use std::cell::RefCell;
use std::hash::Hash;
use std::sync::Arc;

use arc_swap::ArcSwap;
use rustc_hash::{FxBuildHasher, FxHashMap};

use crate::cch::contract::Topology;
use crate::cch::customize::{Shortcuts, WeightMap, Weights};
use crate::cch::query::Query;

pub mod contract;
pub mod customize;
pub mod order;
pub mod path;
pub mod query;

pub mod prelude {
    pub use super::{Cch, CchEngine, CchGraph, EngineData, PathResult, ProfileData, ProfileId};
}

pub trait ProfileId: Eq + Hash + Copy + Send + Sync + 'static {}
impl<T: Eq + Hash + Copy + Send + Sync + 'static> ProfileId for T {}

thread_local! {
    static QUERY_BUFFER: RefCell<Query> = RefCell::new(Query::new(0));
}

#[derive(Debug, Clone)]
pub struct PathResult {
    pub distance: f32,
    pub path: Vec<u32>,
}

pub trait CchGraph {
    fn num_nodes(&self) -> usize;
    fn num_edges(&self) -> usize;

    fn first_out(&self) -> &[u32];
    fn head(&self) -> &[u32];

    fn x(&self, node_id: u32) -> f32;
    fn y(&self, node_id: u32) -> f32;

    #[inline(always)]
    fn edge_indices(&self, u: usize) -> std::ops::Range<usize> {
        let start = self.first_out()[u] as usize;
        let end = self.first_out()[u + 1] as usize;
        start..end
    }
    #[inline(always)]
    fn neighbors(&self, u: u32) -> impl Iterator<Item = u32> + '_ {
        let range = self.edge_indices(u as usize);
        self.head()[range].iter().cloned()
    }
}

#[derive(Clone)]
pub struct EngineData<P: ProfileId> {
    pub cch: Arc<Cch>,
    pub profiles: FxHashMap<P, Arc<ProfileData>>,
}

#[derive(Clone)]
pub struct CchEngine<P: ProfileId> {
    pub data: Arc<ArcSwap<EngineData<P>>>,
}

impl<P: ProfileId> CchEngine<P> {
    pub fn new<'a, G: CchGraph + Sync>(graph: &G, profile_weights: impl IntoIterator<Item = (&'a P, &'a Vec<f32>)>) -> Self {
        let cch = Arc::new(Cch::new(graph));
        let mut profiles = FxHashMap::default();
        for (pid, weights) in profile_weights {
            let (w, s) = cch.customize(&cch.weight_map, &cch.scheduler, &weights);
            profiles.insert(*pid, Arc::new(ProfileData { weights: w, shortcuts: s }));
        }
        Self {
            data: Arc::new(ArcSwap::from_pointee(EngineData { cch, profiles })),
        }
    }

    pub fn update_weights(&self, profile_id: P, new_weights: &[f32]) {
        let current = self.data.load();
        let (weights, shortcuts) = current.cch.customize(&current.cch.weight_map, &current.cch.scheduler, new_weights);
        let mut new_profiles = current.profiles.clone();
        new_profiles.insert(profile_id, Arc::new(ProfileData { weights, shortcuts }));
        self.data.store(Arc::new(EngineData {
            cch: Arc::clone(&current.cch),
            profiles: new_profiles,
        }));
    }

    pub fn update_topology<G: CchGraph + Sync>(&self, graph: &G, modified_old_nodes: &[u32], new_nodes: &[u32], profile_weights: &FxHashMap<P, Vec<f32>>) {
        let current = self.data.load();
        let mut new_cch_inner = (*current.cch).clone();

        let start_rank = new_cch_inner.update_order(graph, modified_old_nodes, new_nodes);
        let new_topology = new_cch_inner.recontract(graph, start_rank, &current.cch.topology);

        new_cch_inner.weight_map = WeightMap::build(graph, &new_cch_inner.ranks, &new_topology);
        new_cch_inner.scheduler = new_topology.build_scheduler();
        new_cch_inner.topology = new_topology;

        let cch = Arc::new(new_cch_inner);
        let mut profiles = FxHashMap::with_capacity_and_hasher(profile_weights.len(), FxBuildHasher::default());

        for (pid, weights) in profile_weights {
            let (w, s) = cch.customize(&cch.weight_map, &cch.scheduler, weights);
            profiles.insert(*pid, Arc::new(ProfileData { weights: w, shortcuts: s }));
        }

        self.data.store(Arc::new(EngineData { cch, profiles }));
    }

    pub fn rebuild_topology<G: CchGraph + Sync>(&self, graph: &G, profile_weights: &FxHashMap<P, Vec<f32>>) {
        let new_engine = Self::new(graph, profile_weights);
        self.data.store(new_engine.data.load_full());
    }

    pub fn query_path(&self, profile: P, from: u32, to: u32) -> Option<PathResult> {
        let current = self.data.load();
        let profile_data = current.profiles.get(&profile)?;
        QUERY_BUFFER.with(|q| {
            let mut server = q.borrow_mut();
            let num_nodes = current.cch.ranks.len();
            if server.fw.len() < num_nodes {
                *server = Query::new(num_nodes);
            }
            let result = current.cch.query(&mut server, &profile_data.weights, from, to)?;
            let path = current.cch.query_path(&server, &profile_data.shortcuts, &result);
            Some(PathResult { distance: result.distance, path })
        })
    }
}

pub struct ProfileData {
    pub weights: Weights,
    pub shortcuts: Shortcuts,
}

#[derive(Clone)]
pub struct Cch {
    pub topology: Topology,
    pub weight_map: WeightMap,
    pub scheduler: Vec<Vec<u32>>,

    pub ranks: Vec<u32>,
    pub order: Vec<u32>,
}

impl Cch {
    pub fn new<G: CchGraph + Sync>(graph: &G) -> Self {
        let ranks = Self::get_metis_order(graph);

        let mut order = vec![0; graph.num_nodes()];
        for (node_id, &rank) in ranks.iter().enumerate() {
            order[rank as usize] = node_id as u32;
        }

        let topology = Self::contract(&ranks, graph);
        let weight_map = WeightMap::build(graph, &ranks, &topology);
        let scheduler = topology.build_scheduler();

        Self {
            topology,
            weight_map,
            scheduler,
            ranks,
            order,
        }
    }

    pub fn update_order<G: CchGraph + Sync>(&mut self, graph: &G, modified_old_nodes: &[u32], new_nodes: &[u32]) -> u32 {
        let old_num = self.ranks.len();
        let new_num = graph.num_nodes();

        self.ranks.resize(new_num, 0);
        self.order.resize(new_num, 0);

        for (i, &u) in new_nodes.iter().enumerate() {
            let rank = (old_num + i) as u32;
            self.ranks[u as usize] = rank;
            self.order[rank as usize] = u;
        }

        let mut min_dirty_rank = old_num as u32;
        for &u in modified_old_nodes {
            let r = self.ranks[u as usize];
            if r < min_dirty_rank {
                min_dirty_rank = r;
            }
        }

        min_dirty_rank
    }

    pub fn get_order(&self) -> &[u32] {
        &self.order
    }

    pub fn get_ranks(&self) -> &[u32] {
        &self.ranks
    }
}
