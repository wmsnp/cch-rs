//! Parallelized metric customization phase.
//!
//! Customization is the "C" in CCH. Once the structural topology is built, this module
//! takes a specific set of edge weights (e.g., travel times for a specific vehicle profile)
//! and propagates them through the shortcut edges.
//!
//! This phase is heavily optimized and parallelized using `rayon`. It utilizes a lock-free
//! approach with atomic spin-locks (`AtomicBool`) and thread-local workspaces to evaluate
//! the elimination tree levels concurrently.

use std::cell::RefCell;
use std::sync::atomic::{AtomicBool, Ordering};

use rayon::prelude::*;

use crate::cch::contract::Topology;
use crate::cch::{Cch, CchGraph};

thread_local! {
    static WORKSPACE: RefCell<Vec<WeightPair>> = const { RefCell::new(Vec::new()) };
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct WeightPair {
    up: f32,
    down: f32,
}
pub struct Weights {
    pub upward: Vec<f32>,
    pub downward: Vec<f32>,
}

pub struct Shortcuts {
    pub middles: Vec<MiddlePair>,
}
#[derive(Debug, Clone)]
pub struct WeightMap {
    pub forward_map: Vec<u32>,
    pub backward_map: Vec<u32>,
}

impl WeightMap {
    pub fn build<G: CchGraph>(graph: &G, ranks: &[u32], topology: &Topology) -> Self {
        let (mut forward_map, mut backward_map) = (vec![u32::MAX; graph.num_edges()], vec![u32::MAX; graph.num_edges()]);
        (0..graph.num_nodes() as u32).for_each(|u| {
            let u_rank = ranks[u as usize];
            graph.edge_indices(u as usize).for_each(|edge_idx| {
                let v_rank = ranks[graph.head()[edge_idx] as usize];
                let (from_r, to_r) = if u_rank < v_rank { (u_rank, v_rank) } else { (v_rank, u_rank) };
                if let Some(id) = unsafe { topology.find_edge_id(from_r, to_r) } {
                    let target = if u_rank < v_rank { &mut forward_map } else { &mut backward_map };
                    target[edge_idx] = id;
                }
            });
        });
        Self { forward_map, backward_map }
    }
}
impl WeightPair {
    const INFINITY: Self = Self {
        up: f32::INFINITY,
        down: f32::INFINITY,
    };
    #[inline(always)]
    fn is_infinite(&self) -> bool { self.up == f32::INFINITY && self.down == f32::INFINITY }
    #[inline(always)]
    fn reset(&mut self) {
        self.up = f32::INFINITY;
        self.down = f32::INFINITY;
    }
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct MiddlePair {
    pub up: u32,
    pub down: u32,
}

#[derive(Clone, Copy)]
struct RawSlice<T>(*mut T);
unsafe impl<T> Send for RawSlice<T> {}
unsafe impl<T> Sync for RawSlice<T> {}
impl<T> RawSlice<T> {
    #[inline(always)]
    unsafe fn get(self, i: usize) -> *mut T { unsafe { self.0.add(i) } }
}

impl Cch {
    #[inline]
    fn ensure_workspace_size(&self, ws: &mut Vec<WeightPair>, required_size: usize) {
        if ws.len() < required_size {
            ws.resize(required_size, WeightPair::INFINITY);
        }
    }

    pub fn customize(&self, mapper: &WeightMap, scheduler: &[Vec<u32>], original_weights: &[f32]) -> (Weights, Shortcuts) {
        let n_edges = self.topology.head.len();
        let mut weights = vec![WeightPair::INFINITY; n_edges];
        let mut middles = vec![MiddlePair { up: u32::MAX, down: u32::MAX }; n_edges];

        let w_ptr = RawSlice(weights.as_mut_ptr());
        let m_ptr = RawSlice(middles.as_mut_ptr());

        original_weights.iter().enumerate().for_each(|(i, &w)| unsafe {
            let set_weight = |idx: u32, is_up: bool| {
                if idx != u32::MAX {
                    let p = &mut *w_ptr.get(idx as usize);
                    if is_up {
                        p.up = p.up.min(w);
                    } else {
                        p.down = p.down.min(w);
                    }
                }
            };
            set_weight(mapper.forward_map[i], true);
            set_weight(mapper.backward_map[i], false);
        });

        let num_nodes = self.ranks.len();
        let locks: Vec<AtomicBool> = (0..num_nodes).map(|_| AtomicBool::new(false)).collect();

        scheduler.iter().for_each(|l| l.par_iter().for_each(|&u| self.relax_node(u, w_ptr, m_ptr, &locks)));

        (
            Weights {
                upward: weights.iter().map(|w| w.up).collect(),
                downward: weights.iter().map(|w| w.down).collect(),
            },
            Shortcuts { middles },
        )
    }

    #[inline(always)]
    fn relax_node(&self, u: u32, w: RawSlice<WeightPair>, m: RawSlice<MiddlePair>, locks: &[AtomicBool]) {
        WORKSPACE.with(|cell| {
            let mut ws = cell.borrow_mut();
            self.ensure_workspace_size(&mut ws, self.ranks.len());

            unsafe {
                let ws_ptr = ws.as_mut_ptr();
                let u_rng = self.topology.get_range(u as usize);
                u_rng.clone().for_each(|i| *ws_ptr.add(self.topology.get_head(i)) = *w.get(i));

                for e_uv in u_rng.clone() {
                    let v = self.topology.get_head(e_uv);
                    let uv_pair = *ws_ptr.add(v);
                    if uv_pair.is_infinite() {
                        continue;
                    }

                    let mut backoff = 1;
                    while locks[v].compare_exchange_weak(false, true, Ordering::Acquire, Ordering::Relaxed).is_err() {
                        for _ in 0..backoff {
                            std::hint::spin_loop();
                        }
                        if backoff < 64 {
                            backoff <<= 1;
                        }
                    }

                    for e_vw in self.topology.get_range(v) {
                        let w_node = self.topology.get_head(e_vw);
                        let uw_pair = *ws_ptr.add(w_node);

                        let (target_w, target_m) = (w.get(e_vw), m.get(e_vw));
                        let (n_up, n_down) = (uv_pair.down + uw_pair.up, uv_pair.up + uw_pair.down);

                        if n_up < (*target_w).up {
                            (*target_w).up = n_up;
                            (*target_m).up = u;
                        }
                        if n_down < (*target_w).down {
                            (*target_w).down = n_down;
                            (*target_m).down = u;
                        }
                    }
                    locks[v].store(false, Ordering::Release);
                }
                u_rng.into_iter().for_each(|i| (*ws_ptr.add(self.topology.get_head(i))).reset());
            }
        });
    }
}
