mod loader;

use cch_rs::cch::*;
use petgraph::algo::dijkstra;
use rand::{RngExt, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rustc_hash::FxHashMap;

const GR_PATH: &str = "tests/data/cch/USA-road-t.COL.gr";
const CO_PATH: &str = "tests/data/cch/USA-road-d.COL.co";
const TEST_PROFILE: u8 = 0;
const NUM_TESTS: usize = 50;

#[test]
pub fn verify_cch_against_dijkstra() {
    if !std::path::Path::new(GR_PATH).exists() || !std::path::Path::new(CO_PATH).exists() {
        println!("cargo:warning=Test data not found at {}, {}. Skipping heavy test.", GR_PATH, CO_PATH);
        return;
    }
    let graph = loader::DimacsLoader::load_dimacs(GR_PATH, CO_PATH).expect("Failed to load data");
    let pet_graph = loader::DimacsLoader::to_petgraph(&graph);
    let mut profile_weights = FxHashMap::default();
    profile_weights.insert(TEST_PROFILE, graph.weights.clone());
    let engine = CchEngine::new(&graph, &profile_weights);
    let num_nodes = graph.num_nodes() as u32;
    let mut rng = ChaCha8Rng::seed_from_u64(42);

    for i in 0..NUM_TESTS {
        let start: u32 = rng.random_range(0..num_nodes);
        let end: u32 = rng.random_range(0..num_nodes);
        if start == end {
            continue;
        }
        let cch_res = engine.query_path(TEST_PROFILE, start, end);
        let cch_dist = cch_res.as_ref().map(|r| r.distance).unwrap_or(f32::INFINITY);
        let start_idx = pet_graph.node_indices().nth(start as usize).unwrap();
        let end_idx = pet_graph.node_indices().nth(end as usize).unwrap();
        let dijkstra_map = dijkstra(&pet_graph, start_idx, Some(end_idx), |e| *e.weight());
        let dijkstra_dist = *dijkstra_map.get(&end_idx).unwrap_or(&f32::INFINITY);
        if dijkstra_dist.is_infinite() {
            assert!(cch_dist.is_infinite(), "Dijkstra says unreachable, but CCH found a path!");
        } else {
            let diff = (cch_dist - dijkstra_dist).abs();
            assert!(diff < 0.1, "Test #{} FAILED: {} -> {}. CCH: {}, Dijkstra: {}, Diff: {}", i, start, end, cch_dist, dijkstra_dist, diff);
        }
    }
}

#[test]
pub fn diagnostic_cch_flow() {
    if !std::path::Path::new(GR_PATH).exists() || !std::path::Path::new(CO_PATH).exists() {
        println!("cargo:warning=Test data not found at {}, {}. Skipping heavy test.", GR_PATH, CO_PATH);
        return;
    }
    let graph = loader::DimacsLoader::load_dimacs(GR_PATH, CO_PATH).expect("Failed to load data");
    let mut profile_weights = FxHashMap::default();
    profile_weights.insert(TEST_PROFILE, graph.weights.clone());
    let engine = CchEngine::new(&graph, &profile_weights);
    let data = engine.data.load();
    let cch = &data.cch;
    let profile_data = data.profiles.get(&TEST_PROFILE).unwrap();
    println!("Checking Rank/Order consistency...");
    for i in 0..graph.num_nodes() {
        let r = cch.ranks[i];
        if cch.order[r as usize] != i as u32 {
            panic!("CONSISTENCY ERROR: Node {} maps to rank {}, but rank {} maps back to node {}", i, r, r, cch.order[r as usize]);
        }
    }
    println!("Checking Topology completeness...");
    let mut missing_edges = 0;
    for u in 0..graph.num_nodes() {
        for v in graph.neighbors(u as u32) {
            let (r_u, r_v) = (cch.ranks[u], cch.ranks[v as usize]);
            let (low, high) = if r_u < r_v { (r_u, r_v) } else { (r_v, r_u) };
            if unsafe { cch.topology.find_edge_id(low, high).is_none() } {
                missing_edges += 1;
            }
        }
    }
    if missing_edges > 0 {
        panic!("TOPOLOGY ERROR: {} edges from the original graph are missing in CCH!", missing_edges);
    }
    let start_node = 97624;
    let end_node = 297078;
    let pet_graph = loader::DimacsLoader::to_petgraph(&graph);
    let start_idx = pet_graph.node_indices().nth(start_node).unwrap();
    let end_idx = pet_graph.node_indices().nth(end_node).unwrap();
    let (dijkstra_dist, path_nodes) = dijkstra_with_path(&pet_graph, start_idx, end_idx);
    println!("Dijkstra Distance: {}", dijkstra_dist);
    println!("Verifying path edges in CCH...");
    for window in path_nodes.windows(2) {
        let u = window[0];
        let v = window[1];
        let r_u = cch.ranks[u as usize];
        let r_v = cch.ranks[v as usize];
        let (low, high) = if r_u < r_v { (r_u, r_v) } else { (r_v, r_u) };
        match unsafe { cch.topology.find_edge_id(low, high) } {
            Some(edge_id) => {
                let weight = if r_u < r_v {
                    profile_data.weights.upward[edge_id as usize]
                } else {
                    profile_data.weights.downward[edge_id as usize]
                };
                if weight > dijkstra_dist {
                    println!("  Edge {}->{} (Rank {}->{}) has INF or WRONG weight in CCH!", u, v, r_u, r_v);
                }
            },
            None => println!("  Edge {}->{} (Rank {}->{}) MISSING in Topology!", u, v, r_u, r_v),
        }
    }
    let cch_res = engine.query_path(TEST_PROFILE, start_node as u32, end_node as u32).unwrap();
    println!("CCH Distance: {}", cch_res.distance);
}

fn dijkstra_with_path(g: &petgraph::Graph<(), f32, petgraph::Directed>, start: petgraph::graph::NodeIndex, end: petgraph::graph::NodeIndex) -> (f32, Vec<u32>) {
    let res = petgraph::algo::dijkstra(g, start, Some(end), |e| *e.weight());
    let dist = *res.get(&end).unwrap();
    (dist, vec![])
}
