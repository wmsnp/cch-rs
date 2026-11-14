mod loader;

use std::sync::Barrier;
use std::thread;

use cch_rs::cch::query::Query;
use cch_rs::cch::*;
use loader::{DimacsGraph, DimacsLoader};
use petgraph::algo::dijkstra;
use petgraph::graph::NodeIndex;
use rand::{RngExt, SeedableRng};
use rand_chacha::ChaCha8Rng;
use rustc_hash::FxHashMap;

const INF: f32 = f32::INFINITY;

fn graph(n: usize, edges: &[(u32, u32, f32)]) -> DimacsGraph {
    let mut edges = edges.to_vec();
    edges.sort_by_key(|e| e.0); // Retain parallel edges and unsorted heads deliberately.
    let mut first_out = vec![0; n + 1];
    for &(u, _, _) in &edges {
        first_out[u as usize + 1] += 1;
    }
    for u in 0..n {
        first_out[u + 1] += first_out[u];
    }
    DimacsGraph {
        first_out,
        head: edges.iter().map(|e| e.1).collect(),
        weights: edges.iter().map(|e| e.2).collect(),
        xs: vec![0.0; n],
        ys: vec![0.0; n],
    }
}

fn profiles(g: &DimacsGraph) -> FxHashMap<u8, Vec<f32>> { FxHashMap::from_iter([(0, g.weights.clone()), (1, g.weights.iter().map(|w| w * 2.0).collect())]) }

fn engine(g: &DimacsGraph) -> CchEngine<u8> { CchEngine::new(g, &profiles(g)) }

fn structure(c: &Cch, n: usize) {
    assert_eq!(c.ranks.len(), n);
    assert_eq!(c.order.len(), n);
    assert_eq!(c.topology.etree.len(), n);
    assert_eq!(c.topology.first_out.len(), n + 1);
    assert_eq!(c.topology.first_out[0], 0);
    assert_eq!(*c.topology.first_out.last().unwrap() as usize, c.topology.head.len());
    for u in 0..n {
        assert_eq!(c.order[c.ranks[u] as usize], u as u32);
        let range = c.topology.first_out[u] as usize..c.topology.first_out[u + 1] as usize;
        let heads = &c.topology.head[range];
        assert!(heads.iter().all(|&v| v as usize > u && (v as usize) < n));
        assert!(heads.windows(2).all(|w| w[0] < w[1]));
        assert_eq!(c.topology.etree[u], heads.first().copied(), "parent at rank {u}");
    }
    let mut scheduled: Vec<_> = c.scheduler.iter().flatten().copied().collect();
    scheduled.sort_unstable();
    assert_eq!(scheduled, (0..n as u32).collect::<Vec<_>>());
}

fn path(g: &DimacsGraph, weights: &[f32], from: u32, to: u32, distance: f32, result: Option<PathResult>) {
    if distance == INF {
        assert!(result.is_none(), "{from}->{to}: expected unreachable, got {result:?}");
        return;
    }
    let result = result.unwrap_or_else(|| panic!("{from}->{to}: missing path of weight {distance}"));
    assert_eq!(result.distance, distance, "{from}->{to}");
    assert_eq!(result.path.first(), Some(&from));
    assert_eq!(result.path.last(), Some(&to));
    assert!(result.path.len() <= g.num_nodes(), "cyclic path: {:?}", result.path);
    let sum: f32 = result
        .path
        .windows(2)
        .map(|w| {
            let weight = g.edge_indices(w[0] as usize).filter(|&e| g.head[e] == w[1]).map(|e| weights[e]).fold(INF, f32::min);
            assert!(weight.is_finite(), "absent/closed edge: {w:?}");
            weight
        })
        .sum();
    assert_eq!(sum, distance, "{from}->{to}: unpacked path {:?}", result.path);
}

// Quarter-integer fixture weights allow exact distance comparisons.
fn all_pairs(g: &DimacsGraph, weights: &[f32], mut query: impl FnMut(u32, u32) -> Option<PathResult>) {
    let mut reference = DimacsLoader::to_petgraph(g);
    for (edge, &w) in reference.edge_weights_mut().zip(weights) {
        *edge = w;
    }
    for from in 0..g.num_nodes() as u32 {
        let distances = dijkstra(&reference, NodeIndex::new(from as usize), None, |e| *e.weight());
        for to in 0..g.num_nodes() as u32 {
            path(g, weights, from, to, *distances.get(&NodeIndex::new(to as usize)).unwrap_or(&INF), query(from, to));
        }
    }
}

fn check(g: &DimacsGraph, e: &CchEngine<u8>, weights: &FxHashMap<u8, Vec<f32>>) {
    let data = e.data.load();
    structure(&data.cch, g.num_nodes());
    for (&id, w) in weights {
        let p = data.profiles[&id].read();
        let arcs = data.cch.topology.head.len();
        assert_eq!((p.weights.up.len(), p.weights.down.len(), p.shortcuts.middles.len()), (arcs, arcs, arcs));
        assert_eq!(p.input_weights, *w);
        drop(p);
        all_pairs(g, w, |from, to| {
            let path = e.query_path(id, from, to);
            assert_eq!(e.query_distance(id, from, to), path.as_ref().map(|r| r.distance));
            path
        });
    }
}

#[test]
fn graph_shapes_and_query_buffer_reuse() {
    for g in [
        graph(0, &[]),
        graph(1, &[]),
        graph(4, &[]),
        graph(6, &[(0, 1, 0.0), (1, 2, 0.0), (2, 0, 0.0), (2, 3, 1.25), (4, 5, 2.5)]),
        graph(4, &[(0, 3, 9.0), (0, 1, 5.0), (0, 1, 1.0), (1, 2, 1.0), (0, 2, 2.0), (2, 3, 0.0), (3, 0, INF), (1, 1, 0.0)]),
        graph(2, &[(0, 1, 7.0)]), // Shrink after a larger graph on the same TLS.
    ] {
        check(&g, &engine(&g), &profiles(&g));
    }
}

#[test]
fn exhaustive_three_node_directed_graphs() {
    let arcs: Vec<_> = (0..3).flat_map(|u| (0..3).filter(move |&v| v != u).map(move |v| (u, v))).collect();
    for mask in 0..1 << arcs.len() {
        let edges: Vec<_> = arcs.iter().enumerate().filter(|(i, _)| mask & (1 << i) != 0).map(|(i, &(u, v))| (u, v, (i % 3) as f32)).collect();
        let g = graph(3, &edges);
        check(&g, &engine(&g), &profiles(&g));
    }
}

#[test]
fn repeated_metric_updates_against_dijkstra() {
    for seed in 0..12 {
        let mut rng = ChaCha8Rng::seed_from_u64(seed);
        let edges: Vec<_> = (0..96).map(|_| (rng.random_range(0..16), rng.random_range(0..16), rng.random_range(0..80) as f32 / 4.0)).collect();
        let g = graph(16, &edges);
        let partial = engine(&g);
        let full = engine(&g);
        let cch = full.data.load().cch.clone();
        let context = cch.build_partial_update_context();
        let mut owned = cch.build_profile(&g.weights);
        let mut q = Query::new(g.num_nodes());
        let mut expected = profiles(&g);
        check(&g, &partial, &expected);
        for step in 0..12 {
            let changes: Vec<_> = match step {
                0 => vec![],
                1 => (0..g.num_edges()).map(|i| (i, INF)).collect(),
                2 => g.weights.iter().copied().enumerate().collect(),
                3 => vec![(0, 9.0), (0, 0.0)],
                _ => (0..8).map(|_| (rng.random_range(0..g.num_edges()), rng.random_range(0..120) as f32 / 4.0)).collect(),
            };
            eprintln!("seed={seed}, update={step}, changes={changes:?}");
            for &(i, w) in &changes {
                expected.get_mut(&0).unwrap()[i] = w;
            }
            partial.update_weights_partial(0, &changes);
            full.update_weights(0, &expected[&0]);
            if step % 2 == 0 {
                cch.customize_profile_partial_with_context(&mut owned, &context, &changes);
            } else {
                cch.customize_profile_partial(&mut owned, &changes);
            }
            check(&g, &partial, &expected);
            check(&g, &full, &expected);
            assert_eq!(owned.input_weights, expected[&0]);
            all_pairs(&g, &expected[&0], |a, b| {
                cch.query(&mut q, &owned.weights, a, b).map(|r| PathResult {
                    distance: r.distance,
                    path: cch.query_path(&q, &owned.shortcuts, &r),
                })
            });
        }
        cch.recustomize_profile(&mut owned, &g.weights);
        all_pairs(&g, &g.weights, |a, b| {
            cch.query(&mut q, &owned.weights, a, b).map(|r| PathResult {
                distance: r.distance,
                path: cch.query_path(&q, &owned.shortcuts, &r),
            })
        });
    }
}

#[test]
fn triangle_enumeration_matches_contracted_graph() {
    for seed in 0..12 {
        let mut rng = ChaCha8Rng::seed_from_u64(seed);
        let edges: Vec<_> = (0..64).map(|_| (rng.random_range(0..18), rng.random_range(0..18), 1.0)).collect();
        let g = graph(18, &edges);
        let cch = Cch::new(&g);
        let context = cch.build_partial_update_context();
        let mut arcs = vec![vec![None; g.num_nodes()]; g.num_nodes()];
        for (u, row) in arcs.iter_mut().enumerate() {
            for arc in cch.topology.first_out[u]..cch.topology.first_out[u + 1] {
                row[cch.topology.head[arc as usize] as usize] = Some(arc);
            }
        }
        let mut triangles = Vec::new();
        for x in 0..g.num_nodes() {
            for y in x + 1..g.num_nodes() {
                for z in y + 1..g.num_nodes() {
                    if let (Some(xy), Some(xz), Some(yz)) = (arcs[x][y], arcs[x][z], arcs[y][z]) {
                        triangles.push([xy, xz, yz]);
                    }
                }
            }
        }
        for arc in 0..cch.topology.head.len() as u32 {
            for kind in 0..3 {
                let expected: Vec<_> = triangles.iter().copied().filter(|t| t[kind] == arc).collect();
                let mut actual = Vec::new();
                let emit = |a, b, c| actual.push([a, b, c]);
                match kind {
                    0 => context.for_each_upper(&cch.topology, arc, emit),
                    1 => context.for_each_intermediate(&cch.topology, arc, emit),
                    _ => context.for_each_lower(&cch.topology, arc, emit),
                }
                assert_eq!(actual, expected, "seed={seed}, arc={arc}, kind={kind}");
            }
        }
    }
}

#[test]
fn partial_updates_with_skewed_triangle_lists() {
    let mut edges = Vec::new();
    for u in 0..256 {
        for h in 0..9 {
            if u % (1 << h) == 0 {
                edges.push((u, 256 + h, (u % 17 + h + 1) as f32));
                edges.push((256 + h, u, (u % 13 + h + 1) as f32));
            }
        }
    }
    edges.push((0, 264, 0.5));
    let g = graph(266, &edges);
    let ranks: Vec<_> = (0..g.num_nodes() as u32).collect();
    let topology = Cch::contract(&ranks, &g);
    let cch = Cch {
        weight_map: customize::WeightMap::build(&g, &ranks, &topology),
        scheduler: topology.build_scheduler(),
        topology,
        order: ranks.clone(),
        ranks,
    };
    let context = cch.build_partial_update_context();
    let mut profile = cch.build_profile(&g.weights);
    let mut expected = g.weights.clone();
    let mut rng = ChaCha8Rng::seed_from_u64(53);
    let mut q = Query::new(g.num_nodes());
    for step in 0..24 {
        let updates: Vec<_> = (0..1 + step % 7)
            .map(|_| {
                let edge = rng.random_range(0..g.num_edges());
                let weight = if step % 3 == 0 { INF } else { rng.random_range(0..80) as f32 / 4.0 };
                (edge, weight)
            })
            .collect();
        for &(edge, weight) in &updates {
            expected[edge] = weight;
        }
        cch.customize_profile_partial_with_context(&mut profile, &context, &updates);
        let (full, _) = cch.customize(&cch.weight_map, &cch.scheduler, &expected);
        assert_eq!(profile.weights.up, full.up, "step {step}");
        assert_eq!(profile.weights.down, full.down, "step {step}");
        all_pairs(&g, &expected, |a, b| {
            cch.query(&mut q, &profile.weights, a, b).map(|r| PathResult {
                distance: r.distance,
                path: cch.query_path(&q, &profile.shortcuts, &r),
            })
        });
    }
}

#[test]
fn suffix_contraction_matches_full_at_every_boundary() {
    let edges: Vec<_> = (0..32).flat_map(|u| [(u, (u + 1) % 32, 1.0), (u, (u * 13 + 7) % 32, 2.0)]).collect();
    let g = graph(32, &edges);
    let cch = Cch::new(&g);
    for start in 0..=32 {
        let mut changed: Vec<_> = edges
            .iter()
            .copied()
            .filter(|&(u, v, _)| cch.ranks[u as usize] < start || cch.ranks[v as usize] < start || (u + v) % 3 != 0)
            .collect();
        if start < 31 {
            changed.push((cch.order[start as usize], cch.order[31], 3.0));
        }
        let changed = graph(32, &changed);
        let expected = Cch::contract(&cch.ranks, &changed);
        let actual = cch.recontract(&changed, start, &cch.topology);
        assert_eq!(actual.first_out, expected.first_out, "boundary {start}");
        assert_eq!(actual.head, expected.head, "boundary {start}");
        assert_eq!(actual.etree, expected.etree, "boundary {start}");
    }
}

#[test]
fn equal_distance_update_replaces_path_witnesses() {
    let g = graph(4, &[(0, 1, 1.0), (0, 2, 1.0), (1, 3, 1.0), (2, 3, 1.0)]);
    let e = engine(&g);
    let before = e.query_path(0, 0, 3).unwrap();
    let closed = g.edge_indices(0).find(|&i| g.head[i] == before.path[1]).unwrap();
    let mut weights = profiles(&g);
    weights.get_mut(&0).unwrap()[closed] = INF;
    e.update_weights_partial(0, &[(closed, INF)]);
    check(&g, &e, &weights);
    let after = e.query_path(0, 0, 3).unwrap();
    assert_eq!(before.distance, after.distance);
    assert_ne!(before.path, after.path);
}

#[test]
fn query_epoch_wraparound() {
    let g = graph(4, &[(0, 1, 2.0), (1, 2, 3.0)]);
    let e = engine(&g);
    let data = e.data.load();
    let profile = data.profiles[&0].read();
    let mut q = Query::new(g.num_nodes());
    // Stale epoch 1 entries must not become valid again after the counter wraps.
    for slot in q.fw.iter_mut().chain(&mut q.bw) {
        slot.epoch = 1;
        slot.dist = 0.0;
    }
    q.epoch = u32::MAX;
    assert!(data.cch.query(&mut q, &profile.weights, 3, 0).is_none());
    assert_eq!(q.epoch, 1);
    all_pairs(&g, &g.weights, |a, b| {
        data.cch.query(&mut q, &profile.weights, a, b).map(|r| PathResult {
            distance: r.distance,
            path: data.cch.query_path(&q, &profile.shortcuts, &r),
        })
    });
}

#[test]
fn missing_profiles_and_empty_updates() {
    let g = graph(2, &[(0, 1, 1.0)]);
    let e = engine(&g);
    assert!(e.query_path(99, 0, 1).is_none());
    assert!(e.query_distance(99, 0, 1).is_none());
    e.update_weights(99, &g.weights);
    e.update_weights_partial(99, &[(0, 7.0)]);
    e.update_weights_partial(0, &[]);
    check(&g, &e, &profiles(&g));
}

fn topology_change(old: &DimacsGraph, new: &DimacsGraph, dirty: &[u32], added: &[u32]) {
    let e = engine(old);
    let clone = e.clone();
    // Exercise rebuilding the cached partial-update context as well.
    if !old.weights.is_empty() {
        e.update_weights_partial(0, &[(0, old.weights[0])]);
    }
    e.update_topology(new, dirty, added, &profiles(new));
    check(new, &clone, &profiles(new));
    check(new, &engine(new), &profiles(new));
    if !new.weights.is_empty() {
        let mut weights = profiles(new);
        weights.get_mut(&0).unwrap()[0] = 0.25;
        clone.update_weights_partial(0, &[(0, 0.25)]);
        check(new, &e, &weights);
    }
}

#[test]
fn topology_edge_insert_delete_and_noop() {
    let old = graph(5, &[(0, 1, 1.0), (1, 2, 1.0), (2, 3, 1.0), (3, 4, 1.0), (0, 4, 8.0)]);
    let new = graph(5, &[(0, 1, 1.0), (1, 4, 0.5), (2, 3, 1.0), (3, 4, 1.0), (0, 4, 8.0)]);
    topology_change(&old, &old, &[], &[]);
    topology_change(&old, &new, &[1, 2, 4], &[]);
    topology_change(&new, &old, &[1, 2, 4], &[]);
}

#[test]
fn topology_remove_last_edge_resets_parent() { topology_change(&graph(2, &[(0, 1, 1.0)]), &graph(2, &[]), &[0, 1], &[]); }

#[test]
fn repeated_topology_edits_against_rebuild() {
    let mut rng = ChaCha8Rng::seed_from_u64(2026);
    let mut edges: Vec<_> = (0..10).map(|u| (u, (u + 1) % 10, 1.0)).collect();
    let mut g = graph(10, &edges);
    let e = engine(&g);
    for step in 0..24 {
        let (u, v) = (rng.random_range(0..10), rng.random_range(0..10));
        edges.retain(|&(a, b, _)| (a, b) != (u, v));
        if step % 3 != 0 {
            edges.push((u, v, rng.random_range(0..16) as f32 / 4.0));
        }
        g = graph(10, &edges);
        eprintln!("topology edit {step}: {u}->{v}");
        e.update_topology(&g, &[u, v], &[], &profiles(&g));
        check(&g, &e, &profiles(&g));
        check(&g, &engine(&g), &profiles(&g));
    }
}

#[test]
fn topology_add_connected_node() { topology_change(&graph(1, &[]), &graph(2, &[(0, 1, 1.0)]), &[0], &[1]); }

#[test]
fn topology_add_isolated_node() { topology_change(&graph(1, &[]), &graph(2, &[]), &[], &[1]); }

#[test]
fn topology_add_connected_component() { topology_change(&graph(1, &[]), &graph(3, &[(1, 2, 1.0)]), &[], &[1, 2]); }

#[test]
fn full_rebuild_replaces_profiles_and_reuses_query_buffers() {
    let e = engine(&graph(0, &[]));
    let clone = e.clone();
    for n in [1, 8, 3, 0, 5] {
        let g = graph(n, &(1..n as u32).map(|v| (v - 1, v, 1.0)).collect::<Vec<_>>());
        let mut weights = profiles(&g);
        weights.remove(&1);
        e.rebuild_topology(&g, &weights);
        check(&g, &clone, &weights);
        if n > 0 {
            assert!(clone.query_path(1, 0, 0).is_none());
        }
        if n > 1 {
            weights.get_mut(&0).unwrap()[0] = 7.0;
            clone.update_weights_partial(0, &[(0, 7.0)]);
            check(&g, &e, &weights);
        }
    }
}

#[test]
fn concurrent_queries_observe_complete_metrics() {
    let g = graph(4, &[(0, 1, 1.0), (0, 2, 8.0), (1, 3, 1.0), (2, 3, 8.0)]);
    let e = engine(&g);
    let barrier = Barrier::new(5);
    thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| {
                barrier.wait();
                for _ in 0..200 {
                    let r = e.query_path(0, 0, 3).unwrap();
                    assert!(matches!(e.query_distance(0, 0, 3), Some(2.0 | 4.0)));
                    assert!((r.distance == 2.0 && r.path == [0, 1, 3]) || (r.distance == 4.0 && r.path == [0, 2, 3]), "mixed metric: {r:?}");
                    assert_eq!(e.query_path(1, 0, 3).unwrap().distance, 4.0);
                }
            });
        }
        barrier.wait();
        for i in 0..100 {
            let weights = if i % 2 == 0 { vec![9.0, 2.0, 9.0, 2.0] } else { g.weights.clone() };
            if i % 2 == 0 {
                e.update_weights(0, &weights);
            } else {
                e.update_weights_partial(0, &weights.into_iter().enumerate().collect::<Vec<_>>());
            }
        }
    });
    check(&g, &e, &profiles(&g));
}

#[test]
fn concurrent_queries_observe_complete_topologies() {
    let graphs = [graph(4, &[(0, 1, 1.0), (1, 3, 1.0)]), graph(4, &[(0, 2, 2.0), (2, 3, 2.0)])];
    let e = engine(&graphs[0]);
    let old = e.data.load_full();
    let barrier = Barrier::new(5);
    thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| {
                barrier.wait();
                for _ in 0..200 {
                    let r = e.query_path(0, 0, 3).unwrap();
                    assert!((r.distance == 2.0 && r.path == [0, 1, 3]) || (r.distance == 4.0 && r.path == [0, 2, 3]), "mixed topology: {r:?}");
                }
            });
        }
        barrier.wait();
        for i in 0..20 {
            let g = &graphs[(i + 1) % 2];
            if i % 2 == 0 {
                e.rebuild_topology(g, &profiles(g));
            } else {
                e.update_topology(g, &[0, 1, 2, 3], &[], &profiles(g));
            }
        }
    });
    check(&graphs[0], &e, &profiles(&graphs[0]));
    // A retained old topology remains usable after newer versions are published.
    let p = old.profiles[&0].read();
    let mut q = Query::new(4);
    all_pairs(&graphs[0], &graphs[0].weights, |a, b| {
        old.cch.query(&mut q, &p.weights, a, b).map(|r| PathResult {
            distance: r.distance,
            path: old.cch.query_path(&q, &p.shortcuts, &r),
        })
    });
}

#[test]
fn concurrent_builds() {
    const CHILD: &str = "CCH_CONCURRENT_BUILD_CHILD";
    if std::env::var_os(CHILD).is_none() {
        let mut child = std::process::Command::new(std::env::current_exe().unwrap())
            .args(["--exact", "concurrent_builds", "--nocapture"])
            .env(CHILD, "1")
            .stdout(std::process::Stdio::piped())
            .stderr(std::process::Stdio::piped())
            .spawn()
            .unwrap();
        let deadline = std::time::Instant::now() + std::time::Duration::from_secs(30);
        while child.try_wait().unwrap().is_none() {
            if std::time::Instant::now() >= deadline {
                child.kill().unwrap();
                child.wait().unwrap();
                panic!("concurrent construction exceeded 30 seconds");
            }
            thread::sleep(std::time::Duration::from_millis(10));
        }
        let output = child.wait_with_output().unwrap();
        assert!(
            output.status.success(),
            "concurrent construction: {}\n{}\n{}",
            output.status,
            String::from_utf8_lossy(&output.stdout),
            String::from_utf8_lossy(&output.stderr)
        );
        return;
    }
    let g = graph(512, &(0..512).flat_map(|u| [(u, (u + 1) % 512, 1.0), (u, (u + 31) % 512, 2.0)]).collect::<Vec<_>>());
    let barrier = Barrier::new(4);
    thread::scope(|s| {
        for _ in 0..4 {
            s.spawn(|| {
                barrier.wait();
                for _ in 0..8 {
                    let e = CchEngine::new(&g, &profiles(&g));
                    assert_eq!(e.query_path(0, 0, 31).unwrap().distance, 2.0);
                }
            });
        }
    });
}

#[test]
fn dimacs_loader_preserves_edges_and_coordinates() {
    let dir = tempfile::tempdir().unwrap();
    let gr = dir.path().join("graph.gr");
    let co = dir.path().join("graph.co");
    std::fs::write(&co, "c unsorted sparse ids, including an isolated node\np aux sp co 4\nv 30 3 4\nv 10 1 2\nv 40 7 8\nv 20 5 6\n").unwrap();
    std::fs::write(&gr, "p sp 4 4\na 20 30 2\na 10 30 9\na 10 30 5\na 30 10 3\n").unwrap();
    let g = DimacsLoader::load_dimacs(gr.to_str().unwrap(), co.to_str().unwrap()).unwrap();
    assert_eq!(g.first_out, [0, 1, 2, 3, 3]);
    assert_eq!(g.head, [2, 2, 0]);
    assert_eq!(g.weights, [5.0, 2.0, 3.0]);
    assert_eq!(g.xs, [1.0, 5.0, 3.0, 7.0]);
    assert_eq!(g.ys, [2.0, 6.0, 4.0, 8.0]);
    check(&g, &engine(&g), &profiles(&g));
    std::fs::write(&gr, "a 10 30 invalid\n").unwrap();
    assert!(DimacsLoader::load_dimacs(gr.to_str().unwrap(), co.to_str().unwrap()).is_err());
}

#[test]
fn optional_colorado_dataset() {
    let (gr, co) = ("tests/data/USA-road-t.COL.gr", "tests/data/USA-road-d.COL.co");
    if !std::path::Path::new(gr).exists() || !std::path::Path::new(co).exists() {
        eprintln!("Skipping optional Colorado dataset (not shipped to crates.io)");
        return;
    }
    let g = DimacsLoader::load_dimacs(gr, co).unwrap();
    assert_eq!((g.num_nodes(), g.num_edges()), (435_666, 1_042_400));
    let e = engine(&g);
    structure(&e.data.load().cch, g.num_nodes());
    let reference = DimacsLoader::to_petgraph(&g);
    let mut rng = ChaCha8Rng::seed_from_u64(42);
    let pairs = [(97_624, 297_078), (0, 0)]
        .into_iter()
        .chain((0..50).map(|_| (rng.random_range(0..g.num_nodes() as u32), rng.random_range(0..g.num_nodes() as u32))));
    for (from, to) in pairs {
        let end = NodeIndex::new(to as usize);
        let distances = dijkstra(&reference, NodeIndex::new(from as usize), Some(end), |e| *e.weight());
        let expected = *distances.get(&end).unwrap_or(&INF);
        assert_eq!(e.query_distance(0, from, to).unwrap_or(INF), expected);
        path(&g, &g.weights, from, to, expected, e.query_path(0, from, to));
    }

    let data = e.data.load();
    let context = data.cch.build_partial_update_context();
    let mut profile = data.cch.build_profile(&g.weights);
    for step in 0..6 {
        let updates: Vec<_> = (0..8)
            .map(|i| {
                let edge = (i * 104_729) % g.num_edges();
                let weight = match step % 3 {
                    0 => g.weights[edge] + 10.0,
                    1 => INF,
                    _ => g.weights[edge],
                };
                (edge, weight)
            })
            .chain([(0, INF), (0, g.weights[0] + step as f32)])
            .collect();
        data.cch.customize_profile_partial_with_context(&mut profile, &context, &updates);
        let (full, _) = data.cch.customize(&data.cch.weight_map, &data.cch.scheduler, &profile.input_weights);
        assert_eq!(profile.weights.up, full.up, "Colorado partial update {step}");
        assert_eq!(profile.weights.down, full.down, "Colorado partial update {step}");
    }
}
