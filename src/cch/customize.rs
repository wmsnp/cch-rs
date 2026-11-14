//! Parallelized metric customization phase.
//!
//! Customization is the "C" in CCH. Once the structural topology is built, this module
//! takes a specific set of edge weights (e.g., travel times for a specific vehicle profile)
//! and propagates them through the shortcut arcs.
//!
//! This phase is parallelized using `rayon`. It uses atomic spin-locks (`AtomicBool`)
//! and reusable thread-local workspaces to evaluate
//! the elimination tree levels concurrently.

use std::cell::RefCell;
use std::cmp::Reverse;
use std::collections::BinaryHeap;
use std::sync::atomic::{AtomicBool, Ordering};

use rayon::prelude::*;

use crate::cch::contract::Topology;
use crate::cch::{Cch, CchGraph};

thread_local! {
    static PARTIAL_QUEUE: RefCell<MinArcQueue> = RefCell::default();
    static FULL_BUFFER: RefCell<(Vec<WeightPair>, Vec<AtomicBool>)> = const { RefCell::new((Vec::new(), Vec::new())) };
    static WORKSPACE: RefCell<Vec<WeightPair>> = const { RefCell::new(Vec::new()) };
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct WeightPair {
    up: f32,
    down: f32,
}
#[derive(Clone)]
pub struct Weights {
    pub up: Vec<f32>,
    pub down: Vec<f32>,
}
#[repr(C)]
#[derive(Clone, Copy)]
pub struct WitnessPair {
    pub up: u32,
    pub down: u32,
}
#[derive(Clone)]
pub struct Shortcuts {
    pub middles: Vec<WitnessPair>,
}

#[derive(Debug, Clone)]
pub struct WeightMap {
    pub up_map: Vec<u32>,
    pub down_map: Vec<u32>,
}
impl WeightMap {
    pub fn build<G: CchGraph>(graph: &G, ranks: &[u32], topology: &Topology) -> Self {
        let (mut up_map, mut down_map) = (vec![u32::MAX; graph.num_edges()], vec![u32::MAX; graph.num_edges()]);
        (0..graph.num_nodes() as u32).for_each(|u| {
            let u_rank = ranks[u as usize];
            graph.edge_indices(u as usize).for_each(|edge_idx| {
                let v_rank = ranks[graph.head()[edge_idx] as usize];
                let (from_r, to_r) = if u_rank < v_rank { (u_rank, v_rank) } else { (v_rank, u_rank) };
                if let Some(arc_id) = unsafe { topology.find_edge_id(from_r, to_r) } {
                    let target = if u_rank < v_rank { &mut up_map } else { &mut down_map };
                    target[edge_idx] = arc_id;
                }
            });
        });
        Self { up_map, down_map }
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

#[derive(Clone, Copy)]
struct RawSlice<T>(*mut T);
unsafe impl<T> Send for RawSlice<T> {}
unsafe impl<T> Sync for RawSlice<T> {}
impl<T> RawSlice<T> {
    #[inline(always)]
    unsafe fn get(self, i: usize) -> *mut T { unsafe { self.0.add(i) } }
}

#[derive(Default)]
struct MinArcQueue {
    heap: BinaryHeap<Reverse<u32>>,
    queued: Vec<bool>,
}
impl MinArcQueue {
    fn push(&mut self, arc: u32) {
        let slot = &mut self.queued[arc as usize];
        if !*slot {
            *slot = true;
            self.heap.push(Reverse(arc));
        }
    }

    fn pop(&mut self) -> Option<u32> {
        self.heap.pop().map(|Reverse(arc)| {
            self.queued[arc as usize] = false;
            arc
        })
    }
}

#[derive(Clone)]
pub struct PartialUpdateContext {
    tail: Vec<u32>,
    first_in: Vec<u32>,
    in_arc: Vec<u32>,
    in_tail: Vec<u32>,
    up_first: Vec<u32>,
    up_src: Vec<u32>,
    down_first: Vec<u32>,
    down_src: Vec<u32>,
}
impl PartialUpdateContext {
    pub fn build(topology: &Topology, mapper: &WeightMap) -> Self {
        let arc_count = topology.head.len();
        let mut tail = vec![0; arc_count];
        topology.first_out.windows(2).enumerate().for_each(|(u, w)| tail[w[0] as usize..w[1] as usize].fill(u as u32));

        let mut first_in = vec![0; topology.first_out.len()];
        topology.head.iter().for_each(|&v| first_in[v as usize + 1] += 1);
        (1..first_in.len()).for_each(|i| first_in[i] += first_in[i - 1]);

        let mut in_arc = vec![0; arc_count];
        let mut next_in = first_in[..first_in.len() - 1].to_vec();
        topology.head.iter().enumerate().for_each(|(arc, &v)| {
            in_arc[next_in[v as usize] as usize] = arc as u32;
            next_in[v as usize] += 1;
        });

        let in_tail = in_arc.iter().map(|&arc| tail[arc as usize]).collect();
        let (up_first, up_src) = Self::build_source_index(&mapper.up_map, arc_count);
        let (down_first, down_src) = Self::build_source_index(&mapper.down_map, arc_count);

        Self {
            tail,
            first_in,
            in_arc,
            in_tail,
            up_first,
            up_src,
            down_first,
            down_src,
        }
    }

    fn build_source_index(map: &[u32], arc_count: usize) -> (Vec<u32>, Vec<u32>) {
        let mut f = vec![0; arc_count + 1];
        map.iter().filter(|&&a| a != u32::MAX).for_each(|&a| f[a as usize + 1] += 1);
        (1..f.len()).for_each(|i| f[i] += f[i - 1]);
        let (mut s, mut n) = (vec![0; f[arc_count] as usize], f.clone());
        map.iter().enumerate().filter(|&(_, &a)| a != u32::MAX).for_each(|(i, &a)| {
            s[n[a as usize] as usize] = i as u32;
            n[a as usize] += 1;
        });
        (f, s)
    }

    #[inline(always)]
    fn skip_below(values: &[u32], target: u32) -> usize {
        // values[0] < target has already been established.
        let (mut start, mut end) = (1, 1);
        while end < values.len() && values[end] < target {
            start = end + 1;
            end *= 2;
        }
        start + values[start..end.min(values.len())].partition_point(|&v| v < target)
    }

    #[inline(always)]
    fn intersect(a: &[u32], b: &[u32], mut f: impl FnMut(usize, usize)) {
        let (mut i, mut j) = (0, 0);
        while i < a.len() && j < b.len() {
            match a[i].cmp(&b[j]) {
                std::cmp::Ordering::Less => i += Self::skip_below(&a[i..], b[j]),
                std::cmp::Ordering::Greater => j += Self::skip_below(&b[j..], a[i]),
                std::cmp::Ordering::Equal => {
                    f(i, j);
                    i += 1;
                    j += 1;
                },
            }
        }
    }

    #[inline(always)]
    fn match_subset(a: &[u32], b: &[u32], mut f: impl FnMut(usize, usize)) {
        let mut j = 0;
        for (i, &v) in a.iter().enumerate() {
            if b[j] < v {
                j += Self::skip_below(&b[j..], v);
            }
            f(i, j);
            j += 1;
        }
    }

    pub fn for_each_upper<F: FnMut(u32, u32, u32)>(&self, topo: &Topology, arc: u32, mut f: F) {
        let (x, y) = (self.tail[arc as usize] as usize, topo.head[arc as usize] as usize);
        let (xo, yo) = (arc as usize + 1, topo.first_out[y] as usize);
        Self::match_subset(&topo.head[xo..topo.first_out[x + 1] as usize], &topo.head[yo..topo.first_out[y + 1] as usize], |i, j| {
            f(arc, (xo + i) as u32, (yo + j) as u32)
        });
    }

    pub fn for_each_intermediate<F: FnMut(u32, u32, u32)>(&self, topo: &Topology, arc: u32, mut f: F) {
        let (x, y) = (self.tail[arc as usize] as usize, topo.head[arc as usize] as usize);
        let (xo, yo) = (topo.first_out[x] as usize, self.first_in[y] as usize);
        Self::match_subset(&topo.head[xo..arc as usize], &self.in_tail[yo..self.first_in[y + 1] as usize], |i, j| {
            f((xo + i) as u32, arc, self.in_arc[yo + j])
        });
    }

    pub fn for_each_lower<F: FnMut(u32, u32, u32)>(&self, topo: &Topology, arc: u32, mut f: F) {
        let (x, y) = (self.tail[arc as usize] as usize, topo.head[arc as usize] as usize);
        let (xo, yo) = (self.first_in[x] as usize, self.first_in[y] as usize);
        Self::intersect(&self.in_tail[xo..self.first_in[x + 1] as usize], &self.in_tail[yo..self.first_in[y + 1] as usize], |i, j| {
            f(self.in_arc[xo + i], self.in_arc[yo + j], arc)
        });
    }
}

impl Cch {
    pub fn build_partial_update_context(&self) -> PartialUpdateContext { PartialUpdateContext::build(&self.topology, &self.weight_map) }

    #[inline]
    fn ensure_workspace_size(&self, ws: &mut Vec<WeightPair>, required_size: usize) {
        if ws.len() < required_size {
            ws.resize(required_size, WeightPair::INFINITY);
        }
    }

    #[inline(always)]
    fn initial_arc_weight(&self, ctx: &PartialUpdateContext, input_weights: &[f32], arc: u32) -> WeightPair {
        let mut pair = WeightPair::INFINITY;
        ctx.up_src[ctx.up_first[arc as usize] as usize..ctx.up_first[arc as usize + 1] as usize]
            .iter()
            .for_each(|&e| pair.up = pair.up.min(input_weights[e as usize]));
        ctx.down_src[ctx.down_first[arc as usize] as usize..ctx.down_first[arc as usize + 1] as usize]
            .iter()
            .for_each(|&e| pair.down = pair.down.min(input_weights[e as usize]));
        pair
    }

    #[inline]
    fn recompute_arc(&self, ctx: &PartialUpdateContext, input_weights: &[f32], weights: &mut Weights, shortcuts: &mut Shortcuts, arc: u32) -> WeightPair {
        let mut pair = self.initial_arc_weight(ctx, input_weights, arc);
        let mut middle = WitnessPair { up: u32::MAX, down: u32::MAX };

        ctx.for_each_lower(&self.topology, arc, |bottom_arc, mid_arc, _| {
            let bottom = bottom_arc as usize;
            let mid = mid_arc as usize;
            let witness = ctx.tail[bottom];

            let next_up = weights.down[bottom] + weights.up[mid];
            if next_up < pair.up {
                pair.up = next_up;
                middle.up = witness;
            }

            let next_down = weights.up[bottom] + weights.down[mid];
            if next_down < pair.down {
                pair.down = next_down;
                middle.down = witness;
            }
        });

        weights.up[arc as usize] = pair.up;
        weights.down[arc as usize] = pair.down;
        shortcuts.middles[arc as usize] = middle;
        pair
    }

    pub fn customize(&self, mapper: &WeightMap, scheduler: &[Vec<u32>], original_weights: &[f32]) -> (Weights, Shortcuts) {
        let mut weights = Weights { up: Vec::new(), down: Vec::new() };
        let mut shortcuts = Shortcuts { middles: Vec::new() };
        self.customize_into(mapper, scheduler, original_weights, &mut weights, &mut shortcuts);
        (weights, shortcuts)
    }

    pub(super) fn customize_into(&self, mapper: &WeightMap, scheduler: &[Vec<u32>], original_weights: &[f32], out: &mut Weights, shortcuts: &mut Shortcuts) {
        FULL_BUFFER.with(|cell| {
            let mut scratch = cell.borrow_mut();
            let (weights, locks) = &mut *scratch;
            let num_arcs = self.topology.head.len();
            weights.resize(num_arcs, WeightPair::INFINITY);
            weights.fill(WeightPair::INFINITY);
            shortcuts.middles.resize(num_arcs, WitnessPair { up: u32::MAX, down: u32::MAX });
            shortcuts.middles.fill(WitnessPair { up: u32::MAX, down: u32::MAX });

            let weights_ptr = RawSlice(weights.as_mut_ptr());
            let witness_ptr = RawSlice(shortcuts.middles.as_mut_ptr());

            original_weights.iter().enumerate().for_each(|(i, &weight)| unsafe {
                let set_weight = |idx: u32, is_up: bool| {
                    if idx != u32::MAX {
                        let p = &mut *weights_ptr.get(idx as usize);
                        if is_up {
                            p.up = p.up.min(weight);
                        } else {
                            p.down = p.down.min(weight);
                        }
                    }
                };
                set_weight(mapper.up_map[i], true);
                set_weight(mapper.down_map[i], false);
            });

            let num_nodes = self.ranks.len();
            locks.resize_with(num_nodes, || AtomicBool::new(false));

            scheduler.iter().for_each(|l| l.par_iter().for_each(|&u| self.relax_node(u, weights_ptr, witness_ptr, &locks)));

            out.up.clear();
            out.up.extend(weights.iter().map(|w| w.up));
            out.down.clear();
            out.down.extend(weights.iter().map(|w| w.down));
        });
    }

    pub fn customize_partial(&self, mapper: &WeightMap, ctx: &PartialUpdateContext, input_weights: &mut [f32], weights: &mut Weights, shortcuts: &mut Shortcuts, updates: &[(usize, f32)]) {
        if updates.is_empty() {
            return;
        }

        PARTIAL_QUEUE.with(|cell| {
            let mut queue = cell.borrow_mut();
            // pop() clears each marker; only newly added slots need initialization.
            queue.queued.resize(self.topology.head.len(), false);
            updates.iter().for_each(|&(edge_idx, new_weight)| {
                assert!(edge_idx < input_weights.len(), "Input edge index {edge_idx} out of bounds");
                input_weights[edge_idx] = new_weight;

                let up_arc = mapper.up_map[edge_idx];
                if up_arc != u32::MAX {
                    queue.push(up_arc);
                }

                let down_arc = mapper.down_map[edge_idx];
                if down_arc != u32::MAX {
                    queue.push(down_arc);
                }
            });

            while let Some(arc) = queue.pop() {
                let old_up = weights.up[arc as usize];
                let old_down = weights.down[arc as usize];
                let new_pair = self.recompute_arc(ctx, input_weights, weights, shortcuts, arc);

                let up_changed = old_up != new_pair.up;
                let down_changed = old_down != new_pair.down;
                if !up_changed && !down_changed {
                    continue;
                }

                ctx.for_each_intermediate(&self.topology, arc, |bottom_arc, _, top_arc| {
                    let bottom = bottom_arc as usize;
                    let top = top_arc as usize;
                    let witness = ctx.tail[bottom];
                    if up_changed && (shortcuts.middles[top].up == witness || weights.down[bottom] + new_pair.up < weights.up[top])
                        || down_changed && (shortcuts.middles[top].down == witness || weights.up[bottom] + new_pair.down < weights.down[top])
                    {
                        queue.push(top_arc);
                    }
                });

                ctx.for_each_upper(&self.topology, arc, |_, mid_arc, top_arc| {
                    let mid = mid_arc as usize;
                    let top = top_arc as usize;
                    let witness = ctx.tail[arc as usize];
                    if down_changed && (shortcuts.middles[top].up == witness || weights.up[mid] + new_pair.down < weights.up[top])
                        || up_changed && (shortcuts.middles[top].down == witness || weights.down[mid] + new_pair.up < weights.down[top])
                    {
                        queue.push(top_arc);
                    }
                });
            }
        });

        #[cfg(debug_assertions)]
        {
            (0..self.topology.head.len() as u32).for_each(|arc| {
                ctx.for_each_lower(&self.topology, arc, |bottom_arc, mid_arc, top_arc| {
                    let bottom = bottom_arc as usize;
                    let mid = mid_arc as usize;
                    let top = top_arc as usize;
                    assert!(weights.up[top] <= weights.down[bottom] + weights.up[mid]);
                    assert!(weights.down[top] <= weights.up[bottom] + weights.down[mid]);
                });
            });
        }
    }

    #[inline(always)]
    fn relax_node(&self, u: u32, weights_ptr: RawSlice<WeightPair>, witnesses_ptr: RawSlice<WitnessPair>, locks: &[AtomicBool]) {
        let u_rng = unsafe { self.topology.get_range(u as usize) };
        if u_rng.len() < 2 {
            return;
        }
        WORKSPACE.with(|cell| {
            let mut ws = cell.borrow_mut();
            self.ensure_workspace_size(&mut ws, self.ranks.len());

            unsafe {
                let ws_ptr = ws.as_mut_ptr();
                u_rng.clone().for_each(|arc| *ws_ptr.add(self.topology.get_head(arc)) = *weights_ptr.get(arc));

                // The highest neighbor has no later neighbor to form an upper triangle.
                for uv_arc in u_rng.start..u_rng.end - 1 {
                    let v = self.topology.get_head(uv_arc);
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

                    for vw_arc in self.topology.get_range(v) {
                        let w = self.topology.get_head(vw_arc);
                        let uw_pair = *ws_ptr.add(w);

                        let (target_weight, target_witness) = (weights_ptr.get(vw_arc), witnesses_ptr.get(vw_arc));
                        let (n_up, n_down) = (uv_pair.down + uw_pair.up, uv_pair.up + uw_pair.down);

                        if n_up < (*target_weight).up {
                            (*target_weight).up = n_up;
                            (*target_witness).up = u;
                        }
                        if n_down < (*target_weight).down {
                            (*target_weight).down = n_down;
                            (*target_witness).down = u;
                        }
                    }
                    locks[v].store(false, Ordering::Release);
                }
                u_rng.into_iter().for_each(|arc| (*ws_ptr.add(self.topology.get_head(arc))).reset());
            }
        });
    }
}
