//! Structural graph contraction and elimination tree construction.
//!
//! This module performs the topology-only contraction phase. It determines which shortcut
//! edges need to be added to the graph based on the node ordering.
//!
//! Full and partial contraction share the same suffix contraction pass. Partial updates
//! preserve the unchanged CSR prefix and only allocate mutable adjacency lists for the suffix.

use std::ops::Range;

use crate::cch::{Cch, CchGraph};

#[derive(Clone)]
pub struct Topology {
    pub first_out: Vec<u32>,
    pub head: Vec<u32>,
    pub etree: Vec<Option<u32>>,
}

impl Topology {
    pub fn build_scheduler(&self) -> Vec<Vec<u32>> {
        let n = self.etree.len();
        let mut depths = vec![0; n];
        let mut max_depth = 0;
        for u in (0..n).rev() {
            if let Some(p) = self.etree[u] {
                depths[u] = depths[p as usize] + 1;
                max_depth = max_depth.max(depths[u]);
            }
        }
        let mut levels = vec![Vec::new(); max_depth + 1];
        for u in 0..n {
            levels[max_depth - depths[u]].push(u as u32);
        }
        levels
    }
    /// Finds the edge ID between two nodes.
    ///
    /// # Safety
    /// The caller must ensure that `from` and `to` are valid rank indices
    /// within the bounds of the hierarchy's topology.
    #[inline(always)]
    pub unsafe fn find_edge_id(&self, from: u32, to: u32) -> Option<u32> {
        let r = unsafe { self.get_range(from as usize) };
        self.head[r.clone()].binary_search(&to).ok().map(|idx| (r.start + idx) as u32)
    }
    /// Returns the edge range for a given node.
    ///
    /// # Safety
    /// `u` must be a valid node index within the range `0..num_nodes`.
    #[inline(always)]
    pub unsafe fn get_range(&self, u: usize) -> Range<usize> { unsafe { *self.first_out.get_unchecked(u) as usize..*self.first_out.get_unchecked(u + 1) as usize } }
    /// Returns the head node of a specific edge.
    ///
    /// # Safety
    /// `edge_id` must be a valid edge index within the range `0..num_edges`.
    #[inline(always)]
    pub unsafe fn get_head(&self, edge_id: usize) -> usize { unsafe { *self.head.get_unchecked(edge_id) as usize } }
}

impl Cch {
    fn internal_contract(mut nodes: Vec<Vec<u32>>, mut topology: Topology) -> Topology {
        let start_rank = topology.etree.len();
        for i in 0..nodes.len() {
            nodes[i].sort_unstable();
            nodes[i].dedup();

            let parent = nodes[i].first().copied();
            topology.etree.push(parent);
            if let Some(lowest) = parent {
                let (lower, upper) = nodes.split_at_mut(lowest as usize - start_rank);
                upper[0].extend_from_slice(&lower[i][1..]);
            }
        }
        topology.head.reserve_exact(nodes.iter().map(Vec::len).sum());
        for edges in nodes {
            topology.head.extend_from_slice(&edges);
            topology.first_out.push(topology.head.len() as u32);
        }
        topology
    }

    pub fn contract<G: CchGraph + Sync>(ranks: &[u32], graph: &G) -> Topology {
        let n = graph.num_nodes();

        let mut up_edges = vec![vec![]; n];
        for u in 0..n {
            let u_r = ranks[u];
            for v in graph.neighbors(u as u32) {
                let v_r = ranks[v as usize];
                if u_r < v_r {
                    up_edges[u_r as usize].push(v_r);
                } else if v_r < u_r {
                    up_edges[v_r as usize].push(u_r);
                }
            }
        }

        let mut first_out = Vec::with_capacity(n + 1);
        first_out.push(0);
        Self::internal_contract(
            up_edges,
            Topology {
                first_out,
                head: Vec::new(),
                etree: Vec::with_capacity(n),
            },
        )
    }

    pub fn recontract<G: CchGraph + Sync>(&self, graph: &G, start_rank: u32, old: &Topology) -> Topology { Self::contract_suffix(&self.ranks, graph, start_rank, old) }

    pub(super) fn contract_suffix<G: CchGraph + Sync>(ranks: &[u32], graph: &G, start_rank: u32, old: &Topology) -> Topology {
        let n = graph.num_nodes();
        let start_r = start_rank as usize;

        let mut new_up_edges = vec![vec![]; n - start_r];

        for u in 0..n {
            let u_r = ranks[u] as usize;
            for v in graph.neighbors(u as u32) {
                let v_r = ranks[v as usize] as usize;
                if u_r < v_r && u_r >= start_r {
                    new_up_edges[u_r - start_r].push(v_r as u32);
                } else if v_r < u_r && v_r >= start_r {
                    new_up_edges[v_r - start_r].push(u_r as u32);
                }
            }
        }
        for r in 0..start_r {
            if let Some(parent) = old.etree[r].filter(|&p| p >= start_rank) {
                let range = old.first_out[r] as usize + 1..old.first_out[r + 1] as usize;
                new_up_edges[parent as usize - start_r].extend_from_slice(&old.head[range]);
            }
        }

        let mut prefix = Topology {
            first_out: Vec::with_capacity(n + 1),
            head: Vec::with_capacity(old.head.len()),
            etree: Vec::with_capacity(n),
        };
        prefix.first_out.extend_from_slice(&old.first_out[..start_r + 1]);
        prefix.head.extend_from_slice(&old.head[..old.first_out[start_r] as usize]);
        prefix.etree.extend_from_slice(&old.etree[..start_r]);
        Self::internal_contract(new_up_edges, prefix)
    }
}
