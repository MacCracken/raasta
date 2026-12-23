//! Hierarchical Pathfinding A* (HPA*).
//!
//! Divides a [`NavGrid`] into rectangular clusters, identifies entrances
//! between adjacent clusters, and builds an abstract graph for fast
//! long-range pathfinding.
//!
//! Every grid search HPA\* runs — between a cluster's entrances at build
//! time, and from the start and goal to their clusters' entrances per query —
//! is confined to one cluster, so each costs the same however large the map
//! is; the abstract search on top scales with the number of entrances.
//!
//! [`GridClusters`] and [`AbstractGraph`] are snapshots of the grid at build
//! time: rebuild both after editing walkability, costs or `allow_diagonal`.
//! [`AbstractGraph::find_path`] re-validates every refined segment against the
//! grid it is given and never returns a path through a blocked cell, but a
//! stale graph can still give suboptimal routes, and openings created after
//! the build (walls removed) are unknown to it, so routes that need them may
//! be missed.

use serde::{Deserialize, Serialize};

#[cfg(feature = "logging")]
use tracing::instrument;

use crate::grid::{GridPos, NavGrid, RectSearch};

/// Identifier for a cluster in the grid hierarchy.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct ClusterId {
    /// Cluster column (x / cluster_size).
    pub cx: u32,
    /// Cluster row (y / cluster_size).
    pub cy: u32,
}

/// An entrance between two adjacent clusters.
#[derive(Debug, Clone, PartialEq, Eq, Serialize, Deserialize)]
pub struct Entrance {
    /// Cells on the border — each pair is (cell_in_cluster_a, cell_in_cluster_b).
    pub cells: Vec<(GridPos, GridPos)>,
    /// The two clusters this entrance connects.
    pub cluster_a: ClusterId,
    pub cluster_b: ClusterId,
}

/// Grid clustering for HPA*.
///
/// Built from a snapshot of the grid; rebuild it (and the [`AbstractGraph`])
/// after the grid's walkability changes.
#[derive(Debug, Clone)]
pub struct GridClusters {
    cluster_size: u32,
    clusters_wide: u32,
    clusters_high: u32,
    entrances: Vec<Entrance>,
}

impl GridClusters {
    /// Build clusters and identify entrances for the given grid.
    ///
    /// `cluster_size` is the width/height of each cluster in cells (e.g., 8 or 16).
    ///
    /// A `cluster_size` of 0, or a grid with zero width or height, yields an
    /// empty clustering (no clusters, no entrances) for which
    /// [`AbstractGraph::find_path`] always returns `None`.
    #[cfg_attr(feature = "logging", instrument(skip(grid), fields(w = grid.width(), h = grid.height())))]
    #[must_use]
    pub fn build(grid: &NavGrid, cluster_size: u32) -> Self {
        let width = u32::try_from(grid.width()).unwrap_or(u32::MAX);
        let height = u32::try_from(grid.height()).unwrap_or(u32::MAX);
        if cluster_size == 0 || width == 0 || height == 0 {
            return Self {
                cluster_size,
                clusters_wide: 0,
                clusters_high: 0,
                entrances: Vec::new(),
            };
        }
        let clusters_wide = width.div_ceil(cluster_size);
        let clusters_high = height.div_ceil(cluster_size);

        let mut gc = Self {
            cluster_size,
            clusters_wide,
            clusters_high,
            entrances: Vec::new(),
        };

        gc.find_entrances(grid);
        gc
    }

    /// Which cluster a grid position belongs to.
    ///
    /// Returns cluster `(0, 0)` for an empty clustering (`cluster_size` 0).
    #[must_use]
    pub fn cluster_of(&self, pos: GridPos) -> ClusterId {
        ClusterId {
            cx: (pos.x as u32).checked_div(self.cluster_size).unwrap_or(0),
            cy: (pos.y as u32).checked_div(self.cluster_size).unwrap_or(0),
        }
    }

    /// Whether this clustering has no clusters (degenerate grid or cluster size).
    #[inline]
    fn is_empty(&self) -> bool {
        self.clusters_wide == 0 || self.clusters_high == 0
    }

    /// Cluster size in cells.
    #[must_use]
    pub fn cluster_size(&self) -> u32 {
        self.cluster_size
    }

    /// Number of clusters wide.
    #[must_use]
    pub fn clusters_wide(&self) -> u32 {
        self.clusters_wide
    }

    /// Number of clusters high.
    #[must_use]
    pub fn clusters_high(&self) -> u32 {
        self.clusters_high
    }

    /// All identified entrances.
    #[must_use]
    pub fn entrances(&self) -> &[Entrance] {
        &self.entrances
    }

    /// Bounding box of a cluster in grid coordinates (inclusive).
    ///
    /// Coordinates saturate at `i32::MAX` for cluster ids beyond the grid,
    /// in which case `min` may exceed `max`.
    #[must_use]
    pub fn cluster_bounds(&self, id: ClusterId, grid: &NavGrid) -> (GridPos, GridPos) {
        let (min_x, max_x) = cluster_span(id.cx, self.cluster_size);
        let (min_y, max_y) = cluster_span(id.cy, self.cluster_size);
        (
            GridPos::new(min_x, min_y),
            GridPos::new(
                max_x.min(grid_extent(grid.width()) - 1),
                max_y.min(grid_extent(grid.height()) - 1),
            ),
        )
    }

    /// Scan all adjacent cluster pairs and identify entrances.
    fn find_entrances(&mut self, grid: &NavGrid) {
        let max_x = grid_extent(grid.width()) - 1;
        let max_y = grid_extent(grid.height()) - 1;
        // Horizontal borders (between cluster (cx, cy) and (cx+1, cy))
        for cy in 0..self.clusters_high {
            for cx in 0..self.clusters_wide.saturating_sub(1) {
                let (_, border_x) = cluster_span(cx, self.cluster_size);
                let (y_start, y_end) = cluster_span(cy, self.cluster_size);
                let y_end = y_end.min(max_y);

                let cluster_a = ClusterId { cx, cy };
                let cluster_b = ClusterId { cx: cx + 1, cy };

                self.scan_border(
                    grid,
                    border_x,
                    border_x.saturating_add(1),
                    y_start,
                    y_end,
                    true,
                    cluster_a,
                    cluster_b,
                );
            }
        }

        // Vertical borders (between cluster (cx, cy) and (cx, cy+1))
        for cx in 0..self.clusters_wide {
            for cy in 0..self.clusters_high.saturating_sub(1) {
                let (_, border_y) = cluster_span(cy, self.cluster_size);
                let (x_start, x_end) = cluster_span(cx, self.cluster_size);
                let x_end = x_end.min(max_x);

                let cluster_a = ClusterId { cx, cy };
                let cluster_b = ClusterId { cx, cy: cy + 1 };

                self.scan_border(
                    grid,
                    border_y,
                    border_y.saturating_add(1),
                    x_start,
                    x_end,
                    false,
                    cluster_a,
                    cluster_b,
                );
            }
        }
    }

    /// Scan a border between two clusters and create entrances from contiguous
    /// runs of walkable cell pairs.
    #[allow(clippy::too_many_arguments)]
    fn scan_border(
        &mut self,
        grid: &NavGrid,
        a_coord: i32,
        b_coord: i32,
        range_start: i32,
        range_end: i32,
        horizontal: bool,
        cluster_a: ClusterId,
        cluster_b: ClusterId,
    ) {
        let mut current_entrance: Vec<(GridPos, GridPos)> = Vec::new();

        for i in range_start..=range_end {
            let (ax, ay, bx, by) = if horizontal {
                (a_coord, i, b_coord, i)
            } else {
                (i, a_coord, i, b_coord)
            };

            if grid.is_walkable(ax, ay) && grid.is_walkable(bx, by) {
                current_entrance.push((GridPos::new(ax, ay), GridPos::new(bx, by)));
            } else if !current_entrance.is_empty() {
                self.entrances.push(Entrance {
                    cells: std::mem::take(&mut current_entrance),
                    cluster_a,
                    cluster_b,
                });
            }
        }

        if !current_entrance.is_empty() {
            self.entrances.push(Entrance {
                cells: current_entrance,
                cluster_a,
                cluster_b,
            });
        }
    }
}

/// First and last (inclusive) cell coordinate covered by cluster index `c`,
/// saturating at `i32::MAX` instead of overflowing.
#[inline]
fn cluster_span(c: u32, size: u32) -> (i32, i32) {
    let start = u64::from(c) * u64::from(size);
    let end = (u64::from(c) + 1) * u64::from(size);
    (
        i32::try_from(start).unwrap_or(i32::MAX),
        i32::try_from(end.saturating_sub(1)).unwrap_or(i32::MAX),
    )
}

/// A grid dimension as `i32`, saturating for (unaddressable) huge grids.
#[inline]
fn grid_extent(n: usize) -> i32 {
    i32::try_from(n).unwrap_or(i32::MAX)
}

/// Cost of one step onto `to`, charged exactly like [`NavGrid::find_path`]:
/// the step length (1 or √2) times the movement cost of the entered cell.
#[inline]
fn step_cost(grid: &NavGrid, from: GridPos, to: GridPos) -> f32 {
    from.octile_distance(to) * grid.cost(to.x, to.y)
}

/// Weighted cost of walking `path` front to back (the metric grid A* minimises).
#[inline]
fn path_cost(grid: &NavGrid, path: &[GridPos]) -> f32 {
    path.windows(2).map(|w| step_cost(grid, w[0], w[1])).sum()
}

/// Weighted cost of walking `path` back to front. Differs from [`path_cost`]
/// on non-uniform grids because the entered cells differ.
#[inline]
fn reverse_path_cost(grid: &NavGrid, path: &[GridPos]) -> f32 {
    path.windows(2).map(|w| step_cost(grid, w[1], w[0])).sum()
}

/// Whether moving `from → to` is a single legal move on `grid` as it is now:
/// `to` walkable, one cell away, and diagonal only when the grid allows it
/// without cutting a blocked corner (mirrors the grid's neighbour rules).
#[inline]
fn is_legal_step(grid: &NavGrid, from: GridPos, to: GridPos) -> bool {
    if !grid.is_walkable(to.x, to.y) {
        return false;
    }
    let dx = (i64::from(to.x) - i64::from(from.x)).abs();
    let dy = (i64::from(to.y) - i64::from(from.y)).abs();
    match (dx, dy) {
        (0, 1) | (1, 0) => true,
        (1, 1) => {
            grid.allow_diagonal && grid.is_walkable(to.x, from.y) && grid.is_walkable(from.x, to.y)
        }
        _ => false,
    }
}

/// Whether every cell of `path` is walkable and every step is a legal move.
fn is_valid_segment(grid: &NavGrid, path: &[GridPos]) -> bool {
    match path.first() {
        Some(first) => {
            grid.is_walkable(first.x, first.y)
                && path.windows(2).all(|w| is_legal_step(grid, w[0], w[1]))
        }
        None => false,
    }
}

/// A node in the abstract graph — represents one side of an entrance.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct AbstractNodeId(pub u32);

/// An edge in the abstract graph.
#[derive(Debug, Clone)]
struct AbstractEdge {
    to: AbstractNodeId,
    cost: f32,
}

/// Abstract graph for hierarchical pathfinding.
///
/// Nodes are representative cells at cluster entrances.
/// Edges connect entrance pairs (inter-cluster, one step) and entrances within
/// the same cluster (intra-cluster, via a cached shortest path that stays
/// inside the cluster). Edge costs use the
/// same weighted metric as [`NavGrid::find_path`]: step length (1 or √2) times
/// the cost of each entered cell.
///
/// The graph is a snapshot of the grid at build time — rebuild it (and its
/// [`GridClusters`]) after editing the grid. See [`AbstractGraph::find_path`]
/// for how a stale graph behaves.
#[derive(Debug, Clone)]
pub struct AbstractGraph {
    /// Position of each node.
    node_positions: Vec<GridPos>,
    /// Cluster each node belongs to.
    node_clusters: Vec<ClusterId>,
    /// Adjacency list.
    edges: Vec<Vec<AbstractEdge>>,
    /// Cached intra-cluster paths: (node_a, node_b) → grid path.
    /// Keyed with (min_id, max_id) for symmetry.
    path_cache: std::collections::HashMap<(u32, u32), Vec<GridPos>>,
    /// Nodes of each cluster, indexed `cy * clusters_wide + cx`.
    cluster_nodes: Vec<Vec<AbstractNodeId>>,
    clusters_wide: u32,
}

impl AbstractGraph {
    /// Build the abstract graph from grid clusters.
    ///
    /// Each entrance gets a node on either side, joined by a one-step edge.
    /// Within each cluster, one search per node — confined to the cluster —
    /// finds the shortest path to every other node of that cluster; those
    /// paths become cached intra-cluster edges. Nodes that are only connected
    /// through other clusters get no direct edge (the route goes through the
    /// other clusters' nodes instead).
    #[cfg_attr(feature = "logging", instrument(skip(grid, clusters)))]
    #[must_use]
    pub fn build(grid: &NavGrid, clusters: &GridClusters) -> Self {
        let wide = clusters.clusters_wide();
        let slots = wide as usize * clusters.clusters_high() as usize;
        let mut graph = Self {
            node_positions: Vec::new(),
            node_clusters: Vec::new(),
            edges: Vec::new(),
            path_cache: std::collections::HashMap::new(),
            cluster_nodes: vec![Vec::new(); slots],
            clusters_wide: wide,
        };

        // For each entrance, pick a representative cell on each side
        // and create two nodes + an inter-cluster edge.
        // We use the middle cell pair of each entrance.
        for entrance in clusters.entrances() {
            let Some(&(cell_a, cell_b)) = entrance.cells.get(entrance.cells.len() / 2) else {
                continue;
            };

            let id_a = graph.add_node(cell_a, entrance.cluster_a);
            let id_b = graph.add_node(cell_b, entrance.cluster_b);

            // Inter-cluster edge: one step onto the adjacent cell, charged at
            // the entered cell's cost (as grid A* does).
            graph.add_edge(id_a, id_b, step_cost(grid, cell_a, cell_b));
            graph.add_edge(id_b, id_a, step_cost(grid, cell_b, cell_a));
        }

        // Intra-cluster edges: from each node, one search inside the cluster
        // reaches all of the cluster's other nodes. Cache the paths for O(1)
        // refinement.
        let mut search = RectSearch::default();
        for slot in 0..graph.cluster_nodes.len() {
            let nodes = std::mem::take(&mut graph.cluster_nodes[slot]);
            if nodes.len() >= 2 {
                let cluster = ClusterId {
                    cx: (slot % wide as usize) as u32,
                    cy: (slot / wide as usize) as u32,
                };
                let (min, max) = clusters.cluster_bounds(cluster, grid);
                for (i, &a) in nodes.iter().enumerate() {
                    let rest = &nodes[i + 1..];
                    if rest.is_empty() {
                        break;
                    }
                    search.run(grid, graph.node_position(a), None, min, max, false);
                    for &b in rest {
                        let Some(path) = search.path_to(graph.node_position(b)) else {
                            continue;
                        };
                        // The reverse direction replays the same cached path,
                        // so charge it for the cells entered in that direction.
                        graph.add_edge(a, b, path_cost(grid, &path));
                        graph.add_edge(b, a, reverse_path_cost(grid, &path));
                        graph.path_cache.insert(Self::cache_key(a, b), path);
                    }
                }
            }
            graph.cluster_nodes[slot] = nodes;
        }

        graph
    }

    /// Nodes of `cluster` (empty for a cluster this graph does not know).
    fn nodes_in(&self, cluster: ClusterId) -> &[AbstractNodeId] {
        if cluster.cx >= self.clusters_wide {
            return &[];
        }
        let slot = cluster.cy as usize * self.clusters_wide as usize + cluster.cx as usize;
        self.cluster_nodes.get(slot).map_or(&[], Vec::as_slice)
    }

    /// Number of nodes.
    #[must_use]
    pub fn node_count(&self) -> usize {
        self.node_positions.len()
    }

    /// Number of edges (directed).
    #[must_use]
    pub fn edge_count(&self) -> usize {
        self.edges.iter().map(|e| e.len()).sum()
    }

    /// Position of a node.
    ///
    /// Returns the out-of-grid sentinel `GridPos::new(-1, -1)` for an id that
    /// is not in this graph (`id.0 >= node_count()`).
    #[must_use]
    pub fn node_position(&self, id: AbstractNodeId) -> GridPos {
        self.node_positions
            .get(id.0 as usize)
            .copied()
            .unwrap_or(GridPos::new(-1, -1))
    }

    /// Cluster of a node.
    ///
    /// Returns the sentinel `ClusterId { cx: u32::MAX, cy: u32::MAX }` for an
    /// id that is not in this graph (`id.0 >= node_count()`).
    #[must_use]
    pub fn node_cluster(&self, id: AbstractNodeId) -> ClusterId {
        self.node_clusters
            .get(id.0 as usize)
            .copied()
            .unwrap_or(ClusterId {
                cx: u32::MAX,
                cy: u32::MAX,
            })
    }

    fn add_node(&mut self, pos: GridPos, cluster: ClusterId) -> AbstractNodeId {
        let id = AbstractNodeId(self.node_positions.len() as u32);
        self.node_positions.push(pos);
        self.node_clusters.push(cluster);
        self.edges.push(Vec::new());
        if cluster.cx < self.clusters_wide {
            let slot = cluster.cy as usize * self.clusters_wide as usize + cluster.cx as usize;
            if let Some(list) = self.cluster_nodes.get_mut(slot) {
                list.push(id);
            }
        }
        id
    }

    fn add_edge(&mut self, from: AbstractNodeId, to: AbstractNodeId, cost: f32) {
        self.edges[from.0 as usize].push(AbstractEdge { to, cost });
    }

    /// Symmetric cache key — always (min, max).
    fn cache_key(a: AbstractNodeId, b: AbstractNodeId) -> (u32, u32) {
        if a.0 <= b.0 { (a.0, b.0) } else { (b.0, a.0) }
    }

    /// Find a path on the abstract graph using A*.
    ///
    /// If `start` and `goal` share a cluster and are connected inside it, the
    /// shortest path within the cluster is returned (a route through
    /// neighbouring clusters could occasionally be shorter — the usual HPA\*
    /// trade-off). Otherwise `start` and `goal` are connected to the entrance
    /// nodes of their clusters by one search each, confined to the cluster;
    /// A* runs on the abstract graph, and the route is refined through the
    /// cached intra-cluster paths.
    ///
    /// Every refined segment (cached or direct) is re-validated against
    /// `grid`; a segment that is no longer walkable is recomputed with grid
    /// A*, and if that fails the whole query falls back to
    /// [`NavGrid::find_path`]. The result therefore never crosses a blocked
    /// cell or makes an illegal move, even when `self` and `clusters` are
    /// stale. A stale graph may still give a suboptimal route, and routes that
    /// need an opening created after the build may be missed (`None`) —
    /// rebuild both structures after editing the grid.
    ///
    /// Returns `None` if no path exists, or if `clusters` is empty (built with
    /// `cluster_size` 0 or from a zero-sized grid).
    #[cfg_attr(feature = "logging", instrument(skip(self, grid, clusters)))]
    #[must_use]
    pub fn find_path(
        &self,
        grid: &NavGrid,
        clusters: &GridClusters,
        start: GridPos,
        goal: GridPos,
    ) -> Option<Vec<GridPos>> {
        if clusters.is_empty() {
            return None;
        }
        if !grid.is_walkable(start.x, start.y) || !grid.is_walkable(goal.x, goal.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }

        let start_cluster = clusters.cluster_of(start);
        let goal_cluster = clusters.cluster_of(goal);
        let (start_min, start_max) = clusters.cluster_bounds(start_cluster, grid);

        // Same cluster: a path inside it, if there is one.
        let mut start_tree = RectSearch::default();
        if start_cluster == goal_cluster
            && start_tree.run(grid, start, Some(goal), start_min, start_max, false)
        {
            return start_tree.path_to(goal);
        }

        // Costs from `start` to every cell of its cluster, and from every
        // cell of the goal's cluster to `goal`.
        start_tree.run(grid, start, None, start_min, start_max, false);
        let (goal_min, goal_max) = clusters.cluster_bounds(goal_cluster, grid);
        let mut goal_tree = RectSearch::default();
        goal_tree.run(grid, goal, None, goal_min, goal_max, true);

        // Build temporary extended graph with start/goal inserted
        let n = self.node_positions.len();
        let start_id = AbstractNodeId(n as u32);
        let goal_id = AbstractNodeId((n + 1) as u32);

        let start_edges: Vec<AbstractEdge> = self
            .nodes_in(start_cluster)
            .iter()
            .filter_map(|&to| {
                let cost = start_tree.cost_to(self.node_position(to))?;
                Some(AbstractEdge { to, cost })
            })
            .collect();
        let goal_edges_incoming: Vec<(AbstractNodeId, f32)> = self
            .nodes_in(goal_cluster)
            .iter()
            .filter_map(|&from| Some((from, goal_tree.cost_to(self.node_position(from))?)))
            .collect();

        // A* on abstract graph with temporary nodes
        let total_nodes = n + 2;
        let mut g_score = vec![f32::INFINITY; total_nodes];
        let mut came_from: Vec<Option<u32>> = vec![None; total_nodes];
        let mut closed = vec![false; total_nodes];

        g_score[start_id.0 as usize] = 0.0;
        let mut open = std::collections::BinaryHeap::new();

        let h = start.octile_distance(goal);
        open.push(std::cmp::Reverse((OrderedFloat(h), start_id.0)));

        while let Some(std::cmp::Reverse((OrderedFloat(_f), current_raw))) = open.pop() {
            let current = current_raw as usize;

            if current_raw == goal_id.0 {
                // Reconstruct abstract path
                let abstract_path = self.reconstruct_abstract_path(&came_from, start_id, goal_id);
                return self.refine_path(
                    grid,
                    clusters,
                    &abstract_path,
                    (start, &start_tree),
                    (goal, &goal_tree),
                );
            }

            if closed[current] {
                continue;
            }
            closed[current] = true;

            // Get edges for current node
            let edges: &[AbstractEdge] = if current_raw == start_id.0 {
                &start_edges
            } else if current_raw == goal_id.0 {
                &[]
            } else {
                &self.edges[current]
            };

            for edge in edges {
                let next = edge.to.0 as usize;
                if closed[next] {
                    continue;
                }
                let tentative_g = g_score[current] + edge.cost;
                if tentative_g < g_score[next] {
                    g_score[next] = tentative_g;
                    came_from[next] = Some(current_raw);
                    let next_pos = if edge.to == goal_id {
                        goal
                    } else {
                        self.node_positions[next]
                    };
                    let h = next_pos.octile_distance(goal);
                    open.push(std::cmp::Reverse((
                        OrderedFloat(tentative_g + h),
                        edge.to.0,
                    )));
                }
            }

            // Also check goal edges from current node
            if current_raw != start_id.0 && current_raw != goal_id.0 {
                for &(node_id, cost) in &goal_edges_incoming {
                    if node_id.0 as usize == current {
                        let next = goal_id.0 as usize;
                        if !closed[next] {
                            let tentative_g = g_score[current] + cost;
                            if tentative_g < g_score[next] {
                                g_score[next] = tentative_g;
                                came_from[next] = Some(current_raw);
                                let h = goal.octile_distance(goal); // 0
                                open.push(std::cmp::Reverse((
                                    OrderedFloat(tentative_g + h),
                                    goal_id.0,
                                )));
                            }
                        }
                    }
                }
            }
        }

        None
    }

    fn reconstruct_abstract_path(
        &self,
        came_from: &[Option<u32>],
        start_id: AbstractNodeId,
        goal_id: AbstractNodeId,
    ) -> Vec<AbstractNodeId> {
        let mut path = Vec::new();
        let mut current = goal_id.0;
        loop {
            path.push(AbstractNodeId(current));
            if current == start_id.0 {
                break;
            }
            match came_from[current as usize] {
                Some(prev) => current = prev,
                None => break,
            }
        }
        path.reverse();
        path
    }

    /// Refine an abstract path into a full grid path.
    ///
    /// The start and goal segments come from the query's cluster searches.
    /// Cached intra-cluster paths are used after checking them cell by cell
    /// against the current `grid`; a stale one is searched again inside its
    /// cluster, then on the whole grid, and if that fails too the query falls
    /// back to a full grid A*.
    fn refine_path(
        &self,
        grid: &NavGrid,
        clusters: &GridClusters,
        abstract_path: &[AbstractNodeId],
        (start, start_tree): (GridPos, &RectSearch),
        (goal, goal_tree): (GridPos, &RectSearch),
    ) -> Option<Vec<GridPos>> {
        if abstract_path.len() < 2 {
            return grid.find_path(start, goal);
        }

        let n = self.node_positions.len();
        let mut repair = RectSearch::default();
        let mut full_path: Vec<GridPos> = Vec::new();

        for w in abstract_path.windows(2) {
            let (from, to) = (w[0].0 as usize, w[1].0 as usize);
            // Every segment after the first starts on the previous one's last cell.
            let skip = usize::from(!full_path.is_empty());

            let segment = if from >= n {
                // start → its cluster's entrance node
                start_tree.path_to(self.node_position(w[1]))
            } else if to >= n {
                // goal cluster's entrance node → goal
                goal_tree.path_to(self.node_position(w[0]))
            } else {
                let (from_pos, to_pos) = (self.node_position(w[0]), self.node_position(w[1]));
                let key = Self::cache_key(w[0], w[1]);
                if let Some(cached) = self.path_cache.get(&key) {
                    if is_valid_segment(grid, cached) {
                        // Cache stores A→B; if we need B→A, walk it backwards
                        if key.0 == w[0].0 {
                            full_path.extend(cached.iter().skip(skip).copied());
                        } else {
                            full_path.extend(cached.iter().rev().skip(skip).copied());
                        }
                        continue;
                    }
                    // Stale: search again inside the cluster first.
                    let (min, max) = clusters.cluster_bounds(self.node_cluster(w[0]), grid);
                    if repair.run(grid, from_pos, Some(to_pos), min, max, false) {
                        repair.path_to(to_pos)
                    } else {
                        grid.find_path(from_pos, to_pos)
                    }
                } else if grid.is_walkable(from_pos.x, from_pos.y)
                    && is_legal_step(grid, from_pos, to_pos)
                {
                    // Inter-cluster edge (adjacent cells) — direct step
                    if skip == 0 {
                        full_path.push(from_pos);
                    }
                    full_path.push(to_pos);
                    continue;
                } else {
                    // A stale inter-cluster step.
                    grid.find_path(from_pos, to_pos)
                }
            };

            let Some(segment) = segment else {
                // The abstract route is out of date with the grid.
                return grid.find_path(start, goal);
            };
            full_path.extend(segment.into_iter().skip(skip));
        }

        Some(full_path)
    }
}

/// Wrapper for f32 ordering in BinaryHeap (min-heap via Reverse).
#[derive(Debug, Clone, Copy, PartialEq)]
struct OrderedFloat(f32);

impl Eq for OrderedFloat {}

impl PartialOrd for OrderedFloat {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for OrderedFloat {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        self.0
            .partial_cmp(&other.0)
            .unwrap_or(std::cmp::Ordering::Equal)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn cluster_of_basic() {
        let grid = NavGrid::new(20, 20, 1.0);
        let gc = GridClusters::build(&grid, 8);

        assert_eq!(
            gc.cluster_of(GridPos::new(0, 0)),
            ClusterId { cx: 0, cy: 0 }
        );
        assert_eq!(
            gc.cluster_of(GridPos::new(7, 7)),
            ClusterId { cx: 0, cy: 0 }
        );
        assert_eq!(
            gc.cluster_of(GridPos::new(8, 0)),
            ClusterId { cx: 1, cy: 0 }
        );
        assert_eq!(
            gc.cluster_of(GridPos::new(16, 16)),
            ClusterId { cx: 2, cy: 2 }
        );
    }

    #[test]
    fn cluster_dimensions() {
        let grid = NavGrid::new(20, 20, 1.0);
        let gc = GridClusters::build(&grid, 8);

        assert_eq!(gc.cluster_size(), 8);
        assert_eq!(gc.clusters_wide(), 3); // ceil(20/8) = 3
        assert_eq!(gc.clusters_high(), 3);
    }

    #[test]
    fn entrances_open_grid() {
        let grid = NavGrid::new(16, 16, 1.0);
        let gc = GridClusters::build(&grid, 8);

        // 2x2 clusters, open grid: should have entrances on all internal borders
        assert!(!gc.entrances().is_empty());

        // Each border should produce exactly 1 entrance (fully open = 1 contiguous run)
        // 1 horizontal border + 1 vertical border = 2 borders total for 2x2
        // Horizontal: cluster(0,0)↔(1,0) and cluster(0,1)↔(1,1) = 2
        // Vertical: cluster(0,0)↔(0,1) and cluster(1,0)↔(1,1) = 2
        assert_eq!(gc.entrances().len(), 4);
    }

    #[test]
    fn entrances_with_wall() {
        let mut grid = NavGrid::new(16, 16, 1.0);
        // Block half the horizontal border between cluster (0,0) and (1,0)
        for y in 0..4 {
            grid.set_walkable(7, y, false); // left side of border
        }

        let gc = GridClusters::build(&grid, 8);

        // The horizontal border between (0,0)↔(1,0) should be split:
        // y=0..3 blocked, y=4..7 open → 1 entrance (the open part)
        let border_entrances: Vec<_> = gc
            .entrances()
            .iter()
            .filter(|e| {
                e.cluster_a == ClusterId { cx: 0, cy: 0 }
                    && e.cluster_b == ClusterId { cx: 1, cy: 0 }
            })
            .collect();

        assert_eq!(border_entrances.len(), 1);
        // Should have 4 cell pairs (y=4,5,6,7)
        assert_eq!(border_entrances[0].cells.len(), 4);
    }

    #[test]
    fn entrances_fully_blocked_border() {
        let mut grid = NavGrid::new(16, 16, 1.0);
        // Block entire horizontal border between cluster (0,0) and (1,0)
        for y in 0..8 {
            grid.set_walkable(7, y, false);
        }

        let gc = GridClusters::build(&grid, 8);

        let border_entrances: Vec<_> = gc
            .entrances()
            .iter()
            .filter(|e| {
                e.cluster_a == ClusterId { cx: 0, cy: 0 }
                    && e.cluster_b == ClusterId { cx: 1, cy: 0 }
            })
            .collect();

        // Fully blocked — no entrances
        assert!(border_entrances.is_empty());
    }

    #[test]
    fn cluster_bounds() {
        let grid = NavGrid::new(20, 20, 1.0);
        let gc = GridClusters::build(&grid, 8);

        let (min, max) = gc.cluster_bounds(ClusterId { cx: 0, cy: 0 }, &grid);
        assert_eq!(min, GridPos::new(0, 0));
        assert_eq!(max, GridPos::new(7, 7));

        // Last cluster may be smaller
        let (min, max) = gc.cluster_bounds(ClusterId { cx: 2, cy: 2 }, &grid);
        assert_eq!(min, GridPos::new(16, 16));
        assert_eq!(max, GridPos::new(19, 19));
    }

    #[test]
    fn entrance_cells_are_adjacent() {
        let grid = NavGrid::new(16, 16, 1.0);
        let gc = GridClusters::build(&grid, 8);

        for entrance in gc.entrances() {
            for (a, b) in &entrance.cells {
                let dx = (a.x - b.x).abs();
                let dy = (a.y - b.y).abs();
                assert_eq!(
                    dx + dy,
                    1,
                    "entrance cells must be adjacent: ({},{}) ({},{})",
                    a.x,
                    a.y,
                    b.x,
                    b.y
                );
            }
        }
    }

    #[test]
    fn single_cluster_no_entrances() {
        let grid = NavGrid::new(5, 5, 1.0);
        let gc = GridClusters::build(&grid, 8);

        assert_eq!(gc.clusters_wide(), 1);
        assert_eq!(gc.clusters_high(), 1);
        assert!(gc.entrances().is_empty());
    }

    // --- Abstract graph tests ---

    #[test]
    fn abstract_graph_open_grid() {
        let grid = NavGrid::new(16, 16, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        // 4 entrances, each produces 2 nodes = 8 nodes
        assert_eq!(graph.node_count(), 8);
        // Each entrance has 2 inter-cluster edges (bidirectional) = 8
        // Plus intra-cluster edges between nodes in the same cluster
        assert!(graph.edge_count() > 8);
    }

    #[test]
    fn abstract_graph_nodes_are_walkable() {
        let grid = NavGrid::new(16, 16, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        for i in 0..graph.node_count() {
            let pos = graph.node_position(AbstractNodeId(i as u32));
            assert!(
                grid.is_walkable(pos.x, pos.y),
                "abstract node at ({},{}) is not walkable",
                pos.x,
                pos.y
            );
        }
    }

    #[test]
    fn abstract_graph_with_wall() {
        let mut grid = NavGrid::new(16, 16, 1.0);
        // Block entire horizontal border between (0,0)↔(1,0)
        for y in 0..8 {
            grid.set_walkable(7, y, false);
        }
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        // Fewer nodes because one border is fully blocked
        assert!(graph.node_count() < 8);
    }

    #[test]
    fn abstract_graph_intra_cluster_edges() {
        let grid = NavGrid::new(24, 8, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        // 3x1 clusters: 2 horizontal borders, each with 1 entrance
        // Cluster (1,0) has 2 entrance nodes (left and right border)
        // They should be connected with an intra-cluster edge
        assert!(graph.edge_count() > 4); // more than just inter-cluster
    }

    #[test]
    fn abstract_graph_empty_grid() {
        let grid = NavGrid::new(5, 5, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        // Single cluster — no entrances, no nodes
        assert_eq!(graph.node_count(), 0);
        assert_eq!(graph.edge_count(), 0);
    }

    // --- HPA* search tests ---

    #[test]
    fn hpa_cross_cluster_path() {
        let grid = NavGrid::new(32, 32, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        let path = graph.find_path(&grid, &clusters, GridPos::new(0, 0), GridPos::new(31, 31));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(31, 31));

        // Path should be contiguous
        for w in path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(dx <= 1 && dy <= 1 && (dx + dy) > 0);
        }
    }

    #[test]
    fn hpa_same_cluster_path() {
        let grid = NavGrid::new(32, 32, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        // Both in cluster (0,0)
        let path = graph.find_path(&grid, &clusters, GridPos::new(1, 1), GridPos::new(5, 5));
        assert!(path.is_some());
    }

    #[test]
    fn hpa_same_cell() {
        let grid = NavGrid::new(16, 16, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        let path = graph.find_path(&grid, &clusters, GridPos::new(3, 3), GridPos::new(3, 3));
        assert_eq!(path, Some(vec![GridPos::new(3, 3)]));
    }

    #[test]
    fn hpa_blocked_start() {
        let mut grid = NavGrid::new(16, 16, 1.0);
        grid.set_walkable(0, 0, false);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        assert!(
            graph
                .find_path(&grid, &clusters, GridPos::new(0, 0), GridPos::new(15, 15))
                .is_none()
        );
    }

    #[test]
    fn hpa_with_wall() {
        let mut grid = NavGrid::new(32, 32, 1.0);
        // Wall across the middle with a gap
        for y in 0..30 {
            grid.set_walkable(16, y, false);
        }
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        let path = graph.find_path(&grid, &clusters, GridPos::new(0, 0), GridPos::new(31, 31));
        assert!(path.is_some());
        let path = path.unwrap();
        // All cells should be walkable
        for p in &path {
            assert!(grid.is_walkable(p.x, p.y));
        }
    }

    #[test]
    fn hpa_matches_astar_reachability() {
        let mut grid = NavGrid::new(32, 32, 1.0);
        // Complete wall — no path
        for y in 0..32 {
            grid.set_walkable(16, y, false);
        }
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        let astar = grid.find_path(GridPos::new(0, 0), GridPos::new(31, 31));
        let hpa = graph.find_path(&grid, &clusters, GridPos::new(0, 0), GridPos::new(31, 31));
        assert_eq!(astar.is_some(), hpa.is_some());
    }

    // ---- 1.1.0 audit regressions ----

    /// Every cell walkable and every step a legal grid move.
    fn assert_valid_grid_path(grid: &NavGrid, path: &[GridPos]) {
        for p in path {
            assert!(grid.is_walkable(p.x, p.y), "blocked cell {p:?} in path");
        }
        for w in path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(dx <= 1 && dy <= 1 && dx + dy > 0, "illegal step {w:?}");
            if dx == 1 && dy == 1 {
                assert!(grid.is_walkable(w[1].x, w[0].y) && grid.is_walkable(w[0].x, w[1].y));
            }
        }
    }

    /// Weighted cost exactly as `NavGrid::find_path` charges it.
    fn weighted_cost(grid: &NavGrid, path: &[GridPos]) -> f32 {
        path.windows(2)
            .map(|w| w[0].octile_distance(w[1]) * grid.cost(w[1].x, w[1].y))
            .sum()
    }

    #[test]
    fn hpa_stale_cached_path_is_revalidated() {
        let mut grid = NavGrid::new(24, 8, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);
        // Edit the grid after building: the cached cluster (1,0) segment runs through here.
        grid.set_walkable(12, 4, false);

        let path = graph
            .find_path(&grid, &clusters, GridPos::new(0, 4), GridPos::new(23, 4))
            .expect("path still exists around the new obstacle");
        assert!(!path.contains(&GridPos::new(12, 4)));
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 4));
        assert_eq!(*path.last().unwrap(), GridPos::new(23, 4));
        assert_valid_grid_path(&grid, &path);
    }

    #[test]
    fn hpa_stale_entrance_cell_falls_back_to_grid_search() {
        let mut grid = NavGrid::new(24, 8, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);
        // Block the abstract node cells of the (0,0)↔(1,0) entrance (mid = y 4).
        grid.set_walkable(8, 4, false);

        let path = graph
            .find_path(&grid, &clusters, GridPos::new(0, 4), GridPos::new(23, 4))
            .expect("grid is still connected");
        assert!(!path.contains(&GridPos::new(8, 4)));
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 4));
        assert_eq!(*path.last().unwrap(), GridPos::new(23, 4));
        assert_valid_grid_path(&grid, &path);
    }

    #[test]
    fn hpa_stale_graph_disallowed_diagonals_revalidated() {
        // 2x2 clusters: every route crosses a third cluster through a cached,
        // diagonal-heavy segment between two of its entrances.
        let mut grid = NavGrid::new(16, 16, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);
        grid.allow_diagonal = false;

        let path = graph
            .find_path(&grid, &clusters, GridPos::new(15, 0), GridPos::new(0, 15))
            .expect("path exists");
        for w in path.windows(2) {
            let d = (w[1].x - w[0].x).abs() + (w[1].y - w[0].y).abs();
            assert_eq!(d, 1, "diagonal step {w:?} with allow_diagonal = false");
        }
    }

    #[test]
    fn hpa_respects_terrain_cost() {
        let mut grid = NavGrid::new(16, 8, 1.0);
        grid.set_walkable(7, 4, false);
        grid.set_cost(7, 2, 100.0);
        grid.set_cost(8, 2, 100.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);

        let start = GridPos::new(0, 2);
        let goal = GridPos::new(15, 2);
        let astar = grid.find_path(start, goal).expect("A* path");
        let hpa = graph
            .find_path(&grid, &clusters, start, goal)
            .expect("HPA path");
        let astar_cost = weighted_cost(&grid, &astar);
        let hpa_cost = weighted_cost(&grid, &hpa);
        assert!(
            hpa_cost < astar_cost * 1.5,
            "HPA cost {hpa_cost} should be near A* cost {astar_cost}"
        );
        assert!(!hpa.contains(&GridPos::new(7, 2)) && !hpa.contains(&GridPos::new(8, 2)));
    }

    #[test]
    fn hpa_zero_cluster_size_does_not_panic() {
        let grid = NavGrid::new(16, 16, 1.0);
        let clusters = GridClusters::build(&grid, 0);
        assert_eq!(clusters.clusters_wide(), 0);
        assert_eq!(clusters.clusters_high(), 0);
        assert!(clusters.entrances().is_empty());
        let _ = clusters.cluster_of(GridPos::new(3, 3));
        let graph = AbstractGraph::build(&grid, &clusters);
        assert_eq!(graph.node_count(), 0);
        assert!(
            graph
                .find_path(&grid, &clusters, GridPos::new(0, 0), GridPos::new(15, 15))
                .is_none()
        );
        assert!(
            graph
                .find_path(&grid, &clusters, GridPos::new(0, 0), GridPos::new(1, 1))
                .is_none()
        );
    }

    #[test]
    fn hpa_zero_sized_grid_does_not_panic() {
        for (w, h) in [(0, 16), (16, 0), (0, 0)] {
            let grid = NavGrid::try_new(w, h, 1.0).expect("zero-sized grid is constructible");
            let clusters = GridClusters::build(&grid, 8);
            assert_eq!(clusters.clusters_wide(), 0);
            assert_eq!(clusters.clusters_high(), 0);
            let graph = AbstractGraph::build(&grid, &clusters);
            assert!(
                graph
                    .find_path(&grid, &clusters, GridPos::new(0, 0), GridPos::new(1, 1))
                    .is_none()
            );
        }
    }

    #[test]
    fn hpa_node_accessors_invalid_id_do_not_panic() {
        let grid = NavGrid::new(16, 16, 1.0);
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);
        let bad = AbstractNodeId(9_999);
        let pos = graph.node_position(bad);
        assert!(!grid.is_walkable(pos.x, pos.y));
        assert_eq!(
            graph.node_cluster(bad),
            ClusterId {
                cx: u32::MAX,
                cy: u32::MAX
            }
        );
    }

    #[test]
    fn hpa_cluster_bounds_huge_id_does_not_overflow() {
        let grid = NavGrid::new(20, 20, 1.0);
        let gc = GridClusters::build(&grid, 8);
        let (min, max) = gc.cluster_bounds(
            ClusterId {
                cx: u32::MAX,
                cy: u32::MAX / 2,
            },
            &grid,
        );
        assert_eq!(min, GridPos::new(i32::MAX, i32::MAX));
        assert_eq!(max, GridPos::new(19, 19));
        // Bounds of a real cluster are unchanged.
        let (min, max) = gc.cluster_bounds(ClusterId { cx: 1, cy: 2 }, &grid);
        assert_eq!(min, GridPos::new(8, 16));
        assert_eq!(max, GridPos::new(15, 19));
    }

    // ---- cluster-bounded searches ------------------------------------------

    /// 16x16 grid in 8x8 clusters with a diagonal wall (x == y) across
    /// cluster (0, 0): its right and bottom entrances are connected only
    /// through the other three clusters.
    fn diagonal_wall_grid() -> NavGrid {
        let mut grid = NavGrid::new(16, 16, 1.0);
        for i in 0..8 {
            grid.set_walkable(i, i, false);
        }
        grid
    }

    #[test]
    fn hpa_intra_cluster_paths_stay_in_their_cluster() {
        // Regression: intra-cluster edges came from full-grid A*, so two
        // entrances separated inside a cluster were joined by a cached path
        // that detoured through three other clusters.
        let grid = diagonal_wall_grid();
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);
        assert!(!graph.path_cache.is_empty());
        for (&(a, b), path) in &graph.path_cache {
            let cluster = graph.node_cluster(AbstractNodeId(a));
            assert_eq!(cluster, graph.node_cluster(AbstractNodeId(b)));
            let (min, max) = clusters.cluster_bounds(cluster, &grid);
            for p in path {
                assert!(
                    (min.x..=max.x).contains(&p.x) && (min.y..=max.y).contains(&p.y),
                    "cached path {a}->{b} leaves cluster {cluster:?} at {p:?}"
                );
            }
        }
        // The route still exists, around through the other clusters.
        let path = graph
            .find_path(&grid, &clusters, GridPos::new(7, 0), GridPos::new(0, 7))
            .expect("connected around the wall");
        assert_valid_grid_path(&grid, &path);
    }

    #[test]
    fn hpa_same_cluster_route_may_leave_the_cluster() {
        // Start and goal share a cluster but are only connected outside it.
        let grid = diagonal_wall_grid();
        let clusters = GridClusters::build(&grid, 8);
        let graph = AbstractGraph::build(&grid, &clusters);
        let (start, goal) = (GridPos::new(6, 1), GridPos::new(1, 6));
        let path = graph
            .find_path(&grid, &clusters, start, goal)
            .expect("connected around the wall");
        assert_eq!((path[0], *path.last().unwrap()), (start, goal));
        assert_valid_grid_path(&grid, &path);
        assert!(path.iter().any(|p| p.x >= 8 || p.y >= 8));
    }

    #[test]
    fn hpa_matches_astar_reachability_on_random_grids() {
        let mut seed = 0x2545_f491_u32;
        let mut next = |n: u32| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) % n
        };
        for trial in 0..12 {
            let mut grid = NavGrid::new(40, 40, 1.0);
            grid.allow_diagonal = trial % 3 != 0;
            for y in 0..40 {
                for x in 0..40 {
                    if next(100) < 28 {
                        grid.set_walkable(x, y, false);
                    }
                }
            }
            let clusters = GridClusters::build(&grid, 8);
            let graph = AbstractGraph::build(&grid, &clusters);
            for _ in 0..30 {
                let start = GridPos::new(next(40) as i32, next(40) as i32);
                let goal = GridPos::new(next(40) as i32, next(40) as i32);
                let astar = grid.find_path(start, goal);
                let hpa = graph.find_path(&grid, &clusters, start, goal);
                assert_eq!(
                    astar.is_some(),
                    hpa.is_some(),
                    "trial {trial}: {start:?} -> {goal:?}"
                );
                if let (Some(a), Some(h)) = (astar, hpa) {
                    assert_eq!((h[0], *h.last().unwrap()), (start, goal));
                    assert_valid_grid_path(&grid, &h);
                    assert!(weighted_cost(&grid, &h) >= weighted_cost(&grid, &a) - 1e-3);
                }
            }
        }
    }
}
