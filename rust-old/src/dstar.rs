//! D\* Lite — incremental replanning for dynamic environments.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use crate::grid::{GridPos, NavGrid};

#[cfg(feature = "logging")]
use tracing::instrument;

/// D\* Lite incremental pathfinder.
///
/// Searches backwards from goal to start. When the environment changes
/// (cells blocked/unblocked, costs changed), call [`update_cell()`](Self::update_cell)
/// to notify, then [`compute_path()`](Self::compute_path) to incrementally
/// update only the affected nodes.
///
/// More efficient than re-running A\* from scratch when few cells change.
pub struct DStarLite {
    start_idx: usize,
    goal_idx: usize,
    grid_width: usize,
    grid_height: usize,
    allow_diagonal: bool,
    /// g values: cost from node to goal.
    g: Vec<f32>,
    /// rhs values: one-step lookahead.
    rhs: Vec<f32>,
    /// Priority queue.
    open: BinaryHeap<DStarNode>,
    /// Key modifier (increases when start position moves).
    km: f32,
    /// Current start position (can change as agent moves).
    start: GridPos,
    /// Goal position.
    goal: GridPos,
    /// Heuristic scale (`min(1, smallest cell cost)`) the queued keys were
    /// built with. Only ever lowered, re-keying the queue, so the heuristic
    /// stays admissible when cheaper cells appear.
    h_scale: f32,
}

#[derive(Clone, Copy)]
struct DStarNode {
    idx: usize,
    key: (f32, f32), // (k1, k2) priority
}

impl PartialEq for DStarNode {
    fn eq(&self, other: &Self) -> bool {
        self.key == other.key
    }
}

impl Eq for DStarNode {}

impl PartialOrd for DStarNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for DStarNode {
    fn cmp(&self, other: &Self) -> Ordering {
        // Min-heap: reverse ordering. Compare k1 first, then k2.
        match other.key.0.partial_cmp(&self.key.0) {
            Some(Ordering::Equal) | None => other
                .key
                .1
                .partial_cmp(&self.key.1)
                .unwrap_or(Ordering::Equal),
            Some(ord) => ord,
        }
    }
}

impl DStarLite {
    /// Initialize D\* Lite for a grid from `start` to `goal`.
    ///
    /// Returns `None` if start or goal is outside the grid.
    #[cfg_attr(feature = "logging", instrument(skip(grid)))]
    #[must_use]
    pub fn new(grid: &NavGrid, start: GridPos, goal: GridPos) -> Option<Self> {
        let w = grid.width();
        let h = grid.height();
        let len = w * h;

        let start_idx = index(start.x, start.y, w, h)?;
        let goal_idx = index(goal.x, goal.y, w, h)?;

        let g = vec![f32::INFINITY; len];
        let rhs = vec![f32::INFINITY; len];
        let h_scale = grid.heuristic_scale();

        let mut inst = Self {
            start_idx,
            goal_idx,
            grid_width: w,
            grid_height: h,
            allow_diagonal: grid.allow_diagonal,
            g,
            rhs,
            open: BinaryHeap::new(),
            km: 0.0,
            start,
            goal,
            h_scale,
        };
        inst.rhs[goal_idx] = 0.0;

        let key = calculate_key(goal_idx, &inst.g, &inst.rhs, start_idx, 0.0, w, h_scale);
        inst.open.push(DStarNode { idx: goal_idx, key });

        Some(inst)
    }

    /// Compute (or recompute) the shortest path.
    ///
    /// Processes all inconsistent cells so the g-field is fully consistent,
    /// enabling reliable full-path extraction via [`path()`](Self::path).
    ///
    /// Call after [`new()`](Self::new) for initial computation, or after
    /// [`update_cell()`](Self::update_cell) for incremental replanning.
    #[cfg_attr(feature = "logging", instrument(skip(self, grid)))]
    pub fn compute_path(&mut self, grid: &NavGrid) {
        self.process_queue(grid, false);
    }

    /// Compute the shortest path with early termination.
    ///
    /// Stops as soon as the start node is locally consistent, which is
    /// sufficient for single-step navigation via [`next_step()`](Self::next_step).
    /// For full path extraction, use [`compute_path()`](Self::compute_path)
    /// instead.
    #[cfg_attr(feature = "logging", instrument(skip(self, grid)))]
    pub fn compute_path_lazy(&mut self, grid: &NavGrid) {
        self.process_queue(grid, true);
    }

    /// Return the next cell to move to from the current start.
    ///
    /// This is the most efficient way to use D\* Lite: call
    /// [`compute_path_lazy()`](Self::compute_path_lazy), take one step with
    /// this method, then call [`set_start()`](Self::set_start) and repeat.
    ///
    /// Returns `None` if no path exists.
    #[must_use]
    pub fn next_step(&self, grid: &NavGrid) -> Option<GridPos> {
        if self.g[self.start_idx] == f32::INFINITY || !grid.is_walkable(self.goal.x, self.goal.y) {
            return None;
        }
        if self.start_idx == self.goal_idx {
            return Some(self.goal);
        }

        let sx = (self.start_idx % self.grid_width) as i32;
        let sy = (self.start_idx / self.grid_width) as i32;
        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];
        let count = grid_neighbors(grid, sx, sy, self.allow_diagonal, &mut neighbors_buf);

        let mut best_idx = None;
        let mut best_cost = f32::INFINITY;
        for &(nx, ny, move_cost) in &neighbors_buf[..count] {
            if let Some(n_idx) = index(nx, ny, self.grid_width, self.grid_height) {
                let cost = move_cost * grid.cost(nx, ny) + self.g[n_idx];
                if cost < best_cost {
                    best_cost = cost;
                    best_idx = Some(n_idx);
                }
            }
        }

        best_idx.map(|idx| {
            GridPos::new(
                (idx % self.grid_width) as i32,
                (idx / self.grid_width) as i32,
            )
        })
    }

    fn process_queue(&mut self, grid: &NavGrid, early_terminate: bool) {
        self.sync_heuristic_scale(grid);
        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];
        // D* Lite expands each vertex at most twice per call (once over-,
        // once under-consistent). This bound is only a safety net against
        // float pathologies: it counts real expansions, never stale or
        // re-keyed queue entries, and leaves generous headroom.
        let max_expansions = self.g.len().saturating_mul(4).saturating_add(64);
        let mut expansions = 0usize;

        while let Some(top) = self.open.peek() {
            if early_terminate {
                let top_key = top.key;
                let start_key = calculate_key(
                    self.start_idx,
                    &self.g,
                    &self.rhs,
                    self.start_idx,
                    self.km,
                    self.grid_width,
                    self.h_scale,
                );
                let g_neq_rhs = self.rhs[self.start_idx] != self.g[self.start_idx];
                if !(key_less(top_key, start_key) || g_neq_rhs) {
                    break;
                }
            }

            let Some(u) = self.open.pop() else {
                break;
            };
            let u_idx = u.idx;
            let ux = (u_idx % self.grid_width) as i32;
            let uy = (u_idx / self.grid_width) as i32;

            let new_key = calculate_key(
                u_idx,
                &self.g,
                &self.rhs,
                self.start_idx,
                self.km,
                self.grid_width,
                self.h_scale,
            );

            if key_less(u.key, new_key) {
                // Key is outdated: reinsert with updated key.
                self.open.push(DStarNode {
                    idx: u_idx,
                    key: new_key,
                });
                continue;
            }
            if is_consistent(self.g[u_idx], self.rhs[u_idx]) {
                // Locally consistent — stale queue entry, skip.
                continue;
            }

            expansions += 1;
            if expansions > max_expansions {
                break;
            }

            if self.g[u_idx] > self.rhs[u_idx] {
                // Overconsistent.
                self.g[u_idx] = self.rhs[u_idx];
                let count = grid_neighbors(grid, ux, uy, self.allow_diagonal, &mut neighbors_buf);
                for &(nx, ny, _) in &neighbors_buf[..count] {
                    if let Some(n_idx) = index(nx, ny, self.grid_width, self.grid_height) {
                        self.update_vertex(grid, n_idx);
                    }
                }
            } else {
                // Underconsistent.
                self.g[u_idx] = f32::INFINITY;
                // Update u itself.
                self.update_vertex(grid, u_idx);
                let count = grid_neighbors(grid, ux, uy, self.allow_diagonal, &mut neighbors_buf);
                for &(nx, ny, _) in &neighbors_buf[..count] {
                    if let Some(n_idx) = index(nx, ny, self.grid_width, self.grid_height) {
                        self.update_vertex(grid, n_idx);
                    }
                }
            }
        }
    }

    /// Lower the heuristic scale if the grid gained cheaper cells, re-keying
    /// every queued entry so the queue order stays valid.
    fn sync_heuristic_scale(&mut self, grid: &NavGrid) {
        let scale = grid.heuristic_scale();
        if scale >= self.h_scale {
            return;
        }
        self.h_scale = scale;
        let entries = std::mem::take(&mut self.open).into_vec();
        for entry in entries {
            let idx = entry.idx;
            if is_consistent(self.g[idx], self.rhs[idx]) {
                continue; // stale; would be skipped on pop anyway
            }
            let key = calculate_key(
                idx,
                &self.g,
                &self.rhs,
                self.start_idx,
                self.km,
                self.grid_width,
                self.h_scale,
            );
            self.open.push(DStarNode { idx, key });
        }
    }

    /// Notify that a cell's cost or walkability has changed.
    ///
    /// Call this for each changed cell, then call [`compute_path()`](Self::compute_path)
    /// to replan.
    #[cfg_attr(feature = "logging", instrument(skip(self, grid)))]
    pub fn update_cell(&mut self, grid: &NavGrid, pos: GridPos) {
        if let Some(idx) = index(pos.x, pos.y, self.grid_width, self.grid_height) {
            self.update_vertex(grid, idx);
            // Also update all neighbors since their paths through this cell changed.
            let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];
            let count = grid_neighbors(grid, pos.x, pos.y, self.allow_diagonal, &mut neighbors_buf);
            for &(nx, ny, _) in &neighbors_buf[..count] {
                if let Some(n_idx) = index(nx, ny, self.grid_width, self.grid_height) {
                    self.update_vertex(grid, n_idx);
                }
            }
        }
    }

    /// Update the start position (when the agent moves).
    ///
    /// Call [`compute_path()`](Self::compute_path) after to update the path.
    pub fn set_start(&mut self, new_start: GridPos) {
        if let Some(new_idx) = index(new_start.x, new_start.y, self.grid_width, self.grid_height) {
            // Increase km by the heuristic distance between old and new start.
            self.km += heuristic(self.start_idx, new_idx, self.grid_width) * self.h_scale;
            self.start = new_start;
            self.start_idx = new_idx;
        }
    }

    /// Extract the current path from start to goal.
    ///
    /// Returns `None` if no path exists.
    #[must_use]
    pub fn path(&self, grid: &NavGrid) -> Option<Vec<GridPos>> {
        if self.g[self.start_idx] == f32::INFINITY || !grid.is_walkable(self.goal.x, self.goal.y) {
            return None;
        }

        let mut path = Vec::new();
        let mut current = self.start_idx;
        let mut visited = vec![false; self.g.len()];
        let max_steps = self.grid_width * self.grid_height;

        for _ in 0..max_steps {
            let cx = (current % self.grid_width) as i32;
            let cy = (current / self.grid_width) as i32;
            path.push(GridPos::new(cx, cy));

            if current == self.goal_idx {
                return Some(path);
            }

            visited[current] = true;

            // Follow the lowest g-cost neighbor.
            let mut best_idx = current;
            let mut best_cost = f32::INFINITY;
            let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];
            let count = grid_neighbors(grid, cx, cy, self.allow_diagonal, &mut neighbors_buf);

            for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                if let Some(n_idx) = index(nx, ny, self.grid_width, self.grid_height) {
                    if visited[n_idx] {
                        continue;
                    }
                    let cost = move_cost * grid.cost(nx, ny) + self.g[n_idx];
                    if cost < best_cost {
                        best_cost = cost;
                        best_idx = n_idx;
                    }
                }
            }

            if best_idx == current {
                return None; // Stuck.
            }
            current = best_idx;
        }

        None
    }

    /// Start position.
    #[must_use]
    pub fn start(&self) -> GridPos {
        self.start
    }

    /// Goal position.
    #[must_use]
    pub fn goal(&self) -> GridPos {
        self.goal
    }

    fn update_vertex(&mut self, grid: &NavGrid, idx: usize) {
        let x = (idx % self.grid_width) as i32;
        let y = (idx / self.grid_width) as i32;

        if idx != self.goal_idx {
            // rhs = min over successors s': c(u,s') + g(s').
            let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];
            let count = grid_neighbors(grid, x, y, self.allow_diagonal, &mut neighbors_buf);

            if !grid.is_walkable(x, y) {
                self.rhs[idx] = f32::INFINITY;
            } else {
                let mut min_rhs = f32::INFINITY;
                for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                    if let Some(n_idx) = index(nx, ny, self.grid_width, self.grid_height) {
                        let cost = move_cost * grid.cost(nx, ny) + self.g[n_idx];
                        if cost < min_rhs {
                            min_rhs = cost;
                        }
                    }
                }
                self.rhs[idx] = min_rhs;
            }
        }

        // Lazy deletion: stale entries in the heap are skipped via key comparison
        // in compute_path, so we simply push a new entry if g != rhs.
        if !is_consistent(self.g[idx], self.rhs[idx]) {
            let key = calculate_key(
                idx,
                &self.g,
                &self.rhs,
                self.start_idx,
                self.km,
                self.grid_width,
                self.h_scale,
            );
            self.open.push(DStarNode { idx, key });
        }
    }
}

/// Convert (x, y) to a flat index, returning `None` if out of bounds.
#[inline]
fn index(x: i32, y: i32, w: usize, h: usize) -> Option<usize> {
    if x >= 0 && y >= 0 && (x as usize) < w && (y as usize) < h {
        Some(y as usize * w + x as usize)
    } else {
        None
    }
}

/// Octile heuristic between two flat indices.
#[inline]
fn heuristic(a: usize, b: usize, width: usize) -> f32 {
    let ax = (a % width) as f32;
    let ay = (a / width) as f32;
    let bx = (b % width) as f32;
    let by = (b / width) as f32;
    let dx = (ax - bx).abs();
    let dy = (ay - by).abs();
    let (min, max) = if dx < dy { (dx, dy) } else { (dy, dx) };
    max + (std::f32::consts::SQRT_2 - 1.0) * min
}

/// Whether `g` and `rhs` agree (local consistency). Checks equality first so
/// two infinities count as consistent (`inf - inf` is NaN).
#[inline]
fn is_consistent(g: f32, rhs: f32) -> bool {
    g == rhs || (g - rhs).abs() <= f32::EPSILON
}

/// Compare two keys lexicographically: (k1, k2) < (k1', k2').
#[inline]
fn key_less(a: (f32, f32), b: (f32, f32)) -> bool {
    a.0 < b.0 || (a.0 == b.0 && a.1 < b.1)
}

/// Compute the priority key for a node. `h_scale` keeps the octile
/// heuristic admissible on grids with costs below 1.
#[inline]
fn calculate_key(
    idx: usize,
    g: &[f32],
    rhs: &[f32],
    start_idx: usize,
    km: f32,
    width: usize,
    h_scale: f32,
) -> (f32, f32) {
    let min_g_rhs = g[idx].min(rhs[idx]);
    let h = heuristic(start_idx, idx, width) * h_scale;
    (min_g_rhs + h + km, min_g_rhs)
}

/// Compute walkable neighbors into a stack buffer, returning the count.
#[inline]
fn grid_neighbors(
    grid: &NavGrid,
    x: i32,
    y: i32,
    allow_diagonal: bool,
    buf: &mut [(i32, i32, f32); 8],
) -> usize {
    const CARDINAL: [(i32, i32); 4] = [(0, 1), (0, -1), (1, 0), (-1, 0)];
    const DIAGONAL: [(i32, i32); 4] = [(1, 1), (1, -1), (-1, 1), (-1, -1)];

    let mut count = 0;
    for (dx, dy) in CARDINAL {
        let nx = x + dx;
        let ny = y + dy;
        if grid.is_walkable(nx, ny) {
            buf[count] = (nx, ny, 1.0);
            count += 1;
        }
    }
    if allow_diagonal {
        for (dx, dy) in DIAGONAL {
            let nx = x + dx;
            let ny = y + dy;
            if grid.is_walkable(nx, ny)
                && grid.is_walkable(x + dx, y)
                && grid.is_walkable(x, y + dy)
            {
                buf[count] = (nx, ny, std::f32::consts::SQRT_2);
                count += 1;
            }
        }
    }
    count
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn dstar_basic_path() {
        let grid = NavGrid::new(10, 10, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 9)).unwrap();
        ds.compute_path(&grid);
        let path = ds.path(&grid);
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn dstar_blocked_no_path() {
        let mut grid = NavGrid::new(10, 1, 1.0);
        grid.set_walkable(5, 0, false);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 0)).unwrap();
        ds.compute_path(&grid);
        assert!(ds.path(&grid).is_none());
    }

    #[test]
    fn dstar_replan_after_block() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 9)).unwrap();
        ds.compute_path(&grid);
        assert!(ds.path(&grid).is_some());

        // Block a cell and replan.
        grid.set_walkable(5, 5, false);
        ds.update_cell(&grid, GridPos::new(5, 5));
        ds.compute_path(&grid);

        let path = ds.path(&grid);
        assert!(path.is_some());
        // Path should avoid (5,5).
        let path = path.unwrap();
        assert!(!path.contains(&GridPos::new(5, 5)));
    }

    #[test]
    fn dstar_replan_after_unblock() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        // Wall.
        for y in 0..9 {
            grid.set_walkable(5, y, false);
        }
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 0)).unwrap();
        ds.compute_path(&grid);
        let path1 = ds.path(&grid).unwrap();

        // Open a gap.
        grid.set_walkable(5, 0, true);
        ds.update_cell(&grid, GridPos::new(5, 0));
        ds.compute_path(&grid);
        let path2 = ds.path(&grid).unwrap();

        // New path should be shorter (goes through the gap).
        assert!(path2.len() <= path1.len());
    }

    #[test]
    fn dstar_same_start_goal() {
        let grid = NavGrid::new(10, 10, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(5, 5), GridPos::new(5, 5)).unwrap();
        ds.compute_path(&grid);
        let path = ds.path(&grid).unwrap();
        assert_eq!(path.len(), 1);
        assert_eq!(path[0], GridPos::new(5, 5));
    }

    #[test]
    fn dstar_set_start() {
        let grid = NavGrid::new(10, 10, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 9)).unwrap();
        ds.compute_path(&grid);

        // Move start.
        ds.set_start(GridPos::new(2, 2));
        ds.compute_path(&grid);
        let path = ds.path(&grid).unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(2, 2));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn dstar_around_obstacle() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        for y in 0..8 {
            grid.set_walkable(5, y, false);
        }
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 0)).unwrap();
        ds.compute_path(&grid);
        let path = ds.path(&grid);
        assert!(path.is_some());
    }

    #[test]
    fn dstar_sequential_updates() {
        let mut grid = NavGrid::new(20, 20, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(19, 19)).unwrap();
        ds.compute_path(&grid);
        assert!(ds.path(&grid).is_some());

        // Block cells one at a time, replan each time
        for i in 0..5 {
            grid.set_walkable(10, i * 3, false);
            ds.update_cell(&grid, GridPos::new(10, i * 3));
            ds.compute_path(&grid);
        }
        let path = ds.path(&grid);
        assert!(path.is_some());
        // Path should avoid all blocked cells
        let path = path.unwrap();
        for i in 0..5 {
            assert!(!path.contains(&GridPos::new(10, i * 3)));
        }
    }

    #[test]
    fn dstar_moving_start_along_path() {
        let grid = NavGrid::new(20, 20, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(19, 19)).unwrap();
        ds.compute_path(&grid);

        // Simulate agent moving along the path
        ds.set_start(GridPos::new(5, 5));
        ds.compute_path(&grid);
        let path = ds.path(&grid).unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(5, 5));
        assert_eq!(*path.last().unwrap(), GridPos::new(19, 19));
    }

    #[test]
    fn dstar_highly_dynamic() {
        let mut grid = NavGrid::new(20, 20, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(19, 19)).unwrap();
        ds.compute_path(&grid);

        // Block and unblock many cells
        for i in 0..10 {
            grid.set_walkable(i * 2, 10, false);
            ds.update_cell(&grid, GridPos::new(i * 2, 10));
        }
        ds.compute_path(&grid);
        assert!(ds.path(&grid).is_some());

        // Unblock them
        for i in 0..10 {
            grid.set_walkable(i * 2, 10, true);
            ds.update_cell(&grid, GridPos::new(i * 2, 10));
        }
        ds.compute_path(&grid);
        assert!(ds.path(&grid).is_some());
    }

    #[test]
    fn dstar_cost_change() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 9)).unwrap();
        ds.compute_path(&grid);
        let _path1 = ds.path(&grid).unwrap();

        // Make center cells expensive
        for y in 3..7 {
            for x in 3..7 {
                grid.set_cost(x, y, 100.0);
                ds.update_cell(&grid, GridPos::new(x, y));
            }
        }
        ds.compute_path(&grid);
        let path2 = ds.path(&grid).unwrap();
        // Path should change to avoid expensive area (or at least still be valid)
        assert!(!path2.is_empty());
        assert_eq!(*path2.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn dstar_large_grid() {
        let grid = NavGrid::new(100, 100, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(99, 99)).unwrap();
        ds.compute_path(&grid);
        let path = ds.path(&grid);
        assert!(path.is_some());
    }

    #[test]
    fn dstar_complete_wall_off() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 9)).unwrap();
        ds.compute_path(&grid);
        assert!(ds.path(&grid).is_some());

        // Wall off completely
        for y in 0..10 {
            grid.set_walkable(5, y, false);
            ds.update_cell(&grid, GridPos::new(5, y));
        }
        ds.compute_path(&grid);
        assert!(ds.path(&grid).is_none());
    }

    #[test]
    fn dstar_unwalkable_start_no_path() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.set_walkable(0, 0, false);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 9)).unwrap();
        ds.compute_path(&grid);
        // Start is unwalkable, so no path should be found
        assert!(ds.path(&grid).is_none());
    }

    #[test]
    fn dstar_unwalkable_goal_no_path() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.set_walkable(9, 9, false);
        let mut ds = DStarLite::new(&grid, GridPos::new(0, 0), GridPos::new(9, 9)).unwrap();
        ds.compute_path(&grid);
        // Goal is unwalkable, so no path should be found
        assert!(ds.path(&grid).is_none());
    }

    // ---- 1.1.0 audit regressions ----

    /// Cost of a contiguous path, charging each step the cost of the cell entered.
    fn path_cost(grid: &NavGrid, path: &[GridPos]) -> f32 {
        path.windows(2)
            .map(|w| {
                let diagonal = w[0].x != w[1].x && w[0].y != w[1].y;
                let step = if diagonal {
                    std::f32::consts::SQRT_2
                } else {
                    1.0
                };
                step * grid.cost(w[1].x, w[1].y)
            })
            .sum()
    }

    fn costs_match(a: f32, b: f32) -> bool {
        (a - b).abs() <= 1e-3 * b.abs().max(1.0)
    }

    #[test]
    fn dstar_replan_long_detour_is_not_truncated() {
        // A wall with a single gap forces a long replan; the old iteration
        // cap (which counted stale pops) stopped it half-way.
        let mut grid = NavGrid::new(10, 10, 1.0);
        let (s, g) = (GridPos::new(0, 0), GridPos::new(9, 9));
        let mut ds = DStarLite::new(&grid, s, g).unwrap();
        ds.compute_path(&grid);
        for y in 1..10 {
            grid.set_walkable(5, y, false);
            ds.update_cell(&grid, GridPos::new(5, y));
        }
        ds.compute_path(&grid);
        let expected = path_cost(&grid, &grid.find_path(s, g).unwrap());
        let path = ds.path(&grid).expect("D* lost the path after replanning");
        let cost = path_cost(&grid, &path);
        assert!(costs_match(cost, expected), "D* {cost} vs A* {expected}");
    }

    #[test]
    fn dstar_cheap_cells_keep_lazy_search_optimal() {
        let mut grid = NavGrid::new(5, 3, 1.0);
        grid.allow_diagonal = false;
        grid.set_cost_rect(0, 0, 4, 0, 0.1);
        let (s, g) = (GridPos::new(0, 1), GridPos::new(4, 1));
        let mut ds = DStarLite::new(&grid, s, g).unwrap();
        ds.compute_path_lazy(&grid);
        let path = ds.path(&grid).unwrap();
        let cost = path_cost(&grid, &path);
        assert!(costs_match(cost, 1.5), "D* lazy {cost} vs optimal 1.5");
    }

    #[test]
    fn dstar_cost_drop_after_init_rescales_heuristic() {
        // Costs fall below 1 after the first plan: queued keys built with the
        // old heuristic scale must not cut the lazy replan short.
        let mut grid = NavGrid::new(5, 3, 1.0);
        grid.allow_diagonal = false;
        let (s, g) = (GridPos::new(0, 1), GridPos::new(4, 1));
        let mut ds = DStarLite::new(&grid, s, g).unwrap();
        ds.compute_path_lazy(&grid);
        for x in 0..5 {
            grid.set_cost(x, 0, 0.1);
            ds.update_cell(&grid, GridPos::new(x, 0));
        }
        ds.compute_path_lazy(&grid);
        let path = ds.path(&grid).unwrap();
        let cost = path_cost(&grid, &path);
        assert!(
            costs_match(cost, 1.5),
            "D* lazy replan {cost} vs optimal 1.5"
        );
    }

    #[test]
    fn dstar_matches_astar_after_random_updates() {
        let mut rng = 0x00d5_7a71_u64;
        let mut next = move |n: u32| {
            rng = rng
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            ((rng >> 33) as u32) % n
        };
        const COSTS: [f32; 6] = [0.5, 1.0, 1.0, 1.0, 2.0, 5.0];
        for case in 0..150 {
            let (w, h) = (4 + next(10) as usize, 4 + next(10) as usize);
            let mut grid = NavGrid::new(w, h, 1.0);
            grid.allow_diagonal = next(3) != 0;
            for y in 0..h as i32 {
                for x in 0..w as i32 {
                    if next(100) < 20 {
                        grid.set_walkable(x, y, false);
                    }
                    if case % 2 == 1 {
                        grid.set_cost(x, y, COSTS[next(COSTS.len() as u32) as usize]);
                    }
                }
            }
            let s = GridPos::new(next(w as u32) as i32, next(h as u32) as i32);
            let g = GridPos::new(next(w as u32) as i32, next(h as u32) as i32);
            let mut ds = DStarLite::new(&grid, s, g).unwrap();
            ds.compute_path(&grid);
            for round in 0..4 {
                if round > 0 {
                    for _ in 0..1 + next(6) {
                        let p = GridPos::new(next(w as u32) as i32, next(h as u32) as i32);
                        match next(3) {
                            0 => grid.set_walkable(p.x, p.y, false),
                            1 => grid.set_walkable(p.x, p.y, true),
                            _ => grid.set_cost(p.x, p.y, COSTS[next(COSTS.len() as u32) as usize]),
                        }
                        ds.update_cell(&grid, p);
                    }
                    ds.compute_path(&grid);
                }
                let expected = grid.find_path(s, g).map(|p| path_cost(&grid, &p));
                let got = ds.path(&grid);
                assert_eq!(
                    got.is_some(),
                    expected.is_some(),
                    "case {case} round {round}: reachability mismatch {s:?}->{g:?}"
                );
                if let (Some(path), Some(expected)) = (got, expected) {
                    let cost = path_cost(&grid, &path);
                    assert!(
                        costs_match(cost, expected),
                        "case {case} round {round}: D* {cost} vs A* {expected}"
                    );
                }
            }
        }
    }
}
