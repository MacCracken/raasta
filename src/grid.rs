//! Grid-based navigation and A* pathfinding.

use std::cmp::Ordering;
use std::collections::BinaryHeap;

use hisab::Vec2;
use serde::{Deserialize, Serialize};

use crate::error::NavError;

#[cfg(feature = "logging")]
use tracing::instrument;

/// A position on the navigation grid.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct GridPos {
    pub x: i32,
    pub y: i32,
}

impl GridPos {
    #[must_use]
    pub fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }

    /// Manhattan distance to another position.
    #[inline]
    #[must_use]
    pub fn manhattan_distance(self, other: GridPos) -> i32 {
        (self.x - other.x).abs() + (self.y - other.y).abs()
    }

    /// Octile distance (allows diagonal movement).
    #[inline]
    #[must_use]
    pub fn octile_distance(self, other: GridPos) -> f32 {
        let dx = (self.x - other.x).abs() as f32;
        let dy = (self.y - other.y).abs() as f32;
        let (min, max) = if dx < dy { (dx, dy) } else { (dy, dx) };
        max + (std::f32::consts::SQRT_2 - 1.0) * min
    }
}

/// A 2D navigation grid with walkability and movement costs.
///
/// Walkability is stored as a bitset (1 bit per cell) for 8x memory
/// reduction compared to `Vec<bool>`.
///
/// Movement is 8-connected when [`allow_diagonal`](Self::allow_diagonal) is
/// set (a diagonal step is only allowed when both orthogonally adjacent cells
/// are walkable — no corner-cutting), 4-connected otherwise. A step costs its
/// length (1 or √2) times the cost of the cell being entered.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(try_from = "NavGridData")]
pub struct NavGrid {
    width: usize,
    height: usize,
    cell_size: f32,
    /// Bit-packed walkability: 1 = walkable, 0 = blocked. Each u64 stores 64 cells.
    walkable: Vec<u64>,
    /// Per-cell movement cost multiplier (1.0 = normal).
    costs: Vec<f32>,
    /// Whether diagonal movement is allowed.
    pub allow_diagonal: bool,
    /// `min(1, smallest cell cost)`: scales every search heuristic so it
    /// stays admissible when some cells are cheaper than 1. Derived; rebuilt
    /// on deserialization.
    #[serde(skip)]
    min_cost: f32,
    /// Number of cells whose cost, capped at 1, equals `min_cost`. Lets
    /// `min_cost` be maintained in O(1) per cost write.
    #[serde(skip)]
    min_cost_cells: usize,
    /// Number of cells whose cost is not exactly 1.0 (JPS requires none).
    #[serde(skip)]
    non_unit_costs: usize,
}

/// Serialized form of [`NavGrid`]; validated and used to rebuild derived
/// caches on load. Field names and order match the serialized `NavGrid`.
#[derive(Deserialize)]
struct NavGridData {
    width: usize,
    height: usize,
    cell_size: f32,
    walkable: Vec<u64>,
    costs: Vec<f32>,
    allow_diagonal: bool,
}

/// Reasons a serialized [`NavGrid`] is rejected.
#[derive(Debug)]
enum NavGridDataError {
    Grid(NavError),
    WalkableLen { expected: usize, actual: usize },
    CostsLen { expected: usize, actual: usize },
    NanCost { index: usize },
}

impl std::fmt::Display for NavGridDataError {
    fn fmt(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
        match self {
            Self::Grid(e) => write!(f, "{e}"),
            Self::WalkableLen { expected, actual } => {
                write!(f, "walkable bitset has {actual} words, expected {expected}")
            }
            Self::CostsLen { expected, actual } => {
                write!(f, "costs has {actual} entries, expected {expected}")
            }
            Self::NanCost { index } => write!(f, "cost at cell {index} is NaN"),
        }
    }
}

impl TryFrom<NavGridData> for NavGrid {
    type Error = NavGridDataError;

    fn try_from(data: NavGridData) -> Result<Self, Self::Error> {
        let len = NavGrid::checked_len(data.width, data.height, data.cell_size)
            .map_err(NavGridDataError::Grid)?;
        let words = len.div_ceil(64);
        if data.walkable.len() != words {
            return Err(NavGridDataError::WalkableLen {
                expected: words,
                actual: data.walkable.len(),
            });
        }
        if data.costs.len() != len {
            return Err(NavGridDataError::CostsLen {
                expected: len,
                actual: data.costs.len(),
            });
        }
        if let Some(index) = data.costs.iter().position(|c| c.is_nan()) {
            return Err(NavGridDataError::NanCost { index });
        }
        let mut grid = Self {
            width: data.width,
            height: data.height,
            cell_size: data.cell_size,
            walkable: data.walkable,
            costs: data.costs,
            allow_diagonal: data.allow_diagonal,
            min_cost: 1.0,
            min_cost_cells: 0,
            non_unit_costs: 0,
        };
        // Same clamping as the cost setters.
        for c in &mut grid.costs {
            *c = c.max(MIN_CELL_COST);
        }
        grid.recompute_cost_stats();
        Ok(grid)
    }
}

/// Smallest cell cost accepted by the cost setters; lower values are clamped.
const MIN_CELL_COST: f32 = f32::EPSILON;

impl NavGrid {
    /// Create a new grid where all cells are walkable.
    ///
    /// Never panics: if `width * height` overflows `usize`, or `cell_size`
    /// is not finite and positive, a 1x1 fallback grid is returned instead.
    /// Use [`try_new`](Self::try_new) to detect these cases.
    #[must_use]
    pub fn new(width: usize, height: usize, cell_size: f32) -> Self {
        Self::try_new(width, height, cell_size).unwrap_or_else(|_| {
            // Saturating fallback: return a minimal 1x1 grid rather than panicking.
            // Keep the cell size finite and positive (NaN -> EPSILON).
            let cell_size = if cell_size.is_finite() {
                cell_size.max(f32::EPSILON)
            } else if cell_size > 0.0 {
                f32::MAX
            } else {
                f32::EPSILON
            };
            Self {
                width: 1,
                height: 1,
                cell_size,
                walkable: vec![u64::MAX; 1],
                costs: vec![1.0; 1],
                allow_diagonal: true,
                min_cost: 1.0,
                min_cost_cells: 1,
                non_unit_costs: 0,
            }
        })
    }

    /// Fallible constructor — returns an error instead of panicking on overflow.
    ///
    /// # Errors
    ///
    /// Returns [`NavError::GridOverflow`] if `width * height` overflows `usize`,
    /// or [`NavError::InvalidCellSize`] if `cell_size` is not finite and positive.
    pub fn try_new(width: usize, height: usize, cell_size: f32) -> Result<Self, NavError> {
        let len = Self::checked_len(width, height, cell_size)?;
        let bitset_len = len.div_ceil(64);
        Ok(Self {
            width,
            height,
            cell_size,
            walkable: vec![u64::MAX; bitset_len], // all bits set = all walkable
            costs: vec![1.0; len],
            allow_diagonal: true,
            min_cost: 1.0,
            min_cost_cells: len,
            non_unit_costs: 0,
        })
    }

    /// Validate grid parameters; returns the cell count.
    fn checked_len(width: usize, height: usize, cell_size: f32) -> Result<usize, NavError> {
        if !(cell_size.is_finite() && cell_size > 0.0) {
            return Err(NavError::InvalidCellSize { value: cell_size });
        }
        width
            .checked_mul(height)
            .ok_or(NavError::GridOverflow { width, height })
    }

    #[must_use]
    pub fn width(&self) -> usize {
        self.width
    }

    #[must_use]
    pub fn height(&self) -> usize {
        self.height
    }

    #[must_use]
    pub fn cell_size(&self) -> f32 {
        self.cell_size
    }

    /// Set whether a cell is walkable.
    pub fn set_walkable(&mut self, x: i32, y: i32, walkable: bool) {
        if let Some(idx) = self.index(x, y) {
            self.write_walkable(idx, walkable);
        }
    }

    #[inline]
    fn write_walkable(&mut self, idx: usize, walkable: bool) {
        let word = idx / 64;
        let bit = idx % 64;
        if walkable {
            self.walkable[word] |= 1u64 << bit;
        } else {
            self.walkable[word] &= !(1u64 << bit);
        }
    }

    /// Check if a cell is walkable.
    #[inline]
    #[must_use]
    pub fn is_walkable(&self, x: i32, y: i32) -> bool {
        self.index(x, y)
            .map(|idx| (self.walkable[idx / 64] >> (idx % 64)) & 1 == 1)
            .unwrap_or(false)
    }

    /// Set the movement cost for a cell.
    ///
    /// Entering the cell costs the step length (1 or √2) times `cost`.
    /// `NaN` is ignored (the cell keeps its cost); values below
    /// `f32::EPSILON` (zero, negative) are clamped to `f32::EPSILON`;
    /// `f32::INFINITY` makes the cell effectively impassable. Costs below 1
    /// are supported: every search heuristic is scaled by the smallest cost
    /// so results stay optimal (at the price of expanding more nodes).
    pub fn set_cost(&mut self, x: i32, y: i32, cost: f32) {
        if cost.is_nan() {
            return;
        }
        if let Some(idx) = self.index(x, y) {
            self.write_cost(idx, cost.max(MIN_CELL_COST));
        }
    }

    /// Store an already-sanitized cost and keep the derived cost caches in sync.
    #[inline]
    fn write_cost(&mut self, idx: usize, new: f32) {
        let old = self.costs[idx];
        if old == new {
            return;
        }
        self.costs[idx] = new;

        if old != 1.0 {
            self.non_unit_costs = self.non_unit_costs.saturating_sub(1);
        }
        if new != 1.0 {
            self.non_unit_costs += 1;
        }

        let (old_capped, new_capped) = (old.min(1.0), new.min(1.0));
        if new_capped < self.min_cost {
            self.min_cost = new_capped;
            self.min_cost_cells = 1;
            return;
        }
        if new_capped == self.min_cost {
            self.min_cost_cells += 1;
        }
        if old_capped == self.min_cost {
            self.min_cost_cells = self.min_cost_cells.saturating_sub(1);
            if self.min_cost_cells == 0 {
                // The last cell at the minimum was raised; rescan.
                self.recompute_cost_stats();
            }
        }
    }

    /// Rebuild the derived cost caches from scratch (O(cells)).
    fn recompute_cost_stats(&mut self) {
        let mut min_cost = 1.0f32;
        let mut min_cost_cells = 0usize;
        let mut non_unit_costs = 0usize;
        for &c in &self.costs {
            if c != 1.0 {
                non_unit_costs += 1;
            }
            let capped = c.min(1.0);
            if capped < min_cost {
                min_cost = capped;
                min_cost_cells = 1;
            } else if capped == min_cost {
                min_cost_cells += 1;
            }
        }
        self.min_cost = min_cost;
        self.min_cost_cells = min_cost_cells;
        self.non_unit_costs = non_unit_costs;
    }

    /// Factor applied to every distance heuristic: `min(1, smallest cost)`.
    ///
    /// Step costs are `length * cell cost`, so the plain octile/Manhattan
    /// distance is only admissible when every cost is at least 1.
    #[inline]
    #[must_use]
    pub(crate) fn heuristic_scale(&self) -> f32 {
        self.min_cost
    }

    /// Admissible, consistent distance heuristic between two cells for this
    /// grid's movement rules (octile or Manhattan, scaled by the minimum cost).
    #[inline]
    #[must_use]
    pub(crate) fn heuristic(&self, from: GridPos, to: GridPos) -> f32 {
        let d = if self.allow_diagonal {
            from.octile_distance(to)
        } else {
            from.manhattan_distance(to) as f32
        };
        d * self.min_cost
    }

    /// Get the movement cost for a cell.
    #[inline]
    #[must_use]
    pub fn cost(&self, x: i32, y: i32) -> f32 {
        self.index(x, y)
            .map(|idx| self.costs[idx])
            .unwrap_or(f32::INFINITY)
    }

    /// Clamp an inclusive cell rectangle to the grid. Returns `None` if the
    /// rectangle does not overlap the grid.
    #[inline]
    fn clamp_rect(
        &self,
        min_x: i64,
        min_y: i64,
        max_x: i64,
        max_y: i64,
    ) -> Option<(usize, usize, usize, usize)> {
        let w = i64::try_from(self.width).unwrap_or(i64::MAX);
        let h = i64::try_from(self.height).unwrap_or(i64::MAX);
        let (x0, y0) = (min_x.max(0), min_y.max(0));
        let (x1, y1) = (max_x.min(w - 1), max_y.min(h - 1));
        if x0 > x1 || y0 > y1 {
            return None;
        }
        Some((x0 as usize, y0 as usize, x1 as usize, y1 as usize))
    }

    /// Set walkability for every in-grid cell of an inclusive rectangle.
    fn fill_rect_walkable(&mut self, min_x: i32, min_y: i32, max_x: i32, max_y: i32, on: bool) {
        let Some((x0, y0, x1, y1)) =
            self.clamp_rect(min_x.into(), min_y.into(), max_x.into(), max_y.into())
        else {
            return;
        };
        for y in y0..=y1 {
            for x in x0..=x1 {
                self.write_walkable(y * self.width + x, on);
            }
        }
    }

    /// Block a rectangular region of cells (inclusive; clamped to the grid).
    pub fn block_rect(&mut self, min_x: i32, min_y: i32, max_x: i32, max_y: i32) {
        self.fill_rect_walkable(min_x, min_y, max_x, max_y, false);
    }

    /// Unblock a rectangular region of cells (inclusive; clamped to the grid).
    pub fn unblock_rect(&mut self, min_x: i32, min_y: i32, max_x: i32, max_y: i32) {
        self.fill_rect_walkable(min_x, min_y, max_x, max_y, true);
    }

    /// Set walkability for every cell whose center lies within the circle.
    fn fill_circle_walkable(&mut self, center: Vec2, radius: f32, on: bool) {
        if radius.is_nan() || radius < 0.0 {
            return;
        }
        let min = self.world_to_grid(center - Vec2::splat(radius));
        let max = self.world_to_grid(center + Vec2::splat(radius));
        let Some((x0, y0, x1, y1)) =
            self.clamp_rect(min.x.into(), min.y.into(), max.x.into(), max.y.into())
        else {
            return;
        };
        let r_sq = radius * radius;
        for y in y0..=y1 {
            for x in x0..=x1 {
                let cell_center = self.grid_to_world(GridPos::new(x as i32, y as i32));
                if cell_center.distance_squared(center) <= r_sq {
                    self.write_walkable(y * self.width + x, on);
                }
            }
        }
    }

    /// Block all cells whose center lies within a circle (world-space center
    /// and radius). Only cells inside the grid are visited; a NaN or negative
    /// radius is a no-op.
    pub fn block_circle(&mut self, center: Vec2, radius: f32) {
        self.fill_circle_walkable(center, radius, false);
    }

    /// Unblock all cells whose center lies within a circle (world-space center
    /// and radius). Only cells inside the grid are visited; a NaN or negative
    /// radius is a no-op.
    pub fn unblock_circle(&mut self, center: Vec2, radius: f32) {
        self.fill_circle_walkable(center, radius, true);
    }

    /// Set uniform cost for a rectangular region (inclusive; clamped to the
    /// grid). `cost` is sanitized as in [`set_cost`](Self::set_cost).
    pub fn set_cost_rect(&mut self, min_x: i32, min_y: i32, max_x: i32, max_y: i32, cost: f32) {
        if cost.is_nan() {
            return;
        }
        let cost = cost.max(MIN_CELL_COST);
        let Some((x0, y0, x1, y1)) =
            self.clamp_rect(min_x.into(), min_y.into(), max_x.into(), max_y.into())
        else {
            return;
        };
        for y in y0..=y1 {
            for x in x0..=x1 {
                self.write_cost(y * self.width + x, cost);
            }
        }
    }

    /// Find the nearest walkable cell to the given position.
    ///
    /// Searches outward in a spiral pattern. Returns `None` if no walkable
    /// cell exists in the grid.
    #[must_use]
    pub fn nearest_walkable(&self, pos: GridPos) -> Option<GridPos> {
        if self.is_walkable(pos.x, pos.y) {
            return Some(pos);
        }
        let max_radius = self.width.max(self.height) as i32;
        for r in 1..=max_radius {
            for dx in -r..=r {
                for &dy in &[-r, r] {
                    let candidate = GridPos::new(pos.x + dx, pos.y + dy);
                    if self.is_walkable(candidate.x, candidate.y) {
                        return Some(candidate);
                    }
                }
            }
            for dy in (-r + 1)..r {
                for &dx in &[-r, r] {
                    let candidate = GridPos::new(pos.x + dx, pos.y + dy);
                    if self.is_walkable(candidate.x, candidate.y) {
                        return Some(candidate);
                    }
                }
            }
        }
        None
    }

    /// Reset all cells to walkable with cost 1.0.
    pub fn clear(&mut self) {
        self.walkable.fill(u64::MAX);
        self.costs.fill(1.0);
        self.min_cost = 1.0;
        self.min_cost_cells = self.costs.len();
        self.non_unit_costs = 0;
    }

    /// Convert grid position to world position (center of cell).
    #[must_use]
    pub fn grid_to_world(&self, pos: GridPos) -> Vec2 {
        Vec2::new(
            (pos.x as f32 + 0.5) * self.cell_size,
            (pos.y as f32 + 0.5) * self.cell_size,
        )
    }

    /// Convert world position to grid position.
    #[must_use]
    pub fn world_to_grid(&self, world: Vec2) -> GridPos {
        GridPos::new(
            (world.x / self.cell_size).floor() as i32,
            (world.y / self.cell_size).floor() as i32,
        )
    }

    /// Find a path from `start` to `goal` using A*.
    ///
    /// Returns `None` if no path exists.
    #[cfg_attr(feature = "logging", instrument(skip(self), fields(w = self.width, h = self.height)))]
    #[must_use]
    pub fn find_path(&self, start: GridPos, goal: GridPos) -> Option<Vec<GridPos>> {
        if !self.is_walkable(start.x, start.y) || !self.is_walkable(goal.x, goal.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }

        let len = self.width * self.height;
        let mut g_score = vec![f32::INFINITY; len];
        let mut came_from: Vec<Option<usize>> = vec![None; len];
        let mut closed = vec![false; len];
        let mut open = BinaryHeap::new();

        let start_idx = self.index(start.x, start.y)?;
        let goal_idx = self.index(goal.x, goal.y)?;

        g_score[start_idx] = 0.0;
        open.push(AStarNode {
            idx: start_idx,
            f_score: self.heuristic(start, goal),
        });

        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];

        while let Some(current) = open.pop() {
            if current.idx == goal_idx {
                return Some(self.reconstruct_path(&came_from, goal_idx));
            }

            if closed[current.idx] {
                continue;
            }
            closed[current.idx] = true;

            let cx = (current.idx % self.width) as i32;
            let cy = (current.idx / self.width) as i32;
            let count = self.neighbors_into(cx, cy, &mut neighbors_buf);

            for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                let n_idx = self.index_unchecked(nx, ny);
                if closed[n_idx] {
                    continue;
                }
                let tentative_g = g_score[current.idx] + move_cost * self.costs[n_idx];

                if tentative_g < g_score[n_idx] {
                    came_from[n_idx] = Some(current.idx);
                    g_score[n_idx] = tentative_g;
                    open.push(AStarNode {
                        idx: n_idx,
                        f_score: tentative_g + self.heuristic(GridPos::new(nx, ny), goal),
                    });
                }
            }
        }

        None
    }

    /// Find a path from `start` to `goal`, returning a partial path to the
    /// closest reachable point if the goal is unreachable.
    ///
    /// Returns `None` only if the start is not walkable.
    #[cfg_attr(feature = "logging", instrument(skip(self), fields(w = self.width, h = self.height)))]
    #[must_use]
    pub fn find_path_partial(&self, start: GridPos, goal: GridPos) -> Option<Vec<GridPos>> {
        if !self.is_walkable(start.x, start.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }
        // If goal is walkable, try the normal path first
        if self.is_walkable(goal.x, goal.y)
            && let Some(path) = self.find_path(start, goal)
        {
            return Some(path);
        }

        // Run A* from start, tracking the explored node closest to goal
        let len = self.width * self.height;
        let mut g_score = vec![f32::INFINITY; len];
        let mut came_from: Vec<Option<usize>> = vec![None; len];
        let mut closed = vec![false; len];
        let mut open = BinaryHeap::new();

        let start_idx = self.index(start.x, start.y)?;

        g_score[start_idx] = 0.0;
        open.push(AStarNode {
            idx: start_idx,
            f_score: self.heuristic(start, goal),
        });

        // Closeness is the unscaled distance (the scaled heuristic only orders
        // the search).
        let mut best_idx = start_idx;
        let mut best_h = if self.allow_diagonal {
            start.octile_distance(goal)
        } else {
            start.manhattan_distance(goal) as f32
        };

        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];

        while let Some(current) = open.pop() {
            if closed[current.idx] {
                continue;
            }
            closed[current.idx] = true;

            // Track the node closest to goal by heuristic
            let cx = (current.idx % self.width) as i32;
            let cy = (current.idx / self.width) as i32;
            let current_pos = GridPos::new(cx, cy);
            let current_h = if self.allow_diagonal {
                current_pos.octile_distance(goal)
            } else {
                current_pos.manhattan_distance(goal) as f32
            };
            if current_h < best_h {
                best_h = current_h;
                best_idx = current.idx;
            }

            let count = self.neighbors_into(cx, cy, &mut neighbors_buf);

            for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                let n_idx = self.index_unchecked(nx, ny);
                if closed[n_idx] {
                    continue;
                }
                let tentative_g = g_score[current.idx] + move_cost * self.costs[n_idx];

                if tentative_g < g_score[n_idx] {
                    came_from[n_idx] = Some(current.idx);
                    g_score[n_idx] = tentative_g;
                    open.push(AStarNode {
                        idx: n_idx,
                        f_score: tentative_g + self.heuristic(GridPos::new(nx, ny), goal),
                    });
                }
            }
        }

        // Reconstruct path to the closest explored node
        Some(self.reconstruct_path(&came_from, best_idx))
    }

    /// Find a path using Jump Point Search (JPS).
    ///
    /// JPS is significantly faster than A* on uniform-cost grids with diagonal
    /// movement. It prunes symmetric paths by "jumping" along straight lines
    /// and only expanding nodes where forced neighbors exist. This is the
    /// no-corner-cutting variant, matching the grid's movement rules: a
    /// diagonal step requires both orthogonally adjacent cells to be walkable.
    ///
    /// **Requirements:** `allow_diagonal` must be `true` and every cell must
    /// have cost 1.0. Falls back to [`find_path`](Self::find_path) (standard
    /// A\*) if these conditions are not met; the check is O(1).
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn find_path_jps(&self, start: GridPos, goal: GridPos) -> Option<Vec<GridPos>> {
        // JPS requires diagonal movement and uniform unit costs.
        if !self.allow_diagonal || self.non_unit_costs > 0 {
            return self.find_path(start, goal);
        }
        if !self.is_walkable(start.x, start.y) || !self.is_walkable(goal.x, goal.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }

        let len = self.width * self.height;
        let mut g_score = vec![f32::INFINITY; len];
        let mut came_from: Vec<Option<usize>> = vec![None; len];
        let mut closed = vec![false; len];
        let mut open = BinaryHeap::new();

        let start_idx = self.index(start.x, start.y)?;
        let goal_idx = self.index(goal.x, goal.y)?;

        g_score[start_idx] = 0.0;
        open.push(AStarNode {
            idx: start_idx,
            f_score: start.octile_distance(goal),
        });

        while let Some(current) = open.pop() {
            if current.idx == goal_idx {
                return Some(self.reconstruct_jps_path(&came_from, goal_idx));
            }

            if closed[current.idx] {
                continue;
            }
            closed[current.idx] = true;

            let cx = (current.idx % self.width) as i32;
            let cy = (current.idx / self.width) as i32;
            let current_pos = GridPos::new(cx, cy);

            // Determine search directions from parent
            let directions = if let Some(parent_idx) = came_from[current.idx] {
                let px = (parent_idx % self.width) as i32;
                let py = (parent_idx / self.width) as i32;
                let dx = (cx - px).signum();
                let dy = (cy - py).signum();
                self.jps_prune_directions(cx, cy, dx, dy)
            } else {
                // Start node: expand all 8 directions
                [
                    (1, 0),
                    (-1, 0),
                    (0, 1),
                    (0, -1),
                    (1, 1),
                    (1, -1),
                    (-1, 1),
                    (-1, -1),
                ]
            };

            for (dx, dy) in directions {
                if dx == 0 && dy == 0 {
                    continue;
                }
                if let Some(jump_pos) = self.jump(cx, cy, dx, dy, goal) {
                    let j_idx = self.index_unchecked(jump_pos.x, jump_pos.y);
                    if closed[j_idx] {
                        continue;
                    }

                    let dist = current_pos.octile_distance(jump_pos);
                    let tentative_g = g_score[current.idx] + dist;

                    if tentative_g < g_score[j_idx] {
                        g_score[j_idx] = tentative_g;
                        came_from[j_idx] = Some(current.idx);
                        let h = jump_pos.octile_distance(goal);
                        open.push(AStarNode {
                            idx: j_idx,
                            f_score: tentative_g + h,
                        });
                    }
                }
            }
        }

        None
    }

    /// Jump in direction (dx, dy) from (x, y). Returns the jump point if found.
    ///
    /// No-corner-cutting rules: a diagonal step (including the first) needs
    /// both orthogonally adjacent cells walkable, and diagonal moves have no
    /// forced neighbors — a diagonal cell is a jump point only when one of
    /// its straight sub-jumps finds one.
    ///
    /// Iterative implementation to avoid stack overflow on large grids.
    #[inline]
    fn jump(&self, x: i32, y: i32, dx: i32, dy: i32, goal: GridPos) -> Option<GridPos> {
        if dx == 0 || dy == 0 {
            return self.jump_straight(x, y, dx, dy, goal);
        }
        let mut px = x;
        let mut py = y;

        loop {
            // Diagonal step requires both cardinal cells walkable (no corner-cutting)
            if !self.is_walkable(px + dx, py) || !self.is_walkable(px, py + dy) {
                return None;
            }
            let cx = px + dx;
            let cy = py + dy;
            if !self.is_walkable(cx, cy) {
                return None;
            }
            if cx == goal.x && cy == goal.y {
                return Some(GridPos::new(cx, cy));
            }
            // Straight sub-jumps (these are straight-line, safe to iterate)
            if self.jump_straight(cx, cy, dx, 0, goal).is_some()
                || self.jump_straight(cx, cy, 0, dy, goal).is_some()
            {
                return Some(GridPos::new(cx, cy));
            }
            px = cx;
            py = cy;
        }
    }

    /// Straight-line (cardinal) jump — iterative helper for diagonal jump's sub-searches.
    ///
    /// A cell is a jump point when a side cell is walkable but the side cell
    /// one step back is blocked: that side cell (and the diagonal past it)
    /// can then only be reached optimally through this cell.
    #[inline]
    fn jump_straight(&self, x: i32, y: i32, dx: i32, dy: i32, goal: GridPos) -> Option<GridPos> {
        debug_assert!(
            (dx == 0) != (dy == 0),
            "jump_straight must be cardinal only"
        );
        let mut cx = x + dx;
        let mut cy = y + dy;

        loop {
            if !self.is_walkable(cx, cy) {
                return None;
            }
            if cx == goal.x && cy == goal.y {
                return Some(GridPos::new(cx, cy));
            }
            if dx != 0 {
                if (self.is_walkable(cx, cy + 1) && !self.is_walkable(cx - dx, cy + 1))
                    || (self.is_walkable(cx, cy - 1) && !self.is_walkable(cx - dx, cy - 1))
                {
                    return Some(GridPos::new(cx, cy));
                }
            } else if (self.is_walkable(cx + 1, cy) && !self.is_walkable(cx + 1, cy - dy))
                || (self.is_walkable(cx - 1, cy) && !self.is_walkable(cx - 1, cy - dy))
            {
                return Some(GridPos::new(cx, cy));
            }
            cx += dx;
            cy += dy;
        }
    }

    /// Prune directions for JPS based on parent direction (no-corner-cutting
    /// variant). Returns up to 8 (dx, dy) pairs; unused slots are (0, 0).
    /// Diagonal first-step legality is checked by [`Self::jump`].
    fn jps_prune_directions(&self, x: i32, y: i32, dx: i32, dy: i32) -> [(i32, i32); 8] {
        let mut dirs = [(0i32, 0i32); 8];

        if dx != 0 && dy != 0 {
            // Diagonal: natural neighbors only. Arriving diagonally implies
            // both cells behind are walkable, so nothing is ever forced.
            dirs[0] = (dx, 0);
            dirs[1] = (0, dy);
            dirs[2] = (dx, dy);
        } else if dx != 0 {
            // Horizontal: natural neighbor is (dx, 0)
            dirs[0] = (dx, 0);
            let mut count = 1;
            // Forced: side cell open but the side cell behind is blocked, so
            // the parent could not reach it (or the diagonal past it) directly.
            for side in [1, -1] {
                if self.is_walkable(x, y + side) && !self.is_walkable(x - dx, y + side) {
                    dirs[count] = (0, side);
                    dirs[count + 1] = (dx, side);
                    count += 2;
                }
            }
        } else if dy != 0 {
            // Vertical: natural neighbor is (0, dy)
            dirs[0] = (0, dy);
            let mut count = 1;
            for side in [1, -1] {
                if self.is_walkable(x + side, y) && !self.is_walkable(x + side, y - dy) {
                    dirs[count] = (side, 0);
                    dirs[count + 1] = (side, dy);
                    count += 2;
                }
            }
        }

        dirs
    }

    /// Reconstruct path from JPS came_from, inserting intermediate cells
    /// along jumps so the path is contiguous.
    fn reconstruct_jps_path(&self, came_from: &[Option<usize>], goal_idx: usize) -> Vec<GridPos> {
        // First collect jump points in reverse
        let mut jump_points = Vec::new();
        let mut current = goal_idx;
        loop {
            let x = (current % self.width) as i32;
            let y = (current / self.width) as i32;
            jump_points.push(GridPos::new(x, y));
            match came_from[current] {
                Some(prev) => current = prev,
                None => break,
            }
        }
        jump_points.reverse();

        if jump_points.len() <= 1 {
            return jump_points;
        }

        // Interpolate between consecutive jump points
        let mut path = Vec::with_capacity(jump_points.len() * 4);
        path.push(jump_points[0]);

        for w in jump_points.windows(2) {
            let from = w[0];
            let to = w[1];
            let dx = (to.x - from.x).signum();
            let dy = (to.y - from.y).signum();
            let mut cx = from.x;
            let mut cy = from.y;
            while cx != to.x || cy != to.y {
                cx += dx;
                cy += dy;
                path.push(GridPos::new(cx, cy));
            }
        }

        path
    }

    /// Check line-of-sight between two grid cells.
    ///
    /// Traces the segment between the two cell centers and returns `true` if
    /// every cell it passes through is walkable. The test is symmetric
    /// (`a -> b` and `b -> a` agree) and conservative: where the segment
    /// passes exactly through a cell corner, both cells beside the corner must
    /// be walkable too, so a line never squeezes diagonally between two
    /// blocked cells (matching the no-corner-cutting movement rule).
    #[must_use]
    pub fn has_line_of_sight(&self, from: GridPos, to: GridPos) -> bool {
        // Both endpoints in-grid also bounds the arithmetic below.
        if !self.is_walkable(from.x, from.y) || !self.is_walkable(to.x, to.y) {
            return false;
        }
        let dx = i64::from(to.x) - i64::from(from.x);
        let dy = i64::from(to.y) - i64::from(from.y);
        let (nx, ny) = (dx.abs(), dy.abs());
        let (sx, sy) = (dx.signum() as i32, dy.signum() as i32);
        let (mut x, mut y) = (from.x, from.y);
        let (mut ix, mut iy) = (0i64, 0i64);

        while ix < nx || iy < ny {
            // Compare where the segment crosses the next vertical boundary,
            // (ix + 0.5) / nx, with the next horizontal one, (iy + 0.5) / ny.
            let decision = (1 + 2 * ix) * ny - (1 + 2 * iy) * nx;
            if decision == 0 {
                // Exactly through a corner: require both side cells.
                if !self.is_walkable(x + sx, y) || !self.is_walkable(x, y + sy) {
                    return false;
                }
                x += sx;
                y += sy;
                ix += 1;
                iy += 1;
            } else if decision < 0 {
                x += sx;
                ix += 1;
            } else {
                y += sy;
                iy += 1;
            }
            if !self.is_walkable(x, y) {
                return false;
            }
        }
        true
    }

    /// Find a path using Theta\* (any-angle pathfinding).
    ///
    /// Like A\*, but checks line-of-sight to the parent's parent. If LOS
    /// exists, skips the intermediate node, producing smoother paths
    /// without post-processing. On grids with non-uniform costs the
    /// shortcut is only taken when its summed line cost is no higher than
    /// the regular step.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn find_path_theta(&self, start: GridPos, goal: GridPos) -> Option<Vec<GridPos>> {
        if !self.is_walkable(start.x, start.y) || !self.is_walkable(goal.x, goal.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }

        let len = self.width * self.height;
        let mut g_score = vec![f32::INFINITY; len];
        let mut came_from: Vec<Option<usize>> = vec![None; len];
        let mut closed = vec![false; len];
        let mut open = BinaryHeap::new();

        let start_idx = self.index(start.x, start.y)?;
        let goal_idx = self.index(goal.x, goal.y)?;
        let h_scale = self.heuristic_scale();
        let uniform = self.non_unit_costs == 0;

        g_score[start_idx] = 0.0;
        open.push(AStarNode {
            idx: start_idx,
            f_score: start.octile_distance(goal) * h_scale,
        });

        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];

        while let Some(current) = open.pop() {
            if current.idx == goal_idx {
                return Some(self.reconstruct_path(&came_from, goal_idx));
            }

            if closed[current.idx] {
                continue;
            }
            closed[current.idx] = true;

            let cx = (current.idx % self.width) as i32;
            let cy = (current.idx / self.width) as i32;
            let count = self.neighbors_into(cx, cy, &mut neighbors_buf);

            for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                let n_idx = self.index_unchecked(nx, ny);
                if closed[n_idx] {
                    continue;
                }

                let neighbor_pos = GridPos::new(nx, ny);
                // Regular A* step — adjacent cell
                let step_g = g_score[current.idx] + move_cost * self.costs[n_idx];

                // Theta* key insight: check LOS from parent of current to neighbor
                let (source_idx, tentative_g) = match came_from[current.idx] {
                    Some(parent_idx) => {
                        let parent_pos = GridPos::new(
                            (parent_idx % self.width) as i32,
                            (parent_idx / self.width) as i32,
                        );
                        if self.has_line_of_sight(parent_pos, neighbor_pos) {
                            // LOS shortcut — sum costs along the line
                            let shortcut_g =
                                g_score[parent_idx] + self.line_cost(parent_pos, neighbor_pos);
                            if uniform || shortcut_g <= step_g {
                                (parent_idx, shortcut_g)
                            } else {
                                (current.idx, step_g)
                            }
                        } else {
                            (current.idx, step_g)
                        }
                    }
                    None => (current.idx, step_g),
                };

                if tentative_g < g_score[n_idx] {
                    came_from[n_idx] = Some(source_idx);
                    g_score[n_idx] = tentative_g;
                    let h = neighbor_pos.octile_distance(goal) * h_scale;
                    open.push(AStarNode {
                        idx: n_idx,
                        f_score: tentative_g + h,
                    });
                }
            }
        }

        None
    }

    /// Find a path using Lazy Theta\* (any-angle with deferred LOS checks).
    ///
    /// Like Theta\*, produces smooth any-angle paths, but defers line-of-sight
    /// checks until a node is expanded rather than when it's generated.
    /// This typically requires fewer LOS checks than standard Theta\*.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn find_path_lazy_theta(&self, start: GridPos, goal: GridPos) -> Option<Vec<GridPos>> {
        if !self.is_walkable(start.x, start.y) || !self.is_walkable(goal.x, goal.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }

        let len = self.width * self.height;
        let mut g_score = vec![f32::INFINITY; len];
        // parent stores the index of the node's parent in the path
        // In lazy theta*, we optimistically set parent to grandparent
        let mut parent: Vec<Option<usize>> = vec![None; len];
        let mut closed = vec![false; len];
        let mut open = BinaryHeap::new();

        let start_idx = self.index(start.x, start.y)?;
        let goal_idx = self.index(goal.x, goal.y)?;
        let h_scale = self.heuristic_scale();
        let uniform = self.non_unit_costs == 0;

        g_score[start_idx] = 0.0;
        open.push(AStarNode {
            idx: start_idx,
            f_score: start.octile_distance(goal) * h_scale,
        });

        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];

        while let Some(current) = open.pop() {
            if closed[current.idx] {
                continue;
            }

            let cx = (current.idx % self.width) as i32;
            let cy = (current.idx / self.width) as i32;
            let current_pos = GridPos::new(cx, cy);

            // LAZY THETA* KEY (SetVertex): check LOS now, at expansion time.
            // If current's parent has LOS to current, keep the parent link.
            // Otherwise, revert to the best closed adjacent neighbor (like A*).
            if let Some(pp_idx) = parent[current.idx] {
                let pp_pos =
                    GridPos::new((pp_idx % self.width) as i32, (pp_idx / self.width) as i32);
                if !self.has_line_of_sight(pp_pos, current_pos) {
                    let mut best_g = f32::INFINITY;
                    let mut best_parent = None;
                    // Each candidate edge enters `current`.
                    let enter_cost = self.costs[current.idx];
                    let count = self.neighbors_into(cx, cy, &mut neighbors_buf);
                    for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                        let n_idx = self.index_unchecked(nx, ny);
                        if closed[n_idx] {
                            let g = g_score[n_idx] + move_cost * enter_cost;
                            if g < best_g {
                                best_g = g;
                                best_parent = Some(n_idx);
                            }
                        }
                    }
                    if let Some(bp) = best_parent {
                        parent[current.idx] = Some(bp);
                        g_score[current.idx] = best_g;
                    }
                }
            }

            // Only now is current's parent link verified.
            if current.idx == goal_idx {
                return Some(self.reconstruct_path(&parent, goal_idx));
            }

            closed[current.idx] = true;
            let current_g = g_score[current.idx];
            let grandparent = parent[current.idx];

            // Expand neighbors
            let count = self.neighbors_into(cx, cy, &mut neighbors_buf);
            for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                let n_idx = self.index_unchecked(nx, ny);
                if closed[n_idx] {
                    continue;
                }

                let neighbor_pos = GridPos::new(nx, ny);

                // Normal A* step through current.
                let step_g = current_g + move_cost * self.costs[n_idx];

                // Optimistically assume LOS from current's parent to neighbor.
                let (source_idx, tentative_g) = match grandparent {
                    Some(pp_idx) => {
                        let pp_pos = GridPos::new(
                            (pp_idx % self.width) as i32,
                            (pp_idx / self.width) as i32,
                        );
                        let shortcut_g = g_score[pp_idx] + self.line_cost(pp_pos, neighbor_pos);
                        if uniform || shortcut_g <= step_g {
                            (pp_idx, shortcut_g)
                        } else {
                            (current.idx, step_g)
                        }
                    }
                    None => (current.idx, step_g),
                };

                if tentative_g < g_score[n_idx] {
                    parent[n_idx] = Some(source_idx);
                    g_score[n_idx] = tentative_g;
                    let h = neighbor_pos.octile_distance(goal) * h_scale;
                    open.push(AStarNode {
                        idx: n_idx,
                        f_score: tentative_g + h,
                    });
                }
            }
        }

        None
    }

    /// Generate a flow field toward the given goal.
    ///
    /// Returns a grid-sized Vec of direction vectors `(dx, dy)` where
    /// `(0, 0)` means the goal cell or unreachable. Each reachable cell points
    /// to the neighbor that starts a cheapest path to the goal (steps cost
    /// their length times the cost of the cell entered, as in A\*). An
    /// out-of-bounds or unwalkable goal yields an all-`(0, 0)` field.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn flow_field(&self, goal: GridPos) -> Vec<(i32, i32)> {
        let len = self.width * self.height;
        let mut directions = vec![(0i32, 0i32); len];

        let goal_idx = match self.index(goal.x, goal.y) {
            Some(idx) if self.is_walkable(goal.x, goal.y) => idx,
            _ => return directions,
        };

        // Dijkstra from goal over reversed edges: dist[n] is the cost of the
        // cheapest path n -> goal. Stepping from neighbor n onto `current`
        // enters `current`, so that is the cell whose cost is charged. The
        // cell that last improved dist[n] is the argmin of
        // `step_cost + dist[next]`, so the direction is recorded right away.
        let mut dist = vec![f32::INFINITY; len];
        dist[goal_idx] = 0.0;
        let mut closed = vec![false; len];
        let mut queue = BinaryHeap::new();
        queue.push(AStarNode {
            idx: goal_idx,
            f_score: 0.0,
        });

        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];

        while let Some(current) = queue.pop() {
            if closed[current.idx] {
                continue;
            }
            closed[current.idx] = true;

            let cx = (current.idx % self.width) as i32;
            let cy = (current.idx / self.width) as i32;
            let enter_cost = self.costs[current.idx];
            let count = self.neighbors_into(cx, cy, &mut neighbors_buf);

            for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                let n_idx = self.index_unchecked(nx, ny);
                if closed[n_idx] {
                    continue;
                }
                let new_dist = dist[current.idx] + move_cost * enter_cost;
                if new_dist < dist[n_idx] {
                    dist[n_idx] = new_dist;
                    directions[n_idx] = (cx - nx, cy - ny);
                    queue.push(AStarNode {
                        idx: n_idx,
                        f_score: new_dist,
                    });
                }
            }
        }

        directions
    }

    /// Sum movement costs along a Bresenham line from `from` to `to`.
    /// Used by Theta\* for cost-aware LOS shortcuts.
    fn line_cost(&self, from: GridPos, to: GridPos) -> f32 {
        if self.non_unit_costs == 0 {
            // Unit costs: the Bresenham walk takes max(dx, dy) steps, of which
            // min(dx, dy) are diagonal — exactly the octile distance.
            return from.octile_distance(to);
        }
        let mut cost = 0.0f32;
        let mut x = from.x;
        let mut y = from.y;
        let dx = (to.x - from.x).abs();
        let dy = (to.y - from.y).abs();
        let sx = if from.x < to.x { 1 } else { -1 };
        let sy = if from.y < to.y { 1 } else { -1 };
        let mut err = dx - dy;

        loop {
            if x == to.x && y == to.y {
                break;
            }
            let e2 = 2 * err;
            let mut moved_x = false;
            let mut moved_y = false;
            if e2 > -dy {
                err -= dy;
                x += sx;
                moved_x = true;
            }
            if e2 < dx {
                err += dx;
                y += sy;
                moved_y = true;
            }
            let step_dist = if moved_x && moved_y {
                std::f32::consts::SQRT_2
            } else {
                1.0
            };
            let cell_cost = self.index(x, y).map(|idx| self.costs[idx]).unwrap_or(1.0);
            cost += step_dist * cell_cost;
        }

        cost
    }

    #[inline]
    fn index(&self, x: i32, y: i32) -> Option<usize> {
        if x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height {
            Some(y as usize * self.width + x as usize)
        } else {
            None
        }
    }

    /// Index for coordinates known to be in-bounds (from `neighbors_into` or
    /// bounded iteration). Debug-asserts validity; returns 0 in release if
    /// the invariant is somehow broken (callers already filter via `closed`).
    #[inline]
    fn index_unchecked(&self, x: i32, y: i32) -> usize {
        debug_assert!(
            x >= 0 && y >= 0 && (x as usize) < self.width && (y as usize) < self.height,
            "index_unchecked called with out-of-bounds ({x}, {y})"
        );
        y as usize * self.width + x as usize
    }

    /// Write walkable neighbors into `buf` and return the count.
    /// Zero-allocation hot-path alternative to returning a Vec.
    #[inline]
    fn neighbors_into(&self, x: i32, y: i32, buf: &mut [(i32, i32, f32); 8]) -> usize {
        const CARDINAL: [(i32, i32); 4] = [(0, 1), (0, -1), (1, 0), (-1, 0)];
        const DIAGONAL: [(i32, i32); 4] = [(1, 1), (1, -1), (-1, 1), (-1, -1)];

        let mut count = 0;
        for (dx, dy) in CARDINAL {
            let nx = x + dx;
            let ny = y + dy;
            if self.is_walkable(nx, ny) {
                buf[count] = (nx, ny, 1.0);
                count += 1;
            }
        }
        if self.allow_diagonal {
            for (dx, dy) in DIAGONAL {
                let nx = x + dx;
                let ny = y + dy;
                // Diagonal requires both adjacent cardinal cells walkable (no corner-cutting)
                if self.is_walkable(nx, ny)
                    && self.is_walkable(x + dx, y)
                    && self.is_walkable(x, y + dy)
                {
                    buf[count] = (nx, ny, std::f32::consts::SQRT_2);
                    count += 1;
                }
            }
        }
        count
    }

    /// Find a path using fringe search.
    ///
    /// An IDA\*-like algorithm that iteratively deepens with an f-threshold,
    /// keeping a g-cache so nodes are not regenerated. Uses flat lists
    /// instead of a priority queue, which can be more cache-friendly than
    /// A\* on large grids. Returns optimal paths (same cost as
    /// [`find_path`](Self::find_path)).
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn find_path_fringe(&self, start: GridPos, goal: GridPos) -> Option<Vec<GridPos>> {
        if !self.is_walkable(start.x, start.y) || !self.is_walkable(goal.x, goal.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }

        let len = self.width * self.height;
        let start_idx = self.index(start.x, start.y)?;
        let goal_idx = self.index(goal.x, goal.y)?;

        let mut g_score = vec![f32::INFINITY; len];
        let mut came_from: Vec<Option<usize>> = vec![None; len];

        g_score[start_idx] = 0.0;

        // The fringe is split into the part still to be visited in this pass
        // (`now`, a stack so freshly generated children are visited right
        // after their parent) and the part deferred to the next pass
        // (`later`). Entries carry the g they were queued with; a node whose
        // g has since improved has a newer entry, so the old one is skipped.
        let mut threshold = self.heuristic(start, goal);
        let mut now: Vec<(usize, f32)> = vec![(start_idx, 0.0)];
        let mut later: Vec<(usize, f32)> = Vec::new();
        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];

        loop {
            let mut next_threshold = f32::INFINITY;

            while let Some((node_idx, queued_g)) = now.pop() {
                let g = g_score[node_idx];
                if queued_g != g {
                    continue; // superseded by a cheaper entry
                }
                let nx = (node_idx % self.width) as i32;
                let ny = (node_idx / self.width) as i32;
                let f = g + self.heuristic(GridPos::new(nx, ny), goal);

                if f > threshold {
                    // Defer to the next pass.
                    later.push((node_idx, g));
                    if f < next_threshold {
                        next_threshold = f;
                    }
                    continue;
                }

                if node_idx == goal_idx {
                    return Some(self.reconstruct_path(&came_from, goal_idx));
                }

                let count = self.neighbors_into(nx, ny, &mut neighbors_buf);
                for &(cnx, cny, move_cost) in &neighbors_buf[..count] {
                    let n_idx = self.index_unchecked(cnx, cny);
                    let tentative_g = g + move_cost * self.costs[n_idx];

                    if tentative_g < g_score[n_idx] {
                        g_score[n_idx] = tentative_g;
                        came_from[n_idx] = Some(node_idx);
                        // Visit in this pass, right after the current node.
                        now.push((n_idx, tentative_g));
                    }
                }
            }

            if later.is_empty() {
                return None;
            }
            threshold = next_threshold;
            std::mem::swap(&mut now, &mut later);
        }
    }

    /// Find a path using weighted A\* (focal search).
    ///
    /// Uses an inflated heuristic (`weight * h(n)`) to find paths faster
    /// at the cost of bounded suboptimality. A weight of 1.0 gives optimal
    /// A\*; higher weights find paths faster but up to `weight` times longer.
    ///
    /// `weight` is clamped to minimum 1.0.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn find_path_weighted(
        &self,
        start: GridPos,
        goal: GridPos,
        weight: f32,
    ) -> Option<Vec<GridPos>> {
        let weight = weight.max(1.0);

        if !self.is_walkable(start.x, start.y) || !self.is_walkable(goal.x, goal.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }

        let len = self.width * self.height;
        let mut g_score = vec![f32::INFINITY; len];
        let mut came_from: Vec<Option<usize>> = vec![None; len];
        let mut closed = vec![false; len];
        let mut open = BinaryHeap::new();

        let start_idx = self.index(start.x, start.y)?;
        let goal_idx = self.index(goal.x, goal.y)?;

        g_score[start_idx] = 0.0;
        open.push(AStarNode {
            idx: start_idx,
            f_score: weight * self.heuristic(start, goal),
        });

        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];

        while let Some(current) = open.pop() {
            if current.idx == goal_idx {
                return Some(self.reconstruct_path(&came_from, goal_idx));
            }

            if closed[current.idx] {
                continue;
            }
            closed[current.idx] = true;

            let cx = (current.idx % self.width) as i32;
            let cy = (current.idx / self.width) as i32;
            let count = self.neighbors_into(cx, cy, &mut neighbors_buf);

            for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                let n_idx = self.index_unchecked(nx, ny);
                if closed[n_idx] {
                    continue;
                }
                let tentative_g = g_score[current.idx] + move_cost * self.costs[n_idx];

                if tentative_g < g_score[n_idx] {
                    came_from[n_idx] = Some(current.idx);
                    g_score[n_idx] = tentative_g;
                    let h = self.heuristic(GridPos::new(nx, ny), goal);
                    open.push(AStarNode {
                        idx: n_idx,
                        f_score: tentative_g + weight * h,
                    });
                }
            }
        }

        None
    }

    fn reconstruct_path(&self, came_from: &[Option<usize>], goal_idx: usize) -> Vec<GridPos> {
        let mut path = Vec::new();
        let mut current = goal_idx;
        loop {
            let x = (current % self.width) as i32;
            let y = (current / self.width) as i32;
            path.push(GridPos::new(x, y));
            match came_from[current] {
                Some(prev) => current = prev,
                None => break,
            }
        }
        path.reverse();
        path
    }

    /// Compute connected-component IDs for all walkable cells.
    ///
    /// Returns a grid-sized Vec where each cell contains its component ID.
    /// Unwalkable cells get `u32::MAX`. Two cells with the same ID are
    /// mutually reachable. Use to reject unreachable pathfinding queries instantly.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn connected_components(&self) -> Vec<u32> {
        use std::collections::VecDeque;

        let len = self.width * self.height;
        let mut component = vec![u32::MAX; len];
        let mut current_id: u32 = 0;
        let mut queue = VecDeque::new();
        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];

        for start in 0..len {
            // Skip unwalkable or already-assigned cells
            let sx = (start % self.width) as i32;
            let sy = (start / self.width) as i32;
            if !self.is_walkable(sx, sy) || component[start] != u32::MAX {
                continue;
            }

            // BFS flood-fill from this cell
            component[start] = current_id;
            queue.push_back(start);

            while let Some(idx) = queue.pop_front() {
                let cx = (idx % self.width) as i32;
                let cy = (idx / self.width) as i32;
                let count = self.neighbors_into(cx, cy, &mut neighbors_buf);

                for &(nx, ny, _) in &neighbors_buf[..count] {
                    let n_idx = self.index_unchecked(nx, ny);
                    if component[n_idx] == u32::MAX && self.is_walkable(nx, ny) {
                        component[n_idx] = current_id;
                        queue.push_back(n_idx);
                    }
                }
            }

            current_id = current_id.saturating_add(1);
        }

        component
    }

    /// Find a path using bidirectional A*.
    ///
    /// Searches from both start and goal simultaneously, tracking the best
    /// start→goal connection `mu` found where the frontiers touch. Stops as
    /// soon as either search's smallest f-value reaches `mu`, which (with
    /// the consistent heuristics used here) proves `mu` optimal.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn find_path_bidirectional(&self, start: GridPos, goal: GridPos) -> Option<Vec<GridPos>> {
        if !self.is_walkable(start.x, start.y) || !self.is_walkable(goal.x, goal.y) {
            return None;
        }
        if start == goal {
            return Some(vec![start]);
        }

        let len = self.width * self.height;
        let start_idx = self.index(start.x, start.y)?;
        let goal_idx = self.index(goal.x, goal.y)?;

        let mut g_fwd = vec![f32::INFINITY; len];
        let mut g_bwd = vec![f32::INFINITY; len];
        let mut came_from_fwd: Vec<Option<usize>> = vec![None; len];
        let mut came_from_bwd: Vec<Option<usize>> = vec![None; len];
        let mut closed_fwd = vec![false; len];
        let mut closed_bwd = vec![false; len];
        let mut open_fwd = BinaryHeap::new();
        let mut open_bwd = BinaryHeap::new();

        g_fwd[start_idx] = 0.0;
        g_bwd[goal_idx] = 0.0;

        let h_start = self.heuristic(start, goal);
        open_fwd.push(AStarNode {
            idx: start_idx,
            f_score: h_start,
        });
        open_bwd.push(AStarNode {
            idx: goal_idx,
            f_score: h_start,
        });

        let mut mu = f32::INFINITY;
        let mut best_meeting: Option<usize> = None;
        let mut neighbors_buf = [(0i32, 0i32, 0.0f32); 8];
        let mut forward = true;

        loop {
            // Discard entries for already-expanded nodes so the heap tops are
            // the true minimum f of each open set.
            while open_fwd.peek().is_some_and(|n| closed_fwd[n.idx]) {
                open_fwd.pop();
            }
            while open_bwd.peek().is_some_and(|n| closed_bwd[n.idx]) {
                open_bwd.pop();
            }
            // An exhausted side has settled everything reachable from its
            // root, so `mu` is already final.
            let (Some(top_f), Some(top_b)) = (open_fwd.peek(), open_bwd.peek()) else {
                break;
            };
            if top_f.f_score >= mu || top_b.f_score >= mu {
                break;
            }

            if forward {
                let Some(current) = open_fwd.pop() else { break };
                closed_fwd[current.idx] = true;

                let cx = (current.idx % self.width) as i32;
                let cy = (current.idx / self.width) as i32;
                let count = self.neighbors_into(cx, cy, &mut neighbors_buf);

                for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                    let n_idx = self.index_unchecked(nx, ny);
                    if closed_fwd[n_idx] {
                        continue;
                    }
                    // Forward step current -> n enters n.
                    let tentative_g = g_fwd[current.idx] + move_cost * self.costs[n_idx];
                    if tentative_g < g_fwd[n_idx] {
                        came_from_fwd[n_idx] = Some(current.idx);
                        g_fwd[n_idx] = tentative_g;
                        open_fwd.push(AStarNode {
                            idx: n_idx,
                            f_score: tentative_g + self.heuristic(GridPos::new(nx, ny), goal),
                        });
                    }
                    // Any node the backward search has reached joins the two
                    // trees into a real start -> goal path.
                    let total = g_fwd[n_idx] + g_bwd[n_idx];
                    if total < mu {
                        mu = total;
                        best_meeting = Some(n_idx);
                    }
                }
            } else {
                let Some(current) = open_bwd.pop() else { break };
                closed_bwd[current.idx] = true;

                let cx = (current.idx % self.width) as i32;
                let cy = (current.idx / self.width) as i32;
                // The backward edge n -> current is the forward step that
                // enters `current`, so `current`'s cost is charged.
                let enter_cost = self.costs[current.idx];
                let count = self.neighbors_into(cx, cy, &mut neighbors_buf);

                for &(nx, ny, move_cost) in &neighbors_buf[..count] {
                    let n_idx = self.index_unchecked(nx, ny);
                    if closed_bwd[n_idx] {
                        continue;
                    }
                    let tentative_g = g_bwd[current.idx] + move_cost * enter_cost;
                    if tentative_g < g_bwd[n_idx] {
                        came_from_bwd[n_idx] = Some(current.idx);
                        g_bwd[n_idx] = tentative_g;
                        open_bwd.push(AStarNode {
                            idx: n_idx,
                            f_score: tentative_g + self.heuristic(GridPos::new(nx, ny), start),
                        });
                    }
                    let total = g_fwd[n_idx] + g_bwd[n_idx];
                    if total < mu {
                        mu = total;
                        best_meeting = Some(n_idx);
                    }
                }
            }
            forward = !forward;
        }

        let meeting = best_meeting?;

        // Reconstruct: forward path from start to meeting
        let mut fwd_path = Vec::new();
        let mut current = meeting;
        loop {
            fwd_path.push(current);
            match came_from_fwd[current] {
                Some(prev) => current = prev,
                None => break,
            }
        }
        fwd_path.reverse();

        // Backward path from meeting to goal (follow came_from_bwd)
        current = meeting;
        while let Some(next) = came_from_bwd[current] {
            current = next;
            fwd_path.push(current);
        }

        // Convert indices to GridPos
        let path: Vec<GridPos> = fwd_path
            .iter()
            .map(|&idx| GridPos::new((idx % self.width) as i32, (idx / self.width) as i32))
            .collect();

        Some(path)
    }
}

/// A* open-set node (min-heap by f_score).
#[derive(Clone, Copy)]
struct AStarNode {
    idx: usize,
    f_score: f32,
}

impl PartialEq for AStarNode {
    fn eq(&self, other: &Self) -> bool {
        self.f_score == other.f_score
    }
}

impl Eq for AStarNode {}

impl PartialOrd for AStarNode {
    fn partial_cmp(&self, other: &Self) -> Option<Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for AStarNode {
    fn cmp(&self, other: &Self) -> Ordering {
        // Reversed for min-heap (BinaryHeap is max-heap)
        other
            .f_score
            .partial_cmp(&self.f_score)
            .unwrap_or(Ordering::Equal)
    }
}

// ---------------------------------------------------------------------------
// Rectangle-bounded search (HPA* cluster searches)
// ---------------------------------------------------------------------------

const NO_PARENT: usize = usize::MAX;

/// A\*/Dijkstra confined to an inclusive rectangle of a grid, with buffers
/// sized to the rectangle, so a search costs the same however large the grid
/// is. Reusable: each [`run`](Self::run) resets it.
pub(crate) struct RectSearch {
    min: GridPos,
    w: usize,
    h: usize,
    source: usize,
    reverse: bool,
    g: Vec<f32>,
    came_from: Vec<usize>,
    closed: Vec<bool>,
    open: BinaryHeap<AStarNode>,
}

impl Default for RectSearch {
    fn default() -> Self {
        Self {
            min: GridPos::new(0, 0),
            w: 0,
            h: 0,
            source: 0,
            reverse: false,
            g: Vec::new(),
            came_from: Vec::new(),
            closed: Vec::new(),
            open: BinaryHeap::new(),
        }
    }
}

impl RectSearch {
    /// Search from `source` over the cells of `grid` inside `[min, max]`
    /// (inclusive, clamped to the grid), with the moves and step costs of
    /// [`NavGrid::find_path`].
    ///
    /// With a `target`, runs A\* and stops once the target is settled,
    /// returning whether it was reached. Without one, settles every reachable
    /// cell (Dijkstra) and returns `true`. With `reverse`, each step is charged
    /// at the cell being left, so a cell's cost is that of walking from it *to*
    /// `source`. Returns `false` if `source` is outside the rectangle or not
    /// walkable.
    pub(crate) fn run(
        &mut self,
        grid: &NavGrid,
        source: GridPos,
        target: Option<GridPos>,
        min: GridPos,
        max: GridPos,
        reverse: bool,
    ) -> bool {
        let extent = |n: usize| i32::try_from(n).unwrap_or(i32::MAX) - 1;
        let min = GridPos::new(min.x.max(0), min.y.max(0));
        let max = GridPos::new(
            max.x.min(extent(grid.width)),
            max.y.min(extent(grid.height)),
        );
        (self.w, self.h) = if max.x < min.x || max.y < min.y {
            (0, 0)
        } else {
            ((max.x - min.x) as usize + 1, (max.y - min.y) as usize + 1)
        };
        self.min = min;
        self.reverse = reverse;
        let len = self.w * self.h;
        self.g.clear();
        self.g.resize(len, f32::INFINITY);
        self.came_from.clear();
        self.came_from.resize(len, NO_PARENT);
        self.closed.clear();
        self.closed.resize(len, false);
        self.open.clear();

        let Some(src) = self.local(source) else {
            return false;
        };
        if !grid.is_walkable(source.x, source.y) {
            return false;
        }
        let goal = match target {
            Some(t) => match self.local(t) {
                Some(i) if grid.is_walkable(t.x, t.y) => Some((i, t)),
                _ => return false,
            },
            None => None,
        };
        let h = |p: GridPos| goal.map_or(0.0, |(_, t)| grid.heuristic(p, t));

        self.source = src;
        self.g[src] = 0.0;
        self.open.push(AStarNode {
            idx: src,
            f_score: h(source),
        });
        let mut buf = [(0i32, 0i32, 0.0f32); 8];
        while let Some(current) = self.open.pop() {
            if goal.is_some_and(|(gi, _)| gi == current.idx) {
                return true;
            }
            if self.closed[current.idx] {
                continue;
            }
            self.closed[current.idx] = true;
            let p = self.pos(current.idx);
            let here = grid.costs[grid.index_unchecked(p.x, p.y)];
            let count = grid.neighbors_into(p.x, p.y, &mut buf);
            for &(nx, ny, len) in &buf[..count] {
                let n = GridPos::new(nx, ny);
                let Some(ni) = self.local(n) else {
                    continue;
                };
                if self.closed[ni] {
                    continue;
                }
                let charged = if reverse {
                    here
                } else {
                    grid.costs[grid.index_unchecked(nx, ny)]
                };
                let tentative = self.g[current.idx] + len * charged;
                if tentative < self.g[ni] {
                    self.g[ni] = tentative;
                    self.came_from[ni] = current.idx;
                    self.open.push(AStarNode {
                        idx: ni,
                        f_score: tentative + h(n),
                    });
                }
            }
        }
        goal.is_none()
    }

    /// Cost found for `p` by the last run: exact after a run without a
    /// target, or for the target of a successful one. `None` if unreached.
    pub(crate) fn cost_to(&self, p: GridPos) -> Option<f32> {
        self.local(p).map(|i| self.g[i]).filter(|g| g.is_finite())
    }

    /// Path between the last run's source and `p`, in walking order:
    /// `source → p` for a forward search, `p → source` for a reverse one.
    pub(crate) fn path_to(&self, p: GridPos) -> Option<Vec<GridPos>> {
        let mut i = self.local(p)?;
        if !self.g[i].is_finite() {
            return None;
        }
        let mut path = vec![self.pos(i)];
        while i != self.source {
            i = *self.came_from.get(i)?;
            if i == NO_PARENT {
                return None;
            }
            path.push(self.pos(i));
        }
        if !self.reverse {
            path.reverse();
        }
        Some(path)
    }

    #[inline]
    fn local(&self, p: GridPos) -> Option<usize> {
        let dx = i64::from(p.x) - i64::from(self.min.x);
        let dy = i64::from(p.y) - i64::from(self.min.y);
        (dx >= 0 && dy >= 0 && (dx as usize) < self.w && (dy as usize) < self.h)
            .then(|| dy as usize * self.w + dx as usize)
    }

    #[inline]
    fn pos(&self, i: usize) -> GridPos {
        GridPos::new(
            self.min.x + (i % self.w) as i32,
            self.min.y + (i / self.w) as i32,
        )
    }
}

// ---------------------------------------------------------------------------
// Tests
// ---------------------------------------------------------------------------

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn grid_pos_manhattan() {
        let a = GridPos::new(0, 0);
        let b = GridPos::new(3, 4);
        assert_eq!(a.manhattan_distance(b), 7);
    }

    #[test]
    fn grid_pos_octile() {
        let a = GridPos::new(0, 0);
        let b = GridPos::new(3, 3);
        let d = a.octile_distance(b);
        // 3 diagonal moves: 3 * sqrt(2) ≈ 4.24
        assert!((d - 3.0 * std::f32::consts::SQRT_2).abs() < 0.01);
    }

    #[test]
    fn empty_grid_path() {
        let grid = NavGrid::new(5, 5, 1.0);
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(4, 4));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(4, 4));
    }

    #[test]
    fn same_start_goal() {
        let grid = NavGrid::new(5, 5, 1.0);
        let path = grid.find_path(GridPos::new(2, 2), GridPos::new(2, 2));
        assert_eq!(path, Some(vec![GridPos::new(2, 2)]));
    }

    #[test]
    fn blocked_path() {
        let mut grid = NavGrid::new(5, 1, 1.0);
        grid.set_walkable(2, 0, false);
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(4, 0));
        assert!(path.is_none());
    }

    #[test]
    fn path_around_wall() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        // Wall across middle
        for x in 0..4 {
            grid.set_walkable(x, 2, false);
        }
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(0, 4));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.last().unwrap(), GridPos::new(0, 4));
    }

    #[test]
    fn blocked_start() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(0, 0, false);
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(4, 4));
        assert!(path.is_none());
    }

    #[test]
    fn blocked_goal() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(4, 4, false);
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(4, 4));
        assert!(path.is_none());
    }

    #[test]
    fn cardinal_only() {
        let mut grid = NavGrid::new(3, 3, 1.0);
        grid.allow_diagonal = false;
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(2, 2));
        assert!(path.is_some());
        let path = path.unwrap();
        // All moves should be cardinal (no diagonals)
        for w in path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(dx + dy == 1, "expected cardinal move, got dx={dx} dy={dy}");
        }
    }

    #[test]
    fn movement_cost() {
        let mut grid = NavGrid::new(5, 1, 1.0);
        grid.allow_diagonal = false;
        grid.set_cost(2, 0, 100.0); // expensive cell
        // Path should still go through it (only option in 1D)
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(4, 0));
        assert!(path.is_some());
    }

    #[test]
    fn grid_to_world_conversion() {
        let grid = NavGrid::new(10, 10, 2.0);
        let w = grid.grid_to_world(GridPos::new(3, 4));
        assert!((w.x - 7.0).abs() < f32::EPSILON);
        assert!((w.y - 9.0).abs() < f32::EPSILON);
    }

    #[test]
    fn world_to_grid_conversion() {
        let grid = NavGrid::new(10, 10, 2.0);
        let pos = grid.world_to_grid(Vec2::new(7.5, 9.5));
        assert_eq!(pos, GridPos::new(3, 4));
    }

    #[test]
    fn walkable_default() {
        let grid = NavGrid::new(5, 5, 1.0);
        assert!(grid.is_walkable(0, 0));
        assert!(grid.is_walkable(4, 4));
        assert!(!grid.is_walkable(-1, 0)); // out of bounds
        assert!(!grid.is_walkable(5, 0)); // out of bounds
    }

    #[test]
    fn cost_default() {
        let grid = NavGrid::new(5, 5, 1.0);
        assert!((grid.cost(0, 0) - 1.0).abs() < f32::EPSILON);
        assert!(grid.cost(-1, 0).is_infinite()); // out of bounds
    }

    #[test]
    fn flow_field_basic() {
        let grid = NavGrid::new(5, 5, 1.0);
        let field = grid.flow_field(GridPos::new(4, 4));
        // Cell (0,0) should point toward (4,4) — direction should be (1,1) diagonal
        let (dx, dy) = field[0]; // index for (0,0)
        assert!(
            dx > 0 && dy > 0,
            "expected positive direction, got ({dx},{dy})"
        );
        // Goal cell should be (0,0)
        let goal_idx = 4 * 5 + 4; // y=4, x=4
        assert_eq!(field[goal_idx], (0, 0));
    }

    #[test]
    fn flow_field_blocked() {
        let mut grid = NavGrid::new(3, 1, 1.0);
        grid.set_walkable(1, 0, false);
        let field = grid.flow_field(GridPos::new(2, 0));
        // Cell (0,0) is unreachable — direction should be (0,0)
        assert_eq!(field[0], (0, 0));
    }

    #[test]
    fn no_corner_cutting() {
        // Diagonal should not cut through corners
        let mut grid = NavGrid::new(3, 3, 1.0);
        grid.set_walkable(1, 0, false);
        grid.set_walkable(0, 1, false);
        // (0,0) to (1,1) diagonal should be blocked because adjacent cardinals are blocked
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(1, 1));
        assert!(path.is_none());
    }

    #[test]
    fn large_grid_path() {
        let grid = NavGrid::new(100, 100, 1.0);
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(99, 99));
        assert!(path.is_some());
    }

    #[test]
    fn grid_dimensions() {
        let grid = NavGrid::new(10, 20, 0.5);
        assert_eq!(grid.width(), 10);
        assert_eq!(grid.height(), 20);
        assert!((grid.cell_size() - 0.5).abs() < f32::EPSILON);
    }

    #[test]
    fn grid_1x1() {
        let grid = NavGrid::new(1, 1, 1.0);
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(0, 0));
        assert_eq!(path, Some(vec![GridPos::new(0, 0)]));
    }

    #[test]
    fn out_of_bounds_start_goal() {
        let grid = NavGrid::new(5, 5, 1.0);
        assert!(
            grid.find_path(GridPos::new(-1, 0), GridPos::new(4, 4))
                .is_none()
        );
        assert!(
            grid.find_path(GridPos::new(0, 0), GridPos::new(5, 5))
                .is_none()
        );
    }

    #[test]
    fn flow_field_out_of_bounds_goal() {
        let grid = NavGrid::new(5, 5, 1.0);
        let field = grid.flow_field(GridPos::new(-1, -1));
        // All directions should be (0,0) — no valid goal
        assert!(field.iter().all(|&d| d == (0, 0)));
    }

    #[test]
    fn manhattan_distance_symmetry() {
        let a = GridPos::new(2, 3);
        let b = GridPos::new(7, 1);
        assert_eq!(a.manhattan_distance(b), b.manhattan_distance(a));
    }

    #[test]
    fn octile_distance_symmetry() {
        let a = GridPos::new(0, 0);
        let b = GridPos::new(5, 3);
        assert!((a.octile_distance(b) - b.octile_distance(a)).abs() < f32::EPSILON);
    }

    #[test]
    fn set_walkable_out_of_bounds() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        // Should not panic
        grid.set_walkable(-1, 0, false);
        grid.set_walkable(0, 100, false);
    }

    #[test]
    fn set_cost_out_of_bounds() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        // Should not panic
        grid.set_cost(-1, 0, 5.0);
        grid.set_cost(0, 100, 5.0);
    }

    #[test]
    fn gridpos_serde_roundtrip() {
        let pos = GridPos::new(42, -7);
        let json = serde_json::to_string(&pos).unwrap();
        let deserialized: GridPos = serde_json::from_str(&json).unwrap();
        assert_eq!(deserialized, pos);
    }

    #[test]
    fn cost_affects_path_choice() {
        // 3x1 grid with diagonal off: two paths exist in a 3x3 grid
        let mut grid = NavGrid::new(3, 3, 1.0);
        grid.allow_diagonal = false;
        // Make middle row expensive except the center
        grid.set_cost(0, 1, 100.0);
        grid.set_cost(2, 1, 100.0);
        let path = grid.find_path(GridPos::new(0, 0), GridPos::new(2, 2));
        assert!(path.is_some());
        let path = path.unwrap();
        // Path should prefer going through (1,1) which has default cost
        assert!(path.contains(&GridPos::new(1, 1)));
    }

    #[test]
    fn navgrid_serde_roundtrip() {
        let mut grid = NavGrid::new(5, 5, 2.0);
        grid.set_walkable(2, 2, false);
        grid.set_cost(1, 1, 3.0);
        grid.allow_diagonal = false;

        let json = serde_json::to_string(&grid).unwrap();
        let deserialized: NavGrid = serde_json::from_str(&json).unwrap();

        assert_eq!(deserialized.width(), 5);
        assert_eq!(deserialized.height(), 5);
        assert!((deserialized.cell_size() - 2.0).abs() < f32::EPSILON);
        assert!(!deserialized.is_walkable(2, 2));
        assert!((deserialized.cost(1, 1) - 3.0).abs() < f32::EPSILON);
        assert!(!deserialized.allow_diagonal);
    }

    #[test]
    fn grid_overflow_saturates_to_1x1() {
        let grid = NavGrid::new(usize::MAX, 2, 1.0);
        assert_eq!(grid.width(), 1);
        assert_eq!(grid.height(), 1);
    }

    #[test]
    fn try_new_overflow_returns_error() {
        let result = NavGrid::try_new(usize::MAX, 2, 1.0);
        assert!(result.is_err());
    }

    #[test]
    fn try_new_success() {
        let result = NavGrid::try_new(5, 5, 1.0);
        assert!(result.is_ok());
        assert_eq!(result.unwrap().width(), 5);
    }

    // --- JPS tests ---

    #[test]
    fn jps_empty_grid() {
        let grid = NavGrid::new(10, 10, 1.0);
        let path = grid.find_path_jps(GridPos::new(0, 0), GridPos::new(9, 9));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn jps_same_start_goal() {
        let grid = NavGrid::new(5, 5, 1.0);
        let path = grid.find_path_jps(GridPos::new(2, 2), GridPos::new(2, 2));
        assert_eq!(path, Some(vec![GridPos::new(2, 2)]));
    }

    #[test]
    fn jps_blocked_start() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(0, 0, false);
        assert!(
            grid.find_path_jps(GridPos::new(0, 0), GridPos::new(4, 4))
                .is_none()
        );
    }

    #[test]
    fn jps_blocked_goal() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(4, 4, false);
        assert!(
            grid.find_path_jps(GridPos::new(0, 0), GridPos::new(4, 4))
                .is_none()
        );
    }

    #[test]
    fn jps_path_around_wall() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        // Wall across middle
        for x in 0..8 {
            grid.set_walkable(x, 5, false);
        }
        let path = grid.find_path_jps(GridPos::new(0, 0), GridPos::new(0, 9));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.last().unwrap(), GridPos::new(0, 9));
        // All waypoints should be walkable
        for p in &path {
            assert!(
                grid.is_walkable(p.x, p.y),
                "unwalkable cell in path: ({}, {})",
                p.x,
                p.y
            );
        }
    }

    #[test]
    fn jps_no_path() {
        let mut grid = NavGrid::new(5, 1, 1.0);
        grid.set_walkable(2, 0, false);
        // 1D grid with a wall — no way around
        assert!(
            grid.find_path_jps(GridPos::new(0, 0), GridPos::new(4, 0))
                .is_none()
        );
    }

    #[test]
    fn jps_matches_astar_result() {
        // JPS should find a path of equal or shorter length than A*
        let mut grid = NavGrid::new(20, 20, 1.0);
        for y in 0..15 {
            grid.set_walkable(10, y, false);
        }
        let astar_path = grid
            .find_path(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();
        let jps_path = grid
            .find_path_jps(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();

        // Same endpoints
        assert_eq!(jps_path.first(), astar_path.first());
        assert_eq!(jps_path.last(), astar_path.last());

        // JPS path should be contiguous (each step is adjacent)
        for w in jps_path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(
                dx <= 1 && dy <= 1 && (dx + dy) > 0,
                "non-adjacent step: ({},{}) -> ({},{})",
                w[0].x,
                w[0].y,
                w[1].x,
                w[1].y
            );
        }
    }

    #[test]
    fn jps_large_grid() {
        let grid = NavGrid::new(100, 100, 1.0);
        let path = grid.find_path_jps(GridPos::new(0, 0), GridPos::new(99, 99));
        assert!(path.is_some());
    }

    #[test]
    fn jps_fallback_cardinal_only() {
        // JPS falls back to A* when diagonal is disabled
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.allow_diagonal = false;
        let path = grid.find_path_jps(GridPos::new(0, 0), GridPos::new(4, 4));
        assert!(path.is_some());
        // Verify all moves are cardinal
        let path = path.unwrap();
        for w in path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(dx + dy == 1);
        }
    }

    // --- Dynamic obstacle tests ---

    #[test]
    fn block_rect() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.block_rect(2, 2, 4, 4);
        assert!(!grid.is_walkable(2, 2));
        assert!(!grid.is_walkable(3, 3));
        assert!(!grid.is_walkable(4, 4));
        assert!(grid.is_walkable(1, 1));
        assert!(grid.is_walkable(5, 5));
    }

    #[test]
    fn unblock_rect() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.block_rect(0, 0, 9, 9);
        grid.unblock_rect(3, 3, 6, 6);
        assert!(!grid.is_walkable(0, 0));
        assert!(grid.is_walkable(4, 4));
    }

    #[test]
    fn block_circle() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.block_circle(Vec2::new(5.0, 5.0), 2.0);
        // Center should be blocked
        assert!(!grid.is_walkable(5, 5));
        assert!(!grid.is_walkable(4, 5));
        // Far corner should be fine
        assert!(grid.is_walkable(0, 0));
    }

    #[test]
    fn unblock_circle() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.block_rect(0, 0, 9, 9);
        grid.unblock_circle(Vec2::new(5.0, 5.0), 2.0);
        assert!(grid.is_walkable(5, 5));
        assert!(!grid.is_walkable(0, 0));
    }

    #[test]
    fn set_cost_rect() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.set_cost_rect(2, 2, 4, 4, 5.0);
        assert!((grid.cost(3, 3) - 5.0).abs() < f32::EPSILON);
        assert!((grid.cost(0, 0) - 1.0).abs() < f32::EPSILON);
    }

    #[test]
    fn clear_grid() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.block_rect(0, 0, 9, 9);
        grid.set_cost_rect(0, 0, 9, 9, 99.0);
        grid.clear();
        assert!(grid.is_walkable(5, 5));
        assert!((grid.cost(5, 5) - 1.0).abs() < f32::EPSILON);
    }

    #[test]
    fn dynamic_obstacle_repath() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        // Path exists
        assert!(
            grid.find_path(GridPos::new(0, 0), GridPos::new(9, 9))
                .is_some()
        );
        // Block the way
        grid.block_rect(0, 5, 9, 5);
        // No path through solid wall
        assert!(
            grid.find_path(GridPos::new(0, 0), GridPos::new(0, 9))
                .is_none()
        );
        // Open a gap
        grid.set_walkable(5, 5, true);
        // Path exists again
        assert!(
            grid.find_path(GridPos::new(0, 0), GridPos::new(0, 9))
                .is_some()
        );
    }

    #[test]
    fn block_rect_out_of_bounds() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        // Partially out of bounds — should not panic
        grid.block_rect(-2, -2, 1, 1);
        assert!(!grid.is_walkable(0, 0));
        assert!(!grid.is_walkable(1, 1));
    }

    #[test]
    fn jps_contiguous_path_with_obstacles() {
        let mut grid = NavGrid::new(15, 15, 1.0);
        // Create an L-shaped wall
        for y in 0..10 {
            grid.set_walkable(7, y, false);
        }
        for x in 7..15 {
            grid.set_walkable(x, 10, false);
        }
        let path = grid.find_path_jps(GridPos::new(0, 0), GridPos::new(14, 14));
        assert!(path.is_some());
        let path = path.unwrap();
        for p in &path {
            assert!(grid.is_walkable(p.x, p.y));
        }
        for w in path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(dx <= 1 && dy <= 1 && (dx + dy) > 0);
        }
    }

    // --- Nav query tests ---

    #[test]
    fn nearest_walkable_already_walkable() {
        let grid = NavGrid::new(10, 10, 1.0);
        assert_eq!(
            grid.nearest_walkable(GridPos::new(5, 5)),
            Some(GridPos::new(5, 5))
        );
    }

    #[test]
    fn nearest_walkable_blocked() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.set_walkable(5, 5, false);
        let nearest = grid.nearest_walkable(GridPos::new(5, 5));
        assert!(nearest.is_some());
        let n = nearest.unwrap();
        // Should be adjacent
        let dist = (n.x - 5).abs() + (n.y - 5).abs();
        assert!(dist <= 2);
    }

    #[test]
    fn nearest_walkable_all_blocked() {
        let mut grid = NavGrid::new(3, 3, 1.0);
        grid.block_rect(0, 0, 2, 2);
        assert!(grid.nearest_walkable(GridPos::new(1, 1)).is_none());
    }

    // --- Theta* / LOS tests ---

    #[test]
    fn los_open_grid() {
        let grid = NavGrid::new(10, 10, 1.0);
        assert!(grid.has_line_of_sight(GridPos::new(0, 0), GridPos::new(9, 9)));
    }

    #[test]
    fn los_blocked_by_wall() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.set_walkable(5, 5, false);
        assert!(!grid.has_line_of_sight(GridPos::new(0, 0), GridPos::new(9, 9)));
    }

    #[test]
    fn los_same_cell() {
        let grid = NavGrid::new(5, 5, 1.0);
        assert!(grid.has_line_of_sight(GridPos::new(2, 2), GridPos::new(2, 2)));
    }

    #[test]
    fn los_horizontal() {
        let grid = NavGrid::new(10, 10, 1.0);
        assert!(grid.has_line_of_sight(GridPos::new(0, 5), GridPos::new(9, 5)));
    }

    #[test]
    fn theta_open_grid() {
        let grid = NavGrid::new(10, 10, 1.0);
        let path = grid.find_path_theta(GridPos::new(0, 0), GridPos::new(9, 9));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn theta_same_start_goal() {
        let grid = NavGrid::new(5, 5, 1.0);
        let path = grid.find_path_theta(GridPos::new(2, 2), GridPos::new(2, 2));
        assert_eq!(path, Some(vec![GridPos::new(2, 2)]));
    }

    #[test]
    fn theta_blocked() {
        let mut grid = NavGrid::new(5, 1, 1.0);
        grid.set_walkable(2, 0, false);
        assert!(
            grid.find_path_theta(GridPos::new(0, 0), GridPos::new(4, 0))
                .is_none()
        );
    }

    #[test]
    fn theta_fewer_waypoints_than_astar() {
        // On an open grid, Theta* should produce fewer waypoints
        // because it can skip intermediate nodes via LOS
        let grid = NavGrid::new(20, 20, 1.0);
        let astar = grid
            .find_path(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();
        let theta = grid
            .find_path_theta(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();
        // Theta* path should be equal or shorter in waypoint count
        assert!(theta.len() <= astar.len());
    }

    #[test]
    fn theta_with_wall() {
        let mut grid = NavGrid::new(20, 20, 1.0);
        for y in 0..18 {
            grid.set_walkable(10, y, false);
        }
        let path = grid.find_path_theta(GridPos::new(0, 0), GridPos::new(19, 19));
        assert!(path.is_some());
        let path = path.unwrap();
        for p in &path {
            assert!(grid.is_walkable(p.x, p.y));
        }
    }

    #[test]
    fn theta_respects_movement_costs() {
        // 10x3 grid with expensive vertical stripe at x=5.
        // If Theta* respects costs, it should avoid cells in column 5.
        let mut grid = NavGrid::new(10, 3, 1.0);
        for y in 0..3 {
            grid.set_cost(5, y, 100.0);
        }
        let path = grid.find_path_theta(GridPos::new(0, 1), GridPos::new(9, 1));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 1));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 1));
        // All waypoints should be walkable
        for p in &path {
            assert!(grid.is_walkable(p.x, p.y));
        }
        // The path should avoid the expensive column 5 at y=1
        // (may pass through (5,0) or (5,2) which are cheaper routes)
        let passes_through_5_1 = path.contains(&GridPos::new(5, 1));
        // With a cost of 100x, the path should detour around column 5 via row 0 or 2
        assert!(
            !passes_through_5_1,
            "Theta* should avoid expensive cell (5,1)"
        );
    }

    #[test]
    fn flow_field_with_costs() {
        let mut grid = NavGrid::new(5, 1, 1.0);
        grid.allow_diagonal = false;
        // Make cell (2,0) expensive
        grid.set_cost(2, 0, 10.0);
        let field = grid.flow_field(GridPos::new(4, 0));
        // Cell (1,0) should still point toward goal (positive dx)
        let idx = 1; // (1, 0)
        assert_eq!(field[idx].0, 1);
    }

    #[test]
    fn jps_large_grid_with_maze() {
        // Stress test: 200x200 grid with maze-like walls
        let mut grid = NavGrid::new(200, 200, 1.0);
        for y in (0..200).step_by(4) {
            for x in 0..198 {
                grid.set_walkable(x, y, false);
            }
        }
        for y in (2..200).step_by(4) {
            for x in 2..200 {
                grid.set_walkable(x, y, false);
            }
        }
        let path = grid.find_path_jps(GridPos::new(0, 1), GridPos::new(199, 199));
        // Either finds a path or correctly returns None — just shouldn't stack overflow
        if let Some(path) = &path {
            for p in path {
                assert!(grid.is_walkable(p.x, p.y));
            }
            for w in path.windows(2) {
                let dx = (w[1].x - w[0].x).abs();
                let dy = (w[1].y - w[0].y).abs();
                assert!(dx <= 1 && dy <= 1 && (dx + dy) > 0);
            }
        }
    }

    #[test]
    fn partial_path_blocked_goal() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.set_walkable(9, 9, false);
        let path = grid.find_path_partial(GridPos::new(0, 0), GridPos::new(9, 9));
        assert!(path.is_some());
        let path = path.unwrap();
        // Should reach a cell near (9,9)
        let last = path.last().unwrap();
        let dist = last.octile_distance(GridPos::new(9, 9));
        assert!(dist < 3.0);
    }

    #[test]
    fn partial_path_unreachable_island() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        // Wall off the right side completely
        for y in 0..10 {
            grid.set_walkable(5, y, false);
        }
        let path = grid.find_path_partial(GridPos::new(0, 0), GridPos::new(9, 9));
        assert!(path.is_some());
        let path = path.unwrap();
        let last = path.last().unwrap();
        // Should end near x=4 (closest reachable to goal)
        assert!(last.x <= 4);
    }

    #[test]
    fn partial_path_reachable_returns_full() {
        let grid = NavGrid::new(10, 10, 1.0);
        let partial = grid.find_path_partial(GridPos::new(0, 0), GridPos::new(9, 9));
        let full = grid.find_path(GridPos::new(0, 0), GridPos::new(9, 9));
        assert_eq!(partial, full);
    }

    #[test]
    fn partial_path_unwalkable_start() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.set_walkable(0, 0, false);
        assert!(
            grid.find_path_partial(GridPos::new(0, 0), GridPos::new(9, 9))
                .is_none()
        );
    }

    // --- Lazy Theta* tests ---

    #[test]
    fn lazy_theta_basic() {
        let grid = NavGrid::new(10, 10, 1.0);
        let path = grid.find_path_lazy_theta(GridPos::new(0, 0), GridPos::new(9, 9));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn lazy_theta_same_start_goal() {
        let grid = NavGrid::new(10, 10, 1.0);
        let path = grid.find_path_lazy_theta(GridPos::new(5, 5), GridPos::new(5, 5));
        assert_eq!(path, Some(vec![GridPos::new(5, 5)]));
    }

    #[test]
    fn lazy_theta_unwalkable() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        grid.set_walkable(0, 0, false);
        assert!(
            grid.find_path_lazy_theta(GridPos::new(0, 0), GridPos::new(9, 9))
                .is_none()
        );
    }

    #[test]
    fn lazy_theta_blocked() {
        let mut grid = NavGrid::new(10, 1, 1.0);
        grid.set_walkable(5, 0, false);
        assert!(
            grid.find_path_lazy_theta(GridPos::new(0, 0), GridPos::new(9, 0))
                .is_none()
        );
    }

    #[test]
    fn lazy_theta_around_obstacle() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        for y in 0..8 {
            grid.set_walkable(5, y, false);
        }
        let path = grid.find_path_lazy_theta(GridPos::new(0, 0), GridPos::new(9, 0));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 0));
    }

    #[test]
    fn lazy_theta_fewer_waypoints_than_astar() {
        // On an open grid, lazy theta* should produce fewer waypoints
        // (more direct) than regular A*
        let grid = NavGrid::new(20, 20, 1.0);
        let astar = grid
            .find_path(GridPos::new(0, 0), GridPos::new(19, 0))
            .unwrap();
        let theta = grid
            .find_path_lazy_theta(GridPos::new(0, 0), GridPos::new(19, 0))
            .unwrap();
        // Theta* should have same or fewer waypoints
        assert!(theta.len() <= astar.len());
    }

    // --- Fringe search tests ---

    #[test]
    fn fringe_empty_grid() {
        let grid = NavGrid::new(10, 10, 1.0);
        let path = grid.find_path_fringe(GridPos::new(0, 0), GridPos::new(9, 9));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn fringe_same_start_goal() {
        let grid = NavGrid::new(5, 5, 1.0);
        let path = grid.find_path_fringe(GridPos::new(2, 2), GridPos::new(2, 2));
        assert_eq!(path, Some(vec![GridPos::new(2, 2)]));
    }

    #[test]
    fn fringe_blocked_start() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(0, 0, false);
        assert!(
            grid.find_path_fringe(GridPos::new(0, 0), GridPos::new(4, 4))
                .is_none()
        );
    }

    #[test]
    fn fringe_blocked_goal() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(4, 4, false);
        assert!(
            grid.find_path_fringe(GridPos::new(0, 0), GridPos::new(4, 4))
                .is_none()
        );
    }

    #[test]
    fn fringe_blocked_no_path() {
        let mut grid = NavGrid::new(5, 1, 1.0);
        grid.set_walkable(2, 0, false);
        assert!(
            grid.find_path_fringe(GridPos::new(0, 0), GridPos::new(4, 0))
                .is_none()
        );
    }

    #[test]
    fn fringe_around_obstacle() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        for y in 0..8 {
            grid.set_walkable(5, y, false);
        }
        let path = grid.find_path_fringe(GridPos::new(0, 0), GridPos::new(9, 0));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 0));
        for p in &path {
            assert!(
                grid.is_walkable(p.x, p.y),
                "unwalkable cell in fringe path: ({}, {})",
                p.x,
                p.y
            );
        }
    }

    #[test]
    fn fringe_matches_astar_endpoints() {
        let mut grid = NavGrid::new(20, 20, 1.0);
        for y in 0..15 {
            grid.set_walkable(10, y, false);
        }
        let astar_path = grid
            .find_path(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();
        let fringe_path = grid
            .find_path_fringe(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();

        assert_eq!(fringe_path.first(), astar_path.first());
        assert_eq!(fringe_path.last(), astar_path.last());

        // Fringe path should be contiguous
        for w in fringe_path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(
                dx <= 1 && dy <= 1 && (dx + dy) > 0,
                "non-adjacent step in fringe path: ({},{}) -> ({},{})",
                w[0].x,
                w[0].y,
                w[1].x,
                w[1].y
            );
        }
    }

    // --- Weighted A* tests ---

    #[test]
    fn weighted_empty_grid() {
        let grid = NavGrid::new(10, 10, 1.0);
        let path = grid.find_path_weighted(GridPos::new(0, 0), GridPos::new(9, 9), 2.0);
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn weighted_same_start_goal() {
        let grid = NavGrid::new(5, 5, 1.0);
        let path = grid.find_path_weighted(GridPos::new(2, 2), GridPos::new(2, 2), 1.5);
        assert_eq!(path, Some(vec![GridPos::new(2, 2)]));
    }

    #[test]
    fn weighted_blocked_start() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(0, 0, false);
        assert!(
            grid.find_path_weighted(GridPos::new(0, 0), GridPos::new(4, 4), 1.0)
                .is_none()
        );
    }

    #[test]
    fn weighted_blocked_goal() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(4, 4, false);
        assert!(
            grid.find_path_weighted(GridPos::new(0, 0), GridPos::new(4, 4), 1.0)
                .is_none()
        );
    }

    #[test]
    fn weighted_blocked_no_path() {
        let mut grid = NavGrid::new(5, 1, 1.0);
        grid.set_walkable(2, 0, false);
        assert!(
            grid.find_path_weighted(GridPos::new(0, 0), GridPos::new(4, 0), 3.0)
                .is_none()
        );
    }

    #[test]
    fn weighted_1_0_matches_astar() {
        // Weight 1.0 should produce the same optimal path as A*
        let mut grid = NavGrid::new(20, 20, 1.0);
        for y in 0..15 {
            grid.set_walkable(10, y, false);
        }
        let astar_path = grid
            .find_path(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();
        let weighted_path = grid
            .find_path_weighted(GridPos::new(0, 0), GridPos::new(19, 19), 1.0)
            .unwrap();

        assert_eq!(astar_path, weighted_path);
    }

    #[test]
    fn weighted_higher_weight_finds_path() {
        // Higher weight should still find a valid path (possibly suboptimal)
        let mut grid = NavGrid::new(20, 20, 1.0);
        for y in 0..15 {
            grid.set_walkable(10, y, false);
        }
        let path = grid
            .find_path_weighted(GridPos::new(0, 0), GridPos::new(19, 19), 5.0)
            .unwrap();

        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(19, 19));

        // Path should be contiguous
        for w in path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(
                dx <= 1 && dy <= 1 && (dx + dy) > 0,
                "non-adjacent step in weighted path: ({},{}) -> ({},{})",
                w[0].x,
                w[0].y,
                w[1].x,
                w[1].y
            );
        }
    }

    #[test]
    fn weighted_clamps_below_1() {
        // Weight below 1.0 should be clamped to 1.0 (same as A*)
        let grid = NavGrid::new(10, 10, 1.0);
        let path_low = grid
            .find_path_weighted(GridPos::new(0, 0), GridPos::new(9, 9), 0.5)
            .unwrap();
        let path_one = grid
            .find_path_weighted(GridPos::new(0, 0), GridPos::new(9, 9), 1.0)
            .unwrap();
        assert_eq!(path_low, path_one);
    }

    // --- Connected components tests ---

    #[test]
    fn connected_components_all_walkable() {
        let grid = NavGrid::new(5, 5, 1.0);
        let comps = grid.connected_components();
        // All walkable cells should have the same component ID
        let first_id = comps[0];
        assert_ne!(first_id, u32::MAX);
        for &c in &comps {
            assert_eq!(c, first_id);
        }
    }

    #[test]
    fn connected_components_two_islands() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        // Wall across the middle row
        for x in 0..5 {
            grid.set_walkable(x, 2, false);
        }
        let comps = grid.connected_components();
        // Check unwalkable cells
        for x in 0..5 {
            let idx = 2 * 5 + x as usize;
            assert_eq!(comps[idx], u32::MAX);
        }
        // Top and bottom should be different components
        let top_id = comps[0]; // (0,0)
        let bottom_id = comps[3 * 5]; // (0,3)
        assert_ne!(top_id, u32::MAX);
        assert_ne!(bottom_id, u32::MAX);
        assert_ne!(top_id, bottom_id);
    }

    #[test]
    fn connected_components_unwalkable_cells_get_max() {
        let mut grid = NavGrid::new(3, 3, 1.0);
        grid.set_walkable(1, 1, false);
        let comps = grid.connected_components();
        let center_idx = 4; // (1,1) in a 3-wide grid
        assert_eq!(comps[center_idx], u32::MAX);
    }

    #[test]
    fn connected_components_empty_grid() {
        let mut grid = NavGrid::new(3, 3, 1.0);
        // Block all cells
        for y in 0..3 {
            for x in 0..3 {
                grid.set_walkable(x, y, false);
            }
        }
        let comps = grid.connected_components();
        for &c in &comps {
            assert_eq!(c, u32::MAX);
        }
    }

    // --- Bidirectional A* tests ---

    #[test]
    fn bidir_basic_path() {
        let grid = NavGrid::new(10, 10, 1.0);
        let path = grid.find_path_bidirectional(GridPos::new(0, 0), GridPos::new(9, 9));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 9));
    }

    #[test]
    fn bidir_same_start_goal() {
        let grid = NavGrid::new(5, 5, 1.0);
        let path = grid.find_path_bidirectional(GridPos::new(2, 2), GridPos::new(2, 2));
        assert_eq!(path, Some(vec![GridPos::new(2, 2)]));
    }

    #[test]
    fn bidir_blocked() {
        let mut grid = NavGrid::new(5, 1, 1.0);
        grid.set_walkable(2, 0, false);
        let path = grid.find_path_bidirectional(GridPos::new(0, 0), GridPos::new(4, 0));
        assert!(path.is_none());
    }

    #[test]
    fn bidir_around_obstacle() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        for y in 0..8 {
            grid.set_walkable(5, y, false);
        }
        let path = grid.find_path_bidirectional(GridPos::new(0, 0), GridPos::new(9, 0));
        assert!(path.is_some());
        let path = path.unwrap();
        assert_eq!(*path.first().unwrap(), GridPos::new(0, 0));
        assert_eq!(*path.last().unwrap(), GridPos::new(9, 0));
        // All cells in path should be walkable
        for p in &path {
            assert!(grid.is_walkable(p.x, p.y));
        }
    }

    #[test]
    fn bidir_matches_regular_astar() {
        let mut grid = NavGrid::new(20, 20, 1.0);
        for y in 0..15 {
            grid.set_walkable(10, y, false);
        }
        let astar_path = grid
            .find_path(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();
        let bidir_path = grid
            .find_path_bidirectional(GridPos::new(0, 0), GridPos::new(19, 19))
            .unwrap();

        // Same endpoints
        assert_eq!(bidir_path.first(), astar_path.first());
        assert_eq!(bidir_path.last(), astar_path.last());

        // Bidirectional path should be contiguous
        for w in bidir_path.windows(2) {
            let dx = (w[1].x - w[0].x).abs();
            let dy = (w[1].y - w[0].y).abs();
            assert!(
                dx <= 1 && dy <= 1 && (dx + dy) > 0,
                "non-adjacent step: ({},{}) -> ({},{})",
                w[0].x,
                w[0].y,
                w[1].x,
                w[1].y
            );
        }

        // Path lengths should be equal (both optimal)
        assert_eq!(astar_path.len(), bidir_path.len());
    }

    #[test]
    fn bidir_blocked_start() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(0, 0, false);
        assert!(
            grid.find_path_bidirectional(GridPos::new(0, 0), GridPos::new(4, 4))
                .is_none()
        );
    }

    #[test]
    fn bidir_blocked_goal() {
        let mut grid = NavGrid::new(5, 5, 1.0);
        grid.set_walkable(4, 4, false);
        assert!(
            grid.find_path_bidirectional(GridPos::new(0, 0), GridPos::new(4, 4))
                .is_none()
        );
    }

    #[test]
    fn cell_size_zero_returns_error() {
        let result = NavGrid::try_new(10, 10, 0.0);
        assert!(matches!(result, Err(NavError::InvalidCellSize { .. })));
    }

    #[test]
    fn new_overflow_saturates() {
        let grid = NavGrid::new(usize::MAX, usize::MAX, 1.0);
        assert_eq!(grid.width(), 1);
        assert_eq!(grid.height(), 1);
    }

    #[test]
    fn try_new_cell_size_negative() {
        let result = NavGrid::try_new(10, 10, -1.0);
        assert!(result.is_err());
    }

    // ---- 1.1.0 audit regressions ----

    use std::f32::consts::SQRT_2;

    /// Whether `a -> b` is a single legal move under the grid's movement
    /// rules (8-connected without corner-cutting, or 4-connected).
    fn is_legal_step(grid: &NavGrid, a: GridPos, b: GridPos) -> bool {
        let dx = b.x - a.x;
        let dy = b.y - a.y;
        if !grid.is_walkable(a.x, a.y)
            || !grid.is_walkable(b.x, b.y)
            || dx.abs() > 1
            || dy.abs() > 1
            || (dx == 0 && dy == 0)
        {
            return false;
        }
        if dx != 0 && dy != 0 {
            grid.allow_diagonal
                && grid.is_walkable(a.x + dx, a.y)
                && grid.is_walkable(a.x, a.y + dy)
        } else {
            true
        }
    }

    /// Cost of a contiguous path, charging each step the cost of the cell entered.
    fn path_cost(grid: &NavGrid, path: &[GridPos]) -> f32 {
        path.windows(2)
            .map(|w| {
                let diagonal = w[0].x != w[1].x && w[0].y != w[1].y;
                let step = if diagonal { SQRT_2 } else { 1.0 };
                step * grid.cost(w[1].x, w[1].y)
            })
            .sum()
    }

    /// Assert `path` runs from `start` to `goal` using only legal moves; returns its cost.
    fn assert_legal_path(
        grid: &NavGrid,
        path: &[GridPos],
        start: GridPos,
        goal: GridPos,
        what: &str,
    ) -> f32 {
        assert_eq!(path.first(), Some(&start), "{what}: wrong first cell");
        assert_eq!(path.last(), Some(&goal), "{what}: wrong last cell");
        for w in path.windows(2) {
            assert!(
                is_legal_step(grid, w[0], w[1]),
                "{what}: illegal step {:?} -> {:?}",
                w[0],
                w[1]
            );
        }
        path_cost(grid, path)
    }

    /// Plain Dijkstra over the public API — independent of the code under test.
    fn reference_cost(grid: &NavGrid, start: GridPos, goal: GridPos) -> Option<f32> {
        if !grid.is_walkable(start.x, start.y) || !grid.is_walkable(goal.x, goal.y) {
            return None;
        }
        let w = grid.width();
        let at = |p: GridPos| p.y as usize * w + p.x as usize;
        let mut dist = vec![f32::INFINITY; w * grid.height()];
        let mut heap = BinaryHeap::new();
        dist[at(start)] = 0.0;
        heap.push(AStarNode {
            idx: at(start),
            f_score: 0.0,
        });
        while let Some(AStarNode { idx, f_score }) = heap.pop() {
            if f_score > dist[idx] {
                continue;
            }
            let p = GridPos::new((idx % w) as i32, (idx / w) as i32);
            if p == goal {
                return Some(f_score);
            }
            for dy in -1..=1 {
                for dx in -1..=1 {
                    let n = GridPos::new(p.x + dx, p.y + dy);
                    if !is_legal_step(grid, p, n) {
                        continue;
                    }
                    let step = if dx != 0 && dy != 0 { SQRT_2 } else { 1.0 };
                    let nd = f_score + step * grid.cost(n.x, n.y);
                    if nd < dist[at(n)] {
                        dist[at(n)] = nd;
                        heap.push(AStarNode {
                            idx: at(n),
                            f_score: nd,
                        });
                    }
                }
            }
        }
        None
    }

    fn costs_match(a: f32, b: f32) -> bool {
        (a - b).abs() <= 1e-3 * b.abs().max(1.0)
    }

    /// Tiny deterministic LCG for randomized grids (no extra dependencies).
    struct Lcg(u64);

    impl Lcg {
        fn next(&mut self) -> u32 {
            self.0 = self
                .0
                .wrapping_mul(6_364_136_223_846_793_005)
                .wrapping_add(1_442_695_040_888_963_407);
            (self.0 >> 33) as u32
        }

        fn below(&mut self, n: u32) -> u32 {
            self.next() % n
        }

        fn pos(&mut self, grid: &NavGrid) -> GridPos {
            GridPos::new(
                self.below(grid.width() as u32) as i32,
                self.below(grid.height() as u32) as i32,
            )
        }
    }

    fn random_grid(rng: &mut Lcg, with_costs: bool) -> NavGrid {
        const COSTS: [f32; 7] = [0.25, 0.5, 1.0, 1.0, 1.0, 2.0, 5.0];
        let w = 3 + rng.below(12) as usize;
        let h = 3 + rng.below(12) as usize;
        let mut grid = NavGrid::new(w, h, 1.0);
        let density = 10 + rng.below(30);
        for y in 0..h as i32 {
            for x in 0..w as i32 {
                if rng.below(100) < density {
                    grid.set_walkable(x, y, false);
                }
                if with_costs {
                    grid.set_cost(x, y, COSTS[rng.below(COSTS.len() as u32) as usize]);
                }
            }
        }
        grid
    }

    #[test]
    fn jps_does_not_cut_corners() {
        // Repro A: the only connection is a corner-cutting diagonal.
        let mut grid = NavGrid::new(3, 3, 1.0);
        grid.set_walkable(1, 0, false);
        grid.set_walkable(0, 1, false);
        let (s, g) = (GridPos::new(0, 0), GridPos::new(1, 1));
        assert!(grid.find_path(s, g).is_none());
        assert_eq!(grid.find_path_jps(s, g), None);
    }

    #[test]
    fn jps_finds_path_through_corner_rule() {
        // Repro B: A* finds a path, corner-cutting JPS rules pruned it away.
        let mut grid = NavGrid::new(3, 3, 1.0);
        grid.set_walkable(1, 2, false);
        grid.set_walkable(2, 2, false);
        let (s, g) = (GridPos::new(2, 0), GridPos::new(0, 2));
        let astar = grid.find_path(s, g).expect("A* path");
        let jps = grid.find_path_jps(s, g).expect("JPS must find the A* path");
        let jps_cost = assert_legal_path(&grid, &jps, s, g, "jps");
        assert!(costs_match(jps_cost, path_cost(&grid, &astar)));
    }

    #[test]
    fn jps_falls_back_to_astar_on_non_uniform_costs() {
        let mut grid = NavGrid::new(10, 3, 1.0);
        grid.set_cost(5, 1, 100.0);
        let (s, g) = (GridPos::new(0, 1), GridPos::new(9, 1));
        let jps = grid.find_path_jps(s, g).unwrap();
        let cost = assert_legal_path(&grid, &jps, s, g, "jps");
        let expected = reference_cost(&grid, s, g).unwrap();
        assert!(
            costs_match(cost, expected),
            "jps {cost} vs optimal {expected}"
        );
    }

    #[test]
    fn jps_matches_astar_on_random_grids() {
        let mut rng = Lcg(0x00a5_7a25);
        for case in 0..400 {
            let grid = random_grid(&mut rng, false);
            let (s, g) = (rng.pos(&grid), rng.pos(&grid));
            let expected = reference_cost(&grid, s, g);
            let jps = grid.find_path_jps(s, g);
            assert_eq!(
                jps.is_some(),
                expected.is_some(),
                "case {case}: reachability mismatch {s:?}->{g:?}"
            );
            if let (Some(path), Some(expected)) = (jps, expected) {
                let cost = assert_legal_path(&grid, &path, s, g, "jps");
                assert!(
                    costs_match(cost, expected),
                    "case {case}: jps cost {cost} vs optimal {expected}"
                );
            }
        }
    }

    #[test]
    fn lazy_theta_goal_requires_line_of_sight() {
        let mut grid = NavGrid::new(3, 3, 1.0);
        grid.set_walkable(1, 1, false);
        let path = grid
            .find_path_lazy_theta(GridPos::new(0, 0), GridPos::new(2, 2))
            .unwrap();
        assert_eq!(path.first(), Some(&GridPos::new(0, 0)));
        assert_eq!(path.last(), Some(&GridPos::new(2, 2)));
        for w in path.windows(2) {
            assert!(
                grid.has_line_of_sight(w[0], w[1]),
                "waypoints {:?} -> {:?} are not mutually visible: {path:?}",
                w[0],
                w[1]
            );
        }
    }

    #[test]
    fn lazy_theta_respects_movement_costs() {
        let mut grid = NavGrid::new(10, 3, 1.0);
        grid.set_cost(5, 1, 100.0);
        let path = grid
            .find_path_lazy_theta(GridPos::new(0, 1), GridPos::new(9, 1))
            .unwrap();
        let cost: f32 = path.windows(2).map(|w| grid.line_cost(w[0], w[1])).sum();
        assert!(
            cost < 20.0,
            "lazy theta crossed the expensive cell: {path:?} cost {cost}"
        );
    }

    #[test]
    fn lazy_theta_repair_charges_entered_cell() {
        // Found by randomized search. When SetVertex re-parents a node whose
        // optimistic parent is not visible, the new edge must be charged the
        // cost of the node being entered, not of the neighbor it comes from.
        let mut grid = NavGrid::new(3, 3, 1.0);
        for (x, y, c) in [
            (0, 0, 5.0),
            (1, 0, 0.25),
            (1, 1, 5.0),
            (0, 2, 0.5),
            (2, 2, 2.0),
        ] {
            grid.set_cost(x, y, c);
        }
        grid.set_walkable(2, 0, false);
        grid.set_walkable(1, 2, false);
        let path = grid
            .find_path_lazy_theta(GridPos::new(2, 1), GridPos::new(0, 0))
            .unwrap();
        let cost: f32 = path.windows(2).map(|w| grid.line_cost(w[0], w[1])).sum();
        assert!(
            costs_match(cost, 10.25),
            "lazy theta {path:?} cost {cost}, optimal 10.25"
        );
    }

    #[test]
    fn bidirectional_is_optimal_past_first_meeting() {
        let mut grid = NavGrid::new(6, 4, 1.0);
        for (x, y) in [(4, 0), (2, 1), (0, 3), (2, 3), (3, 3)] {
            grid.set_walkable(x, y, false);
        }
        let (s, g) = (GridPos::new(5, 0), GridPos::new(0, 1));
        let path = grid.find_path_bidirectional(s, g).unwrap();
        let cost = assert_legal_path(&grid, &path, s, g, "bidirectional");
        let expected = reference_cost(&grid, s, g).unwrap();
        assert!(
            costs_match(cost, expected),
            "bidir {cost} vs optimal {expected}"
        );
    }

    #[test]
    fn bidirectional_backward_charges_entered_cell() {
        let mut grid = NavGrid::new(3, 2, 1.0);
        grid.set_walkable(2, 1, false);
        grid.set_cost(0, 1, 3.0);
        let (s, g) = (GridPos::new(0, 1), GridPos::new(2, 0));
        let path = grid.find_path_bidirectional(s, g).unwrap();
        let cost = assert_legal_path(&grid, &path, s, g, "bidirectional");
        let expected = reference_cost(&grid, s, g).unwrap();
        assert!(
            costs_match(cost, expected),
            "bidir {cost} vs optimal {expected}"
        );
    }

    #[test]
    fn fringe_respects_movement_costs() {
        let mut grid = NavGrid::new(3, 2, 1.0);
        grid.allow_diagonal = false;
        grid.set_cost(1, 0, 10.0);
        let (s, g) = (GridPos::new(0, 0), GridPos::new(2, 0));
        let path = grid.find_path_fringe(s, g).unwrap();
        let cost = assert_legal_path(&grid, &path, s, g, "fringe");
        assert!(costs_match(cost, 4.0), "fringe cost {cost}, optimal 4");
    }

    #[test]
    fn cheap_cells_keep_searches_optimal() {
        let mut grid = NavGrid::new(5, 3, 1.0);
        grid.allow_diagonal = false;
        grid.set_cost_rect(0, 0, 4, 0, 0.1);
        let (s, g) = (GridPos::new(0, 1), GridPos::new(4, 1));
        let expected = reference_cost(&grid, s, g).unwrap();
        assert!(costs_match(expected, 1.5));
        let results = [
            ("astar", grid.find_path(s, g)),
            ("weighted", grid.find_path_weighted(s, g, 1.0)),
            ("partial", grid.find_path_partial(s, g)),
            ("jps", grid.find_path_jps(s, g)),
            ("bidirectional", grid.find_path_bidirectional(s, g)),
            ("fringe", grid.find_path_fringe(s, g)),
        ];
        for (what, path) in results {
            let path = path.unwrap_or_else(|| panic!("{what}: no path"));
            let cost = assert_legal_path(&grid, &path, s, g, what);
            assert!(
                costs_match(cost, expected),
                "{what}: {cost} vs optimal {expected}"
            );
        }
    }

    #[test]
    fn cheap_cells_scale_theta_heuristic() {
        // Diagonal grid with a cheap corridor along the top row: the direct
        // route costs ~4, the corridor detour ~1.9.
        let mut grid = NavGrid::new(5, 3, 1.0);
        grid.set_cost_rect(0, 0, 4, 0, 0.1);
        let (s, g) = (GridPos::new(0, 1), GridPos::new(4, 1));
        for (what, path) in [
            ("theta", grid.find_path_theta(s, g)),
            ("lazy_theta", grid.find_path_lazy_theta(s, g)),
        ] {
            let path = path.unwrap_or_else(|| panic!("{what}: no path"));
            let cost: f32 = path.windows(2).map(|w| grid.line_cost(w[0], w[1])).sum();
            assert!(
                cost < 3.0,
                "{what} ignored the cheap corridor: {path:?} cost {cost}"
            );
        }
    }

    #[test]
    fn flow_field_follows_cheapest_route() {
        let mut grid = NavGrid::new(3, 2, 1.0);
        grid.set_cost(1, 0, 5.0);
        grid.set_cost(1, 1, 5.0);
        let goal = GridPos::new(2, 0);
        let field = grid.flow_field(goal);
        // (0,1) should step right onto (1,1) (total 6.41), not diagonally (8.07).
        assert_eq!(field[3], (1, 0));
    }

    /// Walk the flow field from `start`; returns the cost to reach `goal`.
    fn follow_flow(grid: &NavGrid, field: &[(i32, i32)], start: GridPos, goal: GridPos) -> f32 {
        let mut p = start;
        let mut cost = 0.0;
        for _ in 0..field.len() {
            if p == goal {
                return cost;
            }
            let (dx, dy) = field[p.y as usize * grid.width() + p.x as usize];
            let n = GridPos::new(p.x + dx, p.y + dy);
            assert!(is_legal_step(grid, p, n), "flow field step {p:?} -> {n:?}");
            cost += path_cost(grid, &[p, n]);
            p = n;
        }
        panic!("flow field from {start:?} never reached {goal:?}");
    }

    #[test]
    fn flow_field_matches_shortest_paths_on_random_grids() {
        let mut rng = Lcg(0xf10f_1e1d);
        for case in 0..150 {
            let mut grid = random_grid(&mut rng, case % 2 == 1);
            grid.allow_diagonal = case % 3 != 0;
            let goal = rng.pos(&grid);
            let field = grid.flow_field(goal);
            for y in 0..grid.height() as i32 {
                for x in 0..grid.width() as i32 {
                    let p = GridPos::new(x, y);
                    match reference_cost(&grid, p, goal) {
                        Some(expected) => {
                            let cost = follow_flow(&grid, &field, p, goal);
                            assert!(
                                costs_match(cost, expected),
                                "case {case}: flow from {p:?} costs {cost}, optimal {expected}"
                            );
                        }
                        None => {
                            let idx = y as usize * grid.width() + x as usize;
                            assert_eq!(field[idx], (0, 0), "case {case}: unreachable {p:?}");
                        }
                    }
                }
            }
        }
    }

    #[test]
    fn flow_field_unwalkable_goal_is_all_zero() {
        let mut grid = NavGrid::new(4, 4, 1.0);
        grid.set_walkable(2, 2, false);
        let field = grid.flow_field(GridPos::new(2, 2));
        assert!(field.iter().all(|&d| d == (0, 0)));
    }

    #[test]
    fn los_is_symmetric() {
        let mut grid = NavGrid::new(3, 2, 1.0);
        grid.set_walkable(1, 1, false);
        let (a, b) = (GridPos::new(0, 0), GridPos::new(2, 1));
        assert_eq!(grid.has_line_of_sight(a, b), grid.has_line_of_sight(b, a));
        // The segment between the cell centres passes through (1,1).
        assert!(!grid.has_line_of_sight(a, b));
    }

    #[test]
    fn los_does_not_squeeze_between_diagonal_blockers() {
        let mut grid = NavGrid::new(2, 2, 1.0);
        grid.set_walkable(1, 0, false);
        grid.set_walkable(0, 1, false);
        assert!(!grid.has_line_of_sight(GridPos::new(0, 0), GridPos::new(1, 1)));
        assert!(!grid.has_line_of_sight(GridPos::new(1, 1), GridPos::new(0, 0)));
    }

    #[test]
    fn los_symmetric_on_random_grids() {
        let mut rng = Lcg(0x0105_5eed);
        for _ in 0..300 {
            let grid = random_grid(&mut rng, false);
            let (a, b) = (rng.pos(&grid), rng.pos(&grid));
            assert_eq!(
                grid.has_line_of_sight(a, b),
                grid.has_line_of_sight(b, a),
                "asymmetric LOS {a:?} <-> {b:?}"
            );
        }
    }

    #[test]
    fn region_edits_are_clamped_to_grid() {
        let mut grid = NavGrid::new(10, 10, 1.0);
        // Would loop ~4e12 times without clamping.
        grid.block_circle(Vec2::ZERO, 1e6);
        assert!(!grid.is_walkable(0, 0));
        assert!(!grid.is_walkable(9, 9));
        grid.unblock_circle(Vec2::ZERO, f32::INFINITY);
        assert!(grid.is_walkable(9, 9));
        grid.block_circle(Vec2::ZERO, f32::NAN);
        assert!(grid.is_walkable(0, 0));
        grid.block_rect(i32::MIN, i32::MIN, i32::MAX, i32::MAX);
        assert!(!grid.is_walkable(5, 5));
        grid.unblock_rect(i32::MIN, i32::MIN, i32::MAX, i32::MAX);
        assert!(grid.is_walkable(5, 5));
        grid.set_cost_rect(i32::MIN, i32::MIN, i32::MAX, i32::MAX, 2.0);
        assert!((grid.cost(7, 3) - 2.0).abs() < f32::EPSILON);
    }

    #[test]
    fn set_cost_sanitizes_invalid_values() {
        let mut grid = NavGrid::new(4, 1, 1.0);
        grid.set_cost(1, 0, f32::NAN);
        assert!(
            (grid.cost(1, 0) - 1.0).abs() < f32::EPSILON,
            "NaN is ignored"
        );
        grid.set_cost(2, 0, -5.0);
        assert!(grid.cost(2, 0) > 0.0, "negative costs are clamped positive");
        let path = grid
            .find_path(GridPos::new(0, 0), GridPos::new(3, 0))
            .unwrap();
        assert_eq!(path.len(), 4);
        assert!(
            grid.find_path_fringe(GridPos::new(0, 0), GridPos::new(3, 0))
                .is_some()
        );
    }

    #[test]
    fn navgrid_deserialize_rejects_inconsistent_data() {
        let bad = [
            r#"{"width":2,"height":2,"cell_size":1.0,"walkable":[],"costs":[],"allow_diagonal":true}"#,
            r#"{"width":2,"height":2,"cell_size":1.0,"walkable":[15],"costs":[1.0],"allow_diagonal":true}"#,
            r#"{"width":2,"height":2,"cell_size":0.0,"walkable":[15],"costs":[1.0,1.0,1.0,1.0],"allow_diagonal":true}"#,
            r#"{"width":2,"height":2,"cell_size":-1.0,"walkable":[15],"costs":[1.0,1.0,1.0,1.0],"allow_diagonal":true}"#,
        ];
        for json in bad {
            assert!(
                serde_json::from_str::<NavGrid>(json).is_err(),
                "accepted invalid grid: {json}"
            );
        }
        let ok = r#"{"width":2,"height":2,"cell_size":1.0,"walkable":[15],"costs":[1.0,0.5,1.0,1.0],"allow_diagonal":true}"#;
        let grid: NavGrid = serde_json::from_str(ok).unwrap();
        assert!(grid.is_walkable(1, 1));
        // Derived caches are rebuilt on load (heuristic scaled by the 0.5 cell).
        assert!((grid.heuristic_scale() - 0.5).abs() < f32::EPSILON);
        // Format unchanged: caches are not serialized.
        let json = serde_json::to_string(&grid).unwrap();
        assert_eq!(json, ok);
    }

    #[test]
    fn cost_caches_track_edits() {
        let mut grid = NavGrid::new(4, 4, 1.0);
        assert_eq!((grid.heuristic_scale(), grid.non_unit_costs), (1.0, 0));
        grid.set_cost(1, 1, 0.5);
        grid.set_cost(2, 2, 0.5);
        grid.set_cost(3, 3, 4.0);
        assert_eq!((grid.heuristic_scale(), grid.non_unit_costs), (0.5, 3));
        grid.set_cost(1, 1, 1.0);
        assert_eq!(grid.heuristic_scale(), 0.5, "(2,2) is still at 0.5");
        grid.set_cost(2, 2, 3.0);
        assert_eq!((grid.heuristic_scale(), grid.non_unit_costs), (1.0, 2));
        grid.set_cost_rect(0, 0, 3, 3, 0.25);
        assert_eq!((grid.heuristic_scale(), grid.non_unit_costs), (0.25, 16));
        grid.set_cost_rect(0, 0, 3, 3, 1.0);
        assert_eq!((grid.heuristic_scale(), grid.non_unit_costs), (1.0, 0));
        grid.set_cost(0, 0, 0.1);
        grid.clear();
        assert_eq!((grid.heuristic_scale(), grid.non_unit_costs), (1.0, 0));
    }

    #[test]
    fn try_new_rejects_non_finite_cell_size() {
        assert!(NavGrid::try_new(4, 4, f32::NAN).is_err());
        assert!(NavGrid::try_new(4, 4, f32::INFINITY).is_err());
        let grid = NavGrid::new(4, 4, f32::NAN);
        assert!(grid.cell_size().is_finite() && grid.cell_size() > 0.0);
    }

    #[test]
    fn optimal_algorithms_match_reference_on_random_grids() {
        let mut rng = Lcg(0x0b71_3a1e);
        for case in 0..400 {
            let mut grid = random_grid(&mut rng, case % 2 == 1);
            grid.allow_diagonal = case % 4 != 0;
            let (s, g) = (rng.pos(&grid), rng.pos(&grid));
            let expected = reference_cost(&grid, s, g);
            let results = [
                ("astar", grid.find_path(s, g)),
                ("weighted", grid.find_path_weighted(s, g, 1.0)),
                ("jps", grid.find_path_jps(s, g)),
                ("bidirectional", grid.find_path_bidirectional(s, g)),
                ("fringe", grid.find_path_fringe(s, g)),
            ];
            for (what, path) in results {
                assert_eq!(
                    path.is_some(),
                    expected.is_some(),
                    "case {case} {what}: reachability mismatch {s:?}->{g:?}"
                );
                if let (Some(path), Some(expected)) = (path, expected) {
                    let cost = assert_legal_path(&grid, &path, s, g, what);
                    assert!(
                        costs_match(cost, expected),
                        "case {case} {what}: cost {cost} vs optimal {expected}"
                    );
                }
            }
        }
    }

    #[test]
    fn rect_search_matches_find_path() {
        // Over the whole grid, every mode of the bounded search agrees with
        // `find_path` on weighted grids, with and without diagonals.
        let cost = |grid: &NavGrid, path: &[GridPos]| -> f32 {
            path.windows(2)
                .map(|w| w[0].octile_distance(w[1]) * grid.cost(w[1].x, w[1].y))
                .sum()
        };
        let mut seed = 0x1234_5678_u32;
        let mut next = |n: u32| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) % n
        };
        let (min, max) = (GridPos::new(0, 0), GridPos::new(19, 14));
        let mut search = RectSearch::default();
        for trial in 0..8 {
            let mut grid = NavGrid::new(20, 15, 1.0);
            grid.allow_diagonal = trial % 2 == 0;
            for y in 0..15 {
                for x in 0..20 {
                    match next(10) {
                        0 | 1 => grid.set_walkable(x, y, false),
                        2 => grid.set_cost(x, y, 0.5 + next(8) as f32),
                        _ => {}
                    }
                }
            }
            for _ in 0..20 {
                let s = GridPos::new(next(20) as i32, next(15) as i32);
                let t = GridPos::new(next(20) as i32, next(15) as i32);
                let Some(reference) = grid.find_path(s, t) else {
                    assert!(!search.run(&grid, s, Some(t), min, max, false));
                    continue;
                };
                let want = cost(&grid, &reference);
                assert!(search.run(&grid, s, Some(t), min, max, false));
                let path = search.path_to(t).unwrap();
                assert_eq!((path[0], *path.last().unwrap()), (s, t));
                assert!((cost(&grid, &path) - want).abs() < 1e-3);

                search.run(&grid, s, None, min, max, false);
                assert!((search.cost_to(t).unwrap() - want).abs() < 1e-3);

                search.run(&grid, t, None, min, max, true);
                assert!((search.cost_to(s).unwrap() - want).abs() < 1e-3);
                let path = search.path_to(s).unwrap();
                assert_eq!((path[0], *path.last().unwrap()), (s, t));
                assert!((cost(&grid, &path) - want).abs() < 1e-3);
            }
        }
    }

    #[test]
    fn rect_search_stays_inside_its_rectangle() {
        // A wall splits the rectangle; the only way around leaves it.
        let mut grid = NavGrid::new(10, 10, 1.0);
        for y in 0..8 {
            grid.set_walkable(4, y, false);
        }
        let (s, t) = (GridPos::new(1, 1), GridPos::new(7, 1));
        assert!(grid.find_path(s, t).is_some());
        let mut search = RectSearch::default();
        assert!(!search.run(
            &grid,
            s,
            Some(t),
            GridPos::new(0, 0),
            GridPos::new(9, 5),
            false
        ));
        assert!(search.path_to(t).is_none());
        search.run(
            &grid,
            s,
            None,
            GridPos::new(0, 0),
            GridPos::new(9, 5),
            false,
        );
        assert!(search.cost_to(t).is_none());
        assert!(search.cost_to(GridPos::new(3, 5)).is_some());
        // Taller rectangle: around the end of the wall.
        assert!(search.run(
            &grid,
            s,
            Some(t),
            GridPos::new(0, 0),
            GridPos::new(9, 9),
            false
        ));
        // Source outside the rectangle, or rectangle off the grid.
        assert!(!search.run(
            &grid,
            s,
            None,
            GridPos::new(5, 5),
            GridPos::new(9, 9),
            false
        ));
        assert!(!search.run(
            &grid,
            s,
            None,
            GridPos::new(20, 20),
            GridPos::new(30, 30),
            false
        ));
        assert!(search.cost_to(s).is_none());
    }
}
