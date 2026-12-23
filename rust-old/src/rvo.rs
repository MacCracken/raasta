//! RVO/ORCA — Reciprocal Velocity Obstacles for local collision avoidance.
//!
//! Implements the ORCA (Optimal Reciprocal Collision Avoidance) algorithm
//! for multi-agent local avoidance.

use std::collections::HashMap;

use hisab::Vec2;
use serde::{Deserialize, Serialize};

#[cfg(feature = "logging")]
use tracing::instrument;

/// A half-plane constraint: all velocities v where `(v - point) · normal ≥ 0`.
///
/// `normal` is expected to be unit length; [`compute_orca_half_plane`] always
/// produces unit normals, and [`solve_velocity`] normalizes any that are not.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HalfPlane {
    /// A point on the constraint boundary.
    pub point: Vec2,
    /// Outward normal — velocities on this side are permitted.
    pub normal: Vec2,
}

/// An RVO agent with position, velocity, and radius.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct RvoAgent {
    pub position: Vec2,
    pub velocity: Vec2,
    pub preferred_velocity: Vec2,
    pub radius: f32,
    pub max_speed: f32,
}

impl RvoAgent {
    #[cfg_attr(feature = "logging", instrument)]
    #[must_use]
    pub fn new(position: Vec2, radius: f32, max_speed: f32) -> Self {
        Self {
            position,
            velocity: Vec2::ZERO,
            preferred_velocity: Vec2::ZERO,
            radius,
            max_speed,
        }
    }
}

/// Compute the ORCA half-plane constraint between two agents.
///
/// Returns the half-plane that agent A should respect to avoid
/// collision with agent B within `time_horizon` seconds.
/// Each agent takes half the responsibility (reciprocal).
///
/// If the agents already overlap, the constraint resolves the overlap over
/// `time_horizon * 0.5` seconds, since this standalone function has no
/// simulation time step. [`RvoSimulation::step`] uses its actual `dt` instead,
/// as the reference RVO2 implementation does.
#[cfg_attr(feature = "logging", instrument(level = "trace"))]
#[inline(always)]
#[must_use]
pub fn compute_orca_half_plane(a: &RvoAgent, b: &RvoAgent, time_horizon: f32) -> HalfPlane {
    let inv_dt = 1.0 / 0.001_f32.max(time_horizon * 0.5);
    orca_half_plane(a, b, 1.0 / time_horizon, inv_dt, 1.0)
}

/// ORCA half-plane for agent `a` against neighbor `b` (RVO2 `computeNewVelocity`).
///
/// `inv_dt` is the reciprocal of the time over which an existing overlap is
/// resolved. `tiebreak` (±1) picks the push direction when both agents are
/// exactly coincident with equal velocities; the two agents of a pair must
/// pass opposite signs so that they separate.
#[inline(always)]
fn orca_half_plane(
    a: &RvoAgent,
    b: &RvoAgent,
    inv_tau: f32,
    inv_dt: f32,
    tiebreak: f32,
) -> HalfPlane {
    let relative_pos = b.position - a.position;
    let relative_vel = a.velocity - b.velocity;
    let combined_radius = a.radius + b.radius;
    let dist_sq = relative_pos.length_squared();
    let combined_radius_sq = combined_radius * combined_radius;

    // `u` is the smallest change to the relative velocity that leaves the
    // velocity obstacle; `normal` points into the permitted half-plane.
    let (u, normal) = if dist_sq > combined_radius_sq {
        // No collision yet — VO is a truncated cone.
        let w = relative_vel - relative_pos * inv_tau;
        let w_len_sq = w.length_squared();
        let dot_product = w.dot(relative_pos);

        if dot_product < 0.0 && dot_product * dot_product > combined_radius_sq * w_len_sq {
            // Project on cut-off circle.
            let w_len = w_len_sq.sqrt();
            let unit_w = w / w_len;
            (unit_w * (combined_radius * inv_tau - w_len), unit_w)
        } else {
            // Project on cone legs. `direction` is the RVO2 line direction; the
            // permitted side lies to its left, so the normal is `direction.perp()`.
            let leg = (dist_sq - combined_radius_sq).sqrt();
            let direction = if relative_pos.perp_dot(w) > 0.0 {
                // Left leg.
                Vec2::new(
                    relative_pos.x * leg - relative_pos.y * combined_radius,
                    relative_pos.x * combined_radius + relative_pos.y * leg,
                ) / dist_sq
            } else {
                // Right leg.
                -Vec2::new(
                    relative_pos.x * leg + relative_pos.y * combined_radius,
                    -relative_pos.x * combined_radius + relative_pos.y * leg,
                ) / dist_sq
            };
            let u = direction * relative_vel.dot(direction) - relative_vel;
            (u, direction.perp())
        }
    } else {
        // Already overlapping — project on the cut-off circle of the time step.
        let w = relative_vel - relative_pos * inv_dt;
        let w_len = w.length();
        if w_len > f32::EPSILON {
            let unit_w = w / w_len;
            (unit_w * (combined_radius * inv_dt - w_len), unit_w)
        } else {
            // Relative velocity sits exactly on the cut-off centre (e.g. two
            // agents spawned on the same spot). Push directly apart, or along
            // ±x by pair order when the positions coincide.
            let normal = (-relative_pos)
                .try_normalize()
                .unwrap_or(Vec2::new(tiebreak, 0.0));
            (normal * (combined_radius * inv_dt), normal)
        }
    };

    HalfPlane {
        point: a.velocity + u * 0.5,
        normal,
    }
}

/// Solve for the optimal velocity given ORCA half-plane constraints.
///
/// Finds the velocity closest to `preferred` that satisfies all half-plane
/// constraints and has magnitude ≤ `max_speed`. When the constraints are
/// infeasible, returns the velocity within `max_speed` that minimizes the
/// maximum constraint violation.
///
/// This is a port of the 2D randomized-incremental linear programs from the
/// reference RVO2 library (`linearProgram1/2/3`). A `max_speed` that is NaN or
/// negative is treated as zero.
#[cfg_attr(feature = "logging", instrument(level = "trace", skip(constraints), fields(n = constraints.len())))]
#[must_use]
pub fn solve_velocity(constraints: &[HalfPlane], preferred: Vec2, max_speed: f32) -> Vec2 {
    let mut scratch = Vec::new();
    let unit = constraints
        .iter()
        .all(|c| (c.normal.length_squared() - 1.0).abs() <= 1e-4);
    if unit {
        solve_velocity_with(constraints, preferred, max_speed, &mut scratch)
    } else {
        let normalized: Vec<HalfPlane> = constraints
            .iter()
            .map(|c| HalfPlane {
                point: c.point,
                normal: c.normal.normalize_or_zero(),
            })
            .collect();
        solve_velocity_with(&normalized, preferred, max_speed, &mut scratch)
    }
}

/// [`solve_velocity`] with a caller-owned scratch buffer (no allocation in
/// the common feasible case; the buffer is reused for the infeasible case).
/// All constraint normals must be unit length.
#[inline]
fn solve_velocity_with(
    constraints: &[HalfPlane],
    preferred: Vec2,
    max_speed: f32,
    scratch: &mut Vec<HalfPlane>,
) -> Vec2 {
    // `!(x > 0)` also catches NaN.
    let radius = if max_speed > 0.0 { max_speed } else { 0.0 };
    let mut result = Vec2::ZERO;
    let fail = linear_program2(constraints, radius, preferred, false, &mut result);
    if fail < constraints.len() {
        linear_program3(constraints, fail, radius, &mut result, scratch);
    }
    result
}

/// Tolerance for treating two constraint lines as parallel (RVO2 `RVO_EPSILON`).
const RVO_EPSILON: f32 = 1e-5;

/// RVO2 line direction for a half-plane: the permitted side is to its left.
#[inline(always)]
fn line_dir(c: &HalfPlane) -> Vec2 {
    Vec2::new(c.normal.y, -c.normal.x)
}

/// Amount by which `v` violates `c` (positive = violated). Equals RVO2's
/// `det(line.direction, line.point - v)` for a unit normal.
#[inline(always)]
fn violation(c: &HalfPlane, v: Vec2) -> f32 {
    (c.point - v).dot(c.normal)
}

/// Optimize on constraint line `line_no` subject to lines `0..line_no` and
/// the speed circle (RVO2 `linearProgram1`). Returns `false` if infeasible.
#[inline]
fn linear_program1(
    lines: &[HalfPlane],
    line_no: usize,
    radius: f32,
    opt_velocity: Vec2,
    direction_opt: bool,
    result: &mut Vec2,
) -> bool {
    let line = &lines[line_no];
    let dir = line_dir(line);
    let dot_product = line.point.dot(dir);
    let discriminant = dot_product * dot_product + radius * radius - line.point.length_squared();
    if discriminant.is_nan() || discriminant < 0.0 {
        // Max speed circle fully invalidates this line.
        return false;
    }

    let sqrt_disc = discriminant.sqrt();
    let mut t_left = -dot_product - sqrt_disc;
    let mut t_right = -dot_product + sqrt_disc;

    for other in &lines[..line_no] {
        let other_dir = line_dir(other);
        let denominator = dir.perp_dot(other_dir);
        let numerator = other_dir.perp_dot(line.point - other.point);

        if denominator.abs() <= RVO_EPSILON {
            // Lines are (almost) parallel.
            if numerator < 0.0 {
                return false;
            }
            continue;
        }

        let t = numerator / denominator;
        if denominator >= 0.0 {
            // `other` bounds this line on the right.
            t_right = t_right.min(t);
        } else {
            // `other` bounds this line on the left.
            t_left = t_left.max(t);
        }

        if t_left > t_right {
            return false;
        }
    }

    *result = if direction_opt {
        // Optimize direction: take the extreme along the line.
        if opt_velocity.dot(dir) > 0.0 {
            line.point + dir * t_right
        } else {
            line.point + dir * t_left
        }
    } else {
        // Optimize closest point.
        let t = dir.dot(opt_velocity - line.point);
        if t < t_left {
            line.point + dir * t_left
        } else if t > t_right {
            line.point + dir * t_right
        } else {
            line.point + dir * t
        }
    };
    true
}

/// Incremental 2D LP (RVO2 `linearProgram2`). Returns the index of the first
/// line that could not be satisfied, or `lines.len()` on success.
#[inline]
fn linear_program2(
    lines: &[HalfPlane],
    radius: f32,
    opt_velocity: Vec2,
    direction_opt: bool,
    result: &mut Vec2,
) -> usize {
    *result = if direction_opt {
        // `opt_velocity` is a unit vector in this case.
        opt_velocity * radius
    } else if opt_velocity.length_squared() > radius * radius {
        opt_velocity.normalize_or_zero() * radius
    } else {
        opt_velocity
    };

    for i in 0..lines.len() {
        if violation(&lines[i], *result) > 0.0 {
            let temp = *result;
            if !linear_program1(lines, i, radius, opt_velocity, direction_opt, result) {
                *result = temp;
                return i;
            }
        }
    }
    lines.len()
}

/// Infeasible fallback (RVO2 `linearProgram3`): minimize the maximum
/// violation over lines `begin_line..`, staying within the speed circle.
#[inline]
fn linear_program3(
    lines: &[HalfPlane],
    begin_line: usize,
    radius: f32,
    result: &mut Vec2,
    proj_lines: &mut Vec<HalfPlane>,
) {
    let mut distance = 0.0f32;

    for i in begin_line..lines.len() {
        if violation(&lines[i], *result) > distance {
            let dir_i = line_dir(&lines[i]);
            proj_lines.clear();

            for line_j in &lines[..i] {
                let dir_j = line_dir(line_j);
                let determinant = dir_i.perp_dot(dir_j);
                let point = if determinant.abs() <= RVO_EPSILON {
                    if dir_i.dot(dir_j) > 0.0 {
                        // Same direction: line j adds nothing.
                        continue;
                    }
                    // Opposite direction.
                    (lines[i].point + line_j.point) * 0.5
                } else {
                    lines[i].point
                        + dir_i * (dir_j.perp_dot(lines[i].point - line_j.point) / determinant)
                };
                let dir = (dir_j - dir_i).normalize_or_zero();
                proj_lines.push(HalfPlane {
                    point,
                    normal: dir.perp(),
                });
            }

            let temp = *result;
            let opt = Vec2::new(-dir_i.y, dir_i.x);
            if linear_program2(proj_lines, radius, opt, true, result) < proj_lines.len() {
                // Only possible through floating-point error; keep the
                // previous (already feasible) result.
                *result = temp;
            }
            distance = violation(&lines[i], *result);
        }
    }
}

/// Spatial hash grid for efficient neighbor queries.
///
/// Maps 2D positions to grid cells so that nearby agents can be found in O(1)
/// per cell rather than scanning all agents.
#[derive(Debug, Clone)]
struct SpatialHash {
    inv_cell_size: f32,
    cells: HashMap<(i32, i32), Vec<usize>>,
}

impl SpatialHash {
    #[must_use]
    fn new(cell_size: f32) -> Self {
        Self {
            inv_cell_size: 1.0 / cell_size,
            cells: HashMap::new(),
        }
    }

    /// Clear all cell contents, keeping the allocations of cells that were
    /// occupied last frame and dropping cells that stayed empty (otherwise the
    /// map grows without bound as agents roam).
    fn clear(&mut self) {
        self.cells.retain(|_, v| !v.is_empty());
        for v in self.cells.values_mut() {
            v.clear();
        }
    }

    #[inline]
    #[must_use]
    fn cell_key(&self, pos: Vec2) -> (i32, i32) {
        (
            (pos.x * self.inv_cell_size).floor() as i32,
            (pos.y * self.inv_cell_size).floor() as i32,
        )
    }

    #[inline]
    fn insert(&mut self, idx: usize, pos: Vec2) {
        let key = self.cell_key(pos);
        self.cells.entry(key).or_default().push(idx);
    }

    /// Query all agent indices in cells overlapping the given position +/- radius.
    #[inline]
    fn query_neighbors(&self, pos: Vec2, radius: f32, result: &mut Vec<usize>) {
        let min_x = ((pos.x - radius) * self.inv_cell_size).floor() as i32;
        let max_x = ((pos.x + radius) * self.inv_cell_size).floor() as i32;
        let min_y = ((pos.y - radius) * self.inv_cell_size).floor() as i32;
        let max_y = ((pos.y + radius) * self.inv_cell_size).floor() as i32;

        for cy in min_y..=max_y {
            for cx in min_x..=max_x {
                if let Some(cell) = self.cells.get(&(cx, cy)) {
                    result.extend_from_slice(cell);
                }
            }
        }
    }
}

/// SOA (struct-of-arrays) layout for agent data — enables better auto-vectorization.
///
/// Stores agent fields in separate contiguous arrays so that inner loops
/// touching only positions (or only radii, etc.) get cache-friendly access
/// and the compiler can auto-vectorize with SIMD instructions.
#[derive(Debug, Clone, Default)]
struct AgentSoa {
    positions_x: Vec<f32>,
    positions_y: Vec<f32>,
    velocities_x: Vec<f32>,
    velocities_y: Vec<f32>,
    preferred_x: Vec<f32>,
    preferred_y: Vec<f32>,
    radii: Vec<f32>,
    max_speeds: Vec<f32>,
}

impl AgentSoa {
    /// Rebuild SOA arrays from the canonical AOS agent slice.
    fn rebuild(&mut self, agents: &[RvoAgent]) {
        let n = agents.len();
        self.positions_x.resize(n, 0.0);
        self.positions_y.resize(n, 0.0);
        self.velocities_x.resize(n, 0.0);
        self.velocities_y.resize(n, 0.0);
        self.preferred_x.resize(n, 0.0);
        self.preferred_y.resize(n, 0.0);
        self.radii.resize(n, 0.0);
        self.max_speeds.resize(n, 0.0);

        for (i, a) in agents.iter().enumerate() {
            self.positions_x[i] = a.position.x;
            self.positions_y[i] = a.position.y;
            self.velocities_x[i] = a.velocity.x;
            self.velocities_y[i] = a.velocity.y;
            self.preferred_x[i] = a.preferred_velocity.x;
            self.preferred_y[i] = a.preferred_velocity.y;
            self.radii[i] = a.radius;
            self.max_speeds[i] = a.max_speed;
        }
    }
}

/// Multi-agent RVO simulation.
///
/// Manages a set of agents and computes collision-free velocities each tick.
/// Uses a spatial hash grid for efficient neighbor queries, reducing the
/// constraint computation from O(n^2) to O(n*k) where k is the average
/// number of nearby agents.
///
/// Internally uses SOA (struct-of-arrays) caching and pre-allocated work
/// buffers to minimize per-frame allocations and improve cache locality.
#[derive(Debug, Clone)]
pub struct RvoSimulation {
    agents: Vec<RvoAgent>,
    time_horizon: f32,
    neighbor_dist: f32,
    spatial_hash: SpatialHash,
    // Pre-allocated work buffers (avoid per-frame allocation)
    soa: AgentSoa,
    new_velocities: Vec<Vec2>,
    constraint_buf: Vec<HalfPlane>,
    neighbor_buf: Vec<usize>,
    lp_scratch: Vec<HalfPlane>,
}

impl RvoSimulation {
    /// Create a new simulation with the given time horizon.
    ///
    /// Uses a default neighbor distance of `time_horizon * 20.0`, which is
    /// generous enough for most scenarios. For tighter control, use
    /// [`with_neighbor_dist`](Self::with_neighbor_dist).
    #[cfg_attr(feature = "logging", instrument)]
    #[must_use]
    pub fn new(time_horizon: f32) -> Self {
        let neighbor_dist = time_horizon * 20.0;
        Self {
            agents: Vec::new(),
            time_horizon,
            neighbor_dist,
            spatial_hash: SpatialHash::new(neighbor_dist),
            soa: AgentSoa::default(),
            new_velocities: Vec::new(),
            constraint_buf: Vec::new(),
            neighbor_buf: Vec::new(),
            lp_scratch: Vec::new(),
        }
    }

    /// Create a new simulation with custom neighbor distance for spatial hashing.
    ///
    /// `neighbor_dist` is the maximum distance at which agents interact.
    /// Agents further apart than this are skipped during constraint computation.
    /// A good default is `max_agent_speed * time_horizon * 2.0`.
    #[cfg_attr(feature = "logging", instrument)]
    #[must_use]
    pub fn with_neighbor_dist(time_horizon: f32, neighbor_dist: f32) -> Self {
        Self {
            agents: Vec::new(),
            time_horizon,
            neighbor_dist,
            spatial_hash: SpatialHash::new(neighbor_dist),
            soa: AgentSoa::default(),
            new_velocities: Vec::new(),
            constraint_buf: Vec::new(),
            neighbor_buf: Vec::new(),
            lp_scratch: Vec::new(),
        }
    }

    /// Add an agent and return its index.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn add_agent(&mut self, agent: RvoAgent) -> usize {
        let idx = self.agents.len();
        self.agents.push(agent);
        idx
    }

    /// Number of agents.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn agent_count(&self) -> usize {
        self.agents.len()
    }

    /// Get an agent by index.
    ///
    /// # Panics
    ///
    /// Panics if `idx >= self.agent_count()`.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn agent(&self, idx: usize) -> &RvoAgent {
        &self.agents[idx]
    }

    /// Mutable access to an agent.
    ///
    /// # Panics
    ///
    /// Panics if `idx >= self.agent_count()`.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn agent_mut(&mut self, idx: usize) -> &mut RvoAgent {
        &mut self.agents[idx]
    }

    /// Set the preferred velocity for an agent.
    ///
    /// # Panics
    ///
    /// Panics if `idx >= self.agent_count()`.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn set_preferred_velocity(&mut self, idx: usize, velocity: Vec2) {
        self.agents[idx].preferred_velocity = velocity;
    }

    /// Step the simulation by `dt` seconds.
    ///
    /// Rebuilds the spatial hash and SOA cache, computes ORCA constraints for
    /// nearby agent pairs, solves for safe velocities, and updates positions.
    ///
    /// Uses pre-allocated buffers to avoid per-frame allocations and SOA layout
    /// for cache-friendly distance checks.
    #[cfg_attr(feature = "logging", instrument(skip(self), fields(agents = self.agents.len())))]
    pub fn step(&mut self, dt: f32) {
        let n = self.agents.len();

        // Reuse velocity buffer across frames
        self.new_velocities.resize(n, Vec2::ZERO);
        self.new_velocities.fill(Vec2::ZERO);

        // Rebuild SOA cache for cache-friendly inner-loop access
        self.soa.rebuild(&self.agents);

        // Rebuild spatial hash
        self.spatial_hash.clear();
        for (i, agent) in self.agents.iter().enumerate() {
            self.spatial_hash.insert(i, agent.position);
        }

        let neighbor_dist_sq = self.neighbor_dist * self.neighbor_dist;
        let inv_tau = 1.0 / self.time_horizon;
        // Overlaps are resolved within one time step, as in RVO2.
        let inv_dt = if dt > f32::EPSILON {
            1.0 / dt
        } else {
            1.0 / 0.001_f32.max(self.time_horizon * 0.5)
        };

        #[allow(clippy::needless_range_loop)]
        for i in 0..n {
            self.constraint_buf.clear();
            self.neighbor_buf.clear();

            // Query nearby agents via spatial hash
            self.spatial_hash.query_neighbors(
                self.agents[i].position,
                self.neighbor_dist,
                &mut self.neighbor_buf,
            );

            for j_idx in 0..self.neighbor_buf.len() {
                let j = self.neighbor_buf[j_idx];
                if i == j {
                    continue;
                }
                // SOA-based distance check — cache-friendly scalar access
                let dx = self.soa.positions_x[j] - self.soa.positions_x[i];
                let dy = self.soa.positions_y[j] - self.soa.positions_y[i];
                let dist_sq = dx * dx + dy * dy;
                if dist_sq > neighbor_dist_sq {
                    continue;
                }

                let tiebreak = if i < j { 1.0 } else { -1.0 };
                let hp =
                    orca_half_plane(&self.agents[i], &self.agents[j], inv_tau, inv_dt, tiebreak);
                self.constraint_buf.push(hp);
            }

            self.new_velocities[i] = solve_velocity_with(
                &self.constraint_buf,
                self.agents[i].preferred_velocity,
                self.agents[i].max_speed,
                &mut self.lp_scratch,
            );
        }

        // Apply velocities and move
        for (i, agent) in self.agents.iter_mut().enumerate() {
            agent.velocity = self.new_velocities[i];
            agent.position += agent.velocity * dt;
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn agents_moving_apart_no_constraint() {
        let a = RvoAgent {
            position: Vec2::ZERO,
            velocity: Vec2::new(-1.0, 0.0),
            preferred_velocity: Vec2::new(-1.0, 0.0),
            radius: 1.0,
            max_speed: 2.0,
        };
        let b = RvoAgent {
            position: Vec2::new(5.0, 0.0),
            velocity: Vec2::new(1.0, 0.0),
            preferred_velocity: Vec2::new(1.0, 0.0),
            radius: 1.0,
            max_speed: 2.0,
        };
        let hp = compute_orca_half_plane(&a, &b, 5.0);
        // The preferred velocity should satisfy the half-plane (agents moving apart)
        let v = a.preferred_velocity - hp.point;
        assert!(v.dot(hp.normal) >= -0.1);
    }

    #[test]
    fn head_on_collision_produces_constraint() {
        let a = RvoAgent {
            position: Vec2::ZERO,
            velocity: Vec2::new(1.0, 0.0),
            preferred_velocity: Vec2::new(1.0, 0.0),
            radius: 1.0,
            max_speed: 2.0,
        };
        let b = RvoAgent {
            position: Vec2::new(4.0, 0.0),
            velocity: Vec2::new(-1.0, 0.0),
            preferred_velocity: Vec2::new(-1.0, 0.0),
            radius: 1.0,
            max_speed: 2.0,
        };
        let hp = compute_orca_half_plane(&a, &b, 5.0);
        // Normal should have a component pushing agent A away from B
        // (half-plane should constrain A from continuing straight at B)
        assert!(hp.normal.length() > 0.5);
    }

    #[test]
    fn overlapping_agents() {
        let a = RvoAgent {
            position: Vec2::ZERO,
            velocity: Vec2::ZERO,
            preferred_velocity: Vec2::new(1.0, 0.0),
            radius: 1.0,
            max_speed: 2.0,
        };
        let b = RvoAgent {
            position: Vec2::new(0.5, 0.0),
            velocity: Vec2::ZERO,
            preferred_velocity: Vec2::new(-1.0, 0.0),
            radius: 1.0,
            max_speed: 2.0,
        };
        // Should not panic even when overlapping
        let hp = compute_orca_half_plane(&a, &b, 5.0);
        assert!(hp.normal.length() > 0.0);
    }

    #[test]
    fn perpendicular_agents() {
        let a = RvoAgent {
            position: Vec2::ZERO,
            velocity: Vec2::new(1.0, 0.0),
            preferred_velocity: Vec2::new(1.0, 0.0),
            radius: 0.5,
            max_speed: 2.0,
        };
        let b = RvoAgent {
            position: Vec2::new(3.0, -3.0),
            velocity: Vec2::new(0.0, 1.0),
            preferred_velocity: Vec2::new(0.0, 1.0),
            radius: 0.5,
            max_speed: 2.0,
        };
        let hp = compute_orca_half_plane(&a, &b, 5.0);
        assert!(hp.normal.length() > 0.0);
    }

    #[test]
    fn rvo_agent_creation() {
        let a = RvoAgent::new(Vec2::new(1.0, 2.0), 0.5, 3.0);
        assert_eq!(a.position, Vec2::new(1.0, 2.0));
        assert_eq!(a.velocity, Vec2::ZERO);
        assert!((a.radius - 0.5).abs() < f32::EPSILON);
        assert!((a.max_speed - 3.0).abs() < f32::EPSILON);
    }

    #[test]
    fn rvo_agent_serde_roundtrip() {
        let a = RvoAgent::new(Vec2::new(1.0, 2.0), 0.5, 3.0);
        let json = serde_json::to_string(&a).unwrap();
        let deserialized: RvoAgent = serde_json::from_str(&json).unwrap();
        assert_eq!(deserialized.position, a.position);
    }

    // --- LP solver tests ---

    #[test]
    fn solve_no_constraints() {
        let v = solve_velocity(&[], Vec2::new(1.0, 0.0), 5.0);
        assert!((v - Vec2::new(1.0, 0.0)).length() < 0.01);
    }

    #[test]
    fn solve_speed_clamped() {
        let v = solve_velocity(&[], Vec2::new(10.0, 0.0), 5.0);
        assert!(v.length() <= 5.0 + f32::EPSILON);
        assert!((v.length() - 5.0).abs() < 0.01);
    }

    #[test]
    fn solve_single_constraint() {
        // Constraint: don't go right (normal points left)
        let hp = HalfPlane {
            point: Vec2::ZERO,
            normal: Vec2::new(-1.0, 0.0),
        };
        let v = solve_velocity(&[hp], Vec2::new(1.0, 0.0), 5.0);
        // Should be pushed to x ≤ 0
        assert!(v.x <= f32::EPSILON);
    }

    #[test]
    fn solve_head_on_agents() {
        let a = RvoAgent {
            position: Vec2::ZERO,
            velocity: Vec2::new(1.0, 0.0),
            preferred_velocity: Vec2::new(1.0, 0.0),
            radius: 0.5,
            max_speed: 2.0,
        };
        let b = RvoAgent {
            position: Vec2::new(3.0, 0.0),
            velocity: Vec2::new(-1.0, 0.0),
            preferred_velocity: Vec2::new(-1.0, 0.0),
            radius: 0.5,
            max_speed: 2.0,
        };
        let hp = compute_orca_half_plane(&a, &b, 5.0);
        let v = solve_velocity(&[hp], a.preferred_velocity, a.max_speed);
        // Should deviate laterally to avoid collision
        assert!(v.length() <= a.max_speed + f32::EPSILON);
    }

    #[test]
    fn solve_multiple_constraints() {
        // Two constraints forming a corridor
        let constraints = vec![
            HalfPlane {
                point: Vec2::new(0.0, 1.0),
                normal: Vec2::new(0.0, -1.0),
            },
            HalfPlane {
                point: Vec2::new(0.0, -1.0),
                normal: Vec2::new(0.0, 1.0),
            },
        ];
        let v = solve_velocity(&constraints, Vec2::new(3.0, 3.0), 5.0);
        // Should be constrained to -1 ≤ y ≤ 1
        assert!(v.y <= 1.0 + 0.1);
        assert!(v.y >= -1.0 - 0.1);
    }

    // --- Simulation tests ---

    #[test]
    fn simulation_basic() {
        let mut sim = RvoSimulation::new(5.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.5, 2.0));
        let b = sim.add_agent(RvoAgent::new(Vec2::new(10.0, 0.0), 0.5, 2.0));

        sim.set_preferred_velocity(a, Vec2::new(1.0, 0.0));
        sim.set_preferred_velocity(b, Vec2::new(-1.0, 0.0));

        assert_eq!(sim.agent_count(), 2);

        // Run a few steps
        for _ in 0..10 {
            sim.step(0.1);
        }

        // Agents should have moved toward each other but not collided
        assert!(sim.agent(a).position.x > 0.0);
        assert!(sim.agent(b).position.x < 10.0);
    }

    #[test]
    fn simulation_agents_dont_overlap() {
        let mut sim = RvoSimulation::new(5.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 1.0, 2.0));
        let b = sim.add_agent(RvoAgent::new(Vec2::new(5.0, 0.0), 1.0, 2.0));

        sim.set_preferred_velocity(a, Vec2::new(1.0, 0.0));
        sim.set_preferred_velocity(b, Vec2::new(-1.0, 0.0));

        for _ in 0..100 {
            sim.step(0.05);
        }

        // Agents should maintain at least some distance
        let dist = sim.agent(a).position.distance(sim.agent(b).position);
        // With ORCA, they should avoid overlap (combined radius = 2.0)
        assert!(dist > 1.0, "agents too close: {dist}");
    }

    #[test]
    fn simulation_single_agent() {
        let mut sim = RvoSimulation::new(5.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.5, 5.0));
        sim.set_preferred_velocity(a, Vec2::new(3.0, 0.0));

        sim.step(1.0);

        // Single agent, no constraints — should move at preferred velocity
        assert!((sim.agent(a).position.x - 3.0).abs() < 0.1);
    }

    #[test]
    fn simulation_four_way_crossing() {
        let mut sim = RvoSimulation::new(3.0);

        let agents: Vec<usize> = vec![
            sim.add_agent(RvoAgent::new(Vec2::new(-5.0, 0.0), 0.5, 2.0)),
            sim.add_agent(RvoAgent::new(Vec2::new(5.0, 0.0), 0.5, 2.0)),
            sim.add_agent(RvoAgent::new(Vec2::new(0.0, -5.0), 0.5, 2.0)),
            sim.add_agent(RvoAgent::new(Vec2::new(0.0, 5.0), 0.5, 2.0)),
        ];

        sim.set_preferred_velocity(agents[0], Vec2::new(1.0, 0.0));
        sim.set_preferred_velocity(agents[1], Vec2::new(-1.0, 0.0));
        sim.set_preferred_velocity(agents[2], Vec2::new(0.0, 1.0));
        sim.set_preferred_velocity(agents[3], Vec2::new(0.0, -1.0));

        // Run for a while — shouldn't panic
        for _ in 0..100 {
            sim.step(0.05);
        }

        // All agents should have moved generally toward their targets
        assert!(sim.agent(agents[0]).position.x > -5.0);
        assert!(sim.agent(agents[1]).position.x < 5.0);
    }

    #[test]
    fn simulation_many_agents() {
        // 20 agents in a circle, all heading to the opposite side
        let mut sim = RvoSimulation::new(3.0);
        let n = 20;
        let radius = 10.0;
        let mut agents = Vec::new();
        for i in 0..n {
            let angle = std::f32::consts::TAU * i as f32 / n as f32;
            let pos = Vec2::new(angle.cos() * radius, angle.sin() * radius);
            let goal = -pos; // opposite side
            let idx = sim.add_agent(RvoAgent::new(pos, 0.5, 2.0));
            let dir = (goal - pos).normalize();
            sim.set_preferred_velocity(idx, dir * 2.0);
            agents.push(idx);
        }

        for _ in 0..200 {
            sim.step(0.05);
        }

        // All agents should have moved — no deadlock
        for &idx in &agents {
            let dist_from_origin = sim.agent(idx).position.length();
            assert!(
                dist_from_origin < radius + 5.0,
                "agent {idx} drifted too far: {dist_from_origin}"
            );
        }
    }

    #[test]
    fn half_plane_serde_roundtrip() {
        let hp = HalfPlane {
            point: Vec2::new(1.0, 2.0),
            normal: Vec2::new(0.0, 1.0),
        };
        let json = serde_json::to_string(&hp).unwrap();
        let deserialized: HalfPlane = serde_json::from_str(&json).unwrap();
        assert!((deserialized.point - hp.point).length() < f32::EPSILON);
        assert!((deserialized.normal - hp.normal).length() < f32::EPSILON);
    }

    // --- Spatial hash tests ---

    #[test]
    fn spatial_hash_basic() {
        let mut sh = SpatialHash::new(10.0);
        sh.insert(0, Vec2::new(5.0, 5.0));
        sh.insert(1, Vec2::new(15.0, 5.0));
        sh.insert(2, Vec2::new(100.0, 100.0));

        let mut results = Vec::new();
        sh.query_neighbors(Vec2::new(5.0, 5.0), 12.0, &mut results);
        assert!(results.contains(&0));
        assert!(results.contains(&1));
        assert!(!results.contains(&2));
    }

    #[test]
    fn spatial_hash_clear_reuse() {
        let mut sh = SpatialHash::new(10.0);
        sh.insert(0, Vec2::new(5.0, 5.0));
        sh.clear();

        let mut results = Vec::new();
        sh.query_neighbors(Vec2::new(5.0, 5.0), 12.0, &mut results);
        assert!(results.is_empty());

        // Re-insert after clear should work
        sh.insert(1, Vec2::new(5.0, 5.0));
        sh.query_neighbors(Vec2::new(5.0, 5.0), 12.0, &mut results);
        assert!(results.contains(&1));
    }

    #[test]
    fn spatial_hash_negative_coords() {
        let mut sh = SpatialHash::new(10.0);
        sh.insert(0, Vec2::new(-15.0, -15.0));
        sh.insert(1, Vec2::new(-5.0, -5.0));

        let mut results = Vec::new();
        sh.query_neighbors(Vec2::new(-10.0, -10.0), 12.0, &mut results);
        assert!(results.contains(&0));
        assert!(results.contains(&1));
    }

    #[test]
    fn rvo_with_spatial_hash() {
        let mut sim = RvoSimulation::with_neighbor_dist(2.0, 10.0);
        // Two agents heading toward each other
        let a = RvoAgent::new(Vec2::ZERO, 0.5, 2.0);
        let b = RvoAgent::new(Vec2::new(4.0, 0.0), 0.5, 2.0);
        sim.add_agent(a);
        sim.add_agent(b);
        sim.set_preferred_velocity(0, Vec2::new(1.0, 0.0));
        sim.set_preferred_velocity(1, Vec2::new(-1.0, 0.0));

        for _ in 0..20 {
            sim.step(0.1);
        }
        // Agents should have avoided each other
        let dist = sim.agent(0).position.distance(sim.agent(1).position);
        assert!(dist >= 0.9, "agents too close: {dist}");
    }

    #[test]
    fn rvo_far_agents_ignored() {
        let mut sim = RvoSimulation::with_neighbor_dist(2.0, 5.0);
        let a = RvoAgent::new(Vec2::ZERO, 0.5, 2.0);
        let b = RvoAgent::new(Vec2::new(100.0, 0.0), 0.5, 2.0);
        sim.add_agent(a);
        sim.add_agent(b);
        sim.set_preferred_velocity(0, Vec2::new(1.0, 0.0));
        sim.set_preferred_velocity(1, Vec2::new(-1.0, 0.0));

        sim.step(0.1);
        // Agent 0 should move at full preferred velocity (no constraints from far agent)
        assert!(
            (sim.agent(0).velocity.x - 1.0).abs() < 0.01,
            "expected ~1.0, got {}",
            sim.agent(0).velocity.x
        );
    }

    #[test]
    fn rvo_many_agents_no_panic() {
        let mut sim = RvoSimulation::new(2.0);
        for i in 0..100 {
            let x = (i % 10) as f32 * 3.0;
            let y = (i / 10) as f32 * 3.0;
            sim.add_agent(RvoAgent::new(Vec2::new(x, y), 0.5, 2.0));
        }
        for i in 0..100 {
            sim.set_preferred_velocity(i, Vec2::new(1.0, 0.0));
        }
        // Should not panic or infinite-loop
        for _ in 0..10 {
            sim.step(0.1);
        }
        assert_eq!(sim.agent_count(), 100);
    }

    #[test]
    fn rvo_step_reuses_buffers() {
        let mut sim = RvoSimulation::new(2.0);
        for i in 0..10 {
            sim.add_agent(RvoAgent::new(Vec2::new(i as f32 * 2.0, 0.0), 0.5, 2.0));
        }
        // Multiple steps should work (buffers reused, no allocation growth)
        for _ in 0..50 {
            sim.step(0.05);
        }
        assert_eq!(sim.agent_count(), 10);
    }

    #[test]
    fn soa_rebuild_matches_agents() {
        let agents = vec![
            RvoAgent::new(Vec2::new(1.0, 2.0), 0.5, 3.0),
            RvoAgent::new(Vec2::new(4.0, 5.0), 1.0, 6.0),
        ];
        let mut soa = AgentSoa::default();
        soa.rebuild(&agents);
        assert!((soa.positions_x[0] - 1.0).abs() < f32::EPSILON);
        assert!((soa.positions_y[1] - 5.0).abs() < f32::EPSILON);
        assert!((soa.radii[0] - 0.5).abs() < f32::EPSILON);
        assert!((soa.max_speeds[1] - 6.0).abs() < f32::EPSILON);
    }

    #[test]
    fn rvo_zero_agents_step() {
        let mut sim = RvoSimulation::new(2.0);
        sim.step(0.1); // Should not panic
        assert_eq!(sim.agent_count(), 0);
    }

    #[test]
    fn rvo_agent_zero_radius() {
        let mut sim = RvoSimulation::new(2.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.0, 2.0));
        let b = sim.add_agent(RvoAgent::new(Vec2::new(1.0, 0.0), 0.0, 2.0));
        sim.set_preferred_velocity(a, Vec2::new(1.0, 0.0));
        sim.set_preferred_velocity(b, Vec2::new(-1.0, 0.0));
        sim.step(0.1); // Should not panic
    }

    #[test]
    fn rvo_agent_zero_max_speed() {
        let mut sim = RvoSimulation::new(2.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.5, 0.0));
        sim.set_preferred_velocity(a, Vec2::new(1.0, 0.0));
        sim.step(0.1);
        // Agent should not move (max_speed = 0)
        assert!(sim.agent(a).velocity.length() < f32::EPSILON);
    }

    #[test]
    fn rvo_1000_agents_stress() {
        let mut sim = RvoSimulation::with_neighbor_dist(2.0, 5.0);
        for i in 0..1000 {
            let x = (i % 32) as f32 * 2.0;
            let y = (i / 32) as f32 * 2.0;
            let idx = sim.add_agent(RvoAgent::new(Vec2::new(x, y), 0.3, 2.0));
            sim.set_preferred_velocity(idx, Vec2::new(1.0, 0.0));
        }
        // Should complete without panic in reasonable time
        sim.step(0.016);
        assert_eq!(sim.agent_count(), 1000);
    }

    #[test]
    fn rvo_head_on_agents_avoid() {
        let mut sim = RvoSimulation::new(2.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::new(0.0, 0.0), 0.5, 2.0));
        let b = sim.add_agent(RvoAgent::new(Vec2::new(5.0, 0.0), 0.5, 2.0));
        sim.set_preferred_velocity(a, Vec2::new(2.0, 0.0));
        sim.set_preferred_velocity(b, Vec2::new(-2.0, 0.0));

        for _ in 0..50 {
            sim.step(0.05);
        }
        // Agents should have avoided each other (not be overlapping)
        let dist = sim.agent(a).position.distance(sim.agent(b).position);
        assert!(dist >= 0.8); // Close to combined radii
    }

    #[test]
    fn rvo_single_agent_no_constraints() {
        let mut sim = RvoSimulation::new(2.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.5, 2.0));
        sim.set_preferred_velocity(a, Vec2::new(1.0, 0.0));
        sim.step(0.1);
        // Should move at preferred velocity (no constraints)
        assert!((sim.agent(a).velocity.x - 1.0).abs() < 0.01);
    }

    // ---- 1.1.0 audit regressions -------------------------------------------

    fn agent_at(pos: Vec2, vel: Vec2, radius: f32, max_speed: f32) -> RvoAgent {
        RvoAgent {
            position: pos,
            velocity: vel,
            preferred_velocity: vel,
            radius,
            max_speed,
        }
    }

    #[test]
    fn orca_right_leg_forbids_colliding_velocity() {
        // Head-on: A's current velocity is inside the VO and must be rejected.
        let a = agent_at(Vec2::ZERO, Vec2::new(1.0, 0.0), 1.0, 2.0);
        let b = agent_at(Vec2::new(4.0, 0.0), Vec2::new(-1.0, 0.0), 1.0, 2.0);
        let hp = compute_orca_half_plane(&a, &b, 5.0);
        let d = (a.velocity - hp.point).dot(hp.normal);
        assert!(d < 0.0, "colliding velocity accepted by right leg: {d}");
    }

    #[test]
    fn orca_left_leg_forbids_colliding_velocity() {
        let a = agent_at(Vec2::ZERO, Vec2::new(1.0, 0.2), 1.0, 2.0);
        let b = agent_at(Vec2::new(4.0, 0.0), Vec2::new(-1.0, 0.0), 1.0, 2.0);
        let hp = compute_orca_half_plane(&a, &b, 5.0);
        let d = (a.velocity - hp.point).dot(hp.normal);
        assert!(d < 0.0, "colliding velocity accepted by left leg: {d}");
    }

    #[test]
    fn simulation_head_on_never_interpenetrates() {
        let mut sim = RvoSimulation::new(2.0);
        let a = sim.add_agent(agent_at(Vec2::ZERO, Vec2::new(2.0, 0.0), 0.5, 2.0));
        let b = sim.add_agent(agent_at(
            Vec2::new(4.0, 0.0),
            Vec2::new(-2.0, 0.0),
            0.5,
            2.0,
        ));
        let mut min_dist = f32::INFINITY;
        for _ in 0..80 {
            sim.step(0.05);
            min_dist = min_dist.min(sim.agent(a).position.distance(sim.agent(b).position));
        }
        // Combined radius is 1.0; allow a small numerical tolerance.
        assert!(
            min_dist > 0.95,
            "agents interpenetrated: min dist {min_dist}"
        );
    }

    #[test]
    fn solve_velocity_no_panic_when_chord_outside_window() {
        // Previously panicked in f32::clamp(min > max).
        let constraints = [
            HalfPlane {
                point: Vec2::new(100.0, 0.75),
                normal: Vec2::new(0.0, 1.0),
            },
            HalfPlane {
                point: Vec2::new(100.0, -0.75),
                normal: Vec2::new(0.0, -1.0),
            },
        ];
        let v = solve_velocity(&constraints, Vec2::ZERO, 1.0);
        assert!(v.is_finite());
        assert!(v.length() <= 1.0 + 1e-4);
    }

    #[test]
    fn solve_velocity_no_panic_on_nan_inputs() {
        let constraints = [
            HalfPlane {
                point: Vec2::new(0.0, 1.0),
                normal: Vec2::new(0.0, 1.0),
            },
            HalfPlane {
                point: Vec2::new(0.0, -1.0),
                normal: Vec2::new(0.0, -1.0),
            },
        ];
        let _ = solve_velocity(&constraints, Vec2::new(1.0, 0.0), f32::NAN);
        let _ = solve_velocity(&constraints, Vec2::NAN, 1.0);
    }

    #[test]
    fn simulation_dense_overlap_no_panic() {
        let mut sim = RvoSimulation::new(2.0);
        for y in [0.0, 0.5, -0.5] {
            let i = sim.add_agent(RvoAgent::new(Vec2::new(0.0, y), 1.0, 1.0));
            sim.agent_mut(i).velocity = Vec2::new(100.0, 0.0);
        }
        sim.step(0.1);
        for i in 0..3 {
            let v = sim.agent(i).velocity;
            assert!(v.is_finite());
            assert!(v.length() <= 1.0 + 1e-4, "speed {} > max", v.length());
        }
    }

    #[test]
    fn solve_velocity_respects_parallel_constraint() {
        let c2 = Vec2::new(-1.0, 1.0).normalize();
        let constraints = [
            HalfPlane {
                point: Vec2::ZERO,
                normal: Vec2::new(0.0, 1.0),
            },
            HalfPlane {
                point: Vec2::new(-2.0, 0.0),
                normal: c2,
            },
            HalfPlane {
                point: Vec2::new(0.0, 1.0),
                normal: Vec2::new(0.0, -1.0),
            },
        ];
        let v = solve_velocity(&constraints, Vec2::new(0.0, 5.0), 10.0);
        for c in &constraints {
            assert!(
                (v - c.point).dot(c.normal) >= -1e-4,
                "constraint violated: {v:?}"
            );
        }
        assert!((v - Vec2::new(-1.0, 1.0)).length() < 1e-3, "got {v:?}");
    }

    #[test]
    fn solve_velocity_radial_clamp_keeps_constraint() {
        // x <= -1, preferred (1,5), max speed 2 → optimum (-1, sqrt(3)).
        let constraints = [HalfPlane {
            point: Vec2::new(-1.0, 0.0),
            normal: Vec2::new(-1.0, 0.0),
        }];
        let v = solve_velocity(&constraints, Vec2::new(1.0, 5.0), 2.0);
        assert!(v.x <= -1.0 + 1e-4, "constraint violated: {v:?}");
        assert!(
            (v - Vec2::new(-1.0, 3.0f32.sqrt())).length() < 1e-3,
            "got {v:?}"
        );
    }

    #[test]
    fn solve_velocity_closest_to_preferred() {
        let constraints = [
            HalfPlane {
                point: Vec2::new(5.0, 0.0),
                normal: Vec2::new(1.0, 0.0),
            },
            HalfPlane {
                point: Vec2::ZERO,
                normal: Vec2::new(1.0, -1.0).normalize(),
            },
        ];
        let v = solve_velocity(&constraints, Vec2::new(0.0, 10.0), 20.0);
        assert!((v - Vec2::new(5.0, 5.0)).length() < 1e-3, "got {v:?}");
    }

    #[test]
    fn solve_velocity_infeasible_stays_within_max_speed() {
        let constraints = [
            HalfPlane {
                point: Vec2::new(0.0, 0.5),
                normal: Vec2::new(-1.0, 1.0).normalize(),
            },
            HalfPlane {
                point: Vec2::new(-100.0, 1.0),
                normal: Vec2::new(0.0, -1.0),
            },
        ];
        let v = solve_velocity(&constraints, Vec2::new(2.0, 5.0), 10.0);
        assert!(v.length() <= 10.0 + 1e-3, "speed {} > max", v.length());
        assert!((v - Vec2::new(0.5, 1.0)).length() < 1e-3, "got {v:?}");
    }

    #[test]
    fn coincident_agents_separate() {
        let mut sim = RvoSimulation::new(2.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.5, 2.0));
        let b = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.5, 2.0));
        for _ in 0..20 {
            sim.step(0.05);
        }
        let d = sim.agent(a).position.distance(sim.agent(b).position);
        assert!(d > 0.5, "coincident agents did not separate: {d}");
    }

    #[test]
    fn overlapping_agents_resolve_within_one_step() {
        // RVO2 resolves an overlap using the simulation time step.
        let mut sim = RvoSimulation::new(10.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.5, 10.0));
        let b = sim.add_agent(RvoAgent::new(Vec2::new(0.5, 0.0), 0.5, 10.0));
        sim.step(0.1);
        let d = sim.agent(a).position.distance(sim.agent(b).position);
        assert!(d >= 0.99, "overlap not resolved: {d}");
    }

    #[test]
    fn spatial_hash_prunes_stale_cells() {
        let mut sim = RvoSimulation::with_neighbor_dist(1.0, 1.0);
        let a = sim.add_agent(RvoAgent::new(Vec2::ZERO, 0.5, 10.0));
        sim.set_preferred_velocity(a, Vec2::new(10.0, 0.0));
        for _ in 0..100 {
            sim.step(1.0);
        }
        assert!(
            sim.spatial_hash.cells.len() <= 2,
            "spatial hash grew to {} cells",
            sim.spatial_hash.cells.len()
        );
    }
}
