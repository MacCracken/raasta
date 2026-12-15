//! Heightfield-based navmesh baking from 3D geometry.
//!
//! Provides a Recast-inspired pipeline: voxelize 3D triangles into a
//! heightfield, identify walkable surfaces, and generate a 2D navmesh
//! projected onto the XZ plane.
//!
//! Each triangle is clipped to every cell it overlaps and fills the column
//! over its full height range there, so walls and steep faces block the cells
//! they pass through. A span is walkable when a walkable-slope triangle forms
//! its top, facing up: only a triangle's front face — the side its normal
//! `(v1 − v0) × (v2 − v0)` points to — is walkable, so floors must wind
//! counter-clockwise when viewed from above in a right-handed, Y-up frame (the
//! glTF/OpenGL front-face convention, as in Recast). Ceilings and the
//! undersides of overhangs still block, but are never walked on. The 2D bake keeps one surface per cell — the lowest walkable span —
//! and connects neighboring cells only when their surfaces differ by at most
//! [`HeightfieldConfig::max_climb`].

use hisab::{Vec2, Vec3};
use serde::{Deserialize, Serialize};

use crate::mesh::NavMesh;

#[cfg(feature = "logging")]
use tracing::instrument;

/// A span in a heightfield column — a vertical range that is solid.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HeightSpan {
    /// Bottom of the solid span (voxel units).
    pub min_y: u16,
    /// Top of the solid span (voxel units).
    pub max_y: u16,
    /// Whether the top surface is walkable.
    pub walkable: bool,
}

/// Baking configuration for heightfield navmesh generation.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
pub struct HeightfieldConfig {
    /// Size of each voxel in world units (XZ plane).
    pub cell_size: f32,
    /// Height of each voxel in world units (Y axis).
    pub cell_height: f32,
    /// Maximum slope angle (radians) considered walkable.
    pub max_slope: f32,
    /// Minimum clearance height (world units) above a walkable surface.
    pub agent_height: f32,
    /// Agent radius (world units) for erosion.
    pub agent_radius: f32,
    /// Minimum region area (in cells) to keep — smaller regions are removed.
    pub min_region_area: usize,
    /// Maximum step height (world units) an agent can climb between
    /// neighboring cells. Walkable cells whose surfaces differ by more are not
    /// connected (a box on the floor, a cliff), and erosion treats the step as
    /// an edge. Missing from serialized configs written before 1.1.0, where it
    /// defaults to 0.9.
    #[serde(default = "default_max_climb")]
    pub max_climb: f32,
}

/// Recast's default climb for a 2 m tall, 0.6 m radius agent.
const DEFAULT_MAX_CLIMB: f32 = 0.9;

fn default_max_climb() -> f32 {
    DEFAULT_MAX_CLIMB
}

impl Default for HeightfieldConfig {
    fn default() -> Self {
        Self {
            cell_size: 0.3,
            cell_height: 0.2,
            max_slope: std::f32::consts::FRAC_PI_4, // 45 degrees
            agent_height: 2.0,
            agent_radius: 0.6,
            min_region_area: 8,
            max_climb: DEFAULT_MAX_CLIMB,
        }
    }
}

/// A heightfield — voxelized representation of 3D geometry.
///
/// Each cell in the XZ grid contains a stack of solid spans representing
/// the vertical extent of geometry at that position.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(try_from = "HeightfieldData")]
pub struct Heightfield {
    width: usize,
    depth: usize,
    origin: Vec3,
    cell_size: f32,
    cell_height: f32,
    /// Column-major storage: `spans[z * width + x]` = Vec of spans for that column.
    spans: Vec<Vec<HeightSpan>>,
}

/// Serialized form of [`Heightfield`], validated on load.
#[derive(Deserialize)]
struct HeightfieldData {
    width: usize,
    depth: usize,
    origin: Vec3,
    cell_size: f32,
    cell_height: f32,
    spans: Vec<Vec<HeightSpan>>,
}

impl TryFrom<HeightfieldData> for Heightfield {
    type Error = String;

    fn try_from(d: HeightfieldData) -> Result<Self, Self::Error> {
        let len = d
            .width
            .checked_mul(d.depth)
            .ok_or("heightfield dimensions overflow")?;
        if d.spans.len() != len || len == 0 {
            return Err(format!(
                "heightfield spans do not match {}x{}",
                d.width, d.depth
            ));
        }
        if !valid_cell(d.cell_size) || !valid_cell(d.cell_height) {
            return Err("heightfield cell sizes must be positive and finite".into());
        }
        Ok(Self {
            width: d.width,
            depth: d.depth,
            origin: d.origin,
            cell_size: d.cell_size,
            cell_height: d.cell_height,
            spans: d.spans,
        })
    }
}

/// A usable cell dimension: positive and finite.
#[inline]
fn valid_cell(v: f32) -> bool {
    v > 0.0 && v.is_finite()
}

impl Heightfield {
    /// Create an empty heightfield covering the given world bounds.
    ///
    /// If `cell_size` or `cell_height` is not a positive finite number, or the
    /// grid size overflows, a 1×1 heightfield is returned (baking it yields an
    /// empty navmesh) instead of attempting an enormous allocation.
    #[must_use]
    pub fn new(min: Vec3, max: Vec3, cell_size: f32, cell_height: f32) -> Self {
        let degenerate = || Self {
            width: 1,
            depth: 1,
            origin: min,
            cell_size: if valid_cell(cell_size) {
                cell_size
            } else {
                1.0
            },
            cell_height: if valid_cell(cell_height) {
                cell_height
            } else {
                1.0
            },
            spans: vec![Vec::new()],
        };
        if !valid_cell(cell_size) || !valid_cell(cell_height) {
            return degenerate();
        }
        // Float → usize casts saturate (NaN → 0), so overflow shows up in the
        // multiplication below.
        let width = (((max.x - min.x) / cell_size).ceil() as usize).max(1);
        let depth = (((max.z - min.z) / cell_size).ceil() as usize).max(1);
        let Some(len) = width.checked_mul(depth) else {
            return degenerate();
        };
        Self {
            width,
            depth,
            origin: min,
            cell_size,
            cell_height,
            spans: vec![Vec::new(); len],
        }
    }

    /// Grid width (number of cells along the X axis).
    #[must_use]
    pub fn width(&self) -> usize {
        self.width
    }

    /// Grid depth (number of cells along the Z axis).
    #[must_use]
    pub fn depth(&self) -> usize {
        self.depth
    }

    /// World-space origin (minimum corner).
    #[must_use]
    pub fn origin(&self) -> Vec3 {
        self.origin
    }

    /// Cell size in world units (XZ plane).
    #[must_use]
    pub fn cell_size(&self) -> f32 {
        self.cell_size
    }

    /// Cell height in world units (Y axis).
    #[must_use]
    pub fn cell_height(&self) -> f32 {
        self.cell_height
    }

    /// Get spans at grid position.
    #[must_use]
    pub fn spans_at(&self, x: usize, z: usize) -> &[HeightSpan] {
        if x < self.width && z < self.depth {
            &self.spans[z * self.width + x]
        } else {
            &[]
        }
    }

    /// Rasterize a single triangle into the heightfield.
    ///
    /// The triangle is clipped to each cell it overlaps in XZ, and the cell's
    /// column gets a solid span covering the triangle's full height range
    /// within that cell. Vertical and steep triangles (walls) therefore fill
    /// the columns they pass through. Triangles with zero area or non-finite
    /// vertices are ignored, as are parts below the heightfield origin.
    pub fn rasterize_triangle(&mut self, v0: Vec3, v1: Vec3, v2: Vec3) {
        let grid = self.grid();
        let spans = &mut self.spans;
        for_each_cell_span(&grid, [v0, v1, v2], |x, z, min_y, max_y| {
            add_span(&mut spans[z * grid.width + x], min_y, max_y);
        });
    }

    /// Geometry needed to map world space onto cells and voxels.
    fn grid(&self) -> GridGeom {
        GridGeom {
            origin: self.origin,
            cell_size: self.cell_size,
            cell_height: self.cell_height,
            width: self.width,
            depth: self.depth,
        }
    }

    /// Rasterize multiple triangles (vertex triplets).
    #[cfg_attr(feature = "logging", instrument(skip(self, triangles)))]
    pub fn rasterize_triangles(&mut self, triangles: &[[Vec3; 3]]) {
        for tri in triangles {
            self.rasterize_triangle(tri[0], tri[1], tri[2]);
        }
    }

    /// Rasterize from indexed vertex/index buffers.
    #[cfg_attr(feature = "logging", instrument(skip(self, vertices, indices)))]
    pub fn rasterize_indexed(&mut self, vertices: &[Vec3], indices: &[u32]) {
        let (triangles, _remainder) = indices.as_chunks::<3>();
        for &[i0, i1, i2] in triangles {
            let (i0, i1, i2) = (i0 as usize, i1 as usize, i2 as usize);
            if i0 < vertices.len() && i1 < vertices.len() && i2 < vertices.len() {
                self.rasterize_triangle(vertices[i0], vertices[i1], vertices[i2]);
            }
        }
    }

    /// Add a span to a column, merging with existing spans if they overlap.
    #[cfg(test)]
    fn add_span(&mut self, x: usize, z: usize, min_y: u16, max_y: u16) {
        add_span(&mut self.spans[z * self.width + x], min_y, max_y);
    }

    /// Mark walkable surfaces based on slope angle.
    ///
    /// A span's top surface is walkable if the triangle normal at that
    /// point has a Y component >= cos(max\_slope).
    pub fn mark_walkable(&mut self, _max_slope: f32) {
        // Simple approach: all top surfaces of spans are potentially walkable.
        // (Real Recast checks triangle normals; we approximate by marking all.
        // Use `mark_walkable_from_triangles` for slope-filtered walkability.)
        for col in &mut self.spans {
            // Sort spans by min_y
            col.sort_by_key(|s| s.min_y);
            for span in col.iter_mut() {
                span.walkable = true;
            }
        }
    }

    /// Mark walkable surfaces using triangle normals for slope filtering.
    ///
    /// A span becomes walkable when an upward-facing triangle no steeper than
    /// `max_slope` reaches its top (within one voxel) in that cell. A floor
    /// cell that a wall passes through has the wall as its top, so it stays
    /// unwalkable; pass the same triangles that were rasterized.
    ///
    /// A triangle faces up when its normal `(v1 − v0) × (v2 − v0)` has a
    /// positive Y component: counter-clockwise when viewed from above in a
    /// right-handed, Y-up frame (glTF/OpenGL front faces, as in Recast).
    /// Downward-facing triangles — ceilings, the undersides of overhangs, or
    /// floors with reversed winding — are never walkable. With the `logging`
    /// feature, a warning is emitted when every walkable-slope triangle faces
    /// down, which usually means the input's winding is reversed.
    #[cfg_attr(feature = "logging", instrument(skip(self, triangles)))]
    pub fn mark_walkable_from_triangles(&mut self, triangles: &[[Vec3; 3]], max_slope: f32) {
        let min_ny = max_slope.cos();

        // First, reset all to non-walkable
        for col in &mut self.spans {
            for span in col.iter_mut() {
                span.walkable = false;
            }
        }

        let grid = self.grid();
        let spans = &mut self.spans;
        #[cfg(feature = "logging")]
        let (mut facing_up, mut facing_down) = (0usize, 0usize);
        for tri in triangles {
            let normal = (tri[1] - tri[0]).cross(tri[2] - tri[0]);
            let len = normal.length();
            if len < f32::EPSILON {
                continue;
            }
            let ny = normal.y / len;
            if ny < min_ny {
                // Too steep, or facing down.
                #[cfg(feature = "logging")]
                if -ny >= min_ny {
                    facing_down += 1;
                }
                continue;
            }
            #[cfg(feature = "logging")]
            {
                facing_up += 1;
            }
            for_each_cell_span(&grid, *tri, |x, z, _, top| {
                let col = &mut spans[z * grid.width + x];
                if let Some(span) = col
                    .iter_mut()
                    .find(|s| s.min_y <= top && top <= s.max_y)
                    .filter(|s| top.saturating_add(WALKABLE_TOP_TOLERANCE) >= s.max_y)
                {
                    span.walkable = true;
                }
            });
        }
        #[cfg(feature = "logging")]
        if facing_up == 0 && facing_down > 0 {
            tracing::warn!(
                facing_down,
                "no upward-facing walkable triangles but {facing_down} face down; \
                 is the winding reversed? (v1 - v0) x (v2 - v0) must point up"
            );
        }
    }

    /// Filter walkable spans by agent clearance height.
    ///
    /// A walkable span needs at least `agent_height` world units of
    /// empty space above it to the next span.
    pub fn filter_clearance(&mut self, agent_height: f32) {
        let clearance_voxels = (agent_height / self.cell_height).ceil() as u16;

        for col in &mut self.spans {
            col.sort_by_key(|s| s.min_y);
            let len = col.len();
            for i in 0..len {
                if !col[i].walkable {
                    continue;
                }
                // Check clearance to next span above
                if i + 1 < len {
                    let gap = col[i + 1].min_y.saturating_sub(col[i].max_y);
                    if gap < clearance_voxels {
                        col[i].walkable = false;
                    }
                }
                // Top span always has infinite clearance (stays walkable)
            }
        }
    }

    /// Erode walkable areas by agent radius.
    ///
    /// Marks walkable cells as unwalkable if any cell within `agent_radius`
    /// (or the grid edge) is not walkable. Surface heights are ignored; use
    /// [`erode_walkable_climb`](Self::erode_walkable_climb) to also keep clear
    /// of steps and drops the agent cannot climb.
    pub fn erode_walkable(&mut self, agent_radius: f32) {
        self.erode_walkable_climb(agent_radius, f32::INFINITY);
    }

    /// Erode walkable areas by agent radius, treating unclimbable steps as
    /// edges.
    ///
    /// A walkable cell is cleared if a cell within `agent_radius` is off the
    /// grid, not walkable, or cannot be reached from it without leaving the
    /// radius or climbing more than `max_climb` between neighbors — the floor
    /// beside a box, the top of a box, the edge of a cliff. Each cell's
    /// surface is its lowest walkable span, as in the 2D bake.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn erode_walkable_climb(&mut self, agent_radius: f32, max_climb: f32) {
        let radius = (agent_radius / self.cell_size).ceil();
        if radius.is_nan() || radius < 1.0 {
            return;
        }
        // Past half the grid every cell's disk leaves the grid, so a larger
        // radius changes nothing; clamp it to keep the window small.
        let r = (radius as usize).min(self.width.max(self.depth) / 2 + 1) as i64;
        let climb = climb_voxels(max_climb, self.cell_height);
        let surfaces = self.surfaces();

        // Disk offsets and their index in the (2r+1)² window.
        let side = 2 * r + 1;
        let disk: Vec<(i64, i64)> = (-r..=r)
            .flat_map(|dz| (-r..=r).map(move |dx| (dx, dz)))
            .filter(|&(dx, dz)| dx * dx + dz * dz <= r * r)
            .collect();
        let (w, d) = (self.width as i64, self.depth as i64);
        let mut stamp = vec![0u32; (side * side) as usize];
        let mut generation = 0u32;
        let mut stack: Vec<(i64, i64)> = Vec::new();

        let mut erode = vec![false; surfaces.len()];
        for z in 0..d {
            for x in 0..w {
                let Some(here) = surfaces[(z * w + x) as usize] else {
                    continue;
                };
                // The disk always reaches ±r along both axes.
                if x < r || z < r || x + r >= w || z + r >= d {
                    erode[(z * w + x) as usize] = true;
                    continue;
                }
                let (mut lo, mut hi, mut open) = (here, here, true);
                for &(dx, dz) in &disk {
                    match surfaces[((z + dz) * w + x + dx) as usize] {
                        Some(h) => (lo, hi) = (lo.min(h), hi.max(h)),
                        None => {
                            open = false;
                            break;
                        }
                    }
                }
                // Everything within one climb of everything else: all reachable.
                if open && hi - lo > climb {
                    open = reach_whole_disk(
                        &surfaces,
                        self.width,
                        (x, z),
                        r,
                        climb,
                        disk.len(),
                        &mut stamp,
                        &mut generation,
                        &mut stack,
                    );
                }
                erode[(z * w + x) as usize] = !open;
            }
        }

        for (col, &cut) in self.spans.iter_mut().zip(&erode) {
            if cut {
                for span in col.iter_mut() {
                    span.walkable = false;
                }
            }
        }
    }

    /// Per-column surface for 2D baking: the top of the lowest walkable span.
    fn surfaces(&self) -> Vec<Option<u16>> {
        self.spans.iter().map(|col| surface(col)).collect()
    }
}

/// Flood-fill the radius-`r` disk around `center` over climbable neighbor
/// steps; `true` if every disk cell is reached. All disk cells are walkable
/// and on the grid (checked by the caller).
#[allow(clippy::too_many_arguments)]
fn reach_whole_disk(
    surfaces: &[Option<u16>],
    width: usize,
    center: (i64, i64),
    r: i64,
    climb: u16,
    disk_len: usize,
    stamp: &mut [u32],
    generation: &mut u32,
    stack: &mut Vec<(i64, i64)>,
) -> bool {
    *generation = generation.wrapping_add(1);
    if *generation == 0 {
        stamp.fill(0);
        *generation = 1;
    }
    let side = 2 * r + 1;
    let height = |dx: i64, dz: i64| {
        surfaces[((center.1 + dz) * width as i64 + center.0 + dx) as usize].unwrap_or(u16::MAX)
    };
    stack.clear();
    stack.push((0, 0));
    stamp[(r * side + r) as usize] = *generation;
    let mut reached = 1;
    while let Some((dx, dz)) = stack.pop() {
        let h = height(dx, dz);
        for (nx, nz) in [(dx + 1, dz), (dx - 1, dz), (dx, dz + 1), (dx, dz - 1)] {
            if nx * nx + nz * nz > r * r {
                continue;
            }
            let slot = ((nz + r) * side + nx + r) as usize;
            if stamp[slot] == *generation || height(nx, nz).abs_diff(h) > climb {
                continue;
            }
            stamp[slot] = *generation;
            reached += 1;
            stack.push((nx, nz));
        }
    }
    reached == disk_len
}

// ---------------------------------------------------------------------------
// Navmesh generation from heightfield
// ---------------------------------------------------------------------------

/// Bake a 2D NavMesh from a heightfield.
///
/// Each cell's surface is its lowest walkable span. Neighboring cells are
/// connected when their surfaces differ by at most `config.max_climb`;
/// connected cells are flood-filled into regions (regions smaller than
/// `config.min_region_area` cells are dropped), and each region is decomposed
/// into convex polygons on the XZ plane (navmesh `x` = world X, `y` = world Z).
/// Polygons tile the walkable cells exactly, so holes and concave outlines are
/// preserved, and polygons are linked only across climbable edges.
///
/// This is the main entry point for heightfield-based navmesh generation.
#[cfg_attr(feature = "logging", instrument(skip(hf)))]
#[must_use]
pub fn bake_from_heightfield(hf: &Heightfield, config: &HeightfieldConfig) -> NavMesh {
    let climb = climb_voxels(config.max_climb, hf.cell_height);
    let surfaces = hf.surfaces();
    let regions = build_regions(&surfaces, hf.width, hf.depth, climb, config.min_region_area);
    crate::region_mesh::mesh_from_cells(
        &regions,
        hf.width,
        hf.depth,
        Vec2::new(hf.origin.x, hf.origin.z),
        hf.cell_size,
        |a, b| climbable(surfaces[a], surfaces[b], climb),
    )
}

/// Full pipeline: rasterize triangles and bake a navmesh.
///
/// Walkable floors must face up — see
/// [`Heightfield::mark_walkable_from_triangles`] for the winding convention.
///
/// Convenience function that runs the complete pipeline:
/// rasterize -> mark walkable -> filter clearance -> erode (climb-aware) ->
/// bake.
#[cfg_attr(feature = "logging", instrument(skip(triangles)))]
#[must_use]
pub fn bake_navmesh_from_geometry(triangles: &[[Vec3; 3]], config: &HeightfieldConfig) -> NavMesh {
    if triangles.is_empty() {
        return NavMesh::new();
    }

    // Compute bounds
    let mut min = Vec3::new(f32::INFINITY, f32::INFINITY, f32::INFINITY);
    let mut max = Vec3::new(f32::NEG_INFINITY, f32::NEG_INFINITY, f32::NEG_INFINITY);
    for tri in triangles {
        for v in tri {
            min.x = min.x.min(v.x);
            min.y = min.y.min(v.y);
            min.z = min.z.min(v.z);
            max.x = max.x.max(v.x);
            max.y = max.y.max(v.y);
            max.z = max.z.max(v.z);
        }
    }

    // Expand bounds slightly
    min.x -= config.cell_size;
    min.y -= config.cell_height;
    min.z -= config.cell_size;
    max.x += config.cell_size;
    max.y += config.cell_height;
    max.z += config.cell_size;

    if !valid_cell(config.cell_size) || !valid_cell(config.cell_height) {
        return NavMesh::new();
    }
    let mut hf = Heightfield::new(min, max, config.cell_size, config.cell_height);
    hf.rasterize_triangles(triangles);
    hf.mark_walkable_from_triangles(triangles, config.max_slope);
    hf.filter_clearance(config.agent_height);
    hf.erode_walkable_climb(config.agent_radius, config.max_climb);

    bake_from_heightfield(&hf, config)
}

// ---------------------------------------------------------------------------
// Internal helpers
// ---------------------------------------------------------------------------

/// A triangle's top may sit this many voxels below its span's top and still
/// make the span walkable (absorbs rounding where triangles meet).
const WALKABLE_TOP_TOLERANCE: u16 = 1;

/// Vertices within this distance (in cells, or voxels for height) of a cell
/// or voxel boundary are treated as lying on it, so float noise does not
/// create sliver spans in the next cell or a one-voxel step between cells.
const CLIP_EPS: f64 = 1e-4;

/// Max vertices of a triangle clipped by four half-planes (3 + 4).
const MAX_CLIP: usize = 7;

/// World-to-grid mapping of a heightfield.
struct GridGeom {
    origin: Vec3,
    cell_size: f32,
    cell_height: f32,
    width: usize,
    depth: usize,
}

/// Small fixed-capacity polygon in grid space: `[x cells, y voxels, z cells]`.
#[derive(Clone, Copy)]
struct ClipPoly {
    v: [[f64; 3]; MAX_CLIP],
    n: usize,
}

impl ClipPoly {
    const EMPTY: Self = Self {
        v: [[0.0; 3]; MAX_CLIP],
        n: 0,
    };

    #[inline]
    fn push(&mut self, p: [f64; 3]) {
        // A convex polygon gains at most one vertex per clip, so this never
        // overflows; drop rather than panic if float noise ever disagrees.
        if self.n < MAX_CLIP {
            self.v[self.n] = p;
            self.n += 1;
        }
    }

    /// Keep the part with `sign * (p[axis] - bound) >= 0` (Sutherland–Hodgman).
    fn clip(&self, axis: usize, bound: f64, sign: f64) -> Self {
        let mut out = Self::EMPTY;
        let side = |p: &[f64; 3]| {
            let d = sign * (p[axis] - bound);
            if d.abs() <= CLIP_EPS { 0.0 } else { d }
        };
        for i in 0..self.n {
            let a = self.v[(i + self.n - 1) % self.n];
            let b = self.v[i];
            let (da, db) = (side(&a), side(&b));
            if (da > 0.0 && db < 0.0) || (da < 0.0 && db > 0.0) {
                let t = da / (da - db);
                out.push([
                    a[0] + (b[0] - a[0]) * t,
                    a[1] + (b[1] - a[1]) * t,
                    a[2] + (b[2] - a[2]) * t,
                ]);
            }
            if db >= 0.0 {
                out.push(b);
            }
        }
        out
    }

    /// Clip to the slab `[lo, lo + 1]` along `axis`.
    #[inline]
    fn slab(&self, axis: usize, lo: f64) -> Self {
        self.clip(axis, lo, 1.0).clip(axis, lo + 1.0, -1.0)
    }

    /// Min and max of one coordinate.
    #[inline]
    fn range(&self, axis: usize) -> (f64, f64) {
        self.v[..self.n]
            .iter()
            .fold((f64::INFINITY, f64::NEG_INFINITY), |(lo, hi), p| {
                (lo.min(p[axis]), hi.max(p[axis]))
            })
    }

    /// For a polygon already clipped to the row `[z, z + 1]`: the x-interval
    /// it covers over the row's whole height, if it spans the row. A convex
    /// polygon's left/right boundaries are extreme at the row's edges, so the
    /// interval is the overlap of its cross-sections there.
    fn full_x(&self, z: f64) -> Option<(f64, f64)> {
        let (lo, hi) = self.range(2);
        if lo > z + CLIP_EPS || hi < z + 1.0 - CLIP_EPS {
            return None;
        }
        let mut edges = [(f64::INFINITY, f64::NEG_INFINITY); 2];
        for p in &self.v[..self.n] {
            for (edge, line) in edges.iter_mut().zip([z, z + 1.0]) {
                if (p[2] - line).abs() <= CLIP_EPS {
                    *edge = (edge.0.min(p[0]), edge.1.max(p[0]));
                }
            }
        }
        let (l, r) = (edges[0].0.max(edges[1].0), edges[0].1.min(edges[1].1));
        (l < r).then_some((l, r))
    }
}

/// Height of a triangle's plane in grid space, `y = y0 + bx·(x − x0) + bz·(z − z0)`.
/// Fully covered cells take their height range from it instead of clipping.
#[derive(Clone, Copy)]
struct Plane {
    origin: [f64; 3],
    bx: f64,
    bz: f64,
}

impl Plane {
    /// Steepest gradient (voxels per cell) the shortcut is used for; float
    /// noise in deciding coverage then moves heights by well under a voxel.
    const MAX_GRADIENT: f64 = 64.0;

    fn of(p: &[[f64; 3]; 3]) -> Option<Self> {
        let u = [p[1][0] - p[0][0], p[1][1] - p[0][1], p[1][2] - p[0][2]];
        let w = [p[2][0] - p[0][0], p[2][1] - p[0][1], p[2][2] - p[0][2]];
        let nx = u[1] * w[2] - u[2] * w[1];
        let ny = u[2] * w[0] - u[0] * w[2];
        let nz = u[0] * w[1] - u[1] * w[0];
        if ny.abs() < 1e-9 {
            return None; // (near) vertical
        }
        let (bx, bz) = (-nx / ny, -nz / ny);
        (bx.abs() <= Self::MAX_GRADIENT && bz.abs() <= Self::MAX_GRADIENT).then_some(Self {
            origin: p[0],
            bx,
            bz,
        })
    }

    /// Height range over the cell `[x, x + 1] × [z, z + 1]` (extremes of a
    /// plane over a rectangle are at its corners).
    #[inline]
    fn cell_range(&self, x: f64, z: f64) -> (f64, f64) {
        let o = self.origin;
        let y = o[1] + self.bx * (x - o[0]) + self.bz * (z - o[2]);
        (
            y + self.bx.min(0.0) + self.bz.min(0.0),
            y + self.bx.max(0.0) + self.bz.max(0.0),
        )
    }
}

/// Inclusive range of cells along one axis that `[lo, hi]` may touch, clamped
/// to `0..len`; `None` if it misses the grid.
#[inline]
fn cell_range(lo: f64, hi: f64, len: usize) -> Option<(usize, usize)> {
    let first = (lo - CLIP_EPS).floor().max(0.0);
    let last = (hi + CLIP_EPS).floor().min(len as f64 - 1.0);
    // NaN fails both comparisons.
    (first <= last).then_some((first as usize, last as usize))
}

/// Call `f(x, z, min_y, max_y)` for every cell the triangle overlaps, with the
/// voxel span covering the triangle's height range inside that cell.
///
/// Touching a cell only along an edge or at a vertex does not count (the
/// clipped polygon has fewer than three vertices), but a vertical triangle
/// inside a column does, so walls rasterize.
#[inline]
fn for_each_cell_span(grid: &GridGeom, tri: [Vec3; 3], f: impl FnMut(usize, usize, u16, u16)) {
    cell_spans(grid, tri, true, f);
}

/// [`for_each_cell_span`], optionally without the plane shortcut for fully
/// covered cells (`use_plane = false` clips every cell; tests compare both).
fn cell_spans(
    grid: &GridGeom,
    tri: [Vec3; 3],
    use_plane: bool,
    mut f: impl FnMut(usize, usize, u16, u16),
) {
    if !tri.iter().all(|v| v.is_finite())
        || (tri[1] - tri[0]).cross(tri[2] - tri[0]).length() < f32::EPSILON
    {
        return;
    }
    let (cs, ch) = (f64::from(grid.cell_size), f64::from(grid.cell_height));
    let o = grid.origin;
    let mut poly = ClipPoly::EMPTY;
    for v in tri {
        poly.push([
            (f64::from(v.x) - f64::from(o.x)) / cs,
            (f64::from(v.y) - f64::from(o.y)) / ch,
            (f64::from(v.z) - f64::from(o.z)) / cs,
        ]);
    }

    let plane = if use_plane {
        Plane::of(&[poly.v[0], poly.v[1], poly.v[2]])
    } else {
        None
    };

    let (z_lo, z_hi) = poly.range(2);
    let Some((z0, z1)) = cell_range(z_lo, z_hi, grid.depth) else {
        return;
    };
    for z in z0..=z1 {
        let row = poly.slab(2, z as f64);
        if row.n < 3 {
            continue;
        }
        let (x_lo, x_hi) = row.range(0);
        let Some((x0, x1)) = cell_range(x_lo, x_hi, grid.width) else {
            continue;
        };
        let full = plane.and_then(|_| row.full_x(z as f64));
        for x in x0..=x1 {
            let (y_lo, y_hi) = match (plane, full) {
                (Some(p), Some((l, r))) if l <= x as f64 && x as f64 + 1.0 <= r => {
                    p.cell_range(x as f64, z as f64)
                }
                _ => {
                    let cell = row.slab(0, x as f64);
                    if cell.n < 3 {
                        continue;
                    }
                    cell.range(1)
                }
            };
            if y_hi < 0.0 {
                continue; // below the heightfield
            }
            // Snap like the cell edges, so a surface exactly on a voxel
            // boundary lands in the same voxel whatever the float noise.
            let top = f64::from(u16::MAX);
            let min_y = (y_lo + CLIP_EPS).floor().clamp(0.0, top - 1.0) as u16;
            let max_y = ((y_hi - CLIP_EPS).ceil().min(top) as u16).max(min_y + 1);
            f(x, z, min_y, max_y);
        }
    }
}

/// Add a span to a column, merging with spans it overlaps or touches.
fn add_span(spans: &mut Vec<HeightSpan>, min_y: u16, max_y: u16) {
    let mut new_min = min_y;
    let mut new_max = max_y;
    let mut i = 0;
    while i < spans.len() {
        if spans[i].min_y <= new_max.saturating_add(1)
            && spans[i].max_y >= new_min.saturating_sub(1)
        {
            new_min = new_min.min(spans[i].min_y);
            new_max = new_max.max(spans[i].max_y);
            spans.swap_remove(i);
        } else {
            i += 1;
        }
    }
    spans.push(HeightSpan {
        min_y: new_min,
        max_y: new_max,
        walkable: false,
    });
}

/// Top of the lowest walkable span: the surface the 2D bake uses.
#[inline]
fn surface(col: &[HeightSpan]) -> Option<u16> {
    col.iter().filter(|s| s.walkable).map(|s| s.max_y).min()
}

/// `max_climb` in whole voxels (rounded down, as in Recast; negative or NaN
/// means no climbing, infinity means any step).
fn climb_voxels(max_climb: f32, cell_height: f32) -> u16 {
    let v = f64::from(max_climb) / f64::from(cell_height);
    if v.is_nan() || v < 0.0 {
        0
    } else {
        // Tolerance so an exact multiple (0.4 / 0.2) is not rounded down.
        (v + 1e-4).floor().min(f64::from(u16::MAX)) as u16
    }
}

/// Two neighboring surfaces are connected if both exist and the step between
/// them is climbable.
#[inline]
fn climbable(a: Option<u16>, b: Option<u16>, climb: u16) -> bool {
    matches!((a, b), (Some(a), Some(b)) if a.abs_diff(b) <= climb)
}

/// Flood-fill climbable neighbor surfaces into regions. Returns a grid of
/// region ids (`0` = not walkable or in a region under `min_area` cells).
fn build_regions(
    surfaces: &[Option<u16>],
    width: usize,
    depth: usize,
    climb: u16,
    min_area: usize,
) -> Vec<u32> {
    // Cells of a dropped region keep this until the end, so they are not
    // flood-filled again from every remaining cell.
    const DROPPED: u32 = u32::MAX;
    let mut region_ids = vec![0u32; surfaces.len()];
    let mut current_region = 1u32;
    let mut stack = Vec::new();
    let mut members = Vec::new();

    for start in 0..surfaces.len() {
        if region_ids[start] != 0 || surfaces[start].is_none() {
            continue;
        }
        stack.clear();
        members.clear();
        stack.push(start);
        region_ids[start] = current_region;
        while let Some(i) = stack.pop() {
            members.push(i);
            let (x, z) = (i % width, i / width);
            let neighbors = [
                (x > 0).then(|| i - 1),
                (x + 1 < width).then_some(i + 1),
                (z > 0).then(|| i - width),
                (z + 1 < depth).then_some(i + width),
            ];
            for n in neighbors.into_iter().flatten() {
                if region_ids[n] == 0 && climbable(surfaces[i], surfaces[n], climb) {
                    region_ids[n] = current_region;
                    stack.push(n);
                }
            }
        }
        if members.len() < min_area {
            for &i in &members {
                region_ids[i] = DROPPED;
            }
        } else {
            current_region += 1;
        }
    }
    for id in &mut region_ids {
        if *id == DROPPED {
            *id = 0;
        }
    }
    region_ids
}

#[cfg(test)]
mod tests {
    use super::*;

    fn flat_floor_triangles() -> Vec<[Vec3; 3]> {
        // Two triangles forming a 10x10 flat floor at y=0
        vec![
            [
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(10.0, 0.0, 10.0),
                Vec3::new(10.0, 0.0, 0.0),
            ],
            [
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 10.0),
                Vec3::new(10.0, 0.0, 10.0),
            ],
        ]
    }

    #[test]
    fn heightfield_new() {
        let hf = Heightfield::new(Vec3::ZERO, Vec3::new(10.0, 5.0, 10.0), 1.0, 0.5);
        assert_eq!(hf.width(), 10);
        assert_eq!(hf.depth(), 10);
    }

    #[test]
    fn heightfield_rasterize_flat() {
        let tris = flat_floor_triangles();
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(11.0, 1.0, 11.0),
            1.0,
            0.5,
        );
        hf.rasterize_triangles(&tris);
        // Center cells should have spans
        let spans = hf.spans_at(5, 5);
        assert!(!spans.is_empty());
    }

    #[test]
    fn heightfield_mark_walkable() {
        let tris = flat_floor_triangles();
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(11.0, 1.0, 11.0),
            1.0,
            0.5,
        );
        hf.rasterize_triangles(&tris);
        hf.mark_walkable(std::f32::consts::FRAC_PI_4);
        // All spans should be walkable (flat floor)
        let spans = hf.spans_at(5, 5);
        assert!(spans.iter().any(|s| s.walkable));
    }

    #[test]
    fn heightfield_filter_clearance() {
        let mut hf = Heightfield::new(Vec3::ZERO, Vec3::new(5.0, 10.0, 5.0), 1.0, 0.5);
        // Add two spans close together (no clearance)
        hf.add_span(2, 2, 0, 1);
        hf.add_span(2, 2, 3, 4); // Only 1 voxel gap
        hf.spans[2 * hf.width + 2].sort_by_key(|s| s.min_y);
        hf.spans[2 * hf.width + 2][0].walkable = true;
        hf.spans[2 * hf.width + 2][1].walkable = true;

        hf.filter_clearance(2.0); // Need 4 voxels clearance at 0.5 cell_height
        let spans = hf.spans_at(2, 2);
        // Bottom span should no longer be walkable (gap too small)
        assert!(!spans[0].walkable);
        // Top span stays walkable (infinite clearance above)
        assert!(spans[1].walkable);
    }

    #[test]
    fn bake_full_pipeline() {
        let tris = flat_floor_triangles();
        let config = HeightfieldConfig {
            cell_size: 1.0,
            cell_height: 0.5,
            max_slope: std::f32::consts::FRAC_PI_4,
            agent_height: 2.0,
            agent_radius: 0.0, // No erosion for simple test
            min_region_area: 1,
            max_climb: 0.9,
        };
        let mesh = bake_navmesh_from_geometry(&tris, &config);
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn bake_empty_triangles() {
        let config = HeightfieldConfig::default();
        let mesh = bake_navmesh_from_geometry(&[], &config);
        assert_eq!(mesh.poly_count(), 0);
    }

    #[test]
    fn bake_produces_pathable_mesh() {
        let tris = flat_floor_triangles();
        let config = HeightfieldConfig {
            cell_size: 0.5,
            cell_height: 0.2,
            max_slope: std::f32::consts::FRAC_PI_4,
            agent_height: 2.0,
            agent_radius: 0.0,
            min_region_area: 1,
            max_climb: 0.9,
        };
        let mesh = bake_navmesh_from_geometry(&tris, &config);
        // Should produce a non-empty mesh from the floor geometry
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn heightfield_rasterize_indexed() {
        let verts = vec![
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 10.0),
            Vec3::new(10.0, 0.0, 0.0),
            Vec3::new(0.0, 0.0, 10.0),
        ];
        let indices = vec![0, 1, 2, 0, 2, 3];
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(11.0, 1.0, 11.0),
            1.0,
            0.5,
        );
        hf.rasterize_indexed(&verts, &indices);
        assert!(!hf.spans_at(5, 5).is_empty());
    }

    #[test]
    fn heightfield_config_default() {
        let config = HeightfieldConfig::default();
        assert!(config.cell_size > 0.0);
        assert!(config.agent_height > 0.0);
    }

    #[test]
    fn heightfield_serde_roundtrip() {
        let hf = Heightfield::new(Vec3::ZERO, Vec3::new(5.0, 5.0, 5.0), 1.0, 0.5);
        let json = serde_json::to_string(&hf).expect("serialize heightfield");
        let deserialized: Heightfield =
            serde_json::from_str(&json).expect("deserialize heightfield");
        assert_eq!(deserialized.width(), hf.width());
    }

    #[test]
    fn heightfield_config_serde_roundtrip() {
        let config = HeightfieldConfig::default();
        let json = serde_json::to_string(&config).expect("serialize config");
        let deserialized: HeightfieldConfig =
            serde_json::from_str(&json).expect("deserialize config");
        assert!((deserialized.cell_size - config.cell_size).abs() < f32::EPSILON);
    }

    #[test]
    fn steep_slope_not_walkable() {
        // Nearly vertical triangle
        let tris = vec![[
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(0.0, 10.0, 0.0),
            Vec3::new(0.0, 10.0, 10.0),
        ]];
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(1.0, 11.0, 11.0),
            1.0,
            0.5,
        );
        hf.rasterize_triangles(&tris);
        hf.mark_walkable_from_triangles(&tris, std::f32::consts::FRAC_PI_4);
        // Vertical triangle should not be walkable
        for z in 0..hf.depth() {
            for x in 0..hf.width() {
                for span in hf.spans_at(x, z) {
                    assert!(!span.walkable, "Vertical surface should not be walkable");
                }
            }
        }
    }

    #[test]
    fn heightfield_degenerate_triangle() {
        // Zero-area triangle (collinear points)
        let tris = vec![[
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(5.0, 0.0, 0.0),
            Vec3::new(10.0, 0.0, 0.0), // collinear
        ]];
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(11.0, 1.0, 1.0),
            1.0,
            0.5,
        );
        hf.rasterize_triangles(&tris); // Should not panic
    }

    #[test]
    fn heightfield_single_triangle() {
        let tris = vec![[
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.5, 0.0, 5.0),
            Vec3::new(5.0, 0.0, 0.0),
        ]];
        let config = HeightfieldConfig {
            cell_size: 1.0,
            cell_height: 0.5,
            agent_height: 2.0,
            agent_radius: 0.0,
            min_region_area: 1,
            ..HeightfieldConfig::default()
        };
        let mesh = bake_navmesh_from_geometry(&tris, &config);
        // Should produce at least one polygon
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn heightfield_cell_size_clamped() {
        // cell_size = 0 should be clamped to EPSILON; use a tiny bounding box
        // so the resulting grid is small
        let hf = Heightfield::new(Vec3::ZERO, Vec3::new(0.001, 0.001, 0.001), 0.0, 0.0);
        // Should not panic, dimensions should be positive
        assert!(hf.width() > 0);
        assert!(hf.depth() > 0);
    }

    #[test]
    fn heightfield_overlapping_triangles() {
        // Two triangles covering the same area
        let tris = vec![
            [
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(10.0, 0.0, 10.0),
                Vec3::new(10.0, 0.0, 0.0),
            ],
            [
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 10.0),
                Vec3::new(10.0, 0.0, 10.0),
            ],
        ];
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(11.0, 1.0, 11.0),
            1.0,
            0.5,
        );
        hf.rasterize_triangles(&tris);
        // Should handle overlapping spans by merging
        let spans = hf.spans_at(5, 5);
        assert!(!spans.is_empty());
    }

    // ---- 1.1.0 audit regressions -------------------------------------------

    #[test]
    fn mark_walkable_marks_the_triangle_span_not_the_last() {
        // Regression: `col.last_mut()` marked whichever span add_span touched
        // last, so a steep triangle rasterized after the floor stole the flag.
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(3.0, 10.0, 3.0),
            1.0,
            0.5,
        );
        let floor = [
            [
                Vec3::new(0.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 2.0),
                Vec3::new(2.0, 0.0, 0.0),
            ],
            [
                Vec3::new(2.0, 0.0, 0.0),
                Vec3::new(0.0, 0.0, 2.0),
                Vec3::new(2.0, 0.0, 2.0),
            ],
        ];
        let steep = [
            Vec3::new(0.0, 4.0, 0.0),
            Vec3::new(2.0, 4.0, 0.0),
            Vec3::new(0.0, 8.0, 2.0),
        ];
        hf.rasterize_triangles(&floor);
        hf.rasterize_triangle(steep[0], steep[1], steep[2]);
        // Re-touch the floor span last so it is no longer `last()`.
        let mut all = floor.to_vec();
        all.push(steep);
        hf.mark_walkable_from_triangles(&all, std::f32::consts::FRAC_PI_4);
        let col = hf.spans_at(1, 1);
        assert!(col.len() >= 2, "{col:?}");
        let floor_span = col.iter().min_by_key(|s| s.min_y).unwrap();
        let high_span = col.iter().max_by_key(|s| s.min_y).unwrap();
        assert!(floor_span.walkable, "{col:?}");
        assert!(!high_span.walkable, "{col:?}");
    }

    #[test]
    fn zero_cell_size_does_not_allocate_huge_grid() {
        let hf = Heightfield::new(Vec3::ZERO, Vec3::new(10.0, 1.0, 10.0), 0.0, 0.0);
        assert_eq!((hf.width(), hf.depth()), (1, 1));
        let hf = Heightfield::new(Vec3::ZERO, Vec3::new(10.0, 1.0, 10.0), f32::NAN, 0.2);
        assert_eq!((hf.width(), hf.depth()), (1, 1));
        let config = HeightfieldConfig {
            cell_size: 0.0,
            ..HeightfieldConfig::default()
        };
        let tris = [[
            Vec3::ZERO,
            Vec3::new(0.0, 0.0, 10.0),
            Vec3::new(10.0, 0.0, 0.0),
        ]];
        assert_eq!(bake_navmesh_from_geometry(&tris, &config).poly_count(), 0);
    }

    #[test]
    fn deserialize_validates_span_grid() {
        let hf = Heightfield::new(Vec3::ZERO, Vec3::new(4.0, 1.0, 4.0), 1.0, 0.5);
        let mut json: serde_json::Value = serde_json::to_value(&hf).unwrap();
        json["spans"] = serde_json::json!([]);
        assert!(serde_json::from_value::<Heightfield>(json).is_err());
        let back: Heightfield = serde_json::from_str(&serde_json::to_string(&hf).unwrap()).unwrap();
        assert_eq!(back.width(), 4);
    }

    fn quad_tris(x0: f32, z0: f32, x1: f32, z1: f32) -> [[Vec3; 3]; 2] {
        [
            [
                Vec3::new(x0, 0.0, z0),
                Vec3::new(x0, 0.0, z1),
                Vec3::new(x1, 0.0, z0),
            ],
            [
                Vec3::new(x1, 0.0, z0),
                Vec3::new(x0, 0.0, z1),
                Vec3::new(x1, 0.0, z1),
            ],
        ]
    }

    fn exact_config() -> HeightfieldConfig {
        HeightfieldConfig {
            cell_size: 1.0,
            cell_height: 0.2,
            max_slope: std::f32::consts::FRAC_PI_4,
            agent_height: 1.0,
            agent_radius: 0.0,
            min_region_area: 1,
            max_climb: 0.9,
        }
    }

    #[test]
    fn concave_floor_is_not_filled_in() {
        // Regression: the L-shaped floor was baked as its convex hull, so
        // (6, 6) — where there is no floor — was walkable.
        let mut tris = Vec::new();
        tris.extend(quad_tris(0.0, 0.0, 10.0, 5.0));
        tris.extend(quad_tris(0.0, 5.0, 5.0, 10.0));
        let mesh = bake_navmesh_from_geometry(&tris, &exact_config());
        assert!(mesh.find_poly_at(Vec2::new(6.0, 6.0)).is_none());
        assert!(mesh.find_poly_at(Vec2::new(2.0, 8.0)).is_some());
        assert!(mesh.find_poly_at(Vec2::new(8.0, 2.0)).is_some());
        assert!(
            mesh.find_path(Vec2::new(2.0, 8.0), Vec2::new(8.0, 2.0))
                .is_some()
        );
    }

    #[test]
    fn floor_hole_is_not_walkable() {
        // 10x10 floor with a 2x2 gap in the middle, built from four strips.
        let mut tris = Vec::new();
        tris.extend(quad_tris(0.0, 0.0, 4.0, 10.0));
        tris.extend(quad_tris(6.0, 0.0, 10.0, 10.0));
        tris.extend(quad_tris(4.0, 0.0, 6.0, 4.0));
        tris.extend(quad_tris(4.0, 6.0, 6.0, 10.0));
        let mesh = bake_navmesh_from_geometry(&tris, &exact_config());
        assert!(mesh.find_poly_at(Vec2::new(5.0, 5.0)).is_none());
        assert!(
            mesh.find_path(Vec2::new(2.0, 5.0), Vec2::new(8.0, 5.0))
                .is_some()
        );
        for p in mesh.polys() {
            assert_eq!(
                p.id.0 as usize,
                mesh.polys().iter().position(|q| q.id == p.id).unwrap()
            );
        }
    }

    // ---- walls and climb ---------------------------------------------------

    /// Vertical quad in the plane x = `x`, spanning `z0..z1` and `0..h`.
    fn wall_x(x: f32, z0: f32, z1: f32, h: f32) -> [[Vec3; 3]; 2] {
        let a = Vec3::new(x, 0.0, z0);
        let b = Vec3::new(x, 0.0, z1);
        let c = Vec3::new(x, h, z1);
        let d = Vec3::new(x, h, z0);
        [[a, b, c], [a, c, d]]
    }

    /// Axis-aligned box standing on y = 0: four vertical sides and a flat top.
    fn box_tris(x0: f32, z0: f32, x1: f32, z1: f32, h: f32) -> Vec<[Vec3; 3]> {
        let p = Vec3::new;
        let quad = |a: Vec3, b: Vec3, c: Vec3, d: Vec3| [[a, b, c], [a, c, d]];
        let mut t = Vec::new();
        t.extend(quad(p(x0, h, z0), p(x0, h, z1), p(x1, h, z1), p(x1, h, z0)));
        t.extend(quad(
            p(x0, 0.0, z0),
            p(x1, 0.0, z0),
            p(x1, h, z0),
            p(x0, h, z0),
        ));
        t.extend(quad(
            p(x0, 0.0, z1),
            p(x0, h, z1),
            p(x1, h, z1),
            p(x1, 0.0, z1),
        ));
        t.extend(wall_x(x0, z0, z1, h));
        t.extend(wall_x(x1, z0, z1, h));
        t
    }

    /// Horizontal quad at height `y`.
    fn quad_at(x0: f32, z0: f32, x1: f32, z1: f32, y: f32) -> [[Vec3; 3]; 2] {
        quad_tris(x0, z0, x1, z1).map(|t| t.map(|v| Vec3::new(v.x, y, v.z)))
    }

    #[test]
    fn vertical_triangle_fills_its_column() {
        // Regression: a vertical triangle has no XZ area, so barycentric
        // interpolation failed and it wrote nothing.
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(3.0, 4.0, 3.0),
            1.0,
            0.5,
        );
        for t in wall_x(0.5, 0.0, 2.0, 3.0) {
            hf.rasterize_triangle(t[0], t[1], t[2]);
        }
        // Column x = 1 is world x ∈ [0, 1]; y ∈ [0, 3] is voxels 2..8.
        for z in [1, 2] {
            let col = hf.spans_at(1, z);
            assert_eq!(col.len(), 1, "{col:?}");
            assert_eq!((col[0].min_y, col[0].max_y), (2, 8), "{col:?}");
        }
        assert!(hf.spans_at(0, 1).is_empty() && hf.spans_at(2, 1).is_empty());
        assert!(hf.spans_at(1, 0).is_empty() && hf.spans_at(1, 3).is_empty());
    }

    #[test]
    fn steep_triangle_spans_its_height_within_the_cell() {
        // Regression: every triangle wrote a 1-voxel span at the height of the
        // cell centre, leaving steep surfaces as thin slivers.
        let mut hf = Heightfield::new(Vec3::ZERO, Vec3::new(2.0, 10.0, 2.0), 1.0, 0.5);
        // y = 2z: rises 2 m across the first cell.
        hf.rasterize_triangle(
            Vec3::new(0.0, 0.0, 0.0),
            Vec3::new(2.0, 0.0, 0.0),
            Vec3::new(0.0, 4.0, 2.0),
        );
        let col = hf.spans_at(0, 0);
        assert_eq!(col.len(), 1, "{col:?}");
        assert_eq!(col[0].min_y, 0, "{col:?}");
        assert!(col[0].max_y >= 4, "{col:?}");
    }

    #[test]
    fn thin_wall_blocks_the_floor() {
        // Regression: vertical walls never rasterized, so a wall standing on
        // the floor was walked straight through.
        let mut tris = Vec::new();
        tris.extend(quad_tris(0.0, 0.0, 10.0, 10.0));
        tris.extend(wall_x(5.5, 0.0, 8.0, 3.0));
        let mesh = bake_navmesh_from_geometry(&tris, &exact_config());
        assert!(mesh.find_poly_at(Vec2::new(5.5, 4.0)).is_none());
        // Still reachable around the end of the wall...
        assert!(
            mesh.find_path(Vec2::new(2.0, 4.0), Vec2::new(9.0, 4.0))
                .is_some()
        );

        // ...but not through a wall spanning the whole floor.
        let mut tris = Vec::new();
        tris.extend(quad_tris(0.0, 0.0, 10.0, 10.0));
        tris.extend(wall_x(5.5, 0.0, 10.0, 3.0));
        let mesh = bake_navmesh_from_geometry(&tris, &exact_config());
        assert!(
            mesh.find_path(Vec2::new(2.0, 4.0), Vec2::new(9.0, 4.0))
                .is_none()
        );
    }

    #[test]
    fn box_top_is_not_connected_to_the_floor() {
        // Regression: the box's flat top was walkable and flood-filled into the
        // floor region regardless of height, so paths climbed a 1.5 m box.
        let mut tris = Vec::new();
        tris.extend(quad_tris(0.0, 0.0, 10.0, 10.0));
        tris.extend(box_tris(4.5, 4.5, 6.5, 6.5, 1.5));
        let floor = Vec2::new(1.0, 1.0);
        let top = Vec2::new(5.5, 5.5);

        let mesh = bake_navmesh_from_geometry(&tris, &exact_config());
        assert!(
            mesh.find_poly_at(top).is_some(),
            "box top is its own region"
        );
        assert!(mesh.find_path(floor, top).is_none());
        assert!(mesh.find_path(floor, Vec2::new(9.0, 9.0)).is_some());

        let climber = HeightfieldConfig {
            max_climb: 2.0,
            ..exact_config()
        };
        let mesh = bake_navmesh_from_geometry(&tris, &climber);
        assert!(mesh.find_path(floor, top).is_some());
    }

    #[test]
    fn stairs_within_climb_connect_but_a_cliff_does_not() {
        // Eight 0.2 m steps, each 1 m deep. The grid starts one cell before
        // the geometry, so risers fall mid-cell when the first tread starts at
        // x = 0 and exactly on cell boundaries when it starts at x = 0.5.
        for first in [0.0, 0.5] {
            let mut tris = Vec::new();
            for i in 0..8 {
                let x0 = 0.5 + i as f32;
                let y = 0.2 * i as f32;
                tris.extend(quad_at(
                    if i == 0 { first } else { x0 },
                    0.0,
                    x0 + 1.0,
                    4.0,
                    y,
                ));
                if i > 0 {
                    let riser = wall_x(x0, 0.0, 4.0, y)
                        .map(|t| t.map(|v| Vec3::new(v.x, v.y.max(y - 0.2), v.z)));
                    tris.extend(riser);
                }
            }
            let bottom = Vec2::new(1.0, 2.0);
            let top = Vec2::new(8.0, 2.0);
            let mesh = bake_navmesh_from_geometry(&tris, &exact_config());
            assert!(
                mesh.find_path(bottom, top).is_some(),
                "first tread at {first}"
            );
            let no_climb = HeightfieldConfig {
                max_climb: 0.1,
                ..exact_config()
            };
            let mesh = bake_navmesh_from_geometry(&tris, &no_climb);
            assert!(
                mesh.find_path(bottom, top).is_none(),
                "first tread at {first}"
            );
        }

        // A 1.5 m cliff between two floors.
        let mut tris = Vec::new();
        tris.extend(quad_at(0.0, 0.0, 5.5, 4.0, 0.0));
        tris.extend(quad_at(5.5, 0.0, 10.0, 4.0, 1.5));
        tris.extend(wall_x(5.5, 0.0, 4.0, 1.5));
        let mesh = bake_navmesh_from_geometry(&tris, &exact_config());
        assert!(mesh.find_poly_at(Vec2::new(8.0, 2.0)).is_some());
        assert!(
            mesh.find_path(Vec2::new(2.0, 2.0), Vec2::new(8.0, 2.0))
                .is_none()
        );
    }

    #[test]
    fn cliff_inside_one_region_is_not_crossed() {
        // A low floor and a 1.5 m plateau meet at a cliff along z = 2, and a
        // ramp on the right joins them: one region with a seam along the
        // cliff. The polygons on either side of the cliff must not be linked.
        let mut tris = Vec::new();
        tris.extend(quad_at(0.0, 0.0, 10.0, 2.0, 0.0));
        tris.extend(quad_at(0.0, 2.0, 8.0, 8.0, 1.5));
        let ramp = |x: f32, z: f32| Vec3::new(x, 1.5 * (z - 2.0) / 6.0, z);
        tris.push([ramp(8.0, 2.0), ramp(8.0, 8.0), ramp(10.0, 2.0)]);
        tris.push([ramp(10.0, 2.0), ramp(8.0, 8.0), ramp(10.0, 8.0)]);
        let mesh = bake_navmesh_from_geometry(&tris, &exact_config());

        let low = mesh.find_poly_at(Vec2::new(4.0, 1.5)).unwrap();
        let high = mesh.find_poly_at(Vec2::new(4.0, 2.5)).unwrap();
        assert_ne!(low, high);
        assert!(!mesh.get_poly(low).unwrap().neighbors.contains(&high));
        // Reachable the long way, up the ramp.
        let path = mesh
            .find_path(Vec2::new(4.0, 1.5), Vec2::new(4.0, 2.5))
            .unwrap();
        let ramp_poly = mesh.find_poly_at(Vec2::new(9.0, 5.0)).unwrap();
        assert!(path.contains(&ramp_poly), "{path:?}");
    }

    #[test]
    fn erosion_keeps_clear_of_boxes_with_walkable_tops() {
        // Regression: erosion only looked at a 2D walkable mask, so the box's
        // walkable top counted as open floor and the floor beside it was kept.
        let mut tris = Vec::new();
        tris.extend(quad_tris(0.0, 0.0, 10.0, 10.0));
        tris.extend(box_tris(4.6, 4.6, 6.4, 6.4, 1.5));
        let config = HeightfieldConfig {
            cell_size: 0.5,
            agent_radius: 0.5,
            ..exact_config()
        };
        let mesh = bake_navmesh_from_geometry(&tris, &config);
        assert!(mesh.find_poly_at(Vec2::new(4.25, 5.5)).is_none());
        assert!(mesh.find_poly_at(Vec2::new(2.0, 5.5)).is_some());
    }

    #[test]
    fn erode_walkable_matches_the_radius_window_rule() {
        // Without a climb limit, erosion clears a walkable column exactly when
        // a column within the radius is not walkable (or off the grid),
        // whatever the surface heights.
        let mut hf = Heightfield::new(Vec3::ZERO, Vec3::new(6.0, 4.0, 4.5), 0.5, 0.5);
        let (w, d) = (hf.width(), hf.depth());
        let mut seed = 0x2545_f491_u32;
        let mut walkable = vec![false; w * d];
        for z in 0..d {
            for x in 0..w {
                seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
                if seed >> 28 < 14 {
                    let h = ((seed >> 8) % 20) as u16;
                    hf.add_span(x, z, h, h + 1);
                    hf.spans[z * w + x][0].walkable = true;
                    walkable[z * w + x] = true;
                }
            }
        }
        hf.erode_walkable(1.0); // radius 2 cells
        let r = 2i32;
        for z in 0..d as i32 {
            for x in 0..w as i32 {
                let blocked = |nx: i32, nz: i32| {
                    nx < 0
                        || nz < 0
                        || nx >= w as i32
                        || nz >= d as i32
                        || !walkable[(nz * w as i32 + nx) as usize]
                };
                let near = (-r..=r).any(|dz| {
                    (-r..=r).any(|dx| dx * dx + dz * dz <= r * r && blocked(x + dx, z + dz))
                });
                let expect = walkable[(z * w as i32 + x) as usize] && !near;
                let got = hf
                    .spans_at(x as usize, z as usize)
                    .iter()
                    .any(|s| s.walkable);
                assert_eq!(got, expect, "cell ({x}, {z})");
            }
        }
    }

    #[test]
    fn plane_shortcut_matches_clipping() {
        // Fully covered cells take their height range from the triangle's
        // plane; it must agree with clipping every cell.
        let grid = GridGeom {
            origin: Vec3::new(-1.3, -0.7, -0.9),
            cell_size: 0.37,
            cell_height: 0.13,
            width: 40,
            depth: 40,
        };
        let mut seed = 0x9e37_79b9_u32;
        let mut next = || {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) as f32 / (1u32 << 24) as f32
        };
        let mut cells = 0;
        for _ in 0..300 {
            let mut v = || Vec3::new(next() * 14.0, next() * 3.0, next() * 14.0);
            let tri = [v(), v(), v()];
            let (mut fast, mut slow) = (Vec::new(), Vec::new());
            cell_spans(&grid, tri, true, |x, z, a, b| fast.push((x, z, a, b)));
            cell_spans(&grid, tri, false, |x, z, a, b| slow.push((x, z, a, b)));
            assert_eq!(fast, slow, "{tri:?}");
            cells += fast.len();
        }
        assert!(cells > 10_000, "{cells}");
    }

    #[test]
    fn config_without_max_climb_uses_the_default() {
        let mut json = serde_json::to_value(HeightfieldConfig::default()).unwrap();
        json.as_object_mut().unwrap().remove("max_climb");
        let config: HeightfieldConfig = serde_json::from_value(json).unwrap();
        assert!((config.max_climb - 0.9).abs() < f32::EPSILON);
    }

    // ---- winding -----------------------------------------------------------

    /// `tris` with every triangle's winding reversed (normals flipped).
    fn flipped(tris: impl IntoIterator<Item = [Vec3; 3]>) -> Vec<[Vec3; 3]> {
        tris.into_iter().map(|[a, b, c]| [a, c, b]).collect()
    }

    #[test]
    fn downward_facing_triangles_are_not_walkable() {
        // Regression: walkability used |normal.y|, so a ceiling — the
        // underside of a slab — was as walkable as the floor below it.
        let mut tris = quad_tris(0.0, 0.0, 4.0, 4.0).to_vec();
        tris.extend(flipped(quad_at(0.0, 0.0, 4.0, 4.0, 3.0)));
        let mut hf = Heightfield::new(
            Vec3::new(-1.0, -1.0, -1.0),
            Vec3::new(5.0, 4.0, 5.0),
            1.0,
            0.5,
        );
        hf.rasterize_triangles(&tris);
        hf.mark_walkable_from_triangles(&tris, std::f32::consts::FRAC_PI_4);
        let col = hf.spans_at(2, 2);
        assert_eq!(col.len(), 2, "{col:?}");
        let floor = col.iter().min_by_key(|s| s.min_y).unwrap();
        let ceiling = col.iter().max_by_key(|s| s.min_y).unwrap();
        assert!(floor.walkable, "{col:?}");
        assert!(!ceiling.walkable, "{col:?}");
    }

    #[test]
    fn overhang_over_a_pit_is_not_walkable() {
        // A floor with a 2 m gap, roofed at 2.5 m by a slab seen only from
        // below: its underside used to bake as a walkable island.
        let mut tris = Vec::new();
        tris.extend(quad_tris(0.0, 0.0, 4.0, 10.0));
        tris.extend(quad_tris(6.0, 0.0, 10.0, 10.0));
        tris.extend(flipped(quad_at(4.0, 0.0, 6.0, 10.0, 2.5)));
        let mesh = bake_navmesh_from_geometry(&tris, &exact_config());
        assert!(mesh.find_poly_at(Vec2::new(5.0, 5.0)).is_none());
        assert!(mesh.find_poly_at(Vec2::new(2.0, 5.0)).is_some());
        // A floor wound the wrong way faces down too.
        let reversed = flipped(quad_tris(0.0, 0.0, 10.0, 10.0));
        assert_eq!(
            bake_navmesh_from_geometry(&reversed, &exact_config()).poly_count(),
            0
        );
    }
}
