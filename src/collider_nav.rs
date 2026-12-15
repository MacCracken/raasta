//! NavMesh generation from physics colliders.
//!
//! Generates a 2D NavMesh from a walkable boundary with collider
//! obstacles subtracted. Uses grid-based rasterization for robust
//! handling of arbitrary collider shapes.

use hisab::Vec2;
use serde::{Deserialize, Serialize};

use crate::mesh::NavMesh;

#[cfg(feature = "logging")]
use tracing::instrument;

/// A collider shape for navmesh generation.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[non_exhaustive]
pub enum ColliderShape {
    /// Circular collider.
    Circle { center: Vec2, radius: f32 },
    /// Axis-aligned bounding box.
    Aabb { min: Vec2, max: Vec2 },
    /// Convex polygon collider (vertices in CCW order).
    ConvexPoly { vertices: Vec<Vec2> },
}

/// Configuration for collider-based navmesh generation.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct ColliderNavConfig {
    /// Resolution of the internal rasterization grid (world units per cell).
    /// Smaller values produce more accurate navmeshes but are slower.
    pub cell_size: f32,
    /// Extra padding around colliders (agent radius).
    pub agent_radius: f32,
    /// Minimum region area in cells to keep (removes tiny fragments).
    pub min_region_area: usize,
}

impl Default for ColliderNavConfig {
    fn default() -> Self {
        Self {
            cell_size: 0.5,
            agent_radius: 0.0,
            min_region_area: 4,
        }
    }
}

/// Generate a NavMesh from a walkable boundary with collider obstacles.
///
/// The boundary defines the outer walkable area (convex or concave polygon).
/// Colliders are subtracted from this area. The result is a navmesh covering
/// the walkable space.
///
/// # Arguments
///
/// * `boundary` — Outer walkable polygon vertices (CCW order)
/// * `colliders` — Obstacle shapes to subtract
/// * `config` — Generation settings
#[cfg_attr(feature = "logging", instrument(skip(boundary, colliders)))]
#[must_use]
pub fn navmesh_from_colliders(
    boundary: &[Vec2],
    colliders: &[ColliderShape],
    config: &ColliderNavConfig,
) -> NavMesh {
    if boundary.len() < 3 {
        return NavMesh::new();
    }

    // Compute bounds
    let mut min = Vec2::new(f32::INFINITY, f32::INFINITY);
    let mut max = Vec2::new(f32::NEG_INFINITY, f32::NEG_INFINITY);
    for v in boundary {
        min.x = min.x.min(v.x);
        min.y = min.y.min(v.y);
        max.x = max.x.max(v.x);
        max.y = max.y.max(v.y);
    }

    // A zero, negative or non-finite cell size would overflow the grid size.
    if !(config.cell_size > 0.0 && config.cell_size.is_finite()) {
        return NavMesh::new();
    }
    let width = ((max.x - min.x) / config.cell_size).ceil() as usize;
    let height = ((max.y - min.y) / config.cell_size).ceil() as usize;
    if width == 0 || height == 0 {
        return NavMesh::new();
    }

    // Step 1: Rasterize — mark cells as walkable if inside boundary
    let Some(len) = width.checked_mul(height) else {
        return NavMesh::new();
    };
    let mut walkable = vec![false; len];

    for y in 0..height {
        for x in 0..width {
            let cx = min.x + (x as f32 + 0.5) * config.cell_size;
            let cy = min.y + (y as f32 + 0.5) * config.cell_size;
            let p = Vec2::new(cx, cy);

            if point_in_polygon(p, boundary) {
                walkable[y * width + x] = true;
            }
        }
    }

    // Step 2: Subtract colliders (with agent radius padding)
    let padding = config.agent_radius;
    for collider in colliders {
        for y in 0..height {
            for x in 0..width {
                if !walkable[y * width + x] {
                    continue;
                }
                let cx = min.x + (x as f32 + 0.5) * config.cell_size;
                let cy = min.y + (y as f32 + 0.5) * config.cell_size;
                let p = Vec2::new(cx, cy);

                if collider_contains_padded(collider, p, padding) {
                    walkable[y * width + x] = false;
                }
            }
        }
    }

    // Step 3: Build regions via flood-fill
    let regions = flood_fill_regions(&walkable, width, height, config.min_region_area);

    // Step 4: Decompose regions into convex polygons (holes and concave
    // outlines are preserved; neighbors linked by shared edges).
    crate::region_mesh::mesh_from_cell_regions(&regions, width, height, min, config.cell_size)
}

/// Simplified variant: generate navmesh from just collider obstacles
/// within a rectangular area.
#[cfg_attr(feature = "logging", instrument(skip(colliders)))]
#[must_use]
pub fn navmesh_from_colliders_rect(
    area_min: Vec2,
    area_max: Vec2,
    colliders: &[ColliderShape],
    config: &ColliderNavConfig,
) -> NavMesh {
    let boundary = vec![
        area_min,
        Vec2::new(area_max.x, area_min.y),
        area_max,
        Vec2::new(area_min.x, area_max.y),
    ];
    navmesh_from_colliders(&boundary, colliders, config)
}

/// Check if a point is inside a polygon (ray-casting).
#[inline]
fn point_in_polygon(point: Vec2, polygon: &[Vec2]) -> bool {
    let n = polygon.len();
    if n < 3 {
        return false;
    }
    let mut inside = false;
    let mut j = n - 1;
    for i in 0..n {
        let vi = polygon[i];
        let vj = polygon[j];
        if ((vi.y > point.y) != (vj.y > point.y))
            && (point.x < (vj.x - vi.x) * (point.y - vi.y) / (vj.y - vi.y) + vi.x)
        {
            inside = !inside;
        }
        j = i;
    }
    inside
}

/// Check if a collider (with padding) contains a point.
#[inline]
fn collider_contains_padded(collider: &ColliderShape, point: Vec2, padding: f32) -> bool {
    match collider {
        ColliderShape::Circle { center, radius } => {
            let r = radius + padding;
            center.distance_squared(point) <= r * r
        }
        ColliderShape::Aabb { min, max } => {
            point.x >= min.x - padding
                && point.x <= max.x + padding
                && point.y >= min.y - padding
                && point.y <= max.y + padding
        }
        ColliderShape::ConvexPoly { vertices } => {
            // For padding, we check point-in-polygon + distance to edges
            if point_in_polygon(point, vertices) {
                return true;
            }
            if padding > f32::EPSILON {
                // Check distance to each edge
                for i in 0..vertices.len() {
                    let j = (i + 1) % vertices.len();
                    let dist = point_to_segment_dist(point, vertices[i], vertices[j]);
                    if dist <= padding {
                        return true;
                    }
                }
            }
            false
        }
    }
}

/// Distance from a point to a line segment.
#[inline]
fn point_to_segment_dist(p: Vec2, a: Vec2, b: Vec2) -> f32 {
    let ab = b - a;
    let len_sq = ab.length_squared();
    if len_sq < f32::EPSILON {
        return p.distance(a);
    }
    let t = ((p - a).dot(ab) / len_sq).clamp(0.0, 1.0);
    p.distance(a + ab * t)
}

/// Flood-fill to identify connected walkable regions.
fn flood_fill_regions(walkable: &[bool], width: usize, height: usize, min_area: usize) -> Vec<u32> {
    let len = width * height;
    let mut regions = vec![0u32; len];
    let mut current = 1u32;

    for start in 0..len {
        if !walkable[start] || regions[start] != 0 {
            continue;
        }

        let mut stack = vec![start];
        let mut area = 0usize;
        regions[start] = current;

        while let Some(idx) = stack.pop() {
            area += 1;
            let x = idx % width;
            let y = idx / width;

            for (dx, dy) in [(0i32, 1), (0, -1), (1, 0), (-1, 0)] {
                let nx = x as i32 + dx;
                let ny = y as i32 + dy;
                if nx < 0 || ny < 0 || nx >= width as i32 || ny >= height as i32 {
                    continue;
                }
                let ni = ny as usize * width + nx as usize;
                if walkable[ni] && regions[ni] == 0 {
                    regions[ni] = current;
                    stack.push(ni);
                }
            }
        }

        if area < min_area {
            for r in regions.iter_mut() {
                if *r == current {
                    *r = 0;
                }
            }
        } else {
            current += 1;
        }
    }

    regions
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::NavPolyId;

    #[test]
    fn empty_boundary() {
        let mesh = navmesh_from_colliders(&[], &[], &ColliderNavConfig::default());
        assert_eq!(mesh.poly_count(), 0);
    }

    #[test]
    fn simple_rect_no_colliders() {
        let boundary = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(20.0, 0.0),
            Vec2::new(20.0, 20.0),
            Vec2::new(0.0, 20.0),
        ];
        let mesh = navmesh_from_colliders(
            &boundary,
            &[],
            &ColliderNavConfig {
                cell_size: 1.0,
                agent_radius: 0.0,
                min_region_area: 1,
            },
        );
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn rect_with_circle_collider() {
        let boundary = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(20.0, 0.0),
            Vec2::new(20.0, 20.0),
            Vec2::new(0.0, 20.0),
        ];
        let colliders = vec![ColliderShape::Circle {
            center: Vec2::new(10.0, 10.0),
            radius: 3.0,
        }];
        let mesh = navmesh_from_colliders(
            &boundary,
            &colliders,
            &ColliderNavConfig {
                cell_size: 1.0,
                agent_radius: 0.0,
                min_region_area: 1,
            },
        );
        // Should still produce walkable area around the circle
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn rect_with_aabb_collider() {
        let boundary = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(20.0, 0.0),
            Vec2::new(20.0, 20.0),
            Vec2::new(0.0, 20.0),
        ];
        let colliders = vec![ColliderShape::Aabb {
            min: Vec2::new(8.0, 8.0),
            max: Vec2::new(12.0, 12.0),
        }];
        let mesh = navmesh_from_colliders(
            &boundary,
            &colliders,
            &ColliderNavConfig {
                cell_size: 1.0,
                agent_radius: 0.0,
                min_region_area: 1,
            },
        );
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn rect_convenience() {
        let mesh = navmesh_from_colliders_rect(
            Vec2::ZERO,
            Vec2::new(10.0, 10.0),
            &[],
            &ColliderNavConfig::default(),
        );
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn with_agent_radius() {
        let boundary = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(20.0, 0.0),
            Vec2::new(20.0, 20.0),
            Vec2::new(0.0, 20.0),
        ];
        let colliders = vec![ColliderShape::Circle {
            center: Vec2::new(10.0, 10.0),
            radius: 2.0,
        }];
        let mesh = navmesh_from_colliders(
            &boundary,
            &colliders,
            &ColliderNavConfig {
                cell_size: 1.0,
                agent_radius: 1.0,
                min_region_area: 1,
            },
        );
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn convex_poly_collider() {
        let boundary = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(20.0, 0.0),
            Vec2::new(20.0, 20.0),
            Vec2::new(0.0, 20.0),
        ];
        let colliders = vec![ColliderShape::ConvexPoly {
            vertices: vec![
                Vec2::new(8.0, 8.0),
                Vec2::new(12.0, 8.0),
                Vec2::new(12.0, 12.0),
                Vec2::new(8.0, 12.0),
            ],
        }];
        let mesh = navmesh_from_colliders(
            &boundary,
            &colliders,
            &ColliderNavConfig {
                cell_size: 1.0,
                agent_radius: 0.0,
                min_region_area: 1,
            },
        );
        assert!(mesh.poly_count() > 0);
    }

    #[test]
    fn collider_config_default() {
        let config = ColliderNavConfig::default();
        assert!(config.cell_size > 0.0);
    }

    #[test]
    fn collider_shape_serde_roundtrip() {
        let shape = ColliderShape::Circle {
            center: Vec2::new(5.0, 5.0),
            radius: 2.0,
        };
        let json = serde_json::to_string(&shape).expect("serialize failed");
        let deserialized: ColliderShape = serde_json::from_str(&json).expect("deserialize failed");
        match deserialized {
            ColliderShape::Circle { center, radius } => {
                assert!((center.x - 5.0).abs() < f32::EPSILON);
                assert!((radius - 2.0).abs() < f32::EPSILON);
            }
            _ => panic!("wrong variant"),
        }
    }

    #[test]
    fn full_coverage_collider_blocks_all() {
        // Collider covers the entire boundary
        let boundary = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(5.0, 0.0),
            Vec2::new(5.0, 5.0),
            Vec2::new(0.0, 5.0),
        ];
        let colliders = vec![ColliderShape::Aabb {
            min: Vec2::new(-1.0, -1.0),
            max: Vec2::new(6.0, 6.0),
        }];
        let mesh = navmesh_from_colliders(
            &boundary,
            &colliders,
            &ColliderNavConfig {
                cell_size: 1.0,
                agent_radius: 0.0,
                min_region_area: 1,
            },
        );
        assert_eq!(mesh.poly_count(), 0);
    }

    #[test]
    fn point_in_polygon_basic() {
        let poly = vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(10.0, 0.0),
            Vec2::new(10.0, 10.0),
            Vec2::new(0.0, 10.0),
        ];
        assert!(point_in_polygon(Vec2::new(5.0, 5.0), &poly));
        assert!(!point_in_polygon(Vec2::new(15.0, 5.0), &poly));
    }

    // ---- 1.1.0 audit regressions -------------------------------------------

    #[test]
    fn zero_cell_size_returns_empty_mesh() {
        // Regression: cell_size 0 → usize::MAX² overflow panic (debug) or OOB.
        let boundary = [
            Vec2::new(0.0, 0.0),
            Vec2::new(10.0, 0.0),
            Vec2::new(10.0, 10.0),
            Vec2::new(0.0, 10.0),
        ];
        for cell_size in [0.0, -1.0, f32::NAN, f32::INFINITY] {
            let config = ColliderNavConfig {
                cell_size,
                ..ColliderNavConfig::default()
            };
            assert_eq!(
                navmesh_from_colliders(&boundary, &[], &config).poly_count(),
                0
            );
        }
    }

    fn square_boundary(size: f32) -> Vec<Vec2> {
        vec![
            Vec2::new(0.0, 0.0),
            Vec2::new(size, 0.0),
            Vec2::new(size, size),
            Vec2::new(0.0, size),
        ]
    }

    fn exact_config() -> ColliderNavConfig {
        ColliderNavConfig {
            cell_size: 1.0,
            agent_radius: 0.0,
            min_region_area: 1,
        }
    }

    /// Every polygon is convex and CCW, ids equal indices, and neighbor links
    /// are symmetric.
    fn assert_well_formed(mesh: &NavMesh) {
        for (i, p) in mesh.polys().iter().enumerate() {
            assert_eq!(p.id, NavPolyId(i as u32));
            let n = p.vertices.len();
            assert!(n >= 3);
            for k in 0..n {
                let a = p.vertices[k];
                let b = p.vertices[(k + 1) % n];
                let c = p.vertices[(k + 2) % n];
                assert!((b - a).perp_dot(c - b) >= 0.0, "poly {i} not convex/CCW");
            }
            for nb in &p.neighbors {
                assert!(mesh.polys()[nb.0 as usize].neighbors.contains(&p.id));
            }
        }
    }

    #[test]
    fn circle_collider_leaves_a_hole() {
        // Regression: one convex hull per region covered the obstacle.
        let colliders = [ColliderShape::Circle {
            center: Vec2::new(10.0, 10.0),
            radius: 3.0,
        }];
        let mesh = navmesh_from_colliders(&square_boundary(20.0), &colliders, &exact_config());
        assert_well_formed(&mesh);
        assert!(mesh.find_poly_at(Vec2::new(10.0, 10.0)).is_none());
        assert!(mesh.find_poly_at(Vec2::new(11.5, 9.0)).is_none());
        // Walkable space around the hole is still covered and connected.
        for p in [
            Vec2::new(2.0, 10.0),
            Vec2::new(18.0, 10.0),
            Vec2::new(10.0, 2.0),
        ] {
            assert!(mesh.find_poly_at(p).is_some(), "{p:?} not covered");
        }
        let polys = mesh
            .find_path(Vec2::new(2.0, 10.0), Vec2::new(18.0, 10.0))
            .unwrap();
        let portals = crate::smooth::extract_portals(
            &mesh,
            &polys,
            Vec2::new(2.0, 10.0),
            Vec2::new(18.0, 10.0),
        )
        .unwrap();
        for w in crate::smooth::funnel_portals(&portals, 0.0).windows(2) {
            let mid = (w[0] + w[1]) * 0.5;
            assert!(
                mid.distance(Vec2::new(10.0, 10.0)) > 2.5,
                "path crosses hole at {mid:?}"
            );
        }
    }

    #[test]
    fn concave_boundary_is_not_filled_in() {
        // Regression: an L-shaped boundary was baked as its convex hull.
        let boundary = [
            Vec2::new(0.0, 0.0),
            Vec2::new(20.0, 0.0),
            Vec2::new(20.0, 10.0),
            Vec2::new(10.0, 10.0),
            Vec2::new(10.0, 20.0),
            Vec2::new(0.0, 20.0),
        ];
        let mesh = navmesh_from_colliders(&boundary, &[], &exact_config());
        assert_well_formed(&mesh);
        assert!(mesh.find_poly_at(Vec2::new(15.0, 15.0)).is_none());
        assert!(mesh.find_poly_at(Vec2::new(5.0, 15.0)).is_some());
        assert!(mesh.find_poly_at(Vec2::new(15.0, 5.0)).is_some());
        assert!(
            mesh.find_path(Vec2::new(5.0, 18.0), Vec2::new(18.0, 5.0))
                .is_some()
        );
        // Cells tile the walkable area exactly: 300 m² for this L.
        let area: f32 = mesh.polys().iter().map(|p| shoelace(&p.vertices)).sum();
        assert!((area - 300.0).abs() < 1e-3, "area {area}");
    }

    #[test]
    fn open_rectangle_is_a_single_polygon() {
        let mesh = navmesh_from_colliders(&square_boundary(20.0), &[], &exact_config());
        assert_eq!(mesh.poly_count(), 1);
        assert!(mesh.find_poly_at(Vec2::new(0.2, 19.8)).is_some());
    }

    fn shoelace(v: &[Vec2]) -> f32 {
        let n = v.len();
        (0..n).map(|i| v[i].perp_dot(v[(i + 1) % n])).sum::<f32>() * 0.5
    }
}
