//! Convex decomposition of rasterized walkable regions into navmesh polygons.
//!
//! Shared by the heightfield and collider bakers. The input is a grid of region
//! labels (`0` = not walkable). Each region is split into axis-aligned
//! rectangles of whole cells: maximal horizontal runs per row, merged with the
//! run directly below when both span exactly the same columns. Rectangles tile
//! the walkable cells exactly, so holes and concave outlines are preserved and
//! every polygon is convex. Neighbors are linked wherever two rectangles share
//! an edge segment of positive length (T-junctions included).
//!
//! Adjacent cells of one region can still be disconnected — a step too high to
//! climb on a path that loops back around a cliff. Such *seams* never fall
//! inside a rectangle, each rectangle edge is entirely connected or entirely
//! seam where it borders its own region, and rectangles are linked only across
//! connected edges, so every portal is traversable along its whole length.

use hisab::Vec2;

use crate::mesh::{NavMesh, NavPoly, NavPolyId};

/// Half-open cell rectangle `[x0, x1) × [y0, y1)`.
#[derive(Debug, Clone, Copy, PartialEq, Eq)]
struct CellRect {
    x0: usize,
    x1: usize,
    y0: usize,
    y1: usize,
    /// [`CONN`]/[`SEAM`] flags seen along the left and right edges.
    left: u8,
    right: u8,
}

/// Edge state flags between a cell and its neighbor in the same region. Pairs
/// in different regions (or off the grid) contribute no flag.
const CONN: u8 = 1;
const SEAM: u8 = 2;
const MIXED: u8 = CONN | SEAM;

/// Build a navmesh from a `width × height` grid of region labels, where all
/// adjacent cells of a region are connected.
///
/// Cell `(x, y)` covers `origin + [x, x+1) × [y, y+1) · cell_size` in the
/// navmesh plane. Polygons are CCW with ids equal to their index; neighbor
/// lists are sorted.
#[must_use]
pub(crate) fn mesh_from_cell_regions(
    regions: &[u32],
    width: usize,
    height: usize,
    origin: Vec2,
    cell_size: f32,
) -> NavMesh {
    mesh_from_cells(regions, width, height, origin, cell_size, |_, _| true)
}

/// Like [`mesh_from_cell_regions`], but two orthogonally adjacent cells of the
/// same region are only traversable when `connected(a, b)` (cell indices
/// `y * width + x`) returns `true`.
#[must_use]
pub(crate) fn mesh_from_cells(
    regions: &[u32],
    width: usize,
    height: usize,
    origin: Vec2,
    cell_size: f32,
    connected: impl Fn(usize, usize) -> bool,
) -> NavMesh {
    if regions.len() != width.saturating_mul(height) {
        return NavMesh::new();
    }
    let linked = |a: usize, b: usize| regions[a] == regions[b] && connected(a, b);
    let rects = decompose(regions, width, height, &linked);
    let neighbors = link_neighbors(&rects, width, height, &linked);

    let mut mesh = NavMesh::new();
    for (i, (r, nbs)) in rects.iter().zip(neighbors).enumerate() {
        let corner = |x: usize, y: usize| {
            Vec2::new(
                origin.x + x as f32 * cell_size,
                origin.y + y as f32 * cell_size,
            )
        };
        mesh.add_poly(NavPoly {
            id: NavPolyId(i as u32),
            vertices: vec![
                corner(r.x0, r.y0),
                corner(r.x1, r.y0),
                corner(r.x1, r.y1),
                corner(r.x0, r.y1),
            ],
            neighbors: nbs.into_iter().map(|j| NavPolyId(j as u32)).collect(),
            cost: 1.0,
            layer: 0,
        });
    }
    mesh
}

/// Split labeled cells into rectangles (row runs merged vertically when their
/// column span matches exactly). Output order is deterministic (row-major).
///
/// A run ends at a label change, a seam to the next cell, or where its top or
/// bottom edge would mix connected and seam pairs. A run extends the rectangle
/// above only if every vertical pair between them is connected and the
/// rectangle's side edges stay unmixed.
fn decompose(
    regions: &[u32],
    width: usize,
    height: usize,
    linked: &impl Fn(usize, usize) -> bool,
) -> Vec<CellRect> {
    // Flag for the pair (a, b), b given as an optional neighbor index.
    let state = |a: usize, b: Option<usize>| match b {
        Some(b) if regions[a] == regions[b] => {
            if linked(a, b) {
                CONN
            } else {
                SEAM
            }
        }
        _ => 0,
    };

    let mut rects: Vec<CellRect> = Vec::new();
    // Rectangles that end on the previous row, sorted by x0.
    let mut open: Vec<usize> = Vec::new();
    let mut next_open: Vec<usize> = Vec::new();

    for y in 0..height {
        let base = y * width;
        let above = |i: usize| (y > 0).then(|| i - width);
        let below = |i: usize| (y + 1 < height).then_some(i + width);
        next_open.clear();
        let mut cursor = 0; // index into `open` (both sorted by x0)
        let mut x = 0;
        while x < width {
            let label = regions[base + x];
            if label == 0 {
                x += 1;
                continue;
            }
            let x0 = x;
            let mut up = state(base + x, above(base + x));
            let mut down = state(base + x, below(base + x));
            x += 1;
            while x < width && regions[base + x] == label && linked(base + x - 1, base + x) {
                let i = base + x;
                let (u, d) = (up | state(i, above(i)), down | state(i, below(i)));
                if u == MIXED || d == MIXED {
                    break;
                }
                (up, down) = (u, d);
                x += 1;
            }
            let x1 = x;
            let left = state(base + x0, x0.checked_sub(1).map(|l| base + l));
            let right = state(base + x1 - 1, (x1 < width).then_some(base + x1));

            // Advance past open rectangles that start left of this run.
            while cursor < open.len() && rects[open[cursor]].x0 < x0 {
                cursor += 1;
            }
            let extend = open.get(cursor).copied().filter(|&ri| {
                let r = &rects[ri];
                r.x0 == x0
                    && r.x1 == x1
                    && regions[base - width + x0] == label
                    && up == CONN
                    && r.left | left != MIXED
                    && r.right | right != MIXED
            });
            match extend {
                Some(ri) => {
                    let r = &mut rects[ri];
                    r.y1 = y + 1;
                    r.left |= left;
                    r.right |= right;
                    next_open.push(ri);
                    cursor += 1;
                }
                None => {
                    rects.push(CellRect {
                        x0,
                        x1,
                        y0: y,
                        y1: y + 1,
                        left,
                        right,
                    });
                    next_open.push(rects.len() - 1);
                }
            }
        }
        std::mem::swap(&mut open, &mut next_open);
    }
    rects
}

/// Neighbor lists: rectangles sharing a connected edge segment of positive
/// length. Edges are never mixed (see [`decompose`]), so testing the first
/// cell pair of the shared segment decides the whole segment.
fn link_neighbors(
    rects: &[CellRect],
    width: usize,
    height: usize,
    linked: &impl Fn(usize, usize) -> bool,
) -> Vec<Vec<usize>> {
    // Bucket rectangles by their bottom row and left column so each rectangle
    // only checks the ones starting right where it ends.
    let mut by_y0: Vec<Vec<usize>> = vec![Vec::new(); height + 1];
    let mut by_x0: Vec<Vec<usize>> = vec![Vec::new(); width + 1];
    for (i, r) in rects.iter().enumerate() {
        by_y0[r.y0].push(i);
        by_x0[r.x0].push(i);
    }

    let mut neighbors: Vec<Vec<usize>> = vec![Vec::new(); rects.len()];
    for (i, r) in rects.iter().enumerate() {
        for &j in &by_y0[r.y1] {
            let s = r.x0.max(rects[j].x0);
            if s < r.x1.min(rects[j].x1) && linked((r.y1 - 1) * width + s, r.y1 * width + s) {
                neighbors[i].push(j);
                neighbors[j].push(i);
            }
        }
        for &j in &by_x0[r.x1] {
            let s = r.y0.max(rects[j].y0);
            if s < r.y1.min(rects[j].y1) && linked(s * width + r.x1 - 1, s * width + r.x1) {
                neighbors[i].push(j);
                neighbors[j].push(i);
            }
        }
    }
    for list in &mut neighbors {
        list.sort_unstable();
    }
    neighbors
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Parse an ASCII grid (`#` walkable, `.` blocked); row 0 is the first line.
    fn grid(rows: &[&str]) -> (Vec<u32>, usize, usize) {
        let height = rows.len();
        let width = rows[0].len();
        let cells = rows
            .iter()
            .flat_map(|r| r.bytes().map(|b| u32::from(b == b'#')))
            .collect();
        (cells, width, height)
    }

    fn total_area(mesh: &NavMesh) -> f32 {
        mesh.polys()
            .iter()
            .map(|p| {
                let v = &p.vertices;
                let n = v.len();
                (0..n).map(|i| v[i].perp_dot(v[(i + 1) % n])).sum::<f32>() * 0.5
            })
            .sum()
    }

    #[test]
    fn full_grid_is_one_rectangle() {
        let (cells, w, h) = grid(&["####", "####", "####"]);
        let mesh = mesh_from_cell_regions(&cells, w, h, Vec2::ZERO, 2.0);
        assert_eq!(mesh.poly_count(), 1);
        assert!((total_area(&mesh) - 48.0).abs() < 1e-4);
    }

    #[test]
    fn hole_is_excluded_and_ring_is_connected() {
        let (cells, w, h) = grid(&["#####", "#...#", "#...#", "#####"]);
        let mesh = mesh_from_cell_regions(&cells, w, h, Vec2::ZERO, 1.0);
        // Bottom row, two side columns, top row.
        assert_eq!(mesh.poly_count(), 4);
        assert!((total_area(&mesh) - 14.0).abs() < 1e-4);
        assert!(mesh.find_poly_at(Vec2::new(2.5, 1.5)).is_none());
        assert!(
            mesh.find_path(Vec2::new(0.5, 0.5), Vec2::new(4.5, 3.5))
                .is_some()
        );
    }

    #[test]
    fn corner_contact_is_not_a_neighbor() {
        let (cells, w, h) = grid(&["#.", ".#"]);
        let mesh = mesh_from_cell_regions(&cells, w, h, Vec2::ZERO, 1.0);
        assert_eq!(mesh.poly_count(), 2);
        assert!(mesh.polys().iter().all(|p| p.neighbors.is_empty()));
    }

    #[test]
    fn t_junction_neighbors_are_linked() {
        // A wide row under a narrower one: partial edge overlap.
        let (cells, w, h) = grid(&["#####", ".###."]);
        let mesh = mesh_from_cell_regions(&cells, w, h, Vec2::ZERO, 1.0);
        assert_eq!(mesh.poly_count(), 2);
        assert_eq!(mesh.polys()[0].neighbors, vec![NavPolyId(1)]);
        let polys = mesh
            .find_path(Vec2::new(0.5, 0.5), Vec2::new(2.5, 1.5))
            .unwrap();
        assert!(
            crate::smooth::extract_portals(&mesh, &polys, Vec2::new(0.5, 0.5), Vec2::new(2.5, 1.5))
                .is_some()
        );
    }

    #[test]
    fn different_regions_are_kept_separate() {
        let cells = vec![1, 1, 2, 2];
        let mesh = mesh_from_cell_regions(&cells, 4, 1, Vec2::ZERO, 1.0);
        assert_eq!(mesh.poly_count(), 2);
    }

    #[test]
    fn empty_grid_is_empty_mesh() {
        let mesh = mesh_from_cell_regions(&[], 0, 0, Vec2::ZERO, 1.0);
        assert_eq!(mesh.poly_count(), 0);
        let mesh = mesh_from_cell_regions(&[0, 0, 0], 3, 1, Vec2::ZERO, 1.0);
        assert_eq!(mesh.poly_count(), 0);
    }

    #[test]
    fn seams_are_neither_merged_nor_linked() {
        // One region, but columns 0 and 1 only connect along the top row (a
        // U-turn, like a ramp that climbs around a cliff).
        let (cells, w, h) = grid(&["###", "###", "###"]);
        let connected = |a: usize, b: usize| {
            let (ax, ay, bx, by) = (a % w, a / w, b % w, b / w);
            !(ay == by && ay < 2 && ax.min(bx) == 0 && ax.max(bx) == 1)
        };
        let mesh = mesh_from_cells(&cells, w, h, Vec2::ZERO, 1.0, connected);
        assert!((total_area(&mesh) - 9.0).abs() < 1e-4);
        for y in 0..2 {
            let l = mesh.find_poly_at(Vec2::new(0.5, y as f32 + 0.5)).unwrap();
            let r = mesh.find_poly_at(Vec2::new(1.5, y as f32 + 0.5)).unwrap();
            assert_ne!(l, r);
            assert!(!mesh.get_poly(l).unwrap().neighbors.contains(&r));
        }
        assert!(
            mesh.find_path(Vec2::new(0.5, 0.5), Vec2::new(1.5, 0.5))
                .is_some()
        );
    }

    #[test]
    fn partially_connected_edges_are_split() {
        // Rows 0 and 1 connect in columns 0-1 but not 2-3: no polygon edge may
        // mix the two, or its portal would span the seam.
        let (cells, w, h) = grid(&["####", "####"]);
        let connected = |a: usize, b: usize| a % w == b % w && a % w < 2 || a / w == b / w;
        let mesh = mesh_from_cells(&cells, w, h, Vec2::ZERO, 1.0, connected);
        let low = mesh.find_poly_at(Vec2::new(2.5, 0.5)).unwrap();
        let high = mesh.find_poly_at(Vec2::new(2.5, 1.5)).unwrap();
        assert_ne!(low, high);
        assert!(!mesh.get_poly(low).unwrap().neighbors.contains(&high));
        assert_eq!(
            mesh.find_poly_at(Vec2::new(0.5, 0.5)),
            mesh.find_poly_at(Vec2::new(0.5, 1.5))
        );
        assert!(
            mesh.find_path(Vec2::new(3.5, 0.5), Vec2::new(3.5, 1.5))
                .is_some()
        );
    }
}
