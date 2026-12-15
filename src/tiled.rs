//! Tiled NavMesh — streaming and localized re-baking for open worlds.

use std::collections::HashMap;

use hisab::Vec2;
use serde::{Deserialize, Serialize};

use crate::mesh::{NavMesh, NavPoly, NavPolyId, edge_overlap};

#[cfg(feature = "logging")]
use tracing::instrument;

/// Identifies a tile by its grid coordinates.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct TileCoord {
    pub x: i32,
    pub y: i32,
}

impl TileCoord {
    #[must_use]
    pub fn new(x: i32, y: i32) -> Self {
        Self { x, y }
    }
}

/// A globally unique polygon ID combining tile coordinate and local polygon index.
#[derive(Debug, Clone, Copy, PartialEq, Eq, Hash, Serialize, Deserialize)]
pub struct GlobalPolyId {
    pub tile: TileCoord,
    pub local: NavPolyId,
}

/// A tile containing its own local navmesh.
#[derive(Debug, Clone, Serialize, Deserialize)]
pub struct NavTile {
    /// The tile's local navmesh.
    pub mesh: NavMesh,
    /// World-space origin of this tile (bottom-left corner).
    pub origin: Vec2,
}

/// Connection between polygons across tile boundaries.
#[derive(Debug, Clone, Copy, Serialize, Deserialize)]
struct TileConnection {
    from: GlobalPolyId,
    to: GlobalPolyId,
    cost: f32,
}

/// A tiled navmesh for open-world navigation.
///
/// Divides the world into rectangular tiles, each with its own `NavMesh`.
/// Supports streaming (load/unload tiles at runtime) and localized
/// re-baking (only rebuild the affected tile).
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(from = "TiledNavMeshData")]
pub struct TiledNavMesh {
    /// Size of each tile in world units.
    tile_size: f32,
    /// Loaded tiles.
    #[serde(serialize_with = "serialize_tile_map")]
    tiles: HashMap<TileCoord, NavTile>,
    /// Cross-tile connections (border polygon pairs).
    connections: Vec<TileConnection>,
    /// Query index derived from `tiles` and `connections`, rebuilt whenever
    /// either changes.
    #[serde(skip)]
    index: QueryIndex,
}

/// What a cross-tile query needs without walking every tile: each border
/// polygon's links to other tiles, and the heuristic scale.
#[derive(Debug, Clone, Default)]
struct QueryIndex {
    /// Polygon → (polygon in a neighbouring tile, centroid distance), in
    /// `connections` order.
    links: HashMap<GlobalPolyId, Vec<(GlobalPolyId, f32)>>,
    /// `min(1, cheapest polygon cost)` over all tiles, keeping the
    /// straight-line heuristic admissible.
    h_scale: f32,
}

/// Serialized form of [`TiledNavMesh`]; the query index is rebuilt on load.
#[derive(Deserialize)]
struct TiledNavMeshData {
    tile_size: f32,
    #[serde(deserialize_with = "deserialize_tile_map")]
    tiles: HashMap<TileCoord, NavTile>,
    connections: Vec<TileConnection>,
}

impl From<TiledNavMeshData> for TiledNavMesh {
    fn from(d: TiledNavMeshData) -> Self {
        let mut tiled = Self {
            tile_size: d.tile_size,
            tiles: d.tiles,
            connections: d.connections,
            index: QueryIndex::default(),
        };
        tiled.reindex();
        tiled
    }
}

fn serialize_tile_map<S>(
    map: &HashMap<TileCoord, NavTile>,
    serializer: S,
) -> Result<S::Ok, S::Error>
where
    S: serde::Serializer,
{
    use serde::ser::SerializeSeq;
    // Sorted so the output does not depend on `HashMap` iteration order.
    let mut entries: Vec<(&TileCoord, &NavTile)> = map.iter().collect();
    entries.sort_unstable_by_key(|(c, _)| (c.x, c.y));
    let mut seq = serializer.serialize_seq(Some(entries.len()))?;
    for (k, v) in entries {
        seq.serialize_element(&(*k, v))?;
    }
    seq.end()
}

fn deserialize_tile_map<'de, D>(deserializer: D) -> Result<HashMap<TileCoord, NavTile>, D::Error>
where
    D: serde::Deserializer<'de>,
{
    let entries: Vec<(TileCoord, NavTile)> = Vec::deserialize(deserializer)?;
    Ok(entries.into_iter().collect())
}

impl TiledNavMesh {
    /// Create a new tiled navmesh with the given tile size.
    #[cfg_attr(feature = "logging", instrument)]
    #[must_use]
    pub fn new(tile_size: f32) -> Self {
        Self {
            tile_size,
            tiles: HashMap::new(),
            connections: Vec::new(),
            index: QueryIndex {
                links: HashMap::new(),
                h_scale: 1.0,
            },
        }
    }

    /// Rebuild the query index after `tiles` or `connections` changed.
    /// Linear in the number of connections and tiles, not polygons.
    fn reindex(&mut self) {
        let links = &mut self.index.links;
        links.clear();
        for c in &self.connections {
            links.entry(c.from).or_default().push((c.to, c.cost));
            links.entry(c.to).or_default().push((c.from, c.cost));
        }
        self.index.h_scale = self
            .tiles
            .values()
            .map(|t| t.mesh.heuristic_scale())
            .fold(1.0, f32::min);
    }

    /// Tile size in world units.
    #[must_use]
    pub fn tile_size(&self) -> f32 {
        self.tile_size
    }

    /// Number of loaded tiles.
    #[must_use]
    pub fn tile_count(&self) -> usize {
        self.tiles.len()
    }

    /// Get the tile coordinate for a world position.
    #[must_use]
    pub fn world_to_tile(&self, pos: Vec2) -> TileCoord {
        TileCoord {
            x: (pos.x / self.tile_size).floor() as i32,
            y: (pos.y / self.tile_size).floor() as i32,
        }
    }

    /// Load (insert) a tile. If a tile already exists at this coordinate, it is
    /// replaced and its cross-tile connections are dropped (they refer to the
    /// old mesh's polygons).
    ///
    /// After loading, call `rebuild_connections()` (or
    /// `rebuild_tile_connections(coord)`) to update cross-tile connectivity.
    #[cfg_attr(feature = "logging", instrument(skip(self, mesh)))]
    pub fn load_tile(&mut self, coord: TileCoord, mesh: NavMesh) {
        let origin = Vec2::new(
            coord.x as f32 * self.tile_size,
            coord.y as f32 * self.tile_size,
        );
        if self.tiles.insert(coord, NavTile { mesh, origin }).is_some() {
            self.connections
                .retain(|c| c.from.tile != coord && c.to.tile != coord);
        }
        self.reindex();
    }

    /// Unload (remove) a tile.
    ///
    /// After unloading, call `rebuild_connections()` to update connectivity.
    pub fn unload_tile(&mut self, coord: TileCoord) -> bool {
        let removed = self.tiles.remove(&coord).is_some();
        if removed {
            // Remove connections involving this tile
            self.connections
                .retain(|c| c.from.tile != coord && c.to.tile != coord);
            self.reindex();
        }
        removed
    }

    /// Check if a tile is loaded.
    #[must_use]
    pub fn has_tile(&self, coord: TileCoord) -> bool {
        self.tiles.contains_key(&coord)
    }

    /// Get a tile's navmesh.
    #[must_use]
    pub fn get_tile(&self, coord: TileCoord) -> Option<&NavTile> {
        self.tiles.get(&coord)
    }

    /// Re-bake a single tile from new boundary geometry.
    ///
    /// Replaces the tile's navmesh with a freshly baked one and rebuilds
    /// only the connections involving this tile and its neighbors.
    /// Much cheaper than `rebuild_connections()` for the full mesh.
    ///
    /// `boundary` is in tile-local coordinates (origin at 0,0).
    #[cfg_attr(feature = "logging", instrument(skip(self, boundary)))]
    pub fn rebake_tile(&mut self, coord: TileCoord, boundary: &[Vec2]) {
        let mesh = NavMesh::bake(boundary);
        self.load_tile(coord, mesh);
        self.rebuild_tile_connections(coord);
    }

    /// Rebuild connections for a single tile and its neighbors.
    ///
    /// Cheaper than full `rebuild_connections()` when only one tile changed.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn rebuild_tile_connections(&mut self, coord: TileCoord) {
        // Remove old connections involving this tile
        self.connections
            .retain(|c| c.from.tile != coord && c.to.tile != coord);

        // Reconnect with all 4 neighbors (none past the edge of the i32 tile range)
        let neighbors = [
            (
                coord.x.checked_add(1).map(|x| TileCoord::new(x, coord.y)),
                Border::Right,
            ),
            (
                coord.x.checked_sub(1).map(|x| TileCoord::new(x, coord.y)),
                Border::Left,
            ),
            (
                coord.y.checked_add(1).map(|y| TileCoord::new(coord.x, y)),
                Border::Top,
            ),
            (
                coord.y.checked_sub(1).map(|y| TileCoord::new(coord.x, y)),
                Border::Bottom,
            ),
        ];

        for (neighbor, border) in neighbors {
            let Some(neighbor) = neighbor else {
                continue;
            };
            if !self.tiles.contains_key(&neighbor) {
                continue;
            }
            match border {
                Border::Right => self.connect_tiles(coord, neighbor, Border::Right),
                Border::Left => self.connect_tiles(neighbor, coord, Border::Right),
                Border::Top => self.connect_tiles(coord, neighbor, Border::Top),
                Border::Bottom => self.connect_tiles(neighbor, coord, Border::Top),
            }
        }
        self.reindex();
    }

    /// Rebuild cross-tile connections for all loaded tiles.
    ///
    /// Scans border polygons of adjacent tiles and connects two polygons when
    /// their edges on the shared tile border overlap with positive length
    /// (an edge counts as on the border when both endpoints lie within 5% of
    /// the tile size of the border line). Polygons that only touch at a
    /// point are not connected.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn rebuild_connections(&mut self) {
        self.connections.clear();

        // Sorted so connection order (and A* tie-breaking) is deterministic.
        let mut coords: Vec<TileCoord> = self.tiles.keys().copied().collect();
        coords.sort_unstable_by_key(|c| (c.x, c.y));

        for &coord in &coords {
            // Check right neighbor
            if let Some(x) = coord.x.checked_add(1) {
                let right = TileCoord::new(x, coord.y);
                if self.tiles.contains_key(&right) {
                    self.connect_tiles(coord, right, Border::Right);
                }
            }
            // Check top neighbor
            if let Some(y) = coord.y.checked_add(1) {
                let top = TileCoord::new(coord.x, y);
                if self.tiles.contains_key(&top) {
                    self.connect_tiles(coord, top, Border::Top);
                }
            }
        }
        self.reindex();
    }

    /// Find a path across tiles from start to goal (world positions).
    ///
    /// Performs a two-level search:
    /// 1. Find start/goal tiles and local polygons
    /// 2. A* across tiles using connections
    ///
    /// When start and goal are in the same tile, that tile's mesh is searched
    /// first; if its polygons are not connected locally, the search falls back
    /// to the cross-tile graph (the route may leave the tile and come back).
    /// Edge costs are centroid distance times the entered polygon's `cost`,
    /// as in [`NavMesh::find_path`].
    ///
    /// Returns the path as a sequence of world-space waypoints (polygon centroids).
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    #[must_use]
    pub fn find_path(&self, start: Vec2, goal: Vec2) -> Option<Vec<Vec2>> {
        let start_tile_coord = self.world_to_tile(start);
        let goal_tile_coord = self.world_to_tile(goal);

        let start_tile = self.tiles.get(&start_tile_coord)?;
        if !self.tiles.contains_key(&goal_tile_coord) {
            return None;
        }

        // If same tile, try local pathfinding first
        if start_tile_coord == goal_tile_coord {
            let local_start = start - start_tile.origin;
            let local_goal = goal - start_tile.origin;
            if let Some(poly_path) = start_tile.mesh.find_path(local_start, local_goal) {
                return Some(
                    poly_path
                        .iter()
                        .filter_map(|&id| start_tile.mesh.get_poly(id))
                        .map(|p| p.centroid() + start_tile.origin)
                        .collect(),
                );
            }
        }

        // Cross-tile (or locally disconnected): A* on the global graph
        self.cross_tile_path(start, goal, start_tile_coord, goal_tile_coord)
    }

    /// Cross-tile A* over `(tile, polygon)` nodes.
    ///
    /// Nodes are visited lazily — local neighbours from the tile's mesh,
    /// links to other tiles from the query index — so a query only touches
    /// the polygons it explores, however many tiles are loaded.
    fn cross_tile_path(
        &self,
        start: Vec2,
        goal: Vec2,
        start_tile: TileCoord,
        goal_tile: TileCoord,
    ) -> Option<Vec<Vec2>> {
        use std::collections::BinaryHeap;

        let st = self.tiles.get(&start_tile)?;
        let start_id = GlobalPolyId {
            tile: start_tile,
            local: st.mesh.find_poly_at(start - st.origin)?,
        };
        let gt = self.tiles.get(&goal_tile)?;
        let goal_id = GlobalPolyId {
            tile: goal_tile,
            local: gt.mesh.find_poly_at(goal - gt.origin)?,
        };
        let (start_pos, _) = self.poly_centroid_cost(start_id)?;
        let (goal_pos, _) = self.poly_centroid_cost(goal_id)?;
        let h = |p: Vec2| p.distance(goal_pos) * self.index.h_scale;

        struct Visit {
            g: f32,
            pos: Vec2,
            from: Option<GlobalPolyId>,
            closed: bool,
        }
        let mut visits: HashMap<GlobalPolyId, Visit> = HashMap::new();
        visits.insert(
            start_id,
            Visit {
                g: 0.0,
                pos: start_pos,
                from: None,
                closed: false,
            },
        );
        let mut open = BinaryHeap::new();
        open.push(TileNode {
            id: start_id,
            f: h(start_pos),
        });
        // (neighbour, step cost, centroid) of the node being expanded.
        let mut steps: Vec<(GlobalPolyId, f32, Vec2)> = Vec::new();

        while let Some(TileNode { id, .. }) = open.pop() {
            if id == goal_id {
                let mut path = Vec::new();
                let mut cur = Some(id);
                while let Some(c) = cur {
                    let v = visits.get(&c)?;
                    path.push(v.pos);
                    cur = v.from;
                }
                path.reverse();
                return Some(path);
            }
            let Some(visit) = visits.get_mut(&id) else {
                continue;
            };
            if visit.closed {
                continue;
            }
            visit.closed = true;
            let (g, pos) = (visit.g, visit.pos);

            // Edge costs are distance times the entered polygon's cost, as in
            // `NavMesh::find_path`; centroids are in world space.
            steps.clear();
            let is_closed = |n: &GlobalPolyId| visits.get(n).is_some_and(|v: &Visit| v.closed);
            if let Some(tile) = self.tiles.get(&id.tile)
                && let Some(poly) = tile.mesh.get_poly(id.local)
            {
                for &local in &poly.neighbors {
                    let n = GlobalPolyId {
                        tile: id.tile,
                        local,
                    };
                    if is_closed(&n) {
                        continue;
                    }
                    if let Some(np) = tile.mesh.get_poly(local) {
                        let npos = np.centroid() + tile.origin;
                        steps.push((n, pos.distance(npos) * np.cost, npos));
                    }
                }
            }
            for &(n, distance) in self.index.links.get(&id).map_or(&[][..], Vec::as_slice) {
                if is_closed(&n) {
                    continue;
                }
                if let Some((npos, cost)) = self.poly_centroid_cost(n) {
                    steps.push((n, distance * cost, npos));
                }
            }

            for &(n, step, npos) in &steps {
                let tentative = g + step;
                let v = visits.entry(n).or_insert(Visit {
                    g: f32::INFINITY,
                    pos: npos,
                    from: None,
                    closed: false,
                });
                if tentative < v.g {
                    v.g = tentative;
                    v.from = Some(id);
                    open.push(TileNode {
                        id: n,
                        f: tentative + h(npos),
                    });
                }
            }
        }

        None
    }

    /// World-space centroid and traversal cost of a polygon.
    #[inline]
    fn poly_centroid_cost(&self, id: GlobalPolyId) -> Option<(Vec2, f32)> {
        let tile = self.tiles.get(&id.tile)?;
        let poly = tile.mesh.get_poly(id.local)?;
        Some((poly.centroid() + tile.origin, poly.cost))
    }

    /// Connect border polygons between two adjacent tiles.
    ///
    /// `b` must be the right (`Border::Right`) or top (`Border::Top`)
    /// neighbour of `a`. Two polygons are connected when one of `a`'s edges on
    /// that border and one of `b`'s edges on the opposite border overlap with
    /// positive length.
    fn connect_tiles(&mut self, a: TileCoord, b: TileCoord, border: Border) {
        let (Some(tile_a), Some(tile_b)) = (self.tiles.get(&a), self.tiles.get(&b)) else {
            return;
        };

        let tile_size = self.tile_size;
        let threshold = tile_size * 0.05; // 5% tolerance for border matching

        // `b`'s local frame expressed in `a`'s, and the border `b` shares with `a`.
        // Derived from `tile_size` (not the origins) so it stays exact far from 0.
        let (offset, opposite) = match border {
            Border::Right => (Vec2::new(tile_size, 0.0), Border::Left),
            Border::Top => (Vec2::new(0.0, tile_size), Border::Bottom),
            Border::Left | Border::Bottom => return,
        };

        let polys_a = tile_a.mesh.polys();
        let polys_b = tile_b.mesh.polys();
        let edges_a = border_edges(polys_a, border, tile_size, threshold, Vec2::ZERO);
        if edges_a.is_empty() {
            return;
        }
        let edges_b = border_edges(polys_b, opposite, tile_size, threshold, offset);

        for group_a in edges_a.chunk_by(|x, y| x.0 == y.0) {
            let Some(poly_a) = group_a.first().and_then(|e| polys_a.get(e.0)) else {
                continue;
            };
            for group_b in edges_b.chunk_by(|x, y| x.0 == y.0) {
                let Some(poly_b) = group_b.first().and_then(|e| polys_b.get(e.0)) else {
                    continue;
                };
                let shares_edge = group_a.iter().any(|&(_, a0, a1)| {
                    group_b
                        .iter()
                        .any(|&(_, b0, b1)| edge_overlap(a0, a1, b0, b1).is_some())
                });
                if !shares_edge {
                    continue;
                }
                let cost =
                    (poly_a.centroid() + tile_a.origin).distance(poly_b.centroid() + tile_b.origin);
                self.connections.push(TileConnection {
                    from: GlobalPolyId {
                        tile: a,
                        local: poly_a.id,
                    },
                    to: GlobalPolyId {
                        tile: b,
                        local: poly_b.id,
                    },
                    cost,
                });
            }
        }
    }
}

/// Open-list entry of the cross-tile search (min-heap on `f`).
#[derive(Clone, Copy)]
struct TileNode {
    id: GlobalPolyId,
    f: f32,
}

impl PartialEq for TileNode {
    fn eq(&self, other: &Self) -> bool {
        self.f == other.f
    }
}

impl Eq for TileNode {}

impl PartialOrd for TileNode {
    fn partial_cmp(&self, other: &Self) -> Option<std::cmp::Ordering> {
        Some(self.cmp(other))
    }
}

impl Ord for TileNode {
    fn cmp(&self, other: &Self) -> std::cmp::Ordering {
        other
            .f
            .partial_cmp(&self.f)
            .unwrap_or(std::cmp::Ordering::Equal)
    }
}

#[derive(Debug, Clone, Copy)]
enum Border {
    Right,
    Top,
    Left,
    Bottom,
}

/// Snap `v` exactly onto the tile-local `border` line if it lies within
/// `threshold` of it.
#[inline]
fn snap_to_border(v: Vec2, border: Border, tile_size: f32, threshold: f32) -> Option<Vec2> {
    match border {
        Border::Right => ((v.x - tile_size).abs() < threshold).then_some(Vec2::new(tile_size, v.y)),
        Border::Left => (v.x.abs() < threshold).then_some(Vec2::new(0.0, v.y)),
        Border::Top => ((v.y - tile_size).abs() < threshold).then_some(Vec2::new(v.x, tile_size)),
        Border::Bottom => (v.y.abs() < threshold).then_some(Vec2::new(v.x, 0.0)),
    }
}

/// Edges of `polys` lying on the tile-local `border` (both endpoints within
/// `threshold` of the border line), snapped onto that line and shifted by
/// `offset`. Each edge is tagged with its polygon's index; polygons appear in
/// order, so each polygon's edges are contiguous.
fn border_edges(
    polys: &[NavPoly],
    border: Border,
    tile_size: f32,
    threshold: f32,
    offset: Vec2,
) -> Vec<(usize, Vec2, Vec2)> {
    let mut edges = Vec::new();
    for (i, poly) in polys.iter().enumerate() {
        let verts = &poly.vertices;
        let n = verts.len();
        for k in 0..n {
            let (Some(p), Some(q)) = (
                snap_to_border(verts[k], border, tile_size, threshold),
                snap_to_border(verts[(k + 1) % n], border, tile_size, threshold),
            ) else {
                continue;
            };
            edges.push((i, p + offset, q + offset));
        }
    }
    edges
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::mesh::NavPoly;

    fn make_tile_mesh() -> NavMesh {
        // Simple square polygon from (0,0) to (10,10)
        let mut mesh = NavMesh::new();
        mesh.add_poly(NavPoly {
            id: NavPolyId(0),
            vertices: vec![
                Vec2::ZERO,
                Vec2::new(10.0, 0.0),
                Vec2::new(10.0, 10.0),
                Vec2::new(0.0, 10.0),
            ],
            neighbors: vec![],
            cost: 1.0,
            layer: 0,
        });
        mesh
    }

    #[test]
    fn tiled_basic() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        assert_eq!(tiled.tile_count(), 1);
        assert!(tiled.has_tile(TileCoord::new(0, 0)));
    }

    #[test]
    fn tiled_world_to_tile() {
        let tiled = TiledNavMesh::new(10.0);
        assert_eq!(
            tiled.world_to_tile(Vec2::new(5.0, 5.0)),
            TileCoord::new(0, 0)
        );
        assert_eq!(
            tiled.world_to_tile(Vec2::new(15.0, 5.0)),
            TileCoord::new(1, 0)
        );
        assert_eq!(
            tiled.world_to_tile(Vec2::new(-5.0, -5.0)),
            TileCoord::new(-1, -1)
        );
    }

    #[test]
    fn tiled_same_tile_path() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        let path = tiled.find_path(Vec2::new(2.0, 2.0), Vec2::new(8.0, 8.0));
        assert!(path.is_some());
    }

    #[test]
    fn tiled_unload() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        assert!(tiled.unload_tile(TileCoord::new(0, 0)));
        assert!(!tiled.has_tile(TileCoord::new(0, 0)));
        assert_eq!(tiled.tile_count(), 0);
    }

    #[test]
    fn tiled_unload_nonexistent() {
        let mut tiled = TiledNavMesh::new(10.0);
        assert!(!tiled.unload_tile(TileCoord::new(0, 0)));
    }

    #[test]
    fn tiled_cross_tile_path() {
        let mut tiled = TiledNavMesh::new(10.0);

        // Two tiles side by side, each with a square polygon
        // Tile (0,0): polygon with vertex at (10,0)-(10,10) on right border
        // Tile (1,0): polygon with vertex at (0,0)-(0,10) on left border (= world 10,0-10,10)
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        tiled.load_tile(TileCoord::new(1, 0), make_tile_mesh());
        tiled.rebuild_connections();

        let path = tiled.find_path(Vec2::new(5.0, 5.0), Vec2::new(15.0, 5.0));
        assert!(path.is_some());
        let path = path.unwrap();
        assert!(path.len() >= 2);
    }

    #[test]
    fn tiled_no_path_unloaded_tile() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        // Goal is in unloaded tile
        assert!(
            tiled
                .find_path(Vec2::new(5.0, 5.0), Vec2::new(25.0, 5.0))
                .is_none()
        );
    }

    #[test]
    fn tiled_serde_roundtrip() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        let json = serde_json::to_string(&tiled).unwrap();
        let deserialized: TiledNavMesh = serde_json::from_str(&json).unwrap();
        assert_eq!(deserialized.tile_count(), 1);
    }

    #[test]
    fn tile_coord_new() {
        let tc = TileCoord::new(3, -2);
        assert_eq!(tc.x, 3);
        assert_eq!(tc.y, -2);
    }

    #[test]
    fn rebake_tile() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        assert_eq!(
            tiled
                .get_tile(TileCoord::new(0, 0))
                .unwrap()
                .mesh
                .poly_count(),
            1
        );

        // Rebake with a triangle
        tiled.rebake_tile(
            TileCoord::new(0, 0),
            &[Vec2::ZERO, Vec2::new(10.0, 0.0), Vec2::new(5.0, 10.0)],
        );
        assert!(tiled.has_tile(TileCoord::new(0, 0)));
        // Poly count may differ after rebake
        assert!(
            tiled
                .get_tile(TileCoord::new(0, 0))
                .unwrap()
                .mesh
                .poly_count()
                >= 1
        );
    }

    #[test]
    fn rebuild_tile_connections_local() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        tiled.load_tile(TileCoord::new(1, 0), make_tile_mesh());
        tiled.rebuild_connections();

        // Rebake one tile — connections should still work
        tiled.rebake_tile(
            TileCoord::new(0, 0),
            &[
                Vec2::ZERO,
                Vec2::new(10.0, 0.0),
                Vec2::new(10.0, 10.0),
                Vec2::new(0.0, 10.0),
            ],
        );

        let path = tiled.find_path(Vec2::new(5.0, 5.0), Vec2::new(15.0, 5.0));
        assert!(path.is_some());
    }

    // ---- 1.1.0 audit regressions ----

    fn rect_poly(id: u32, min: Vec2, max: Vec2, cost: f32) -> NavPoly {
        NavPoly {
            id: NavPolyId(id),
            vertices: vec![min, Vec2::new(max.x, min.y), max, Vec2::new(min.x, max.y)],
            neighbors: vec![],
            cost,
            layer: 0,
        }
    }

    fn mesh_of(polys: Vec<NavPoly>) -> NavMesh {
        let mut mesh = NavMesh::new();
        for p in polys {
            mesh.add_poly(p);
        }
        mesh
    }

    #[test]
    fn tiled_connects_partial_border_overlap_without_shared_vertices() {
        let mut tiled = TiledNavMesh::new(10.0);
        // Shares the 6-unit border segment y in [2, 8] but no vertex with the neighbour.
        tiled.load_tile(
            TileCoord::new(0, 0),
            mesh_of(vec![rect_poly(
                0,
                Vec2::new(0.0, 2.0),
                Vec2::new(10.0, 8.0),
                1.0,
            )]),
        );
        tiled.load_tile(TileCoord::new(1, 0), make_tile_mesh());
        tiled.rebuild_connections();
        assert!(
            tiled
                .find_path(Vec2::new(5.0, 5.0), Vec2::new(15.0, 5.0))
                .is_some()
        );
    }

    #[test]
    fn tiled_does_not_connect_polys_touching_at_a_corner() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(
            TileCoord::new(0, 0),
            mesh_of(vec![rect_poly(0, Vec2::ZERO, Vec2::new(10.0, 5.0), 1.0)]),
        );
        tiled.load_tile(
            TileCoord::new(1, 0),
            mesh_of(vec![rect_poly(
                0,
                Vec2::new(0.0, 5.0),
                Vec2::new(10.0, 10.0),
                1.0,
            )]),
        );
        tiled.rebuild_connections();
        assert!(
            tiled.connections.is_empty(),
            "corner contact is not a portal"
        );
        assert!(
            tiled
                .find_path(Vec2::new(5.0, 2.0), Vec2::new(15.0, 8.0))
                .is_none()
        );
    }

    #[test]
    fn tiled_same_tile_falls_back_to_cross_tile_route() {
        let mut tiled = TiledNavMesh::new(10.0);
        // Two disconnected strips in tile (0,0), joined only through tile (1,0).
        tiled.load_tile(
            TileCoord::new(0, 0),
            mesh_of(vec![
                rect_poly(0, Vec2::ZERO, Vec2::new(10.0, 4.0), 1.0),
                rect_poly(1, Vec2::new(0.0, 6.0), Vec2::new(10.0, 10.0), 1.0),
            ]),
        );
        tiled.load_tile(TileCoord::new(1, 0), make_tile_mesh());
        tiled.rebuild_connections();

        let path = tiled
            .find_path(Vec2::new(5.0, 2.0), Vec2::new(5.0, 8.0))
            .expect("route through the neighbouring tile");
        assert!(path.iter().any(|p| p.x > 10.0), "detours via tile (1,0)");
        // Waypoints are polygon centroids: lower strip first, upper strip last.
        assert_eq!(path.first().copied(), Some(Vec2::new(5.0, 2.0)));
        assert_eq!(path.last().copied(), Some(Vec2::new(5.0, 8.0)));
    }

    #[test]
    fn tiled_cross_tile_respects_poly_cost() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        // Middle tile: the shorter upper strip is very expensive.
        let mut upper = rect_poly(0, Vec2::new(0.0, 4.0), Vec2::new(10.0, 10.0), 100.0);
        upper.neighbors = vec![NavPolyId(1)];
        let mut lower = rect_poly(1, Vec2::ZERO, Vec2::new(10.0, 4.0), 1.0);
        lower.neighbors = vec![NavPolyId(0)];
        tiled.load_tile(TileCoord::new(1, 0), mesh_of(vec![upper, lower]));
        tiled.load_tile(TileCoord::new(2, 0), make_tile_mesh());
        tiled.rebuild_connections();

        let path = tiled
            .find_path(Vec2::new(5.0, 5.0), Vec2::new(25.0, 5.0))
            .expect("path");
        assert_eq!(path.len(), 3);
        // Lower strip centroid (15, 2), not the expensive upper one (15, 7).
        assert!((path[1] - Vec2::new(15.0, 2.0)).length() < 1e-4, "{path:?}");
    }

    #[test]
    fn tiled_cross_tile_cheap_polys_stay_optimal() {
        // Cheap (cost < 1) detour must still win: the heuristic is scaled down.
        let mut tiled = TiledNavMesh::new(10.0);
        // Tile (0,0): start strip at the bottom, cheap column on the left.
        let mut start = rect_poly(0, Vec2::new(2.0, 0.0), Vec2::new(10.0, 2.0), 1.0);
        start.neighbors = vec![NavPolyId(1)];
        let mut column = rect_poly(1, Vec2::ZERO, Vec2::new(2.0, 10.0), 0.01);
        column.neighbors = vec![NavPolyId(0), NavPolyId(2)];
        let mut top = rect_poly(2, Vec2::new(2.0, 8.0), Vec2::new(10.0, 10.0), 0.01);
        top.neighbors = vec![NavPolyId(1)];
        tiled.load_tile(TileCoord::new(0, 0), mesh_of(vec![start, column, top]));
        // Tile (1,0): direct strip at the bottom (total 11.75 vs 9.62 via the
        // column — but an unscaled heuristic pops the goal through it first),
        // goal block on top.
        let mut direct = rect_poly(0, Vec2::ZERO, Vec2::new(10.0, 2.0), 0.75);
        direct.neighbors = vec![NavPolyId(1)];
        let mut goal = rect_poly(1, Vec2::new(0.0, 2.0), Vec2::new(10.0, 10.0), 1.0);
        goal.neighbors = vec![NavPolyId(0)];
        tiled.load_tile(TileCoord::new(1, 0), mesh_of(vec![direct, goal]));
        tiled.rebuild_connections();

        let path = tiled
            .find_path(Vec2::new(6.0, 1.0), Vec2::new(15.0, 6.0))
            .expect("path");
        // Optimal route climbs the cheap column: start strip → column → top → goal.
        let expected = [
            Vec2::new(6.0, 1.0),
            Vec2::new(1.0, 5.0),
            Vec2::new(6.0, 9.0),
            Vec2::new(15.0, 6.0),
        ];
        assert_eq!(path.len(), expected.len(), "{path:?}");
        for (p, e) in path.iter().zip(expected) {
            assert!((*p - e).length() < 1e-4, "{path:?}");
        }
    }

    #[test]
    fn tiled_load_tile_replacement_drops_stale_connections() {
        let mut tiled = TiledNavMesh::new(10.0);
        tiled.load_tile(TileCoord::new(0, 0), make_tile_mesh());
        tiled.load_tile(TileCoord::new(1, 0), make_tile_mesh());
        tiled.rebuild_connections();
        assert!(!tiled.connections.is_empty());

        // Replace with a mesh that no longer reaches the border.
        tiled.load_tile(
            TileCoord::new(0, 0),
            mesh_of(vec![rect_poly(
                0,
                Vec2::new(1.0, 1.0),
                Vec2::new(4.0, 4.0),
                1.0,
            )]),
        );
        assert!(
            tiled
                .connections
                .iter()
                .all(|c| c.from.tile != TileCoord::new(0, 0) && c.to.tile != TileCoord::new(0, 0))
        );
        assert!(
            tiled
                .find_path(Vec2::new(2.0, 2.0), Vec2::new(15.0, 5.0))
                .is_none()
        );
    }

    #[test]
    fn tiled_extreme_tile_coords_do_not_overflow() {
        let mut tiled = TiledNavMesh::new(10.0);
        let far = tiled.world_to_tile(Vec2::new(1e30, -1e30));
        assert_eq!(far, TileCoord::new(i32::MAX, i32::MIN));
        tiled.load_tile(far, make_tile_mesh());
        tiled.load_tile(TileCoord::new(i32::MIN, i32::MAX), make_tile_mesh());
        tiled.rebuild_connections();
        tiled.rebuild_tile_connections(far);
        tiled.rebuild_tile_connections(TileCoord::new(i32::MIN, i32::MAX));
        tiled.rebake_tile(
            far,
            &[
                Vec2::ZERO,
                Vec2::new(10.0, 0.0),
                Vec2::new(10.0, 10.0),
                Vec2::new(0.0, 10.0),
            ],
        );
        assert_eq!(tiled.tile_count(), 2);
    }

    /// Same tiles loaded in different orders must give identical graphs/paths.
    #[test]
    fn tiled_results_independent_of_hash_order() {
        let coords = [
            TileCoord::new(0, 0),
            TileCoord::new(1, 0),
            TileCoord::new(0, 1),
            TileCoord::new(1, 1),
            TileCoord::new(2, 0),
            TileCoord::new(2, 1),
        ];
        let build = |rot: usize| {
            let mut tiled = TiledNavMesh::new(10.0);
            for i in 0..coords.len() {
                tiled.load_tile(coords[(i + rot) % coords.len()], make_tile_mesh());
            }
            tiled.rebuild_connections();
            tiled
        };
        let reference = build(0);
        let ref_path = reference.find_path(Vec2::new(5.0, 5.0), Vec2::new(25.0, 15.0));
        let ref_json = serde_json::to_string(&reference).unwrap();
        for attempt in 0..24 {
            let tiled = build(attempt % coords.len());
            assert_eq!(
                tiled.find_path(Vec2::new(5.0, 5.0), Vec2::new(25.0, 15.0)),
                ref_path
            );
            assert_eq!(serde_json::to_string(&tiled).unwrap(), ref_json);
        }
    }

    // ---- query cost -----------------------------------------------------------

    /// Loaded tiles in ascending `(x, y)` order.
    fn sorted_tiles(tiled: &TiledNavMesh) -> Vec<(TileCoord, &NavTile)> {
        let mut tiles: Vec<(TileCoord, &NavTile)> =
            tiled.tiles.iter().map(|(&c, t)| (c, t)).collect();
        tiles.sort_unstable_by_key(|(c, _)| (c.x, c.y));
        tiles
    }

    /// The 1.0 search, kept as a reference: builds the global polygon graph
    /// of every loaded tile per query, then runs A*.
    fn reference_cross_tile_path(
        tiled: &TiledNavMesh,
        start: Vec2,
        goal: Vec2,
        start_tile: TileCoord,
        goal_tile: TileCoord,
    ) -> Option<Vec<Vec2>> {
        use std::cmp::Ordering;
        use std::collections::BinaryHeap;

        // Find start and goal polygons first (cheap; skips graph building
        // for off-mesh queries)
        let st = tiled.tiles.get(&start_tile)?;
        let start_poly = st.mesh.find_poly_at(start - st.origin)?;
        let gt = tiled.tiles.get(&goal_tile)?;
        let goal_poly = gt.mesh.find_poly_at(goal - gt.origin)?;

        // Build a simple global node list: (tile, local_poly_id) -> global index.
        // Tiles are visited in sorted order so node indices — and therefore A*
        // tie-breaking — are deterministic.
        let tiles = sorted_tiles(tiled);
        let mut node_positions: Vec<Vec2> = Vec::new();
        let mut node_costs: Vec<f32> = Vec::new();
        let mut tile_node_map: HashMap<GlobalPolyId, usize> = HashMap::new();
        let mut min_cost = f32::INFINITY;

        for &(coord, tile) in &tiles {
            for poly in tile.mesh.polys() {
                let gid = GlobalPolyId {
                    tile: coord,
                    local: poly.id,
                };
                tile_node_map.insert(gid, node_positions.len());
                node_positions.push(poly.centroid() + tile.origin);
                node_costs.push(poly.cost);
                min_cost = min_cost.min(poly.cost);
            }
        }

        if node_positions.is_empty() {
            return None;
        }

        let start_idx = *tile_node_map.get(&GlobalPolyId {
            tile: start_tile,
            local: start_poly,
        })?;
        let goal_idx = *tile_node_map.get(&GlobalPolyId {
            tile: goal_tile,
            local: goal_poly,
        })?;

        // Edge costs are `distance * cost` of the entered polygon (as in
        // `NavMesh::find_path`), so the straight-line heuristic is only
        // admissible when scaled by the cheapest polygon cost below 1.
        let h_scale = if min_cost < 1.0 {
            min_cost.max(0.0)
        } else {
            1.0
        };

        // Build adjacency: local neighbors + cross-tile connections
        let n = node_positions.len();
        let mut adj: Vec<Vec<(usize, f32)>> = vec![Vec::new(); n];

        // Local neighbors
        for &(coord, tile) in &tiles {
            for poly in tile.mesh.polys() {
                let gid = GlobalPolyId {
                    tile: coord,
                    local: poly.id,
                };
                let Some(&from_idx) = tile_node_map.get(&gid) else {
                    continue;
                };
                for &neighbor_id in &poly.neighbors {
                    let ngid = GlobalPolyId {
                        tile: coord,
                        local: neighbor_id,
                    };
                    if let Some(&to_idx) = tile_node_map.get(&ngid) {
                        let cost = node_positions[from_idx].distance(node_positions[to_idx])
                            * node_costs[to_idx];
                        adj[from_idx].push((to_idx, cost));
                    }
                }
            }
        }

        // Cross-tile connections (stored cost is the centroid distance)
        for conn in &tiled.connections {
            if let (Some(&from_idx), Some(&to_idx)) =
                (tile_node_map.get(&conn.from), tile_node_map.get(&conn.to))
            {
                adj[from_idx].push((to_idx, conn.cost * node_costs[to_idx]));
                adj[to_idx].push((from_idx, conn.cost * node_costs[from_idx]));
            }
        }

        // A*
        #[derive(Clone, Copy)]
        struct AStarNode {
            idx: usize,
            f: f32,
        }

        impl PartialEq for AStarNode {
            fn eq(&self, other: &Self) -> bool {
                self.f == other.f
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
                other.f.partial_cmp(&self.f).unwrap_or(Ordering::Equal)
            }
        }

        let mut g = vec![f32::INFINITY; n];
        let mut came_from: Vec<Option<usize>> = vec![None; n];
        let mut closed = vec![false; n];
        let mut open = BinaryHeap::new();

        g[start_idx] = 0.0;
        let goal_pos = node_positions[goal_idx];
        let h = node_positions[start_idx].distance(goal_pos) * h_scale;
        open.push(AStarNode {
            idx: start_idx,
            f: h,
        });

        while let Some(current) = open.pop() {
            if current.idx == goal_idx {
                // Reconstruct path
                let mut path = Vec::new();
                let mut cur = goal_idx;
                loop {
                    path.push(node_positions[cur]);
                    match came_from[cur] {
                        Some(prev) => cur = prev,
                        None => break,
                    }
                }
                path.reverse();
                return Some(path);
            }

            if closed[current.idx] {
                continue;
            }
            closed[current.idx] = true;

            for &(ni, cost) in &adj[current.idx] {
                if closed[ni] {
                    continue;
                }
                let tg = g[current.idx] + cost;
                if tg < g[ni] {
                    g[ni] = tg;
                    came_from[ni] = Some(current.idx);
                    let h = node_positions[ni].distance(goal_pos) * h_scale;
                    open.push(AStarNode { idx: ni, f: tg + h });
                }
            }
        }

        None
    }

    /// A 4x4 grid of square polygons with holes and random costs.
    fn random_tile_mesh(next: &mut impl FnMut(u32) -> u32) -> NavMesh {
        let mut ids = [None; 16];
        let mut count = 0;
        for slot in &mut ids {
            if next(10) < 8 {
                *slot = Some(count);
                count += 1;
            }
        }
        let mut polys = Vec::new();
        for (cell, id) in ids.iter().enumerate() {
            let Some(id) = *id else { continue };
            let (i, j) = ((cell % 4) as f32, (cell / 4) as f32);
            let mut p = rect_poly(
                id,
                Vec2::new(i * 2.5, j * 2.5),
                Vec2::new(i * 2.5 + 2.5, j * 2.5 + 2.5),
                0.3 + next(30) as f32 / 10.0,
            );
            let (ci, cj) = (cell % 4, cell / 4);
            let around = [
                (ci > 0).then(|| cell - 1),
                (ci < 3).then(|| cell + 1),
                (cj > 0).then(|| cell - 4),
                (cj < 3).then(|| cell + 4),
            ];
            p.neighbors = around
                .into_iter()
                .flatten()
                .filter_map(|n| ids[n].map(NavPolyId))
                .collect();
            polys.push(p);
        }
        mesh_of(polys)
    }

    #[test]
    fn tiled_search_matches_global_graph_search() {
        // The lazy search must return exactly what building the whole graph
        // returned, on random worlds and after streaming edits.
        let mut seed = 0x5eed_u32;
        let mut next = |n: u32| {
            seed = seed.wrapping_mul(1_664_525).wrapping_add(1_013_904_223);
            (seed >> 8) % n
        };
        let mut found = 0;
        for trial in 0..6 {
            let mut tiled = TiledNavMesh::new(10.0);
            for y in 0..4 {
                for x in 0..5 {
                    if next(10) < 9 {
                        tiled.load_tile(TileCoord::new(x, y), random_tile_mesh(&mut next));
                    }
                }
            }
            tiled.rebuild_connections();
            for edit in 0..3 {
                if edit == 1 {
                    tiled.unload_tile(TileCoord::new(next(5) as i32, next(4) as i32));
                } else if edit == 2 {
                    let coord = TileCoord::new(next(5) as i32, next(4) as i32);
                    tiled.load_tile(coord, random_tile_mesh(&mut next));
                    tiled.rebuild_tile_connections(coord);
                }
                for _ in 0..25 {
                    let s = Vec2::new(next(500) as f32 / 10.0, next(400) as f32 / 10.0);
                    let g = Vec2::new(next(500) as f32 / 10.0, next(400) as f32 / 10.0);
                    let (st, gt) = (tiled.world_to_tile(s), tiled.world_to_tile(g));
                    let got = tiled.cross_tile_path(s, g, st, gt);
                    let want = reference_cross_tile_path(&tiled, s, g, st, gt);
                    assert_eq!(got, want, "trial {trial} edit {edit}: {s:?} -> {g:?}");
                    found += usize::from(got.is_some());
                }
            }
        }
        assert!(found > 100, "{found}");
    }

    #[test]
    fn tiled_deserialized_mesh_rebuilds_its_query_index() {
        let mut tiled = TiledNavMesh::new(10.0);
        for x in 0..3 {
            tiled.load_tile(TileCoord::new(x, 0), make_tile_mesh());
        }
        tiled.rebuild_connections();
        let back: TiledNavMesh =
            serde_json::from_str(&serde_json::to_string(&tiled).unwrap()).unwrap();
        let (s, g) = (Vec2::new(5.0, 5.0), Vec2::new(25.0, 5.0));
        assert!(tiled.find_path(s, g).is_some());
        assert_eq!(back.find_path(s, g), tiled.find_path(s, g));
    }
}
