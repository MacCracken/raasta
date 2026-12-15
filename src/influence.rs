//! Influence maps — overlay grids for danger zones, strategic value, and cost annotations.

use hisab::Vec2;
use serde::{Deserialize, Serialize};

#[cfg(feature = "logging")]
use tracing::instrument;

/// A 2D influence map grid for annotating areas with scalar values.
///
/// Useful for danger zones, strategic value overlays, scent trails,
/// or any spatial cost annotation that affects pathfinding or AI decisions.
///
/// Deserialization validates the data: `cell_size` must be positive and
/// `values` must hold exactly `width * height` entries.
#[derive(Debug, Clone, Serialize, Deserialize)]
#[serde(try_from = "InfluenceMapData")]
pub struct InfluenceMap {
    width: usize,
    height: usize,
    cell_size: f32,
    values: Vec<f32>,
}

/// Unvalidated serialized form of [`InfluenceMap`] (same field layout).
#[derive(Deserialize)]
struct InfluenceMapData {
    width: usize,
    height: usize,
    cell_size: f32,
    values: Vec<f32>,
}

impl TryFrom<InfluenceMapData> for InfluenceMap {
    type Error = String;

    fn try_from(data: InfluenceMapData) -> Result<Self, Self::Error> {
        if data.cell_size.is_nan() || data.cell_size <= 0.0 {
            return Err(format!(
                "influence map cell_size must be positive, got {}",
                data.cell_size
            ));
        }
        let expected = data.width.checked_mul(data.height).ok_or_else(|| {
            format!(
                "influence map dimensions {}x{} overflow",
                data.width, data.height
            )
        })?;
        if data.values.len() != expected {
            return Err(format!(
                "influence map has {} values, expected {expected} ({}x{})",
                data.values.len(),
                data.width,
                data.height
            ));
        }
        Ok(Self {
            width: data.width,
            height: data.height,
            cell_size: data.cell_size,
            values: data.values,
        })
    }
}

impl InfluenceMap {
    /// Create a new influence map initialized to zero.
    ///
    /// A non-positive or NaN `cell_size` is clamped to `f32::EPSILON`. If
    /// `width * height` overflows `usize`, an empty `0 x 0` map is returned
    /// instead of panicking.
    #[must_use]
    pub fn new(width: usize, height: usize, cell_size: f32) -> Self {
        let cell_size = cell_size.max(f32::EPSILON);
        match width.checked_mul(height) {
            Some(len) => Self {
                width,
                height,
                cell_size,
                values: vec![0.0; len],
            },
            None => Self {
                width: 0,
                height: 0,
                cell_size,
                values: Vec::new(),
            },
        }
    }

    /// Grid width in cells.
    #[must_use]
    pub fn width(&self) -> usize {
        self.width
    }

    /// Grid height in cells.
    #[must_use]
    pub fn height(&self) -> usize {
        self.height
    }

    /// Cell size in world units.
    #[must_use]
    pub fn cell_size(&self) -> f32 {
        self.cell_size
    }

    /// Get the influence value at grid coordinates.
    #[inline]
    #[must_use]
    pub fn get(&self, x: usize, y: usize) -> f32 {
        self.index(x, y).map(|i| self.values[i]).unwrap_or(0.0)
    }

    /// Set the influence value at grid coordinates.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn set(&mut self, x: usize, y: usize, value: f32) {
        if let Some(i) = self.index(x, y) {
            self.values[i] = value;
        }
    }

    /// Add to the influence value at grid coordinates.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn add(&mut self, x: usize, y: usize, delta: f32) {
        if let Some(i) = self.index(x, y) {
            self.values[i] += delta;
        }
    }

    /// Sample the influence at a world position (the cell containing it).
    ///
    /// Returns 0.0 for positions outside the map, including negative and NaN
    /// coordinates.
    #[must_use]
    pub fn sample(&self, pos: Vec2) -> f32 {
        let fx = pos.x / self.cell_size;
        let fy = pos.y / self.cell_size;
        // Negated comparison also rejects NaN; `as usize` would map both to 0.
        if !(fx >= 0.0 && fy >= 0.0) {
            return 0.0;
        }
        self.get(fx as usize, fy as usize)
    }

    /// Apply a circular stamp — add `value` to all cells within `radius` of `center`.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn stamp_circle(&mut self, center: Vec2, radius: f32, value: f32) {
        let min_x = ((center.x - radius) / self.cell_size).floor().max(0.0) as usize;
        let max_x = ((center.x + radius) / self.cell_size)
            .ceil()
            .min(self.width as f32 - 1.0) as usize;
        let min_y = ((center.y - radius) / self.cell_size).floor().max(0.0) as usize;
        let max_y = ((center.y + radius) / self.cell_size)
            .ceil()
            .min(self.height as f32 - 1.0) as usize;
        let r_sq = radius * radius;

        for y in min_y..=max_y {
            for x in min_x..=max_x {
                let cx = (x as f32 + 0.5) * self.cell_size;
                let cy = (y as f32 + 0.5) * self.cell_size;
                let dx = cx - center.x;
                let dy = cy - center.y;
                if dx * dx + dy * dy <= r_sq {
                    self.add(x, y, value);
                }
            }
        }
    }

    /// Decay all values toward zero by `factor` (0.0..1.0).
    /// Each value becomes `value * factor`.
    ///
    /// `factor` is clamped to `0.0..=1.0`; a NaN factor leaves the map unchanged.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn decay(&mut self, factor: f32) {
        if factor.is_nan() {
            return;
        }
        let factor = factor.clamp(0.0, 1.0);
        for v in &mut self.values {
            *v *= factor;
        }
    }

    /// Reset all values to zero.
    #[cfg_attr(feature = "logging", instrument(skip(self)))]
    pub fn clear(&mut self) {
        self.values.fill(0.0);
    }

    /// Get the raw values slice.
    #[must_use]
    pub fn values(&self) -> &[f32] {
        &self.values
    }

    /// Maximum value in the map (0.0 for an empty map).
    #[must_use]
    pub fn max_value(&self) -> f32 {
        if self.values.is_empty() {
            return 0.0;
        }
        self.values
            .iter()
            .cloned()
            .fold(f32::NEG_INFINITY, f32::max)
    }

    /// Minimum value in the map (0.0 for an empty map).
    #[must_use]
    pub fn min_value(&self) -> f32 {
        if self.values.is_empty() {
            return 0.0;
        }
        self.values.iter().cloned().fold(f32::INFINITY, f32::min)
    }

    #[inline]
    fn index(&self, x: usize, y: usize) -> Option<usize> {
        if x < self.width && y < self.height {
            Some(y * self.width + x)
        } else {
            None
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn new_initializes_to_zero() {
        let map = InfluenceMap::new(4, 4, 1.0);
        for &v in map.values() {
            assert!((v).abs() < f32::EPSILON);
        }
    }

    #[test]
    fn get_set() {
        let mut map = InfluenceMap::new(4, 4, 1.0);
        map.set(2, 3, 5.0);
        assert!((map.get(2, 3) - 5.0).abs() < f32::EPSILON);
        assert!((map.get(0, 0)).abs() < f32::EPSILON);
    }

    #[test]
    fn add_accumulates() {
        let mut map = InfluenceMap::new(4, 4, 1.0);
        map.add(1, 1, 3.0);
        map.add(1, 1, 2.0);
        assert!((map.get(1, 1) - 5.0).abs() < f32::EPSILON);
    }

    #[test]
    fn sample_world_position() {
        let mut map = InfluenceMap::new(10, 10, 2.0);
        map.set(1, 1, 7.0);
        // World position (2.5, 2.5) / cell_size 2.0 = cell (1, 1)
        let v = map.sample(Vec2::new(2.5, 2.5));
        assert!((v - 7.0).abs() < f32::EPSILON);
    }

    #[test]
    fn stamp_circle_affects_nearby_cells() {
        let mut map = InfluenceMap::new(10, 10, 1.0);
        map.stamp_circle(Vec2::new(5.0, 5.0), 1.5, 1.0);

        // Center cell should be affected
        assert!(map.get(5, 5) > 0.0);
        // Far corner should not be affected
        assert!((map.get(0, 0)).abs() < f32::EPSILON);
    }

    #[test]
    fn decay_reduces_values() {
        let mut map = InfluenceMap::new(4, 4, 1.0);
        map.set(0, 0, 10.0);
        map.decay(0.5);
        assert!((map.get(0, 0) - 5.0).abs() < f32::EPSILON);
    }

    #[test]
    fn clear_resets_all() {
        let mut map = InfluenceMap::new(4, 4, 1.0);
        map.set(0, 0, 10.0);
        map.set(3, 3, 20.0);
        map.clear();
        for &v in map.values() {
            assert!((v).abs() < f32::EPSILON);
        }
    }

    #[test]
    fn max_min_values() {
        let mut map = InfluenceMap::new(4, 4, 1.0);
        map.set(0, 0, -5.0);
        map.set(1, 1, 10.0);
        map.set(2, 2, 3.0);
        assert!((map.max_value() - 10.0).abs() < f32::EPSILON);
        assert!((map.min_value() - (-5.0)).abs() < f32::EPSILON);
    }

    #[test]
    fn out_of_bounds_returns_zero() {
        let map = InfluenceMap::new(4, 4, 1.0);
        assert!((map.get(10, 10)).abs() < f32::EPSILON);
        assert!((map.get(4, 0)).abs() < f32::EPSILON);
        assert!((map.get(0, 4)).abs() < f32::EPSILON);
    }

    #[test]
    fn serde_roundtrip() {
        let mut map = InfluenceMap::new(3, 3, 2.0);
        map.set(1, 1, 42.0);

        let json = serde_json::to_string(&map).expect("serialize");
        let map2: InfluenceMap = serde_json::from_str(&json).expect("deserialize");

        assert_eq!(map2.width(), 3);
        assert_eq!(map2.height(), 3);
        assert!((map2.cell_size() - 2.0).abs() < f32::EPSILON);
        assert!((map2.get(1, 1) - 42.0).abs() < f32::EPSILON);
    }

    // ---- 1.1.0 audit regressions ----

    #[test]
    fn sample_outside_map_returns_zero() {
        let mut map = InfluenceMap::new(4, 4, 1.0);
        map.set(0, 0, 7.0);
        assert_eq!(map.sample(Vec2::new(-3.0, -3.0)), 0.0);
        assert_eq!(map.sample(Vec2::new(-0.5, 0.5)), 0.0);
        assert_eq!(map.sample(Vec2::new(0.5, -0.5)), 0.0);
        assert_eq!(map.sample(Vec2::new(f32::NAN, 0.5)), 0.0);
        assert_eq!(map.sample(Vec2::new(0.5, f32::NAN)), 0.0);
        assert_eq!(map.sample(Vec2::new(f32::NEG_INFINITY, 0.5)), 0.0);
        assert_eq!(map.sample(Vec2::new(4.5, 0.5)), 0.0);
        // In range still samples.
        assert_eq!(map.sample(Vec2::new(0.5, 0.5)), 7.0);
    }

    #[test]
    fn deserialize_rejects_mismatched_values_len() {
        let bad = r#"{"width":4,"height":4,"cell_size":1.0,"values":[]}"#;
        assert!(serde_json::from_str::<InfluenceMap>(bad).is_err());
        let overflow = format!(
            r#"{{"width":{},"height":2,"cell_size":1.0,"values":[]}}"#,
            usize::MAX
        );
        assert!(serde_json::from_str::<InfluenceMap>(&overflow).is_err());
    }

    #[test]
    fn deserialize_rejects_bad_cell_size() {
        for cs in ["0.0", "-1.0"] {
            let json = format!(r#"{{"width":1,"height":1,"cell_size":{cs},"values":[0.0]}}"#);
            assert!(serde_json::from_str::<InfluenceMap>(&json).is_err(), "{cs}");
        }
        let ok = r#"{"width":1,"height":2,"cell_size":0.5,"values":[1.0,2.0]}"#;
        let map: InfluenceMap = serde_json::from_str(ok).expect("valid map");
        assert_eq!(map.get(0, 1), 2.0);
    }

    #[test]
    fn new_overflowing_dimensions_gives_empty_map() {
        let map = InfluenceMap::new(usize::MAX, 2, 1.0);
        assert_eq!(map.width(), 0);
        assert_eq!(map.height(), 0);
        assert!(map.values().is_empty());
        assert_eq!(map.get(0, 0), 0.0);
        assert_eq!(map.sample(Vec2::new(0.5, 0.5)), 0.0);
    }

    #[test]
    fn new_sanitizes_cell_size_and_roundtrips() {
        for cs in [0.0, -2.0, f32::NAN] {
            let map = InfluenceMap::new(2, 2, cs);
            assert!(map.cell_size() > 0.0, "{cs}");
            let json = serde_json::to_string(&map).unwrap();
            assert!(serde_json::from_str::<InfluenceMap>(&json).is_ok(), "{cs}");
        }
    }

    #[test]
    fn decay_ignores_invalid_factor() {
        let mut map = InfluenceMap::new(2, 2, 1.0);
        map.set(0, 0, 10.0);
        map.decay(f32::NAN);
        assert_eq!(map.get(0, 0), 10.0);
        map.decay(-1.0);
        assert_eq!(map.get(0, 0), 0.0);
        map.set(0, 0, 10.0);
        map.decay(2.0);
        assert_eq!(map.get(0, 0), 10.0);
    }

    #[test]
    fn max_min_on_empty_map_are_zero() {
        let map = InfluenceMap::new(0, 0, 1.0);
        assert_eq!(map.max_value(), 0.0);
        assert_eq!(map.min_value(), 0.0);
    }
}
