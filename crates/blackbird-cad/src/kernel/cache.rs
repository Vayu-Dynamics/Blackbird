// Copyright (c) 2026 Kalpajit Bepary — Project Blackbird (Vayu Dynamics). All Rights Reserved.
// Use of this file is governed by the Project Blackbird License Agreement in LICENSE.txt
// (https://github.com/Vayu-Dynamics/Blackbird), unless a separate written license from
// Kalpajit Bepary or Vayu Dynamics governs your use.

//! Bounded in-memory tessellation cache keyed by a shape identity string and
//! the tessellation tolerance.
//!
//! A display mesh is always derived data: the cache holds tessellation output
//! only and is never a source of truth for the exact shape. The key includes
//! both deflection values so changing the tolerance never returns a stale mesh.

use std::collections::HashMap;

use super::protocol::TessellationOptions;

/// A cached tessellation artifact (paths/identity, not raw geometry).
#[derive(Debug, Clone, PartialEq)]
pub struct CachedTessellation {
    pub stl_path: String,
    pub triangles: Option<usize>,
}

#[derive(Debug, Clone, PartialEq, Eq, Hash)]
struct CacheKey {
    shape_id: String,
    linear_bits: u64,
    angular_bits: u64,
}

/// Bounded cache. When full, the oldest inserted entry is evicted (insertion
/// order is tracked explicitly; no LRU timestamps are claimed).
#[derive(Debug)]
pub struct TessellationCache {
    entries: HashMap<CacheKey, CachedTessellation>,
    order: std::collections::VecDeque<CacheKey>,
    capacity: usize,
    hits: u64,
    misses: u64,
}

impl TessellationCache {
    pub const DEFAULT_CAPACITY: usize = 64;

    pub fn new(capacity: usize) -> Self {
        let capacity = capacity.max(1);
        Self {
            entries: HashMap::new(),
            order: std::collections::VecDeque::new(),
            capacity,
            hits: 0,
            misses: 0,
        }
    }

    pub fn capacity(&self) -> usize {
        self.capacity
    }

    pub fn len(&self) -> usize {
        self.entries.len()
    }

    pub fn is_empty(&self) -> bool {
        self.entries.is_empty()
    }

    pub fn hits(&self) -> u64 {
        self.hits
    }

    pub fn misses(&self) -> u64 {
        self.misses
    }

    fn key(shape_id: &str, tolerance: &TessellationOptions) -> CacheKey {
        CacheKey {
            shape_id: shape_id.to_string(),
            linear_bits: tolerance.linear_deflection_m.to_bits(),
            angular_bits: tolerance.angular_deflection_rad.to_bits(),
        }
    }

    /// Looks up a tessellation. Updates hit/miss counters.
    pub fn get(
        &mut self,
        shape_id: &str,
        tolerance: &TessellationOptions,
    ) -> Option<&CachedTessellation> {
        let key = Self::key(shape_id, tolerance);
        if self.entries.contains_key(&key) {
            self.hits += 1;
            self.entries.get(&key)
        } else {
            self.misses += 1;
            None
        }
    }

    /// Inserts a tessellation, evicting the oldest entry when at capacity.
    pub fn insert(
        &mut self,
        shape_id: &str,
        tolerance: &TessellationOptions,
        value: CachedTessellation,
    ) {
        let key = Self::key(shape_id, tolerance);
        if let std::collections::hash_map::Entry::Occupied(mut slot) =
            self.entries.entry(key.clone())
        {
            slot.insert(value);
            return;
        }
        while self.entries.len() >= self.capacity {
            if let Some(oldest) = self.order.pop_front() {
                self.entries.remove(&oldest);
            } else {
                break;
            }
        }
        self.order.push_back(key.clone());
        self.entries.insert(key, value);
    }

    /// Drops every entry whose shape id matches (for example when a feature is
    /// edited). Returns the number of removed entries.
    pub fn invalidate_shape(&mut self, shape_id: &str) -> usize {
        let before = self.entries.len();
        self.entries.retain(|k, _| k.shape_id != shape_id);
        self.order.retain(|k| k.shape_id != shape_id);
        before - self.entries.len()
    }

    pub fn clear(&mut self) {
        self.entries.clear();
        self.order.clear();
    }
}

impl Default for TessellationCache {
    fn default() -> Self {
        Self::new(Self::DEFAULT_CAPACITY)
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn opts(linear: f64) -> TessellationOptions {
        TessellationOptions {
            linear_deflection_m: linear,
            angular_deflection_rad: 0.25,
        }
    }

    fn entry(stl: &str) -> CachedTessellation {
        CachedTessellation {
            stl_path: stl.to_string(),
            triangles: Some(12),
        }
    }

    #[test]
    fn cache_hits_on_same_shape_and_tolerance_only() {
        let mut cache = TessellationCache::new(4);
        cache.insert("shape-a", &opts(0.001), entry("a.stl"));
        assert_eq!(cache.hits(), 0);
        assert_eq!(cache.misses(), 0);
        assert!(cache.get("shape-a", &opts(0.001)).is_some());
        assert_eq!(cache.hits(), 1);
        // different tolerance: miss, must not return the stale entry.
        assert!(cache.get("shape-a", &opts(0.01)).is_none());
        // different shape: miss.
        assert!(cache.get("shape-b", &opts(0.001)).is_none());
    }

    #[test]
    fn cache_evicts_oldest_when_full_and_stays_bounded() {
        let mut cache = TessellationCache::new(2);
        cache.insert("a", &opts(0.001), entry("a.stl"));
        cache.insert("b", &opts(0.001), entry("b.stl"));
        cache.insert("c", &opts(0.001), entry("c.stl"));
        assert_eq!(cache.len(), 2);
        assert!(cache.get("a", &opts(0.001)).is_none(), "oldest evicted");
        assert!(cache.get("b", &opts(0.001)).is_some());
        assert!(cache.get("c", &opts(0.001)).is_some());
    }

    #[test]
    fn invalidate_shape_removes_matching_tolerances() {
        let mut cache = TessellationCache::new(8);
        cache.insert("a", &opts(0.001), entry("a1.stl"));
        cache.insert("a", &opts(0.01), entry("a2.stl"));
        cache.insert("b", &opts(0.001), entry("b.stl"));
        assert_eq!(cache.invalidate_shape("a"), 2);
        assert_eq!(cache.len(), 1);
        assert!(cache.get("a", &opts(0.001)).is_none());
        assert!(cache.get("b", &opts(0.001)).is_some());
    }
}
