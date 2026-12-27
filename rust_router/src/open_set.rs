//! A* open set: a 4-ary min-heap on a packed (f_score, counter) key.
//!
//! Pops in exactly the order of `BinaryHeap<OpenEntry>`: `OpenEntry` orders by
//! lowest f_score, then lowest counter, and the packed u64 key compares the
//! same two fields in the same order (f_score with its sign bit flipped so the
//! unsigned compare matches the signed one). The counter is unique per push, so
//! the order is total and the pop sequence does not depend on heap shape.
//! One u64 compare per step and a shallower tree make push/pop cheaper.

use crate::types::{GridState, OpenEntry};

const ARITY: usize = 4;

#[derive(Clone, Copy)]
struct Slot {
    key: u64,
    g_score: i32,
    gx: i32,
    gy: i32,
    layer: u8,
}

impl Slot {
    #[inline]
    fn from_entry(e: OpenEntry) -> Self {
        let f = (e.f_score as u32) ^ 0x8000_0000;
        Slot {
            key: ((f as u64) << 32) | e.counter as u64,
            g_score: e.g_score,
            gx: e.state.gx,
            gy: e.state.gy,
            layer: e.state.layer,
        }
    }

    #[inline]
    fn to_entry(self) -> OpenEntry {
        OpenEntry {
            f_score: (((self.key >> 32) as u32) ^ 0x8000_0000) as i32,
            g_score: self.g_score,
            state: GridState { gx: self.gx, gy: self.gy, layer: self.layer },
            counter: self.key as u32,
        }
    }
}

pub(crate) struct OpenSet {
    heap: Vec<Slot>,
}

impl OpenSet {
    pub(crate) fn new() -> Self {
        OpenSet { heap: Vec::new() }
    }

    #[inline]
    pub(crate) fn len(&self) -> usize {
        self.heap.len()
    }

    #[inline]
    pub(crate) fn push(&mut self, entry: OpenEntry) {
        let slot = Slot::from_entry(entry);
        let heap = &mut self.heap;
        let mut i = heap.len();
        heap.push(slot);
        while i > 0 {
            let parent = (i - 1) / ARITY;
            if heap[parent].key <= slot.key {
                break;
            }
            heap[i] = heap[parent];
            i = parent;
        }
        heap[i] = slot;
    }

    #[inline]
    pub(crate) fn pop(&mut self) -> Option<OpenEntry> {
        let heap = &mut self.heap;
        let last = heap.pop()?;
        let n = heap.len();
        if n == 0 {
            return Some(last.to_entry());
        }
        let top = heap[0];
        let mut i = 0;
        loop {
            let first = i * ARITY + 1;
            if first >= n {
                break;
            }
            let end = (first + ARITY).min(n);
            let mut best = first;
            let mut best_key = heap[first].key;
            for c in first + 1..end {
                let k = heap[c].key;
                if k < best_key {
                    best_key = k;
                    best = c;
                }
            }
            if best_key >= last.key {
                break;
            }
            heap[i] = heap[best];
            i = best;
        }
        heap[i] = last;
        Some(top.to_entry())
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::collections::BinaryHeap;

    fn lcg(s: &mut u64) -> u64 {
        *s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        *s >> 33
    }

    fn entry(f: i32, counter: u32, s: &mut u64) -> OpenEntry {
        OpenEntry {
            f_score: f,
            g_score: lcg(s) as i32,
            state: GridState { gx: lcg(s) as i32 - 1_000_000, gy: lcg(s) as i32 - 1_000_000, layer: lcg(s) as u8 },
            counter,
        }
    }

    /// Replays one push/pop trace (Some(f) = push, None = pop) through the
    /// std BinaryHeap the open set replaces and through OpenSet: every pop and
    /// every len must match.
    fn same_as_binary_heap(trace: &[Option<i32>], seed: u64) {
        let mut s = seed;
        let mut old: BinaryHeap<OpenEntry> = BinaryHeap::new();
        let mut new = OpenSet::new();
        let mut counter = 0u32;
        for op in trace {
            match op {
                Some(f) => {
                    let e = entry(*f, counter, &mut s);
                    counter = counter.wrapping_add(1);
                    old.push(e);
                    new.push(e);
                }
                None => assert_eq!(old.pop(), new.pop()),
            }
            assert_eq!(old.len(), new.len());
        }
        while !old.is_empty() {
            assert_eq!(old.pop(), new.pop());
        }
        assert_eq!(new.pop(), None);
    }

    /// Random interleavings with many equal f values (ties resolved by the
    /// counter), negative f, and the extremes of i32.
    #[test]
    fn open_set_pops_like_binary_heap_random() {
        let mut s = 7u64;
        for round in 0..200 {
            let spread = [1u64, 3, 50, 100_000, u32::MAX as u64][round % 5];
            let mut trace = Vec::new();
            for _ in 0..(lcg(&mut s) % 5000) {
                if lcg(&mut s) % 3 == 0 {
                    trace.push(None);
                } else {
                    let f = match lcg(&mut s) % 50 {
                        0 => i32::MIN,
                        1 => i32::MAX,
                        _ => (lcg(&mut s) % spread) as i64 as i32 - (spread / 2) as i32,
                    };
                    trace.push(Some(f));
                }
            }
            same_as_binary_heap(&trace, round as u64);
        }
    }

    /// A*-shaped traces: pops mostly rise, pushes land at or above the last
    /// popped f with occasional pushes below it (weighted heuristic).
    #[test]
    fn open_set_pops_like_binary_heap_astar_shaped() {
        let mut s = 11u64;
        for round in 0..20 {
            let mut trace = Vec::new();
            let mut base = 1_500_000i32;
            for _ in 0..20_000 {
                for _ in 0..(lcg(&mut s) % 9) {
                    let d = (lcg(&mut s) % 4000) as i32 - 100;
                    trace.push(Some(base + d));
                }
                trace.push(None);
                base += (lcg(&mut s) % 40) as i32;
            }
            same_as_binary_heap(&trace, 1000 + round);
        }
    }

    /// Counter wrap keeps the old comparator's (wrapped) order.
    #[test]
    fn open_set_counter_wrap_matches_binary_heap() {
        let mut s = 3u64;
        let mut old: BinaryHeap<OpenEntry> = BinaryHeap::new();
        let mut new = OpenSet::new();
        for i in 0..64u32 {
            let e = entry((i % 3) as i32, (u32::MAX - 31).wrapping_add(i), &mut s);
            old.push(e);
            new.push(e);
        }
        while let Some(e) = old.pop() {
            assert_eq!(Some(e), new.pop());
        }
        assert_eq!(new.pop(), None);
    }
}
