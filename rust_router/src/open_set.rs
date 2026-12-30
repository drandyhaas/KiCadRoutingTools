//! A* open set: a 4-ary min-heap on a packed (f_score, counter) key.
//!
//! Pops by lowest f_score, then lowest counter: the packed u64 key compares the
//! two in that order (f_score with its sign bit flipped so the unsigned compare
//! matches the signed one). The counter is unique per push, so the order is
//! total and the pop sequence does not depend on heap shape. One u64 compare
//! per step and a shallower tree make push/pop cheaper.

const ARITY: usize = 4;

/// (16 bytes: the node by its number in the search's store, which has its place)
#[derive(Clone, Copy)]
struct Slot {
    key: u64,
    g_score: i32,
    node: u32,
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

    /// `node`: the number of the node in its search's store
    #[inline]
    pub(crate) fn push(&mut self, f_score: i32, counter: u32, g_score: i32, node: u32) {
        let slot = Slot { key: ((((f_score as u32) ^ 0x8000_0000) as u64) << 32) | counter as u64, g_score, node };
        let heap = &mut self.heap;
        // (a long list grows by a half, not to twice its size)
        if heap.len() == heap.capacity() && heap.len() >= 1 << 20 {
            heap.reserve_exact(heap.len() / 2);
        }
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

    /// (f_score, g_score, node)
    #[inline]
    pub(crate) fn pop(&mut self) -> Option<(i32, i32, u32)> {
        let to = |s: Slot| ((((s.key >> 32) as u32) ^ 0x8000_0000) as i32, s.g_score, s.node);
        let heap = &mut self.heap;
        let last = heap.pop()?;
        let n = heap.len();
        if n == 0 {
            return Some(to(last));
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
        Some(to(top))
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use std::cmp::Reverse;
    use std::collections::BinaryHeap;

    fn lcg(s: &mut u64) -> u64 {
        *s = s.wrapping_mul(6364136223846793005).wrapping_add(1442695040888963407);
        *s >> 33
    }

    /// Replays one push/pop trace (Some(f) = push, None = pop), the counter begun at `from`, through std's BinaryHeap
    /// and through OpenSet: every pop and every len must match.
    fn same_as_binary_heap(trace: &[Option<i32>], seed: u64, from: u32) {
        let (mut s, mut old, mut new) = (seed, BinaryHeap::new(), OpenSet::new());
        let mut counter = from;
        let pop = |old: &mut BinaryHeap<Reverse<(i32, u32, i32, u32)>>| old.pop().map(|Reverse((f, _, g, node))| (f, g, node));
        for op in trace {
            match op {
                Some(f) => {
                    let (g, node) = (lcg(&mut s) as i32, lcg(&mut s) as u32);
                    old.push(Reverse((*f, counter, g, node)));
                    new.push(*f, counter, g, node);
                    counter = counter.wrapping_add(1);
                }
                None => assert_eq!(pop(&mut old), new.pop()),
            }
            assert_eq!(old.len(), new.len());
        }
        while !old.is_empty() {
            assert_eq!(pop(&mut old), new.pop());
        }
        assert_eq!(new.pop(), None);
    }

    /// Random interleavings with many equal f values (ties resolved by the counter), negative f, and the extremes of i32.
    #[test]
    fn pops_like_binary_heap_random() {
        let mut s = 7u64;
        for round in 0..200 {
            let spread = [1u64, 3, 50, 100_000, u32::MAX as u64][round % 5];
            let mut trace = Vec::new();
            for _ in 0..(lcg(&mut s) % 5000) {
                trace.push(match (lcg(&mut s) % 3, lcg(&mut s) % 50) {
                    (0, _) => None,
                    (_, 0) => Some(i32::MIN),
                    (_, 1) => Some(i32::MAX),
                    _ => Some((lcg(&mut s) % spread) as i64 as i32 - (spread / 2) as i32),
                });
            }
            same_as_binary_heap(&trace, round as u64, 0);
        }
    }

    /// A*-shaped traces: pops mostly rise, pushes land at or above the last popped f with occasional pushes below it.
    #[test]
    fn pops_like_binary_heap_astar_shaped() {
        let mut s = 11u64;
        for round in 0..20 {
            let (mut trace, mut base) = (Vec::new(), 1_500_000i32);
            for _ in 0..20_000 {
                for _ in 0..(lcg(&mut s) % 9) {
                    trace.push(Some(base + (lcg(&mut s) % 4000) as i32 - 100));
                }
                trace.push(None);
                base += (lcg(&mut s) % 40) as i32;
            }
            same_as_binary_heap(&trace, 1000 + round, 0);
        }
    }

    /// A counter past the top of its range goes on from 0, and is compared as it stands.
    #[test]
    fn a_counter_that_wraps_is_compared_as_it_stands() {
        let trace: Vec<_> = (0..64).map(|i| Some(i % 3)).collect();
        same_as_binary_heap(&trace, 3, u32::MAX - 31);
    }
}
