//! The cheapest way of a pair's two legs to ONE place side by side (awx/one_pairs.py's `Pairs.both`): each from where it may begin, by itself, through a via of its own where the two leave on
//! another layer than their pads', to a place beside the other, and from there the two together (pair_walk.rs).
//!
//! BACK FROM THAT PLACE, what costs the least with what is still to go first (A*). What is still to go is known: the tables settled once for all the places of a row (PairWalk.settle; a leg's own ways)
//! say what it costs to come to any point as things were found, and with one leg held to its way and the other kept off it nothing costs less. So where nothing is in the way the search runs straight
//! back, and where something is it looks at what lies round that, and no farther than it has to. The tables settled anew for each of these questions were two thirds of a whole search on a board of long
//! rows.
//!
//! Of ways as cheap the one is taken that tracing back through settled tables takes: together as long as they can be, straight on before a turn, a via where one leads here.

use rustc_hash::FxHashMap;
use std::cell::RefCell;
use std::cmp::Reverse;
use std::collections::BinaryHeap;

use crate::pair_walk::{whole, PairWalk, Turn, WAYS};

/// two prices so near are one
const SAME: f64 = 1e-5;
/// (the last digits of a settled table go by the order it was settled in)
const HAIR: f64 = 1e-6;
/// (prices in the open lists: so many steps to a via)
const FINE: f64 = 4096.0;
/// no way: half of what shuts
const MOST: f64 = 5e4;
/// what a point is to a leg by itself: its pad's own (no price for being alone); shut to its track, its via; where its way may begin
const OWN: u8 = 1;
const SHUT: u8 = 2;
const NO_VIA: u8 = 4;
const BEGINS: u8 = 8;

/// a leg by itself: what stands on a point of the pads' row and of the row asked for, what a step there costs beside that by each way, what a via costs, what its way to each point of the two rows was
/// found to cost; where its way may begin (point, price) -- one that `stands` on the row asked for already, `less` cheaper than found at the most --, the points that cost nothing for being alone,
/// the points shut to its tracks on either row, to its vias
pub struct Leg<'a> {
    pub t: [&'a [f64]; 2],
    pub e: Option<[[&'a [f64]; 4]; 2]>,
    pub v: &'a [f64],
    pub found: [&'a [f64]; 2],
    pub begins: Vec<(usize, f64)>,
    pub stands: bool,
    pub less: f64,
    pub own: Vec<usize>,
    pub shut: [Vec<usize>; 3],
}

/// what the two are asked of: the walk of two; whether their row is the pads' own; what a step costs a leg by itself out of a point, [row][way], and the two into one on the row asked for; what being
/// alone costs a step; what coming to each place of the two together was found to cost [offset * points + point]
pub struct Ground<'a> {
    pub w: &'a PairWalk,
    pub flat: bool,
    pub go: [[&'a [f64]; 4]; 2],
    pub into: [&'a [f64]; 4],
    pub lone: f64,
    pub found: &'a [f64],
}

/// (what it costs, [leg] (its points by itself [(on the row asked for?, point)], its via), [leg] its points beside the other from there on, what of the price is for walking too far apart)
pub struct Found {
    pub x: f64,
    pub alone: [(Vec<(bool, usize)>, Option<usize>); 2],
    pub beside: [Vec<usize>; 2],
    pub far: f64,
}

/// what it costs from a point on, which search said so, and where it goes on to
#[derive(Clone, Copy)]
struct Cell {
    d: f64,
    of: u32,
    on: u32,
}

/// a search's own room, kept from one to the next: a cell a place, the places in the order they are looked at
struct Field {
    its: Vec<Cell>,
    now: u32,
    open: BinaryHeap<Reverse<(u64, u32)>>,
    n: u32,
}

/// what coming to a place costs as things are asked: that, or no less than that
type Known = FxHashMap<u32, (f64, bool)>;

struct Room {
    alone: Field,
    two: Field,
    known: Known,
    marks: Vec<u8>,
    /// how many more places may be looked at
    left: usize,
}

thread_local! {
    static ROOM: RefCell<Option<Room>> = const { RefCell::new(None) };
}

const NOWHERE: u32 = u32::MAX;
/// (beside a place's number: the two come there each by itself)
const PART: u32 = 1 << 31;

impl Field {
    fn new() -> Self {
        Field { its: Vec::new(), now: 0, open: BinaryHeap::new(), n: 0 }
    }

    fn begin(&mut self, places: usize) {
        if self.its.len() < places || self.now == u32::MAX {
            (self.its, self.now) = (vec![Cell { d: 0.0, of: 0, on: 0 }; places], 0);
        }
        self.now += 1;
        self.open.clear();
    }

    /// (of places as good the last that was put in is the next looked at: straight on, before another as good)
    #[inline(always)]
    fn put(&mut self, s: u32, all: f64) {
        self.n = self.n.wrapping_add(1);
        self.open.push(Reverse(((((all + HAIR).max(0.0) * FINE) as u64) << 32 | (u32::MAX - self.n) as u64, s)));
    }

    #[inline(always)]
    fn from(&self, s: u32) -> f64 {
        let c = &self.its[s as usize];
        if c.of == self.now {
            c.d
        } else {
            f64::INFINITY
        }
    }

    /// from place s it costs `d`, going on to `on`, and all in all no less than `all`
    #[inline(always)]
    fn come(&mut self, s: u32, d: f64, on: u32, all: f64, most: f64) {
        if all < most && d < self.from(s) {
            self.its[s as usize] = Cell { d, of: self.now, on };
            self.put(s, all);
        }
    }
}

struct Search<'a, 'b> {
    g: &'b Ground<'a>,
    legs: &'b [Leg<'a>; 2],
    n: usize,
    ways: [usize; 4],
    turns: Vec<Turn>,
}

impl Search<'_, '_> {
    #[inline(always)]
    fn is(&self, (i, j): (isize, isize)) -> bool {
        i >= 0 && j >= 0 && i < self.g.w.ni as isize && j < self.g.w.nj as isize
    }

    #[inline(always)]
    fn at(&self, (i, j): (isize, isize)) -> usize {
        i as usize * self.g.w.nj + j as usize
    }

    #[inline(always)]
    fn point(&self, c: usize) -> (isize, isize) {
        ((c / self.g.w.nj) as isize, (c % self.g.w.nj) as isize)
    }

    /// N's place with P at p and it at offset q
    #[inline(always)]
    fn mate(&self, q: usize, p: (isize, isize)) -> (isize, isize) {
        (p.0 + self.g.w.off[q].0, p.1 + self.g.w.off[q].1)
    }

    /// the row leg l begins on
    #[inline(always)]
    fn first_row(&self, l: usize) -> usize {
        (self.legs[l].stands || self.g.flat) as usize
    }

    /// what leg l's way to point c of row z costs by itself at the least
    #[inline(always)]
    fn least(&self, l: usize, z: usize, c: usize) -> f64 {
        self.legs[l].found[z][c] - self.legs[l].less
    }

    /// ... and that of the two to P at c, N at offset q
    #[inline(always)]
    fn least_of_two(&self, q: usize, c: usize) -> f64 {
        self.g.found[q * self.n + c] - self.legs[0].less - self.legs[1].less
    }

    /// what a step by way k from point a to point b of row z costs leg l by itself
    #[inline(always)]
    fn step(&self, marks: &[u8], l: usize, z: usize, k: usize, a: usize, b: usize) -> f64 {
        let (leg, m) = (&self.legs[l], marks[(2 * l + z) * self.n + b]);
        if m & SHUT != 0 {
            return self.g.w.shut;
        }
        let x = self.g.go[z][k][a] + if m & OWN != 0 { leg.t[z][b] } else { leg.t[z][b] + self.g.lone };
        whole(match &leg.e {
            Some(e) => x + e[z][k][b],
            None => x,
        })
    }

    /// what a via at p costs leg l
    #[inline(always)]
    fn via(&self, marks: &[u8], l: usize, p: (isize, isize)) -> f64 {
        let (c, w) = (self.at(p), self.g.w);
        let rim = p.0 == 0 || p.1 == 0 || p.0 == w.ni as isize - 1 || p.1 == w.nj as isize - 1;
        if rim || marks[2 * l * self.n + c] & NO_VIA != 0 {
            return w.shut;
        }
        whole(self.legs[l].v[c])
    }

    /// what a step by way k to point c costs leg l beside the other
    #[inline(always)]
    fn beside(&self, marks: &[u8], l: usize, k: usize, c: usize) -> f64 {
        let leg = &self.legs[l];
        if marks[(2 * l + 1) * self.n + c] & SHUT != 0 {
            return self.g.w.shut;
        }
        let x = self.g.into[k][c] + leg.t[1][c];
        whole(match &leg.e {
            Some(e) => x + e[1][k][c],
            None => x,
        })
    }

    /// what a step of the two along way k costs to P at p, N at offset q
    #[inline(always)]
    fn along(&self, marks: &[u8], q: usize, k: usize, p: (isize, isize)) -> f64 {
        let o = self.mate(q, p);
        if !self.is(p) || !self.is(o) {
            return self.g.w.shut;
        }
        self.beside(marks, 0, k, self.at(p)) + self.beside(marks, 1, k, self.at(o)) + 2.0 * self.g.w.by[q]
    }

    /// what the last steps of leg l cost that comes to p by way k, as many as the offset along it
    fn last(&self, marks: &[u8], l: usize, k: usize, p: (isize, isize)) -> f64 {
        let mut z = 0.0;
        for s in 0..self.g.w.size(k) as isize {
            let p = (p.0 - s * WAYS[k].0, p.1 - s * WAYS[k].1);
            if !self.is(p) {
                return self.g.w.shut;
            }
            z += self.beside(marks, l, k, self.at(p));
        }
        z
    }

    /// what turn u costs to P at p
    fn turn(&self, marks: &[u8], u: &Turn, p: (isize, isize)) -> f64 {
        let (w, x, y) = (self.g.w, (p.0 + u.here.0, p.1 + u.here.1), (p.0 + u.there.0, p.1 + u.there.1));
        if !self.is(p) || !self.is(x) || !self.is(y) || w.unfit[u.to].as_ref().is_some_and(|no| no[self.at(p)]) {
            return w.shut;
        }
        self.last(marks, u.leg, u.first, x) + self.last(marks, u.leg, u.then, y) + u.more
    }

    /// what is known of a place: Ok(what it costs, where that is less than `most`, or None: no less than that), Err: nothing that says so
    #[inline(always)]
    fn known(known: &Known, s: u32, most: f64) -> Result<Option<f64>, ()> {
        match known.get(&s) {
            Some(&(x, true)) => Ok((x < most).then_some(x)),
            Some(&(x, false)) if x >= most => Ok(None),
            _ => Err(()),
        }
    }

    /// WHAT THE WAY OF LEG l TO POINT p OF ROW z COSTS BY ITSELF as things are asked, where that is less than `most`
    fn alone(&self, room: &mut Room, l: usize, z: usize, p: (isize, isize), most: f64) -> Option<f64> {
        let (n, c0) = (self.n, self.at(p));
        let of = |z: usize| (2 * l + z) as u32 * n as u32;              // (a place's number among the known: the field's own plus this)
        let Room { alone: f, known, marks, left, .. } = room;
        if let Ok(x) = Self::known(known, of(z) + c0 as u32, most) {
            return x;
        }
        if self.least(l, z, c0) >= most {
            return None;
        }
        f.begin(2 * n);
        f.come((z * n + c0) as u32, 0.0, NOWHERE, self.least(l, z, c0), most);
        let (mut best, mut end) = (most, NOWHERE);
        while let Some(Reverse((key, s))) = f.open.pop() {
            if (key >> 32) as f64 > best * FINE {
                break;
            }
            if *left == 0 {
                return None;
            }
            *left -= 1;
            let (z, c) = (s as usize / n, s as usize % n);
            let d = f.from(s);
            if d + self.least(l, z, c) >= best - if end == NOWHERE { 0.0 } else { HAIR } {
                continue;
            }
            if let Some(&(x, true)) = known.get(&(of(z) + c as u32)) {
                if d + x < best {
                    (best, end) = (d + x, s);
                }
                continue;
            }
            if z == self.first_row(l) && marks[(2 * l + z) * n + c] & BEGINS != 0 {
                for b in self.legs[l].begins.iter().filter(|b| b.0 == c) {
                    if d + b.1 < best {
                        (best, end) = (d + b.1, s);
                    }
                }
            }
            // (straight on the next, a via before all: the order a way is traced back in)
            let (p, on) = (self.point(c), f.its[s as usize].on);
            let came = (0..4).find(|&k| on != NOWHERE && on as usize / n == z && self.at((p.0 + WAYS[k].0, p.1 + WAYS[k].1)) == on as usize % n);
            for k in (0..4).rev().filter(|k| Some(*k) != came).chain(came) {
                let o = (p.0 - WAYS[k].0, p.1 - WAYS[k].1);
                if self.is(o) {
                    let a = self.at(o);
                    let x = d + self.step(marks, l, z, k, a, c);
                    f.come((z * n + a) as u32, x, s, x + self.least(l, z, a), best);
                }
            }
            if z == 1 && self.first_row(l) == 0 {
                let x = d + self.via(marks, l, p);
                f.come(c as u32, x, s, x + self.least(l, 0, c), best);
            }
        }
        if end == NOWHERE {
            known.insert(of(z) + c0 as u32, (most, false));
            return None;
        }
        // (the sum from its beginning on, and what each point on it costs)
        let (ez, ec) = (end as usize / n, end as usize % n);
        let mut x = match known.get(&(of(ez) + ec as u32)) {
            Some(&(x, true)) => x,
            _ => self.legs[l].begins.iter().filter(|b| b.0 == ec).fold(f64::INFINITY, |a, b| a.min(b.1)),
        };
        let mut s = end;
        known.insert(of(ez) + ec as u32, (x, true));
        while f.its[s as usize].on != NOWHERE {
            let on = f.its[s as usize].on;
            let (z, c, z2, c2) = (s as usize / n, s as usize % n, on as usize / n, on as usize % n);
            let (p, o) = (self.point(c), self.point(c2));
            x += if z != z2 {
                self.via(marks, l, p)
            } else {
                self.step(marks, l, z, (0..4).find(|&k| (p.0 + WAYS[k].0, p.1 + WAYS[k].1) == o).unwrap_or(0), c, c2)
            };
            s = on;
            known.insert(of(z2) + c2 as u32, (x, true));
        }
        (x < most).then_some(x)
    }

    /// WHAT COMING TO P AT p, N AT OFFSET q COSTS THE TWO as things are asked, where that is less than `most`
    fn two(&self, room: &mut Room, q: usize, p: (isize, isize), most: f64) -> Option<f64> {
        let (n, w) = (self.n, self.g.w);
        let of = 4 * n as u32;
        let s0 = (q * n + self.at(p)) as u32;
        if let Ok(x) = Self::known(&room.known, of + s0, most) {
            return x;
        }
        if self.least_of_two(q, self.at(p)) >= most {
            return None;
        }
        room.two.begin(4 * n);
        room.two.come(s0, 0.0, NOWHERE, self.least_of_two(q, self.at(p)), most);
        // (the two come to place `end`: each by itself for so much, or as is known)
        let (mut best, mut end, mut first) = (most, NOWHERE, 0.0);
        while let Some(Reverse((key, s))) = room.two.open.pop() {
            if (key >> 32) as f64 > best * FINE {
                break;
            }
            if room.left == 0 {
                return None;
            }
            room.left -= 1;
            let (part, s) = (s & PART != 0, s & !PART);
            let (q, c) = (s as usize / n, s as usize % n);
            let (d, p, hair) = (room.two.from(s), self.point(c), if end == NOWHERE { 0.0 } else { HAIR });
            if part {
                let (a, b) = (c, self.at(self.mate(q, p)));
                let rest = best - hair - d;
                if self.least(0, 1, a) + self.least(1, 1, b) >= rest {
                    continue;
                }
                // (the one with more to go round first: the other need not be asked where that is too much)
                let Some(x) = self.alone(room, 0, 1, p, rest - self.least(1, 1, b)) else { continue };
                let Some(y) = self.alone(room, 1, 1, self.mate(q, p), rest - x) else { continue };
                if d + (x + y) < best {
                    (best, end, first) = (d + (x + y), s, x + y);
                }
                continue;
            }
            if d + self.least_of_two(q, c) >= best - hair {
                continue;
            }
            if let Some(&(x, true)) = room.known.get(&(of + s)) {
                if d + x < best {
                    (best, end, first) = (d + x, s, x);
                }
                continue;
            }
            for u in self.turns.iter().rev().filter(|u| u.to == q) {
                let o = (p.0 + u.at.0, p.1 + u.at.1);
                if self.is(o) {
                    let (a, x) = (self.at(o), d + self.turn(&room.marks, u, p));
                    room.two.come((u.from * n + a) as u32, x, s, x + self.least_of_two(u.from, a), best);
                }
            }
            let k = self.ways[q];
            let o = (p.0 - WAYS[k].0, p.1 - WAYS[k].1);
            if self.is(o) {
                let (a, x) = (self.at(o), d + self.along(&room.marks, q, k, p));
                room.two.come((q * n + a) as u32, x, s, x + self.least_of_two(q, a), best);
            }
            let o = self.mate(q, p);
            if self.is(o) && !w.unfit[q].as_ref().is_some_and(|no| no[c]) {
                let all = d + self.least(0, 1, c) + self.least(1, 1, self.at(o));
                if all < best {
                    room.two.put(s | PART, all);
                }
            }
        }
        if end == NOWHERE {
            room.known.insert(of + s0, (most, false));
            return None;
        }
        let (mut s, mut x) = (end, first);
        room.known.insert(of + s, (x, true));
        while room.two.its[s as usize].on != NOWHERE {
            let on = room.two.its[s as usize].on;
            x += self.between(&room.marks, s, on);
            s = on;
            room.known.insert(of + s, (x, true));
        }
        (x < most).then_some(x)
    }

    /// what it costs the two to come from place s to the next
    fn between(&self, marks: &[u8], s: u32, on: u32) -> f64 {
        let (q, p, q2, p2) = (s as usize / self.n, self.point(s as usize % self.n), on as usize / self.n, self.point(on as usize % self.n));
        if q == q2 {
            return self.along(marks, q, self.ways[q], p2);
        }
        let its = self.turns.iter().filter(|u| u.from == q && u.to == q2 && (p2.0 + u.at.0, p2.1 + u.at.1) == p);
        its.map(|u| self.turn(marks, u, p2)).fold(f64::INFINITY, f64::min)
    }

    /// back from P at p, N at offset q, where coming there costs d: [leg] its points beside the other, its end first, and what of the price is for walking too far apart; None: it does not trace back
    fn back(&self, room: &mut Room, mut q: usize, mut p: (isize, isize), mut d: f64, mut far: f64) -> Option<([Vec<(isize, isize)>; 2], f64)> {
        let w = self.g.w;
        let mut its = [vec![p], vec![self.mate(q, p)]];
        let undo = |its: &mut Vec<(isize, isize)>, steps: &[(usize, usize)]| {
            for &(k, many) in steps.iter().rev() {
                for _ in 0..many {
                    let p = its[its.len() - 1];
                    its.push((p.0 - WAYS[k].0, p.1 - WAYS[k].1));
                }
            }
        };
        'on: for _ in 0..8 * (self.n + 1) {
            let (c, o) = (self.at(p), self.mate(q, p));
            if !w.unfit[q].as_ref().is_some_and(|no| no[c]) {
                // (what is known by now says it to the last digit, a settled table to some)
                let (most, b) = (d + HAIR, self.at(o));
                let y = room.known.get(&((3 * self.n + b) as u32)).filter(|y| y.1).map_or(self.least(1, 1, b), |y| y.0);
                let x = self.alone(room, 0, 1, p, most - y);
                if x.is_some_and(|x| self.alone(room, 1, 1, o, most - x).is_some()) {
                    return Some((its, far));
                }
            }
            let k = self.ways[q];
            let o = (p.0 - WAYS[k].0, p.1 - WAYS[k].1);
            if self.is(o) {
                let rest = d - self.along(&room.marks, q, k, p);
                if let Some(x) = self.two(room, q, o, rest + SAME) {
                    (p, d) = (o, x);
                    undo(&mut its[0], &[(k, 1)]);
                    undo(&mut its[1], &[(k, 1)]);
                    far += w.by[q] * 2.0;
                    continue;
                }
            }
            for u in self.turns.iter().filter(|u| u.to == q) {
                let o = (p.0 + u.at.0, p.1 + u.at.1);
                if self.is(o) {
                    let rest = d - self.turn(&room.marks, u, p);
                    if let Some(x) = self.two(room, u.from, o, rest + SAME) {
                        undo(&mut its[u.leg], &u.steps);
                        far += w.by[q].max(w.by[u.from]) * u.steps.iter().map(|s| s.1).sum::<usize>() as f64;
                        (q, p, d) = (u.from, o, x);
                        continue 'on;
                    }
                }
            }
            return None;
        }
        None
    }

    /// leg l by itself back from p on the row asked for: (its points from where it began [(on that row?, point)], its via)
    fn back_alone(&self, room: &mut Room, l: usize, p: (isize, isize)) -> Option<(Vec<(bool, usize)>, Option<usize>)> {
        let (leg, n, begins) = (&self.legs[l], self.n, self.first_row(l));
        let (mut z, mut p, mut last, mut via, mut pts) = (1, p, None, None, vec![(true, self.at(p))]);
        let mut d = self.alone(room, l, 1, p, MOST)?;
        'on: for _ in 0..8 * (n + 1) {
            let c = self.at(p);
            if z == begins && room.marks[(2 * l + z) * n + c] & BEGINS != 0 && leg.begins.iter().any(|b| b.0 == c && d >= b.1 - HAIR) {
                pts.reverse();
                return Some((pts, via));
            }
            if z != begins {
                let rest = d - self.via(&room.marks, l, p);
                if let Some(x) = self.alone(room, l, 0, p, rest + SAME) {
                    (z, last, via, d) = (0, None, Some(c), x);
                    pts.push((false, c));
                    continue;
                }
            }
            for k in last.into_iter().chain((0..4).filter(|k| Some(*k) != last)) {
                let o = (p.0 - WAYS[k].0, p.1 - WAYS[k].1);
                if self.is(o) {
                    let rest = d - self.step(&room.marks, l, z, k, self.at(o), c);
                    if let Some(x) = self.alone(room, l, z, o, rest + SAME) {
                        (p, last, d) = (o, Some(k), x);
                        pts.push((z == 1, self.at(o)));
                        continue 'on;
                    }
                }
            }
            return None;
        }
        None
    }
}

/// the two to P at point c and N at its offset q from it, N on the side `hand` of their way; `far`: what of the price is for how far apart they stand there; None: for `most` or more. `enough`: so many
/// places are looked at and no more: (was that enough to say so, the answer). Err: it does not trace back
pub fn place(g: &Ground, legs: &[Leg; 2], hand: isize, q: usize, c: usize, most: f64, far: f64, enough: usize) -> Result<(bool, Option<Found>), String> {
    let w = g.w;
    let n = w.ni * w.nj;
    let s = Search { g, legs, n, ways: [0, 1, 2, 3].map(|q| w.along(q, hand)), turns: w.turns(hand) };
    let p = s.point(c);
    if !s.is(s.mate(q, p)) {
        return Ok((true, None));
    }
    ROOM.with(|room| {
        let mut room = room.borrow_mut();
        let room = room.get_or_insert_with(|| Room { alone: Field::new(), two: Field::new(), known: Known::default(), marks: Vec::new(), left: 0 });
        room.known.clear();
        room.left = enough;
        if room.marks.len() < 4 * n {
            room.marks = vec![0; 4 * n];
        }
        let mark = |marks: &mut Vec<u8>, on: bool| {
            for (l, leg) in legs.iter().enumerate() {
                let mut put = |z: usize, its: &mut dyn Iterator<Item = usize>, bit: u8| {
                    for c in its {
                        let m = &mut marks[(2 * l + z) * n + c];
                        *m = if on { *m | bit } else { 0 };
                    }
                };
                for z in 0..2 {
                    put(z, &mut leg.own.iter().copied(), OWN);
                    put(z, &mut leg.shut[z].iter().copied(), SHUT);
                }
                put(0, &mut leg.shut[2].iter().copied(), NO_VIA);
                put(s.first_row(l), &mut leg.begins.iter().map(|b| b.0), BEGINS);
            }
        };
        mark(&mut room.marks, true);
        let whole = |room: &mut Room| {
            let Some(x) = s.two(room, q, p, most.min(MOST)) else { return Ok((room.left > 0, None)) };
            room.left = usize::MAX;             // (found: what is left is to trace it back)
            let mut whole = || {
                let (its, far) = s.back(room, q, p, x, far)?;
                let alone = [s.back_alone(room, 0, its[0][its[0].len() - 1])?, s.back_alone(room, 1, its[1][its[1].len() - 1])?];
                Some(Found { x, alone, beside: its.map(|its| its.iter().rev().map(|p| s.at(*p)).collect()), far })
            };
            whole().map(|f| (true, Some(f))).ok_or_else(|| format!("the way of two to point {p:?} does not trace back"))
        };
        let got = whole(room);
        mark(&mut room.marks, false);
        got
    })
}
