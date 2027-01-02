//! The search of the routes planned together (py_router/plan_together.py, plan_routes -> search_leg).
//!
//! One net's way over the board's cells, layer by layer, from any cell of its own copper to any cell of the pads it has yet to reach: eight moves a layer
//! (a diagonal only between two cells free to the net), each paying its length times its layer's cost, times (1 + the cell's history), times (1 + PF x the
//! other nets' ways standing on the cell); a change of layer where a via fits, paying the via's cost times (1 + the site's history) times (1 + PF x the
//! other ways within the via's reach).
//!
//! THE WAY IS READ OFF A MAP of what it costs to go to the targets (tile_map.rs), in whole numbers and by a fixed rule, so that it is the same whoever makes
//! the map. Here it is made on one core, as much of it as the way needs: this file is the ground that the map asks for, a tile at a time, out of the plan's
//! own tables (cell_table). WHAT A STEP AND A VIA COST IS KEPT FROM LEG TO LEG (`Prices`): from one to the next only those tiles change that a route was
//! lifted from or laid on, and the tables count what is written to each of theirs.
//!
//! WHAT SHARING COSTS HAS AN END (`TOP`). The plan's price of it grows by a third a round, without one; a cell's price is a whole number that has one (MOST).
//! Past TOP that end would be reached wherever ground is fought over, and how many routes stand there, and how often they did, would no longer count.

use crate::cell_table::{CellMask, CellTable, Cells, Tile, LOG, TILE, WIDE};
use crate::tile_map::{self, code, told, MOST, MOST_VIA};
use numpy::PyReadonlyArray1;
use pyo3::prelude::*;
use std::cell::RefCell;

/// THE HISTORY: for each cell and each place a number, that of its price in `price`. `more`: ground the net pays for besides, the numbers of
/// the prices `cell` of a step there and `via` of a via
#[derive(Clone, Copy)]
struct History<'a> {
    cells: &'a CellTable,
    places: &'a CellTable,
    price: &'a [f64],
    more: Option<Besides<'a>>,
}

#[derive(Clone, Copy)]
struct Besides<'a> {
    cells: &'a CellTable,
    cell: &'a [f64],
    places: &'a CellTable,
    via: &'a [f64],
}

/// WHAT A SEARCH IS ASKED: plan_search's arguments.
struct Ask<'a> {
    own: &'a CellTable,
    vown: &'a CellTable,
    /// what is closed to the net besides, of cells and of places
    shut: Option<(&'a CellMask, &'a CellMask)>,
    used: &'a CellTable,
    vused: &'a CellTable,
    hist: History<'a>,
    inz: &'a [u8],
    lc: &'a [f64],
    w: i64,
    nid: i32,
    h: f64,
    cmin: f64,
    via_cost: f64,
    pf: f64,
    sources: &'a [i64],
    targets: &'a [i64],
    win: (i64, i64, i64, i64),
    room: Option<Dear<'a>>,
    tight: Option<Tight<'a>>,
    small: Option<Small<'a>>,
    /// no history in the window is below this
    least: f64,
}

/// THE ROOM OF WIDE NETS: a step on a cell some of it lies on costs `neck` more of a step, a via at a place of it `via_neck`
struct Dear<'a> {
    cells: &'a CellTable,
    neck: f64,
    places: &'a CellTable,
    via_neck: f64,
}

/// A NET OF A WIDTH OF ITS OWN: a step costs `neck` more where that width has no room -- `near` a wall, on ground another
/// net's copper keeps (`theirs`), or as near to another's way or room, within the window, as a row of `reach` says
struct Tight<'a> {
    theirs: &'a CellTable,
    who: &'a [i32],
    reach: Vec<i64>,
}

/// THE FLOOR'S VIA BESIDE THE RUN'S: each place at the cheaper of the two, the run's where it fits (`own`), the other for
/// `more` of a via more, each at the price of the ways in its own reach (`used`: the other's)
struct Small<'a> {
    own: &'a CellTable,
    used: &'a CellTable,
    more: f64,
}

impl Ask<'_> {
    /// Which cells of a layer's rectangle (board rows j0..j1, columns i0..i1) are dear to the net: a byte each, row by row
    fn dear(&self, li: i64, (j0, j1): (i64, i64), (i0, i1): (i64, i64), out: &mut Vec<bool>, far: &mut Vec<u8>) {
        out.clear();
        let wide = (i1 - i0) as usize;
        let Some(room) = &self.room else {
            out.resize(wide * (j1 - j0) as usize, false);
            return;
        };
        let Some(t) = &self.tight else {
            for j in j0..j1 {
                out.extend((i0..i1).map(|i| room.cells.at(li, j, i) > 0));
            }
            return;
        };
        // (how far along its row each cell has another's way or room, as far as the reach goes: of the window alone)
        let k = t.reach.len() as i64 - 1;
        let (wi0, wj0, wi1, wj1) = self.win;
        let (y0, y1) = ((j0 - k).max(wj0), (j1 + k).min(wj1 + 1));
        let (x0, x1) = ((i0 - k).max(wi0), (i1 + k).min(wi1 + 1));
        far.clear();
        far.resize(wide * (y1 - y0).max(0) as usize, u8::MAX);
        for y in y0..y1 {
            let row = &mut far[(y - y0) as usize * wide..][..wide];
            let taken = |x: i64| room.cells.at(li, y, x) > 0 || self.used.at(li, y, x) > 0;
            let mut last = i64::MIN / 2;
            for x in x0..x1 {
                last = if taken(x) { x } else { last };
                if x >= i0 && x < i1 {
                    row[(x - i0) as usize] = (x - last).min(255) as u8;
                }
            }
            last = i64::MAX / 2;
            for x in (x0..x1).rev() {
                last = if taken(x) { x } else { last };
                if x >= i0 && x < i1 {
                    let d = &mut row[(x - i0) as usize];
                    *d = (*d).min((last - x).min(255) as u8);
                }
            }
        }
        for j in j0..j1 {
            let from = out.len();
            out.extend((i0..i1).map(|i| {
                let its = t.who[t.theirs.at(li, j, i) as usize];
                its != 0 && its != self.nid
            }));
            for y in (j - k).max(y0)..(j + k + 1).min(y1) {
                let r = t.reach[(y - j).unsigned_abs() as usize].min(254) as u8;
                for (o, &d) in out[from..].iter_mut().zip(&far[(y - y0) as usize * wide..][..wide]) {
                    *o |= d <= r;
                }
            }
        }
    }

    /// whether what is free or the net's own
    #[inline(always)]
    fn free(&self, its: i32) -> bool {
        its == 0 || its == self.nid
    }
}

/// WHAT SHARING COSTS AT THE MOST, for each route on a cell so many steps more, times what the plan counts a route for. At twice as much the first ways were lost for costing more than a
/// map can hold, and at a fifth a route was crossed in the last rounds where a way round was left, over ground that is dear itself
const TOP: f64 = 200.0;

/// a tile's prices as they were last made, and of what: what each of the tables held there (its sum), the price of sharing where there is any, the layer's (their bits)
#[derive(Clone, Copy, Default)]
struct Made {
    held: [u64; 4],
    pf: u64,
    lc: u64,
    /// the one price of all its cells (0: each has its own, in `Prices::codes` under `at`)
    same: u32,
    at: u32,
    /// ...and where the fab floor's via has its own (0: made without it)
    small: u32,
}

/// WHAT A STEP AND A VIA COST, tile by tile, KEPT FROM ONE LEG TO THE NEXT: from one to the next only the tiles change that a route was lifted from or laid on, and a tile with nothing
/// on it has one price. The price of a cell is the same for every net but those of a width of their own and those that pay for ground besides: theirs are made for the leg alone
#[derive(Default)]
struct Prices {
    /// (the tables they are of, by their numbers; by tile of the board), the latest asked last
    sets: Vec<([u64; 4], Vec<Made>)>,
    /// (the first stands for none)
    codes: Vec<[u16; TILE]>,
    free: Vec<u32>,
    lent: Vec<u32>,
}

impl Prices {
    /// so many sets at the most: the cells and the places of the nets of two clearances
    const SETS: usize = 4;

    fn slot(&mut self) -> u32 {
        if self.codes.is_empty() {
            self.codes.push([0; TILE]);
        }
        self.free.pop().unwrap_or_else(|| {
            self.codes.push([0; TILE]);
            self.codes.len() as u32 - 1
        })
    }

    /// where the prices of these tables are kept, `n` tiles of them
    fn set(&mut self, ids: [u64; 4], n: usize) -> usize {
        if let Some(k) = self.sets.iter().position(|s| s.0 == ids) {
            let s = self.sets.remove(k);
            self.sets.push(s);
        } else {
            if self.sets.len() == Self::SETS {
                let old = self.sets.remove(0).1;
                self.free.extend(old.iter().flat_map(|m| [m.at, m.small]).filter(|&a| a > 0));
            }
            self.sets.push((ids, vec![Made::default(); n]));
        }
        self.sets.len() - 1
    }

    /// what was made for the leg before alone
    fn back(&mut self) {
        self.free.append(&mut self.lent);
    }
}

/// THE NET'S GROUND AS THE PLAN'S TABLES HAVE IT, in whole tiles of the board from the tile (`y0`, `x0`) on
struct Lay<'a> {
    ask: &'a Ask<'a>,
    y0: i64,
    x0: i64,
    /// rows of the board's places, and its tiles down and across
    rows: i64,
    down: i64,
    across: i64,
    kept: &'a mut Prices,
}

/// a tile's numbers, each one; false: all are 0
fn numbers(t: Option<&Tile>, out: &mut [i32; TILE]) -> bool {
    match t {
        None | Some(Tile::One(0)) => return false,
        Some(Tile::One(v)) => out.fill(*v),
        Some(Tile::Byte(t)) => out.iter_mut().zip(t.iter()).for_each(|(o, &v)| *o = v as i32),
        Some(Tile::Short(t)) => out.iter_mut().zip(t.iter()).for_each(|(o, &v)| *o = v as i32),
        Some(Tile::Long(t)) => out.copy_from_slice(&t[..]),
    }
    true
}

/// a bit for each of a tile's cells that `ok` says yes to, by rows
fn bits<X: Copy>(t: &[X; TILE], ok: impl Fn(X) -> bool) -> [u32; WIDE as usize] {
    std::array::from_fn(|r| {
        let its: &[X; 32] = t[r * 32..][..32].try_into().unwrap();
        let mut b = [0u8; 32];
        for q in 0..32 {
            b[q] = (ok(its[q]) as u8) << (q % 8);
        }
        u32::from_le_bytes(std::array::from_fn(|k| b[k * 8..][..8].iter().fold(0, |a, &x| a | x)))
    })
}

/// WHAT MAKES A TILE'S CELLS (or places) DEAR beside the ways on them: the history each has the number of, what the net pays there besides, and the room of wide nets, `neck` where it lies
struct Beside<'a> {
    hist: &'a [i32; TILE],
    price: &'a [f64],
    more: Option<(&'a [i32; TILE], &'a [f64])>,
    dear: &'a [i32; TILE],
    neck: f64,
}

impl Beside<'_> {
    /// the prices of all: `unit` steps, as many times more as all that says, `always` beside it, and that as many times more as `pf` says for each of the ways `used` on it
    fn priced(&self, unit: f64, always: f64, pf: f64, used: &[i32; TILE], most: u32, out: &mut [u16; TILE]) {
        let plain = code(unit * (1.0 + always), most);
        for r in 0..TILE / 32 {
            let row = |a: &[i32; TILE]| -> [i32; 32] { a[r * 32..][..32].try_into().unwrap() };
            let (used, hist, dear, more) = (row(used), row(self.hist), row(self.dear), self.more.map(|(m, by)| (row(m), by)));
            let out: &mut [u16; 32] = (&mut out[r * 32..][..32]).try_into().unwrap();
            let all = (0..32).fold(0, |a, i| a | used[i] | hist[i] | dear[i]) | more.map_or(0, |(m, _)| m.iter().fold(0, |a, v| a | v));
            if all == 0 {
                out.fill(plain);
                continue;
            }
            let mut v: [f64; 32] = std::array::from_fn(|i| self.price[hist[i] as usize]);
            if let Some((m, by)) = more {
                (0..32).filter(|&i| m[i] != 0).for_each(|i| v[i] += by[m[i] as usize]);
            }
            for i in 0..32 {
                let c = unit * (1.0 + (v[i] + if dear[i] != 0 { self.neck } else { 0.0 } + always)) * (1.0 + pf * used[i] as f64);
                out[i] = code(c, most);
            }
        }
    }
}

impl Lay<'_> {
    /// what a step costs at the price 1 on a layer, in steps on the cheapest
    fn step(&self, l: usize) -> f64 {
        self.ask.lc[l] / self.ask.cmin
    }

    /// which of a tile's cells lie on the board, inside its margin
    fn inside(&self, y: i64, x: i64) -> [u32; WIDE as usize] {
        let (w, j0, i0) = (self.ask.w, y * WIDE, x * WIDE);
        let wide = (w - i0).clamp(0, WIDE) as usize;
        let row = |j: i64| &self.ask.inz[(j * w + i0) as usize..][..wide];
        // (a tile off the board's rim, as most are: its first and last row are inside from end to end)
        let all = |j: i64| j < self.rows && wide == 32 && row(j).iter().fold(1, |a, &z| a & (z != 0) as u8) != 0;
        if all(j0) && all(j0 + WIDE - 1) {
            return [u32::MAX; WIDE as usize];
        }
        std::array::from_fn(|r| if j0 + (r as i64) < self.rows { row(j0 + r as i64).iter().enumerate().fold(0, |b, (q, &z)| b | ((z != 0) as u32) << q) } else { 0 })
    }

    /// which of a tile's cells the net may use: free ones and its own, inside the board's margin, and not closed to it by a keep-out
    fn open(&self, its: Option<&Tile>, shut: Option<&[u32; WIDE as usize]>, y: i64, x: i64) -> [u32; WIDE as usize] {
        let nid = self.ask.nid;
        let mut out = match its {
            None => return [0; WIDE as usize],
            Some(Tile::One(v)) if self.ask.free(*v) => [u32::MAX; WIDE as usize],
            Some(Tile::One(_)) => return [0; WIDE as usize],
            Some(Tile::Byte(t)) => bits(t, |v| v == 0 || v as i32 == nid),
            Some(Tile::Short(t)) => bits(t, |v| v == 0 || v as i32 == nid),
            Some(Tile::Long(t)) => bits(t, |v| v == 0 || v == nid),
        };
        out.iter_mut().zip(self.inside(y, x)).for_each(|(o, z)| *o &= z);
        if let Some(m) = shut {
            out.iter_mut().zip(m).for_each(|(o, m)| *o &= !m);
        }
        out
    }

    /// WHAT A STEP COSTS on the cells of a tile, each by its own history, the ways on it and the rooms it lies in -> the one price of all of them, or 0 and where theirs stand
    fn price(&mut self, l: usize, y: i64, x: i64) -> (u32, u32) {
        let (ask, li, lc) = (self.ask, l as i64, self.step(l));
        let plain = code(lc, MOST);
        let room = ask.room.as_ref().map(|r| r.cells);
        // (ground that is dear to this net alone, or that it pays for besides)
        let own = ask.tight.is_some() || ask.hist.more.is_some_and(|m| !matches!(m.cells.tile(li, y, x), None | Some(Tile::One(0))));
        let now = Made {
            held: [ask.used.sum(li, y, x), ask.hist.cells.sum(li, y, x), room.map_or(0, |r| r.sum(li, y, x)), 0],
            pf: if ask.used.sum(li, y, x) != 0 { ask.pf.to_bits() } else { 0 },
            lc: lc.to_bits(),
            ..Default::default()
        };
        let (mut set, mut was) = (0, Made::default());
        let t = ((li * self.down + y) * self.across + x) as usize;
        if !own {
            set = self.kept.set([ask.used.id(), ask.hist.cells.id(), room.map_or(0, |r| r.id()), 0], ask.lc.len() * (self.down * self.across) as usize);
            was = self.kept.sets[set].1[t];
            if (was.held, was.pf, was.lc) == (now.held, now.pf, now.lc) && was.same + was.at > 0 {
                return (was.same, was.at);
            }
        }
        let (mut used, mut hist, mut more, mut dear) = ([0i32; TILE], [0i32; TILE], [0i32; TILE], [0i32; TILE]);
        let mut any = numbers(ask.used.tile(li, y, x), &mut used) | numbers(ask.hist.cells.tile(li, y, x), &mut hist);
        if own {
            any |= ask.hist.more.is_some_and(|m| numbers(m.cells.tile(li, y, x), &mut more));
            let (j0, i0) = (y * WIDE, x * WIDE);
            let (rows, cols) = ((j0, (j0 + WIDE).min(self.rows)), (i0, (i0 + WIDE).min(ask.w)));
            let mut its = Vec::new();
            ask.dear(li, rows, cols, &mut its, &mut Vec::new());
            for (row, its) in dear.chunks_exact_mut(32).zip(its.chunks(((cols.1 - cols.0) as usize).max(1))) {
                row.iter_mut().zip(its).for_each(|(d, &i)| *d = i as i32);
                any |= its.iter().any(|&i| i);
            }
        } else if let Some(r) = room {
            any |= numbers(r.tile(li, y, x), &mut dear);
        }
        let mut made = Made { same: told(plain), ..now };
        if any {
            made.same = 0;
            made.at = if was.at > 0 { was.at } else { self.kept.slot() };
            let beside = Beside { hist: &hist, price: ask.hist.price, more: ask.hist.more.map(|m| (&more, m.cell)), dear: &dear, neck: ask.room.as_ref().map_or(0.0, |r| r.neck) };
            beside.priced(lc, 0.0, ask.pf, &used, MOST, &mut self.kept.codes[made.at as usize]);
        }
        if own {
            if made.at > 0 {
                self.kept.lent.push(made.at);
            }
        } else {
            if made.at == 0 && was.at > 0 {
                self.kept.free.push(was.at);
            }
            self.kept.sets[set].1[t] = made;
        }
        (made.same, made.at)
    }

    /// WHAT A VIA COSTS at the places of a tile: as `price`; and behind it where the fab floor's stand, which a net may have beside the run's (Small)
    fn via(&mut self, y: i64, x: i64) -> (u32, u32, u32) {
        let ask = self.ask;
        let unit = ask.via_cost / (ask.h * ask.cmin);
        let plain = code(unit, MOST_VIA);
        let room = ask.room.as_ref().map(|r| r.places);
        let small = ask.small.as_ref().map(|s| s.used);
        let own = ask.hist.more.is_some_and(|m| !matches!(m.places.tile(0, y, x), None | Some(Tile::One(0))));
        let held = [ask.vused.sum(0, y, x), ask.hist.places.sum(0, y, x), room.map_or(0, |r| r.sum(0, y, x)), small.map_or(0, |s| s.sum(0, y, x))];
        let now = Made {
            held,
            pf: if held[0] | held[3] != 0 { ask.pf.to_bits() } else { 0 },
            lc: unit.to_bits(),
            ..Default::default()
        };
        let (mut set, mut was) = (0, Made::default());
        let t = (y * self.across + x) as usize;
        if !own {
            set = self.kept.set([ask.vused.id(), ask.hist.places.id(), room.map_or(0, |r| r.id()), small.map_or(0, |s| s.id())], (self.down * self.across) as usize);
            was = self.kept.sets[set].1[t];
            if (was.held, was.pf, was.lc) == (now.held, now.pf, now.lc) && was.same + was.at > 0 {
                return (was.same, was.at, was.small);
            }
        }
        let (mut used, mut hist, mut more, mut dear, mut less) = ([0i32; TILE], [0i32; TILE], [0i32; TILE], [0i32; TILE], [0i32; TILE]);
        let any = numbers(ask.vused.tile(0, y, x), &mut used)
            | numbers(ask.hist.places.tile(0, y, x), &mut hist)
            | room.is_some_and(|r| numbers(r.tile(0, y, x), &mut dear))
            | small.is_some_and(|s| numbers(s.tile(0, y, x), &mut less))
            | ask.hist.more.is_some_and(|m| numbers(m.places.tile(0, y, x), &mut more));
        let mut made = Made { same: told(plain), ..now };
        if any {
            made.same = 0;
            made.at = if was.at > 0 { was.at } else { self.kept.slot() };
            let beside = Beside { hist: &hist, price: ask.hist.price, more: ask.hist.more.map(|m| (&more, m.via)), dear: &dear, neck: ask.room.as_ref().map_or(0.0, |r| r.via_neck) };
            beside.priced(unit, 0.0, ask.pf, &used, MOST_VIA, &mut self.kept.codes[made.at as usize]);
            if let Some(s) = &ask.small {
                made.small = if was.small > 0 { was.small } else { self.kept.slot() };
                beside.priced(unit, s.more, ask.pf, &less, MOST_VIA, &mut self.kept.codes[made.small as usize]);
            }
        }
        if own {
            self.kept.lent.extend([made.at, made.small].into_iter().filter(|&a| a > 0));
        } else {
            self.kept.free.extend([(was.at, made.at), (was.small, made.small)].into_iter().filter(|(w, m)| *w > 0 && *m == 0).map(|(w, _)| w));
            self.kept.sets[set].1[t] = made;
        }
        (made.same, made.at, made.small)
    }
}

impl tile_map::Ground for Lay<'_> {
    fn tile(&mut self, l: usize, y: usize, x: usize) -> tile_map::Tile {
        let (li, y, x) = (l as i64, self.y0 + y as i64, self.x0 + x as i64);
        if self.ask.lc[l] <= 0.0 || y >= self.down || x >= self.across {
            return tile_map::Tile { open: [0; 32], same: 1, at: 0 };
        }
        let open = self.open(self.ask.own.tile(li, y, x), self.ask.shut.and_then(|(cells, _)| cells.tile(li, y, x)), y, x);
        let (same, at) = self.price(l, y, x);
        tile_map::Tile { open, same, at }
    }

    #[inline(always)]
    fn prices(&self, at: u32) -> &[u16; TILE] {
        &self.kept.codes[at as usize]
    }

    fn over(&mut self, y: usize, x: usize, out: &mut tile_map::Over) {
        use tile_map::FAR;
        let (y, x) = (self.y0 + y as i64, self.x0 + x as i64);
        (out.v, out.least) = ([FAR; TILE], FAR);
        if y >= self.down || x >= self.across {
            return;
        }
        let open = self.open(self.ask.vown.tile(0, y, x), self.ask.shut.and_then(|(_, places)| places.tile(0, y, x)), y, x);
        if open == [0; 32] {
            return;
        }
        let (same, at, small) = self.via(y, x);
        // (where the run's via fits too: the cheaper of the two)
        let run = self.ask.small.as_ref().map(|s| match s.own.tile(0, y, x) {
            None => [0; 32],
            Some(Tile::One(v)) => [if self.ask.free(*v) { u32::MAX } else { 0 }; 32],
            Some(t) => {
                let mut its = [0i32; TILE];
                numbers(Some(t), &mut its);
                let nid = self.ask.nid;
                bits(&its, |v| v == 0 || v == nid)
            }
        });
        let less = self.ask.small.as_ref().map_or(0, |s| told(code(self.ask.via_cost / (self.ask.h * self.ask.cmin) * (1.0 + s.more), MOST_VIA)));
        for (r, &o) in open.iter().enumerate().filter(|(_, &o)| o != 0) {
            let to: &mut [u32; 32] = (&mut out.v[r * 32..][..32]).try_into().unwrap();
            let big: [u32; 32] = if same > 0 { [same; 32] } else { std::array::from_fn(|q| told(self.kept.codes[at as usize][r * 32 + q])) };
            let its = match &run {
                None => big,
                Some(run) => std::array::from_fn(|q| {
                    let s = if same > 0 { less } else { told(self.kept.codes[small as usize][r * 32 + q]) };
                    if run[r] >> q & 1 != 0 { s.min(big[q]) } else { s }
                }),
            };
            for q in 0..32 {
                to[q] = if o & 1 << q != 0 { its[q] } else { FAR };
                out.least = out.least.min(to[q]);
            }
        }
    }
}

thread_local! {
    static KEPT: RefCell<(tile_map::Kept, Prices)> = RefCell::default();
}

/// THE WAY OF A LEG, read off a map from its targets -> its cells from a source to a target.
fn by_map(ask: &Ask) -> Option<Vec<i64>> {
    use tile_map::{read_off, slant, Cell, Costs, Led, Search, Size, FAR, STEPS, T};
    let (n, nl, rows) = (ask.inz.len() as i64, ask.lc.len(), ask.inz.len() as i64 / ask.w);
    let (i0, j0, i1, j1) = ask.win;
    let (y0, x0) = (j0 >> LOG, i0 >> LOG);
    let size = Size { nl, down: ((j1 >> LOG) - y0 + 1) as usize, across: ((i1 >> LOG) - x0 + 1) as usize };
    let (h, w) = (size.down * T, size.across * T);
    // (a cell of the board in the window, and back)
    let find = |u: i64| {
        let (l, j, i) = (u / n, u % n / ask.w - y0 * WIDE, u % n % ask.w - x0 * WIDE);
        (u >= 0 && l < nl as i64 && ask.lc[l as usize] > 0.0 && j >= 0 && i >= 0 && j < h as i64 && i < w as i64).then_some((l as usize, j as usize, i as usize))
    };
    let back = |(l, j, i): Cell| l as i64 * n + (j as i64 + y0 * WIDE) * ask.w + i as i64 + x0 * WIDE;
    KEPT.with(|kept| {
        let (kept, prices) = &mut *kept.borrow_mut();
        prices.back();
        let mut lay = Lay { ask, y0, x0, rows, down: (rows + WIDE - 1) >> LOG, across: (ask.w + WIDE - 1) >> LOG, kept: prices };
        let least = 1.0 + ask.least;
        let steps: Vec<u32> = (0..nl).map(|l| if ask.lc[l] > 0.0 { told(code(lay.step(l) * least, MOST)) } else { 0 }).collect();
        let step = steps.iter().copied().filter(|&p| p > 0).min().unwrap_or(1);
        let mut m = Search::new(&mut lay, kept, size, step);
        // (the cells round one that a step may lead to from it: each, and whether it is a slanting one)
        let round = |m: &mut Search<Lay>, (l, j, i): Cell| -> Vec<(Cell, bool)> {
            let mut its = vec![];
            for (dj, di) in STEPS {
                let (y, x, aslant) = (j as i32 + dj, i as i32 + di, dj != 0 && di != 0);
                if y >= 0 && x >= 0 && (y as usize) < h && (x as usize) < w {
                    let v = (l, y as usize, x as usize);
                    if m.open(v) && (!aslant || m.open((l, v.1, i)) && m.open((l, j, v.2))) {
                        its.push((v, aslant));
                    }
                }
            }
            its
        };
        let aslant = |p: u32, on: bool| if on { slant(p) } else { p };
        // WHERE THE WAY MAY BEGIN: a source; one on closed ground (a pad's cell in another's reach) is left by a step or a via that may be taken from it
        let mut ends: Vec<(Cell, u32, i64)> = vec![];
        for &u in ask.sources {
            let Some(c) = find(u) else { continue };
            if m.open(c) {
                ends.push((c, 0, u));
                continue;
            }
            for (v, on) in round(&mut m, c) {
                let p = m.price(v);
                ends.push((v, aslant(p, on), u));
            }
            let p = m.via(c.1, c.2);
            for v in (0..nl).filter(|&o| o != c.0 && p < FAR).map(|o| (o, c.1, c.2)) {
                if m.open(v) {
                    ends.push((v, p, u));
                }
            }
        }
        let targets: Vec<Cell> = ask.targets.iter().filter_map(|&u| find(u)).collect();
        if targets.is_empty() || ends.is_empty() {
            return None;
        }
        let led = Led { ends: ends.iter().map(|e| (e.0, e.1)).collect(), steps, via: told(code(ask.via_cost * least / (ask.h * ask.cmin), MOST_VIA)) };
        // (a source that is a target: nothing to lay)
        let way = |m: &mut dyn Costs| {
            let best = ends.iter().map(|e| m.cost(e.0).saturating_add(e.1)).min().filter(|&c| c < FAR)?;
            let &(c, more, u) = ends.iter().find(|e| m.cost(e.0).saturating_add(e.1) == best)?;
            let mut way: Vec<i64> = if more > 0 || back(c) != u { vec![u] } else { vec![] };
            way.extend(read_off(m, c).into_iter().map(back));
            Some(way)
        };
        let sources: Vec<Cell> = ask.sources.iter().filter_map(|&u| find(u)).collect();
        m.find(&targets, &sources, &led);
        way(&mut m)
    })
}

/// The plan is made: the tables its searches kept from one to the next are given back
#[pyfunction]
pub fn plan_search_over() {
    KEPT.with(|k| *k.borrow_mut() = Default::default());
}

/// The tables are cell_table's, of the board's layers, rows and `w` columns; a cell is layer * N + j * w + i. own: 0 free, a net's
/// id (its copper: free to that net alone), -1 blocked. vown, a layer of the places: the same for a via's barrel. used / vused: the
/// other ways standing on a cell / within a via's spacing of a place. hist (cells, places, prices): the history of a cell and of a
/// place, the number of its price, 0 where it has none; `besides` (cells, their prices, places, theirs) the ground the net pays for besides. inz[place]:
/// 1 inside the board. lc[layer]: the layer's cost (<= 0: not routed on), the least of them `cmin`. -> the way's cells from a source
/// to a target, or None.
///
/// A number of the history stands for the same price as long as the tables are the same: what was made of them is kept.
///
/// `win` (i0, j0, i1, j1): the search's window, or None for the whole board; the map is made of whole tiles of the board (32 x 32
/// cells), so it is taken that much wider. No step leaves it. `shut` (cells, places): what is closed to the net besides.
///
/// `room` (cells, neck, places, via neck), `tight` (near a wall, others' ground, reach in cells), `small` (the run's via's
/// places, used by the floor's via, what it costs more): what is dear to the net (Dear, Tight), and the two sizes of via
/// (Small). Each is a table of the board; a search reads what lies on its way.
///
/// `least`: no history of a cell or a place in the window is below it (None, or 0: no ground there is cheaper than an empty board's).
#[pyfunction]
#[pyo3(signature = (own, vown, used, vused, hist, inz, lc, w, nid, h, cmin, via_cost, pf, sources, targets, win=None, shut=None, besides=None,
                    room=None, tight=None, small=None, least=None))]
#[allow(clippy::too_many_arguments, clippy::type_complexity)]
pub fn plan_search(
    own: PyRef<CellTable>,
    vown: PyRef<CellTable>,
    used: PyRef<CellTable>,
    vused: PyRef<CellTable>,
    hist: (PyRef<CellTable>, PyRef<CellTable>, PyReadonlyArray1<f64>),
    inz: PyReadonlyArray1<u8>,
    lc: Vec<f64>,
    w: i64,
    nid: i32,
    h: f64,
    cmin: f64,
    via_cost: f64,
    pf: f64,
    sources: Cells,
    targets: Cells,
    win: Option<(i64, i64, i64, i64)>,
    shut: Option<(PyRef<CellMask>, PyRef<CellMask>)>,
    besides: Option<(PyRef<CellTable>, PyReadonlyArray1<f64>, PyRef<CellTable>, PyReadonlyArray1<f64>)>,
    room: Option<(PyRef<CellTable>, f64, PyRef<CellTable>, f64)>,
    tight: Option<(PyRef<CellTable>, PyReadonlyArray1<i32>, f64)>,
    small: Option<(PyRef<CellTable>, PyRef<CellTable>, f64)>,
    least: Option<f64>,
) -> PyResult<Option<Vec<i64>>> {
    let inz = inz.as_slice()?;
    let (sources, targets) = (sources.numbers(), targets.numbers());
    let (rows, nl) = (inz.len() as i64 / w.max(1), lc.len() as i64);
    if [&own, &used, &hist.0].iter().any(|t| t.size() != (nl, rows, w)) || [&vown, &vused, &hist.1].iter().any(|t| t.size() != (1, rows, w)) {
        return Err(pyo3::exceptions::PyValueError::new_err("the tables are not of one board"));
    }
    let (i0, j0, i1, j1) = win.unwrap_or((0, 0, w - 1, rows - 1));
    let (i0, j0, i1, j1) = (i0.max(0), j0.max(0), i1.min(w - 1), j1.min(rows - 1));
    if i0 > i1 || j0 > j1 || cmin <= 0.0 || nl > 32 {
        return Ok(None);
    }
    let ask = Ask {
        own: &own,
        vown: &vown,
        shut: shut.as_ref().map(|(cells, places)| (&**cells, &**places)),
        used: &used,
        vused: &vused,
        hist: History {
            cells: &hist.0,
            places: &hist.1,
            price: hist.2.as_slice()?,
            more: match &besides {
                None => None,
                Some((cells, cell, places, via)) => Some(Besides { cells, cell: cell.as_slice()?, places, via: via.as_slice()? }),
            },
        },
        inz,
        lc: &lc,
        w,
        nid,
        h,
        cmin,
        via_cost,
        pf: pf.min(TOP),
        sources: &sources,
        targets: &targets,
        win: (i0 & !(WIDE - 1), j0 & !(WIDE - 1), (i1 | (WIDE - 1)).min(w - 1), (j1 | (WIDE - 1)).min(rows - 1)),
        room: room.as_ref().map(|(cells, neck, places, via_neck)| Dear { cells, neck: *neck, places, via_neck: *via_neck }),
        tight: match &tight {
            None => None,
            Some((theirs, who, r)) => {
                // (a row's reach, so many rows off: the cells of the disc of r cells)
                let inside = |j: i64, i: i64| (j * j + i * i) as f64 <= r * r + 1e-9;
                let reach = (0..).take_while(|&j| inside(j, 0)).map(|j| (0..).take_while(|&i| inside(j, i)).count() as i64 - 1).collect();
                Some(Tight { theirs, who: who.as_slice()?, reach })
            }
        },
        small: small.as_ref().map(|(own, used, more)| Small { own, used, more: *more }),
        least: least.unwrap_or(0.0).min(0.0),
    };
    Ok(by_map(&ask))
}
