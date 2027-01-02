//! Where things lie: a grid of square cells over the board, each with the numbers of what comes into it.

use super::geom::*;

#[derive(Default)]
pub struct Grid {
    x0: i64,
    y0: i64,
    cell: i64,
    nx: i64,
    ny: i64,
    from: Vec<u32>,
    what: Vec<u32>,
}

impl Grid {
    /// A grid over BX for about N things, its cells no smaller than LEAST
    pub fn over(bx: &Bx, n: usize, least: i64) -> Grid {
        if bx.is_none() {
            return Grid { cell: 1_000_000, nx: 1, ny: 1, ..Default::default() };
        }
        let (w, h) = (bx.x1 as i64 - bx.x0 as i64 + 1, bx.y1 as i64 - bx.y0 as i64 + 1);
        let mut cell = (((w as f64) * (h as f64) / (n.max(16) as f64)).sqrt() as i64).max(least);
        while (w / cell + 1) * (h / cell + 1) > 4 * n as i64 + 4096 {
            cell += cell / 2;
        }
        Grid { x0: bx.x0 as i64, y0: bx.y0 as i64, cell, nx: w / cell + 1, ny: h / cell + 1, from: Vec::new(), what: Vec::new() }
    }

    #[inline]
    fn col(&self, x: i64) -> i64 {
        ((x - self.x0).div_euclid(self.cell)).clamp(0, self.nx - 1)
    }
    #[inline]
    fn row(&self, y: i64) -> i64 {
        ((y - self.y0).div_euclid(self.cell)).clamp(0, self.ny - 1)
    }

    /// F on every cell the box comes into
    #[inline]
    pub fn cells_of_box<F: FnMut(usize)>(&self, b: &Bx, mut f: F) {
        let (c0, c1) = (self.col(b.x0 as i64), self.col(b.x1 as i64));
        for r in self.row(b.y0 as i64)..=self.row(b.y1 as i64) {
            for c in c0..=c1 {
                f((r * self.nx + c) as usize);
            }
        }
    }

    /// F on every cell the line AB with the radius R round it comes into (a few more at its sides)
    pub fn cells_of_line<F: FnMut(usize)>(&self, a: P, b: P, r: i32, mut f: F) {
        let (a, b) = if a.y <= b.y { (a, b) } else { (b, a) };
        let r = r as i64;
        let (ay, by, ax, bx) = (a.y as i64, b.y as i64, a.x as i64, b.x as i64);
        let (r0, r1) = (self.row(ay - r), self.row(by + r));
        if r0 == r1 || ay == by || (ax - bx).abs() <= self.cell {
            let (c0, c1) = (self.col(ax.min(bx) - r), self.col(ax.max(bx) + r));
            for row in r0..=r1 {
                for c in c0..=c1 {
                    f((row * self.nx + c) as usize);
                }
            }
            return;
        }
        let slope = (bx - ax) as f64 / (by - ay).max(1) as f64;
        for row in r0..=r1 {
            // the part of the line that can reach this row of cells
            let (lo, hi) = (self.y0 + row * self.cell - r, self.y0 + (row + 1) * self.cell + r);
            let (ya, yb) = (lo.clamp(ay, by), hi.clamp(ay, by));
            let (xa, xb) = (ax as f64 + slope * (ya - ay) as f64, ax as f64 + slope * (yb - ay) as f64);
            let (c0, c1) = (self.col(xa.min(xb).floor() as i64 - r), self.col(xa.max(xb).ceil() as i64 + r));
            for c in c0..=c1 {
                f((row * self.nx + c) as usize);
            }
        }
    }

    /// Fill it: EACH calls back with every (cell, thing), twice over in the same order
    pub fn fill<F: Fn(&Grid, &mut dyn FnMut(usize, u32))>(&mut self, each: F) {
        let n = (self.nx * self.ny) as usize;
        let mut from = vec![0u32; n + 1];
        each(self, &mut |c, _| from[c + 1] += 1);
        for k in 0..n {
            from[k + 1] += from[k];
        }
        let mut at = from.clone();
        let mut what = vec![0u32; from[n] as usize];
        each(self, &mut |c, w| {
            what[at[c] as usize] = w;
            at[c] += 1;
        });
        self.from = from;
        self.what = what;
    }

    #[inline]
    pub fn at(&self, cell: usize) -> &[u32] {
        if self.from.is_empty() {
            return &[];
        }
        &self.what[self.from[cell] as usize..self.from[cell + 1] as usize]
    }
}

/// The ring of a pour with its sides by place: is a point in it, how far is a thing from its border
pub struct Ring {
    grid: Grid,
    /// of each cell: does its middle lie in the ring
    middle_in: Vec<bool>,
    pub bx: Bx,
}

// (a cell's middle, in tenths of a nm, stands on no corner of the ring and on no side of it along the usual directions)
const OFF: (i64, i64) = (5, 3);

impl Ring {
    pub fn of(ring: &[P], bx: Bx) -> Ring {
        let n = ring.len();
        let mut grid = Grid::over(&bx, n, 100_000);
        let side = |k: usize| (ring[k], ring[if k + 1 == n { 0 } else { k + 1 }]);
        grid.fill(|g, put| {
            for k in 0..n {
                let (a, b) = side(k);
                g.cells_of_line(a, b, 0, |c| put(c, k as u32));
            }
        });
        // along the line through the middles of each row of cells: where the ring is crossed
        let (nx, ny) = (grid.nx as usize, grid.ny as usize);
        let mut middle_in = vec![false; nx * ny];
        let mut rows: Vec<Vec<f64>> = vec![Vec::new(); ny];
        for k in 0..n {
            let (a, b) = side(k);
            let (lo, hi) = (a.y.min(b.y) as i64, a.y.max(b.y) as i64);
            let first = (lo - grid.y0 - grid.cell / 2).div_euclid(grid.cell).max(0);
            for r in first..ny as i64 {
                let y = grid.y0 + r * grid.cell + grid.cell / 2;
                if y >= hi {
                    break;
                }
                if y >= lo {
                    let y = y as f64 + OFF.1 as f64 * 0.1;
                    rows[r as usize].push(a.x as f64 + (y - a.y as f64) * (b.x as f64 - a.x as f64) / (b.y as f64 - a.y as f64));
                }
            }
        }
        for (r, xs) in rows.iter_mut().enumerate() {
            xs.sort_by(|a, b| a.total_cmp(b));
            let mut k = 0;
            for c in 0..nx {
                let x = (grid.x0 + c as i64 * grid.cell + grid.cell / 2) as f64 + OFF.0 as f64 * 0.1;
                while k < xs.len() && xs[k] < x {
                    k += 1;
                }
                middle_in[r * nx + c] = k % 2 == 1;
            }
        }
        Ring { grid, middle_in, bx }
    }

    /// is Q in the ring
    pub fn holds(&self, ring: &[P], q: P) -> bool {
        if !self.bx.holds(q) {
            return false;
        }
        let g = &self.grid;
        let (c, r) = (g.col(q.x as i64), g.row(q.y as i64));
        let cell = (r * g.nx + c) as usize;
        let (mx, my) = (10 * (g.x0 + c * g.cell + g.cell / 2) + OFF.0, 10 * (g.y0 + r * g.cell + g.cell / 2) + OFF.1);
        let (qx, qy) = (10 * q.x as i64, 10 * q.y as i64);
        let mut inside = self.middle_in[cell];
        // straight from the cell's middle to Q: each side of the ring crossed on the way turns the answer round
        for &k in g.at(cell) {
            let (a, b) = (ring[k as usize], ring[if k as usize + 1 == ring.len() { 0 } else { k as usize + 1 }]);
            let off = |v: P| (qx - mx) * (10 * v.y as i64 - my) - (qy - my) * (10 * v.x as i64 - mx) > 0;
            if off(a) == off(b) {
                continue;
            }
            let (dx, dy) = (b.x as i64 - a.x as i64, b.y as i64 - a.y as i64);
            let by = |x: i64, y: i64| dx * (y - 10 * a.y as i64) - dy * (x - 10 * a.x as i64) > 0;
            if by(mx, my) != by(qx, qy) {
                inside = !inside;
            }
        }
        inside
    }

    /// The gap between a shape and the ring's inside, 0 where they touch; None where it is more than LIMIT
    pub fn gap(&self, ring: &[P], pool: &[P], s: &Prim, limit: f64) -> Option<f64> {
        let reach = s.r as f64 + limit;
        let d = self.core_off2(ring, pool, s, limit)?;
        (d <= reach * reach).then(|| (d.sqrt() - s.r as f64).max(0.0))
    }

    /// does a shape lie in the ring: as KiCad joins copper, where a round end only meets the border it does not
    pub fn meets(&self, ring: &[P], pool: &[P], s: &Prim) -> bool {
        self.core_off2(ring, pool, s, 0.0).is_some_and(|d| d == 0.0 || d < s.r as f64 * s.r as f64)
    }

    /// From a shape's core to the ring's inside, squared, where the shape is within LIMIT of it
    fn core_off2(&self, ring: &[P], pool: &[P], s: &Prim, limit: f64) -> Option<f64> {
        if s.bx.off2(&self.bx) > limit * limit {
            return None;
        }
        if self.holds(ring, s.a) {
            return Some(0.0);
        }
        self.border_off2(ring, pool, s, limit)
    }

    /// the sides of the ring in the cells of a box, each once
    pub fn sides_in(&self, bx: &Bx) -> Vec<u32> {
        let mut sides: Vec<u32> = Vec::new();
        if self.bx.meets(bx) {
            self.grid.cells_of_box(bx, |c| sides.extend_from_slice(self.grid.at(c)));
        }
        sides.sort_unstable();
        sides.dedup();
        sides
    }

    /// is a side of the ring in one of the cells of a box
    pub fn any_near(&self, bx: &Bx) -> bool {
        let mut is = false;
        if self.bx.meets(bx) {
            self.grid.cells_of_box(bx, |c| is |= !self.grid.at(c).is_empty());
        }
        is
    }

    /// The gap between a shape and the ring's border, None where it is more than LIMIT
    pub fn off_border(&self, ring: &[P], pool: &[P], s: &Prim, limit: f64) -> Option<f64> {
        let d = self.border_off2(ring, pool, s, limit)?.sqrt() - s.r as f64;
        (d <= limit).then(|| d.max(0.0))
    }

    fn border_off2(&self, ring: &[P], pool: &[P], s: &Prim, limit: f64) -> Option<f64> {
        let reach = (s.r as f64 + limit).ceil() as i32;
        let mut best = f64::MAX;
        let n = ring.len();
        let side = |k: u32| (ring[k as usize], ring[if k as usize + 1 == n { 0 } else { k as usize + 1 }]);
        match s.core {
            Core::Point => self.grid.cells_of_box(&s.bx.grown(limit.ceil() as i32), |c| {
                for &k in self.grid.at(c) {
                    let (a, b) = side(k);
                    best = best.min(off_line2(s.a, a, b));
                }
            }),
            Core::Line => self.grid.cells_of_line(s.a, s.b, reach, |c| {
                for &k in self.grid.at(c) {
                    let (a, b) = side(k);
                    best = best.min(lines_off2(s.a, s.b, a, b));
                }
            }),
            // (each side of the polygon for itself, and the ring may lie in it)
            Core::Poly => {
                let own = s.ring(pool);
                if in_ring(ring[0], own) {
                    return Some(0.0);
                }
                for (i, &c) in own.iter().enumerate() {
                    let d = own[if i + 1 == own.len() { 0 } else { i + 1 }];
                    self.grid.cells_of_line(c, d, reach, |cell| {
                        for &k in self.grid.at(cell) {
                            let (a, b) = side(k);
                            best = best.min(lines_off2(c, d, a, b));
                        }
                    });
                    if best == 0.0 {
                        break;
                    }
                }
            }
        }
        (best < f64::MAX).then_some(best)
    }

    /// In how many points the ring meets another closed line: a point where it only touches counts, and where a side of the one
    /// lies on a side of the other an end of that other's side counts too (as KiCad finds them)
    pub fn met_by(&self, ring: &[P], line: &[P]) -> usize {
        let (n, m) = (ring.len(), line.len());
        let mut at: Vec<(i32, i32)> = Vec::new();
        for k in 0..m {
            let (c, d) = (line[k], line[(k + 1) % m]);
            self.grid.cells_of_line(c, d, 0, |cell| {
                for &i in self.grid.at(cell) {
                    let (a, b) = (ring[i as usize], ring[if i as usize + 1 == n { 0 } else { i as usize + 1 }]);
                    if !lines_meet(a, b, c, d) {
                        continue;
                    }
                    let (da, db) = (cross(c, d, a), cross(c, d, b));
                    let (dc, dd) = (cross(a, b, c), cross(a, b, d));
                    let q = if da == 0 && db == 0 || dc == 0 {
                        c
                    } else if dd == 0 {
                        d
                    } else if da == 0 {
                        a
                    } else if db == 0 {
                        b
                    } else {
                        let t = da as f64 / (da as f64 - db as f64);
                        p((a.x as f64 + t * (b.x as f64 - a.x as f64)).round() as i32, (a.y as f64 + t * (b.y as f64 - a.y as f64)).round() as i32)
                    };
                    at.push((q.x, q.y));
                }
            });
        }
        at.sort_unstable();
        at.dedup();
        at.len()
    }

    /// How often the ring comes over the line that lies FAR round a shape (convex, or taken as such)
    pub fn crossed(&self, ring: &[P], pool: &[P], shape: &[Prim], far: f64) -> usize {
        let n = ring.len();
        let mut bx = Bx::NONE;
        shape.iter().for_each(|s| bx.join(&s.bx));
        let sides = self.sides_in(&bx.grown(far.ceil() as i32));
        let off = |s: &Prim| gaps(pool, shape, std::slice::from_ref(s), far).is_some_and(|g| g < far);
        let mut times = 0;
        for k in sides {
            let (a, b) = (ring[k as usize], ring[if k as usize + 1 == n { 0 } else { k as usize + 1 }]);
            match (off(&Prim::disc(a, 0)), off(&Prim::disc(b, 0))) {
                (true, true) => {}
                (false, false) => times += if off(&Prim::line(a, b, 0)) { 2 } else { 0 },
                _ => times += 1,
            }
        }
        times
    }
}

/// An area, a ring and the holes in it, by place; what comes into it by less than BY is not in it
pub struct Area<'a> {
    rings: &'a [Vec<P>],
    at: Vec<Ring>,
    by: f64,
    /// its corners moved inwards by BY, those that are then at least so far from its border (to the nanometre)
    corners: Vec<P>,
}

impl Area<'_> {
    pub fn of(rings: &[Vec<P>], by: f64) -> Area<'_> {
        let at = rings.iter().map(|r| {
            let mut bx = Bx::NONE;
            r.iter().for_each(|&q| bx.add(q));
            Ring::of(r, bx)
        }).collect();
        let mut area = Area { rings, at, by, corners: Vec::new() };
        area.corners = area.inner();
        area
    }

    /// is Q in it, and at least BY from its border
    fn deep(&self, q: P, by: f64) -> bool {
        let all = || self.rings.iter().zip(&self.at);
        all().filter(|(r, a)| a.holds(r, q)).count() % 2 == 1 && !all().any(|(r, a)| a.off_border(r, &[], &Prim::disc(q, 0), by).is_some_and(|d| d < by))
    }

    /// does a pour's ring come into it
    pub fn entered(&self, pour: &Ring, ring: &[P]) -> bool {
        // a corner of the area that lies in the pour, a corner of the pour that lies in the area, or a side of it that runs across
        self.corners.iter().any(|&c| pour.holds(ring, c)) || pour.sides_in(&self.at[0].bx).into_iter().any(|k| {
            let (a, b) = (ring[k as usize], ring[(k as usize + 1) % ring.len()]);
            self.deep(a, self.by) || self.middles(a, b).into_iter().any(|m| self.deep(m, self.by))
        })
    }

    fn inner(&self) -> Vec<P> {
        let by = self.by;
        let mut out = Vec::new();
        for (k, r) in self.rings.iter().enumerate() {
            let n = r.len();
            let to = if (area2(r) > 0.0) == (k == 0) { by } else { -by };
            let left = |a: P, b: P| {
                let (dx, dy) = (b.x as f64 - a.x as f64, b.y as f64 - a.y as f64);
                let l = (dx * dx + dy * dy).sqrt().max(1.0);
                (-dy / l, dx / l)
            };
            for i in 0..n {
                let (u, v) = (left(r[(i + n - 1) % n], r[i]), left(r[i], r[(i + 1) % n]));
                let t = to / (1.0 + u.0 * v.0 + u.1 * v.1).max(0.05);
                let q = p((r[i].x as f64 + t * (u.0 + v.0)).round() as i32, (r[i].y as f64 + t * (u.1 + v.1)).round() as i32);
                if self.deep(q, by - 2.0) {
                    out.push(q);
                }
            }
        }
        out
    }

    /// the middles of the pieces into which its border cuts the line AB; none where it does not
    fn middles(&self, a: P, b: P) -> Vec<P> {
        let mut at: Vec<f64> = Vec::new();
        for (r, ring) in self.rings.iter().zip(&self.at) {
            ring.grid.cells_of_line(a, b, 0, |cell| {
                for &k in ring.grid.at(cell) {
                    let (c, d) = (r[k as usize], r[(k as usize + 1) % r.len()]);
                    if lines_meet(a, b, c, d) {
                        let (x, y) = (cross(c, d, a) as f64, cross(c, d, b) as f64);
                        if x != y {
                            at.push((x / (x - y)).clamp(0.0, 1.0));
                        }
                    }
                }
            });
        }
        if at.is_empty() {
            return Vec::new();
        }
        at.extend([0.0, 1.0]);
        at.sort_by(f64::total_cmp);
        at.windows(2).filter(|w| w[1] > w[0]).map(|w| {
            let t = (w[0] + w[1]) / 2.0;
            p((a.x as f64 + t * (b.x as f64 - a.x as f64)).round() as i32, (a.y as f64 + t * (b.y as f64 - a.y as f64)).round() as i32)
        }).collect()
    }
}
