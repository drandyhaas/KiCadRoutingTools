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
        if s.bx.off2(&self.bx) > limit * limit {
            return None;
        }
        if self.holds(ring, s.a) {
            return Some(0.0);
        }
        let reach = s.r as f64 + limit;
        let mut best = f64::MAX;
        let n = ring.len();
        let mut see = |cell: usize| {
            for &k in self.grid.at(cell) {
                let (a, b) = (ring[k as usize], ring[if k as usize + 1 == n { 0 } else { k as usize + 1 }]);
                let d = match s.core {
                    Core::Point => off_line2(s.a, a, b),
                    Core::Line => lines_off2(s.a, s.b, a, b),
                    Core::Poly => {
                        let side = Prim::line(a, b, 0);
                        cores_off2(pool, s, &side)
                    }
                };
                if d < best {
                    best = d;
                }
            }
        };
        match s.core {
            Core::Line => self.grid.cells_of_line(s.a, s.b, reach.ceil() as i32, &mut see),
            _ => self.grid.cells_of_box(&s.bx.grown(limit.ceil() as i32), &mut see),
        }
        if best == f64::MAX {
            return None;
        }
        let g = (best.sqrt() - s.r as f64).max(0.0);
        (g <= limit).then_some(g)
    }

    /// How often the ring comes over the line that lies FAR round a shape (convex, or taken as such)
    pub fn crossed(&self, ring: &[P], pool: &[P], shape: &[Prim], far: f64) -> usize {
        let n = ring.len();
        let mut bx = Bx::NONE;
        shape.iter().for_each(|s| bx.join(&s.bx));
        let mut sides: Vec<u32> = Vec::new();
        self.grid.cells_of_box(&bx.grown(far.ceil() as i32), |c| sides.extend_from_slice(self.grid.at(c)));
        sides.sort_unstable();
        sides.dedup();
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
