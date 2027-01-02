//! Shapes of copper in whole nm and the gaps between them.
//!
//! A shape is a point, a line or a filled polygon with a radius round it: a circle, an oval, a track, a pad with its corners
//! rounded or not. What is no such thing (a pad drawn by hand) is several of them.

#[derive(Clone, Copy, PartialEq, Eq, Debug, Default, Hash, PartialOrd, Ord)]
pub struct P {
    pub x: i32,
    pub y: i32,
}

#[inline]
pub fn p(x: i32, y: i32) -> P {
    P { x, y }
}

impl P {
    #[inline]
    pub fn to(self, o: P) -> f64 {
        self.to2(o).sqrt()
    }
    #[inline]
    pub fn to2(self, o: P) -> f64 {
        let (dx, dy) = (o.x as f64 - self.x as f64, o.y as f64 - self.y as f64);
        dx * dx + dy * dy
    }
    #[inline]
    pub fn plus(self, o: P) -> P {
        P { x: self.x + o.x, y: self.y + o.y }
    }
}

/// Q turned by DEG as KiCad turns a part (y grows downwards), to whole nm
pub fn turn(x: f64, y: f64, deg: f64) -> (f64, f64) {
    let d = deg.rem_euclid(360.0);
    if d == 0.0 {
        (x, y)
    } else if d == 90.0 {
        (y, -x)
    } else if d == 180.0 {
        (-x, -y)
    } else if d == 270.0 {
        (-y, x)
    } else {
        let (s, c) = d.to_radians().sin_cos();
        (y * s + x * c, y * c - x * s)
    }
}

pub fn turned(q: P, deg: f64) -> P {
    let (x, y) = turn(q.x as f64, q.y as f64, deg);
    p(x.round() as i32, y.round() as i32)
}

/// A box, its borders in it
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Bx {
    pub x0: i32,
    pub y0: i32,
    pub x1: i32,
    pub y1: i32,
}

impl Bx {
    pub const NONE: Bx = Bx { x0: i32::MAX, y0: i32::MAX, x1: i32::MIN, y1: i32::MIN };
    pub fn add(&mut self, q: P) {
        self.x0 = self.x0.min(q.x);
        self.y0 = self.y0.min(q.y);
        self.x1 = self.x1.max(q.x);
        self.y1 = self.y1.max(q.y);
    }
    pub fn join(&mut self, o: &Bx) {
        self.x0 = self.x0.min(o.x0);
        self.y0 = self.y0.min(o.y0);
        self.x1 = self.x1.max(o.x1);
        self.y1 = self.y1.max(o.y1);
    }
    #[inline]
    pub fn grown(&self, r: i32) -> Bx {
        if self.x0 > self.x1 {
            return *self;
        }
        Bx { x0: self.x0.saturating_sub(r), y0: self.y0.saturating_sub(r), x1: self.x1.saturating_add(r), y1: self.y1.saturating_add(r) }
    }
    #[inline]
    pub fn meets(&self, o: &Bx) -> bool {
        self.x0 <= o.x1 && o.x0 <= self.x1 && self.y0 <= o.y1 && o.y0 <= self.y1
    }
    #[inline]
    pub fn holds(&self, q: P) -> bool {
        self.x0 <= q.x && q.x <= self.x1 && self.y0 <= q.y && q.y <= self.y1
    }
    pub fn is_none(&self) -> bool {
        self.x0 > self.x1
    }
    /// how far the two stand apart, squared; 0 where they meet
    pub fn off2(&self, o: &Bx) -> f64 {
        let dx = (o.x0 as f64 - self.x1 as f64).max(self.x0 as f64 - o.x1 as f64).max(0.0);
        let dy = (o.y0 as f64 - self.y1 as f64).max(self.y0 as f64 - o.y1 as f64).max(0.0);
        dx * dx + dy * dy
    }
}

#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub enum Core {
    /// at `a`
    Point,
    /// from `a` to `b`
    Line,
    /// `n` corners from `off` on in the pool of points, filled
    Poly,
}

/// One simple shape: its core and the radius round it
#[derive(Clone, Copy, Debug)]
pub struct Prim {
    pub core: Core,
    pub a: P,
    pub b: P,
    pub off: u32,
    pub n: u32,
    pub r: i32,
    pub bx: Bx,
}

impl Prim {
    pub fn disc(a: P, r: i32) -> Prim {
        Prim { core: Core::Point, a, b: a, off: 0, n: 0, r, bx: Bx { x0: a.x, y0: a.y, x1: a.x, y1: a.y }.grown(r) }
    }
    pub fn line(a: P, b: P, r: i32) -> Prim {
        if a == b {
            return Prim::disc(a, r);
        }
        let mut bx = Bx::NONE;
        bx.add(a);
        bx.add(b);
        Prim { core: Core::Line, a, b, off: 0, n: 0, r, bx: bx.grown(r) }
    }
    /// the polygon PTS, put into POOL
    pub fn poly(pool: &mut Vec<P>, pts: &[P], r: i32) -> Prim {
        let mut bx = Bx::NONE;
        for &q in pts {
            bx.add(q);
        }
        let off = pool.len() as u32;
        pool.extend_from_slice(pts);
        Prim { core: Core::Poly, a: pts[0], b: pts[0], off, n: pts.len() as u32, r, bx: bx.grown(r) }
    }
    #[inline]
    pub fn ring<'a>(&self, pool: &'a [P]) -> &'a [P] {
        &pool[self.off as usize..(self.off + self.n) as usize]
    }
}

#[inline]
pub fn cross(a: P, b: P, c: P) -> i64 {
    (b.x as i64 - a.x as i64) * (c.y as i64 - a.y as i64) - (b.y as i64 - a.y as i64) * (c.x as i64 - a.x as i64)
}

/// do the lines AB and CD have a point in common, their ends counted
pub fn lines_meet(a: P, b: P, c: P, d: P) -> bool {
    if a.x.max(b.x) < c.x.min(d.x) || c.x.max(d.x) < a.x.min(b.x) || a.y.max(b.y) < c.y.min(d.y) || c.y.max(d.y) < a.y.min(b.y) {
        return false;
    }
    let (d1, d2) = (cross(a, b, c).signum(), cross(a, b, d).signum());
    let (d3, d4) = (cross(c, d, a).signum(), cross(c, d, b).signum());
    d1 * d2 <= 0 && d3 * d4 <= 0
}

/// the square of the distance of Q from the line AB, and the point of it that is nearest
#[inline]
pub fn off_line2(q: P, a: P, b: P) -> f64 {
    let (dx, dy) = (b.x as f64 - a.x as f64, b.y as f64 - a.y as f64);
    let (qx, qy) = (q.x as f64 - a.x as f64, q.y as f64 - a.y as f64);
    let l2 = dx * dx + dy * dy;
    let t = qx * dx + qy * dy;
    if t <= 0.0 {
        qx * qx + qy * qy
    } else if t >= l2 {
        q.to2(b)
    } else {
        let c = qx * dy - qy * dx;
        c * c / l2
    }
}

/// the point of the line AB nearest to Q
pub fn foot(q: P, a: P, b: P) -> P {
    let (dx, dy) = (b.x as f64 - a.x as f64, b.y as f64 - a.y as f64);
    let l2 = dx * dx + dy * dy;
    if l2 == 0.0 {
        return a;
    }
    let t = (((q.x as f64 - a.x as f64) * dx + (q.y as f64 - a.y as f64) * dy) / l2).clamp(0.0, 1.0);
    p((a.x as f64 + t * dx).round() as i32, (a.y as f64 + t * dy).round() as i32)
}

pub fn lines_off2(a: P, b: P, c: P, d: P) -> f64 {
    if lines_meet(a, b, c, d) {
        return 0.0;
    }
    off_line2(a, c, d).min(off_line2(b, c, d)).min(off_line2(c, a, b)).min(off_line2(d, a, b))
}

/// is Q in the polygon (on its border or not is left open)
pub fn in_ring(q: P, ring: &[P]) -> bool {
    let mut inside = false;
    let mut j = ring.len() - 1;
    for i in 0..ring.len() {
        let (a, b) = (ring[i], ring[j]);
        if (a.y > q.y) != (b.y > q.y) {
            // the side is crossed left or right of Q by the sign of a cross product: no division
            let c = cross(a, b, q);
            if (c > 0) == (b.y > a.y) && c != 0 {
                inside = !inside;
            }
        }
        j = i;
    }
    inside
}

/// how far the boxes round the lines AB and CD stand apart, squared
#[inline]
fn apart2(a: P, b: P, c: P, d: P) -> f64 {
    let dx = (c.x.min(d.x) as f64 - a.x.max(b.x) as f64).max(a.x.min(b.x) as f64 - c.x.max(d.x) as f64).max(0.0);
    let dy = (c.y.min(d.y) as f64 - a.y.max(b.y) as f64).max(a.y.min(b.y) as f64 - c.y.max(d.y) as f64).max(0.0);
    dx * dx + dy * dy
}

/// The square of the distance of the line AB from a filled ring; MOST2 where it is no less
fn line_ring2(a: P, b: P, ring: &[P], most2: f64) -> f64 {
    if in_ring(a, ring) {
        return 0.0;
    }
    let mut best = most2;
    let mut j = ring.len() - 1;
    for i in 0..ring.len() {
        if apart2(a, b, ring[j], ring[i]) < best {
            let d = if a == b { off_line2(a, ring[j], ring[i]) } else { lines_off2(a, b, ring[j], ring[i]) };
            if d < best {
                best = d;
                if d == 0.0 {
                    return 0.0;
                }
            }
        }
        j = i;
    }
    best
}

/// the same of two filled rings
fn rings_off2(r1: &[P], r2: &[P], most2: f64) -> f64 {
    if in_ring(r1[0], r2) || in_ring(r2[0], r1) { 0.0 } else { borders_off2(r1, r2, most2) }
}

/// and of the borders of two rings
fn borders_off2(r1: &[P], r2: &[P], most2: f64) -> f64 {
    let mut bx = Bx::NONE;
    r2.iter().for_each(|&q| bx.add(q));
    let (c0, c1) = (p(bx.x0, bx.y0), p(bx.x1, bx.y1));
    let mut best = most2;
    let mut j = r1.len() - 1;
    for i in 0..r1.len() {
        if apart2(r1[j], r1[i], c0, c1) < best {
            let mut l = r2.len() - 1;
            for k in 0..r2.len() {
                if apart2(r1[j], r1[i], r2[l], r2[k]) < best {
                    let d = lines_off2(r1[j], r1[i], r2[l], r2[k]);
                    if d < best {
                        best = d;
                        if d == 0.0 {
                            return 0.0;
                        }
                    }
                }
                l = k;
            }
        }
        j = i;
    }
    best
}

/// Do two areas touch, each a ring and the holes in it
pub fn areas_touch(x: &[Vec<P>], y: &[Vec<P>]) -> bool {
    let boxed = |v: &[Vec<P>]| -> Vec<Bx> {
        v.iter().map(|r| {
            let mut bx = Bx::NONE;
            r.iter().for_each(|&q| bx.add(q));
            bx
        }).collect()
    };
    let (bx, by) = (boxed(x), boxed(y));
    if x.iter().zip(&bx).any(|(r, b)| y.iter().zip(&by).any(|(t, c)| b.meets(c) && borders_off2(r, t, f64::MAX) == 0.0)) {
        return true;
    }
    let holds = |v: &[Vec<P>], q: P| v.iter().filter(|r| in_ring(q, r)).count() % 2 == 1;
    x.first().zip(y.first()).is_some_and(|(r, t)| holds(y, r[0]) || holds(x, t[0]))
}

/// the square of the distance between the two cores
pub fn cores_off2(pool: &[P], s: &Prim, t: &Prim) -> f64 {
    cores_within(pool, s, t, f64::MAX)
}

/// the same, where it is less than MOST2
fn cores_within(pool: &[P], s: &Prim, t: &Prim, most2: f64) -> f64 {
    use Core::*;
    match (s.core, t.core) {
        (Point, Point) => s.a.to2(t.a),
        (Point, Line) => off_line2(s.a, t.a, t.b),
        (Line, Point) => off_line2(t.a, s.a, s.b),
        (Line, Line) => lines_off2(s.a, s.b, t.a, t.b),
        (Poly, Poly) => rings_off2(s.ring(pool), t.ring(pool), most2),
        (_, Poly) => line_ring2(s.a, s.b, t.ring(pool), most2),
        (Poly, _) => line_ring2(t.a, t.b, s.ring(pool), most2),
    }
}

/// The gap between two shapes, 0 where they touch or overlap; None where it is surely more than LIMIT
#[inline]
pub fn gap(pool: &[P], s: &Prim, t: &Prim, limit: f64) -> Option<f64> {
    if s.bx.off2(&t.bx) > limit * limit {
        return None;
    }
    // (a little more than the limit: what lies on it is still found)
    let reach = limit + s.r as f64 + t.r as f64 + 1.0;
    let g = (cores_within(pool, s, t, reach * reach).sqrt() - s.r as f64 - t.r as f64).max(0.0);
    (g <= limit).then_some(g)
}

/// Does a shape come into a filled ring by more than BY (one with square corners: by so much)
pub fn comes_in(pool: &[P], s: &Prim, ring: &[P], by: f64) -> bool {
    let left = s.r as f64 - by;
    if left > 0.0 || s.core != Core::Poly {
        let most = left.max(0.0) * left.max(0.0);
        let d = match s.core {
            Core::Poly => rings_off2(s.ring(pool), ring, most + 1.0),
            _ => line_ring2(s.a, s.b, ring, most + 1.0),
        };
        return d == 0.0 || d < most;
    }
    // (a corner that is then no longer in it goes)
    let own = s.ring(pool);
    let q: Vec<P> = moved_in(own, -left).into_iter().filter(|&q| in_ring(q, own)).collect();
    q.len() > 2 && rings_off2(&q, ring, 1.0) == 0.0
}

/// The corners of a filled ring when its border is moved inwards by BY
pub fn moved_in(ring: &[P], by: f64) -> Vec<P> {
    let n = ring.len();
    let to = if area2(ring) > 0.0 { by } else { -by };
    let left = |a: P, b: P| {
        let (dx, dy) = (b.x as f64 - a.x as f64, b.y as f64 - a.y as f64);
        let l = (dx * dx + dy * dy).sqrt().max(1.0);
        (-dy / l, dx / l)
    };
    (0..n).map(|i| {
        let (u, v) = (left(ring[(i + n - 1) % n], ring[i]), left(ring[i], ring[(i + 1) % n]));
        let t = to / (1.0 + u.0 * v.0 + u.1 * v.1).max(0.05);
        p((ring[i].x as f64 + t * (u.0 + v.0)).round() as i32, (ring[i].y as f64 + t * (u.1 + v.1)).round() as i32)
    }).collect()
}

/// the least gap between two shapes of several pieces
pub fn gaps(pool: &[P], s: &[Prim], t: &[Prim], limit: f64) -> Option<f64> {
    let mut best: Option<f64> = None;
    for a in s {
        for b in t {
            if let Some(g) = gap(pool, a, b, best.unwrap_or(limit)) {
                best = Some(best.map_or(g, |x: f64| x.min(g)));
                if g == 0.0 {
                    return best;
                }
            }
        }
    }
    best
}

/// The centre of the arc from A over M to B and its radius; None where the three lie on a line
pub fn arc_centre(a: P, m: P, b: P) -> Option<(f64, f64, f64)> {
    let (ax, ay) = (a.x as f64, a.y as f64);
    let (bx, by) = (m.x as f64 - ax, m.y as f64 - ay);
    // (an arc that ends where it starts is the whole circle)
    if a == b && m != a {
        return Some((((a.x as i64 + m.x as i64) / 2) as f64, ((a.y as i64 + m.y as i64) / 2) as f64, a.to(m) / 2.0));
    }
    let (cx, cy) = (b.x as f64 - ax, b.y as f64 - ay);
    let d = 2.0 * (bx * cy - by * cx);
    if d == 0.0 {
        return None;
    }
    let (b2, c2) = (bx * bx + by * by, cx * cx + cy * cy);
    let (ux, uy) = ((cy * b2 - by * c2) / d, (bx * c2 - cx * b2) / d);
    Some((ax + ux, ay + uy, (ux * ux + uy * uy).sqrt()))
}

/// The arc from A over M to B as a chain of points, no farther off it than ERR (nm)
pub fn arc_points(a: P, m: P, b: P, err: f64) -> Vec<P> {
    let Some((ox, oy, r)) = arc_centre(a, m, b) else { return vec![a, b] };
    if a == b {
        return circle_points(p(ox as i32, oy as i32), r, err);
    }
    let ang = |q: P| (q.y as f64 - oy).atan2(q.x as f64 - ox);
    let (t0, tm, t1) = (ang(a), ang(m), ang(b));
    let tau = std::f64::consts::TAU;
    let (am, ab) = ((tm - t0).rem_euclid(tau), (t1 - t0).rem_euclid(tau));
    let sweep = if am <= ab { ab } else { ab - tau };
    circle_part(ox, oy, r, t0, sweep, a, b, err)
}

#[allow(clippy::too_many_arguments)]
fn circle_part(ox: f64, oy: f64, r: f64, t0: f64, sweep: f64, a: P, b: P, err: f64) -> Vec<P> {
    let step = if r > err { 2.0 * (1.0 - err / r).acos() } else { 1.0 };
    let n = ((sweep.abs() / step).ceil() as usize).clamp(2, 4096);
    let mut out = Vec::with_capacity(n + 1);
    out.push(a);
    for k in 1..n {
        let t = t0 + sweep * k as f64 / n as f64;
        out.push(p((ox + r * t.cos()).round() as i32, (oy + r * t.sin()).round() as i32));
    }
    out.push(b);
    out
}

/// a circle as a closed chain (its first point again at the end)
pub fn circle_points(o: P, r: f64, err: f64) -> Vec<P> {
    let a = p(o.x + r.round() as i32, o.y);
    circle_part(o.x as f64, o.y as f64, r, 0.0, std::f64::consts::TAU, a, a, err)
}

/// a cubic curve as a chain
pub fn curve_points(c: [P; 4], err: f64) -> Vec<P> {
    let len = c[0].to(c[1]) + c[1].to(c[2]) + c[2].to(c[3]);
    let n = ((len / (err * 200.0)).sqrt().ceil() as usize).clamp(8, 256);
    (0..=n)
        .map(|k| {
            let t = k as f64 / n as f64;
            let u = 1.0 - t;
            let w = [u * u * u, 3.0 * u * u * t, 3.0 * u * t * t, t * t * t];
            let (mut x, mut y) = (0.0, 0.0);
            for i in 0..4 {
                x += w[i] * c[i].x as f64;
                y += w[i] * c[i].y as f64;
            }
            p(x.round() as i32, y.round() as i32)
        })
        .collect()
}

pub fn area2(ring: &[P]) -> f64 {
    let mut a = 0.0;
    let mut j = ring.len().wrapping_sub(1);
    for i in 0..ring.len() {
        a += ring[j].x as f64 * ring[i].y as f64 - ring[i].x as f64 * ring[j].y as f64;
        j = i;
    }
    a
}
