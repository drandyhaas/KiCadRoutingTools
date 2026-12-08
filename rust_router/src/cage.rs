//! The bus step's CAGE TESTS (awx/route_bus.py): `cage_test` (`_caged`) -- whether no track of the finest rung gets
//! from a ball to the rest of its net within the cage's view of it, nor to the view's edge, changing layers where a
//! via fits on every layer or at a via of the net's own -- and `far_cage_test` (`_far_caged`), the same question over
//! the whole way to the net's pads off the ball's part, at the end of this file. The Python's raster
//! (placement/reachability.py's slack field per layer: `_capsule`, `_rect`, `_region` stamped on the cells' centres,
//! one clearance class), with its answer cell for cell -- but for a pad's copper, stamped as check_drc grades it (a
//! circle round, an oval or a roundrect with its corners' arcs, a custom pad by its outlines) where the slack field
//! stamps the pad's rectangle:
//!
//! - the room a cell has is the clearance-adjusted distance to the nearest foreign copper, D = min(sqrt(e) * step -
//!   clearance, open room), e the squared distance in cells (scipy's exact transform), -1 on copper. Every test the
//!   Python makes of it (a track's slack 2 D >= track + 2 steps, a via's D >= via / 2 + step) is monotone in e, so each
//!   is `e >= K` for the smallest integer K that passes it -- found by bisection with the Python's own float
//!   operations -- and `e < K` is the foreign copper dilated by the disc of squared radius K - 1, row bitsets ORed;
//! - the own copper's islands and the free room's are walked (the Python labels and unions them: the same cells).
//!
//! The Python hands over what it reads per ball as arrays, the walls' filter (`_walls`) included: each segment and via
//! with its net and whether it is a wall whatever the ball's net (`keep`). Floating point: the same operations in the
//! same order (no fused multiply-add), C's `hypot` as numpy's, and every value the Python takes from its own `math`
//! (a pad's reach, a tilted pad's cosine and sine, a drill's capsule) computed there and passed in.

use numpy::ndarray::{ArrayView1, ArrayView2};
use numpy::{PyReadonlyArray1, PyReadonlyArray2};
use pyo3::prelude::*;

/// Python's int() of a float: truncated toward zero
#[inline]
fn pyint(x: f64) -> i64 {
    x.trunc() as i64
}

/// a w x h raster of bits, rows of `nw` words
struct Bits {
    w: usize,
    h: usize,
    nw: usize,
    v: Vec<u64>,
}

impl Bits {
    fn new(w: usize, h: usize) -> Bits {
        let nw = w.div_ceil(64);
        Bits { w, h, nw, v: vec![0u64; nw * h] }
    }
    #[inline]
    fn set(&mut self, x: usize, y: usize) {
        self.v[y * self.nw + (x >> 6)] |= 1u64 << (x & 63);
    }
    #[inline]
    fn get(&self, x: usize, y: usize) -> bool {
        (self.v[y * self.nw + (x >> 6)] >> (x & 63)) & 1 != 0
    }
    fn any(&self) -> bool {
        self.v.iter().any(|&x| x != 0)
    }
    /// the last word's bits past w
    fn tail_mask(&self) -> u64 {
        let r = self.w & 63;
        if r == 0 {
            !0u64
        } else {
            (1u64 << r) - 1
        }
    }
    /// the cells with a set cell at squared distance < k (k >= 1): each row grown by the half widths of the disc
    fn dilated(&self, k: i64) -> Bits {
        let mut out = Bits::new(self.w, self.h);
        if k <= 0 {
            return out;
        }
        let r2 = k - 1;
        let rr = isqrt(r2) as usize;
        let nw = self.nw;
        let tm = self.tail_mask();
        // grown[j]: every row grown by j cells either way, j = 0..=rr
        let mut grown: Vec<Vec<u64>> = Vec::with_capacity(rr + 1);
        grown.push(self.v.clone());
        for j in 1..=rr {
            let prev = &grown[j - 1];
            let mut g = vec![0u64; nw * self.h];
            for y in 0..self.h {
                let row = &prev[y * nw..(y + 1) * nw];
                let dst = &mut g[y * nw..(y + 1) * nw];
                for i in 0..nw {
                    let lo = if i > 0 { row[i - 1] >> 63 } else { 0 };
                    let hi = if i + 1 < nw { row[i + 1] << 63 } else { 0 };
                    dst[i] = row[i] | (row[i] << 1) | lo | (row[i] >> 1) | hi;
                }
                dst[nw - 1] &= tm;
            }
            grown.push(g);
        }
        let h = self.h as i64;
        for dy in -(rr as i64)..=(rr as i64) {
            let rem = r2 - dy * dy;
            if rem < 0 {
                continue;
            }
            let hw = isqrt(rem) as usize;
            let g = &grown[hw];
            for y in 0..h {
                let ys = y + dy;
                if ys < 0 || ys >= h {
                    continue;
                }
                let (src, dst) = (ys as usize * nw, y as usize * nw);
                for i in 0..nw {
                    out.v[dst + i] |= g[src + i];
                }
            }
        }
        out
    }
}

/// the integer square root (floor)
fn isqrt(n: i64) -> i64 {
    if n <= 0 {
        return 0;
    }
    let mut x = (n as f64).sqrt() as i64;
    while x * x > n {
        x -= 1;
    }
    while (x + 1) * (x + 1) <= n {
        x += 1;
    }
    x
}

/// the smallest e in [0, hi] that passes `pred` (monotone: false, then true), hi + 1 when none does
fn kmin(pred: &dyn Fn(i64) -> bool, hi: i64) -> i64 {
    if !pred(hi) {
        return hi + 1;
    }
    let (mut lo, mut up) = (0i64, hi);
    while lo < up {
        let mid = lo + (up - lo) / 2;
        if pred(mid) {
            up = mid;
        } else {
            lo = mid + 1;
        }
    }
    lo
}

struct Raster {
    w: usize,
    h: usize,
    vx0: f64,
    vy0: f64,
    step: f64,
}

impl Raster {
    /// reachability._capsule: a thick segment (a via as a zero-length one), stamped where the cell centre's distance
    /// to it is <= r
    #[allow(clippy::too_many_arguments)]
    fn capsule(&self, g: &mut Bits, x0: f64, y0: f64, x1: f64, y1: f64, r: f64) {
        let (w, h) = (self.w as i64, self.h as i64);
        let gx0 = pyint(((if x1 < x0 { x1 } else { x0 }) - r - self.vx0) / self.step).max(0);
        let gx1 = (pyint(((if x1 > x0 { x1 } else { x0 }) + r - self.vx0) / self.step) + 2).min(w);
        let gy0 = pyint(((if y1 < y0 { y1 } else { y0 }) - r - self.vy0) / self.step).max(0);
        let gy1 = (pyint(((if y1 > y0 { y1 } else { y0 }) + r - self.vy0) / self.step) + 2).min(h);
        if gx0 >= gx1 || gy0 >= gy1 {
            return;
        }
        let dx = x1 - x0;
        let dy = y1 - y0;
        let l2 = dx * dx + dy * dy;
        for ys in gy0..gy1 {
            let py = self.vy0 + (ys as f64 + 0.5) * self.step;
            for xs in gx0..gx1 {
                let px = self.vx0 + (xs as f64 + 0.5) * self.step;
                let d = if l2 < 1e-12 {
                    (px - x0).hypot(py - y0)
                } else {
                    let t = (((px - x0) * dx + (py - y0) * dy) / l2).max(0.0).min(1.0);
                    (px - (x0 + t * dx)).hypot(py - (y0 + t * dy))
                };
                if d <= r {
                    g.set(xs as usize, ys as usize);
                }
            }
        }
    }

    /// a pad's copper as check_drc grades it (point_to_pad_distance): its rectangle with corners rounded at `r`
    /// (check_drc.pad_corner_radius -- half the short side for a circle or an oval, the ratio of a roundrect, 0 for a
    /// plain rectangle), a cell stamped where its centre lies on the copper. `reach` its half diagonal; a tilted pad's
    /// cosine and sine of minus its residual angle. With `r` 0 this is reachability._rect, cell for cell; a round
    /// ball stamped as its square read the via sites between an array's balls as having no room (0.101 against the
    /// 0.149 a 0.23 mm ball at a 0.5 mm pitch leaves at a 0.09 clearance) and walled in balls a via escapes
    #[allow(clippy::too_many_arguments)]
    fn rect(&self, g: &mut Bits, cx: f64, cy: f64, sx: f64, sy: f64, reach: f64, tilt: bool, c: f64, s: f64, r: f64) {
        let (w, h) = (self.w as i64, self.h as i64);
        let gx0 = pyint((cx - reach - self.vx0) / self.step).max(0);
        let gx1 = (pyint((cx + reach - self.vx0) / self.step) + 2).min(w);
        let gy0 = pyint((cy - reach - self.vy0) / self.step).max(0);
        let gy1 = (pyint((cy + reach - self.vy0) / self.step) + 2).min(h);
        if gx0 >= gx1 || gy0 >= gy1 {
            return;
        }
        let hx = sx / 2.0;
        let hy = sy / 2.0;
        // (the straight sides' half lengths: past them a corner's arc)
        let (ix, iy) = (hx - r, hy - r);
        for ys in gy0..gy1 {
            let py0 = self.vy0 + (ys as f64 + 0.5) * self.step - cy;
            for xs in gx0..gx1 {
                let px0 = self.vx0 + (xs as f64 + 0.5) * self.step - cx;
                let (px, py) = if tilt { (px0 * c - py0 * s, px0 * s + py0 * c) } else { (px0, py0) };
                if px.abs() <= hx && py.abs() <= hy {
                    if r > 0.0 {
                        let (ax, ay) = (px.abs() - ix, py.abs() - iy);
                        if ax > 0.0 && ay > 0.0 && ax.hypot(ay) > r {
                            continue;
                        }
                    }
                    g.set(xs as usize, ys as usize);
                }
            }
        }
    }

    /// reachability._region: a polygon less its holes, check_connected.points_in_polygon_mask's even-odd test on the
    /// cells' centres
    fn region(&self, g: &mut Bits, poly: &[(f64, f64)], holes: &[Vec<(f64, f64)>]) {
        let (w, h) = (self.w as i64, self.h as i64);
        let (mut mnx, mut mxx, mut mny, mut mxy) = (poly[0].0, poly[0].0, poly[0].1, poly[0].1);
        for &(x, y) in poly {
            if x < mnx {
                mnx = x;
            }
            if x > mxx {
                mxx = x;
            }
            if y < mny {
                mny = y;
            }
            if y > mxy {
                mxy = y;
            }
        }
        let gx0 = pyint((mnx - self.vx0) / self.step).max(0);
        let gx1 = (pyint((mxx - self.vx0) / self.step) + 2).min(w);
        let gy0 = pyint((mny - self.vy0) / self.step).max(0);
        let gy1 = (pyint((mxy - self.vy0) / self.step) + 2).min(h);
        if gx0 >= gx1 || gy0 >= gy1 {
            return;
        }
        for ys in gy0..gy1 {
            let py = self.vy0 + (ys as f64 + 0.5) * self.step;
            for xs in gx0..gx1 {
                let px = self.vx0 + (xs as f64 + 0.5) * self.step;
                let mut m = pip(px, py, poly);
                if m {
                    for hole in holes {
                        if hole.len() >= 3 && pip(px, py, hole) {
                            m = false;
                        }
                    }
                }
                if m {
                    g.set(xs as usize, ys as usize);
                }
            }
        }
    }
}

/// check_connected.points_in_polygon_mask at one point: the even-odd ray cast, vertex i against i - 1
#[inline]
fn pip(px: f64, py: f64, poly: &[(f64, f64)]) -> bool {
    let n = poly.len();
    if n < 3 {
        return false;
    }
    let mut odd = false;
    for i in 0..n {
        let (xi, yi) = poly[i];
        let (xj, yj) = poly[(i + n - 1) % n];
        if (yi > py) != (yj > py) {
            let xint = (xj - xi) * (py - yi) / (yj - yi) + xi;
            if px < xint {
                odd = !odd;
            }
        }
    }
    odd
}

/// a board's copper as the Python hands it over (awx/route_bus.py `_CageCrop`)
struct Copper<'a> {
    segs: ArrayView2<'a, f64>,
    seg_layer: ArrayView1<'a, i64>,
    seg_net: ArrayView1<'a, i64>,
    seg_keep: ArrayView1<'a, bool>,
    vias: ArrayView2<'a, f64>,
    via_net: ArrayView1<'a, i64>,
    via_keep: ArrayView1<'a, bool>,
    holes: ArrayView2<'a, f64>,
    pads: ArrayView2<'a, f64>,
    pad_mask: ArrayView1<'a, i64>,
    pad_net: ArrayView1<'a, i64>,
    pad_polys: &'a [(usize, Vec<(f64, f64)>)],
    keepouts: &'a [(i64, Vec<(f64, f64)>, Vec<Vec<(f64, f64)>>)],
}

/// the slack field's answers on each layer of `order` for the net `own_net`: (its own copper, the cells a track is
/// free on -- 2 D >= `thr`, own copper free whatever its room -- and the via sites: the tap grid's cells with D >=
/// `vneed` on every layer)
#[allow(clippy::too_many_arguments)]
fn fields(
    ras: &Raster,
    cu: &Copper,
    order: &[usize],
    own_net: i64,
    clearance: f64,
    thr: f64,
    vneed: f64,
    open_room: f64,
    own_slack: f64,
    tap_x: &[i64],
    tap_y: &[i64],
) -> (Vec<Bits>, Vec<Bits>, Bits) {
    let (w, h, step) = (ras.w, ras.h, ras.step);
    let nl = order.len();
    // the room's tests as thresholds on the squared distance (cells) to the nearest foreign copper: D(e) as the
    // Python computes it, and each test monotone in it
    let dval = |e: i64| -> f64 {
        let v = (e as f64).sqrt() * step - clearance;
        if v < open_room {
            v
        } else {
            open_room
        }
    };
    let hi = ((w as i64 - 1) * (w as i64 - 1) + (h as i64 - 1) * (h as i64 - 1)).max(1);
    let k_free = kmin(&|e| 2.0 * dval(e) >= thr, hi);
    let k_via = kmin(&|e| dval(e) >= vneed, hi);
    // on foreign copper D is -1; with none in the layer, the open room
    let free_on_copper = 2.0 * -1.0 >= thr;
    let via_on_copper = -1.0 >= vneed;
    let free_open = 2.0 * open_room >= thr;
    let via_open = open_room >= vneed;
    // own copper is free whatever its room (its slack the own slack): as the Python
    let own_free = own_slack >= thr;

    let mut own: Vec<Bits> = Vec::with_capacity(nl);
    let mut free: Vec<Bits> = Vec::with_capacity(nl);
    let mut via_ok = Bits::new(w, h);
    let mut has_poly = vec![false; cu.pads.nrows()];
    for (i, poly) in cu.pad_polys {
        if *i < has_poly.len() && poly.len() >= 3 {
            has_poly[*i] = true;
        }
    }
    // the via sites: the route step's tap grid
    for &cy in tap_y {
        for &cx in tap_x {
            via_ok.set(cx as usize, cy as usize);
        }
    }
    for &bl in order {
        let mut occ = Bits::new(w, h);
        let mut o = Bits::new(w, h);
        for i in 0..cu.segs.nrows() {
            if cu.seg_layer[i] as usize != bl || !(cu.seg_keep[i] || cu.seg_net[i] == own_net) {
                continue;
            }
            let g = if cu.seg_net[i] == own_net { &mut o } else { &mut occ };
            ras.capsule(g, cu.segs[[i, 0]], cu.segs[[i, 1]], cu.segs[[i, 2]], cu.segs[[i, 3]], cu.segs[[i, 4]]);
        }
        for i in 0..cu.vias.nrows() {
            if !(cu.via_keep[i] || cu.via_net[i] == own_net) {
                continue;
            }
            let g = if cu.via_net[i] == own_net { &mut o } else { &mut occ };
            let (x, y) = (cu.vias[[i, 0]], cu.vias[[i, 1]]);
            ras.capsule(g, x, y, x, y, cu.vias[[i, 2]]);
        }
        for i in 0..cu.holes.nrows() {
            ras.capsule(&mut occ, cu.holes[[i, 0]], cu.holes[[i, 1]], cu.holes[[i, 2]], cu.holes[[i, 3]],
                        cu.holes[[i, 4]]);
        }
        for i in 0..cu.pads.nrows() {
            if (cu.pad_mask[i] >> bl) & 1 == 0 || has_poly[i] {
                continue;
            }
            let g = if cu.pad_net[i] == own_net { &mut o } else { &mut occ };
            ras.rect(g, cu.pads[[i, 0]], cu.pads[[i, 1]], cu.pads[[i, 2]], cu.pads[[i, 3]], cu.pads[[i, 4]],
                     cu.pads[[i, 5]] != 0.0, cu.pads[[i, 6]], cu.pads[[i, 7]], cu.pads[[i, 8]]);
        }
        // (a custom or chamfered pad: its own outlines, as check_drc reads them)
        for (i, poly) in cu.pad_polys {
            let i = *i;
            if i >= cu.pads.nrows() || (cu.pad_mask[i] >> bl) & 1 == 0 || poly.len() < 3 {
                continue;
            }
            let g = if cu.pad_net[i] == own_net { &mut o } else { &mut occ };
            ras.region(g, poly, &[]);
        }
        for (mask, poly, hs) in cu.keepouts {
            if (mask >> bl) & 1 != 0 && poly.len() >= 3 {
                ras.region(&mut occ, poly, hs);
            }
        }
        let tm = occ.tail_mask();
        let nw = occ.nw;
        let mut fr = Bits::new(w, h);
        if occ.any() {
            // free: own (own_free), else on copper (free_on_copper), else e >= k_free; the via room the same
            let dfree = occ.dilated(k_free);
            let dvia = occ.dilated(k_via);
            for i in 0..occ.v.len() {
                let on = occ.v[i];
                let mut f = !dfree.v[i] & !on;
                if free_on_copper {
                    f |= on;
                }
                if own_free {
                    f |= o.v[i];
                } else {
                    f &= !o.v[i];
                }
                let mut vo = !dvia.v[i] & !on;
                if via_on_copper {
                    vo |= on;
                }
                if (i + 1) % nw == 0 {
                    f &= tm;
                    vo &= tm;
                }
                fr.v[i] = f;
                via_ok.v[i] &= vo;
            }
        } else {
            for i in 0..occ.v.len() {
                let mut f = if free_open { !0u64 } else { 0 };
                if own_free {
                    f |= o.v[i];
                } else {
                    f &= !o.v[i];
                }
                if (i + 1) % nw == 0 {
                    f &= tm;
                }
                fr.v[i] = f;
                if !via_open {
                    via_ok.v[i] = 0;
                }
            }
        }
        own.push(o);
        free.push(fr);
    }
    (own, free, via_ok)
}

/// _caged(walls of the ball, pad, track, via, clearance) -> True when the ball is caged. Arrays (board layer index
/// for `seg_layer`; layer masks over the board's copper layers):
///   segs  N x 5 (x0, y0, x1, y1, half width), seg_layer, seg_net, seg_keep (a wall whatever the ball's net)
///   vias  M x 3 (x, y, half size), via_net, via_keep
///   holes K x 5 (x0, y0, x1, y1, r): the NPTH drills (pad_drill_capsule), every layer
///   pads  P x 9 (cx, cy, sx, sy, reach, tilted, cos, sin, corner radius), pad_mask (pad_on_layer), pad_net
///   pad_polys [(pad index, outline)]: a custom or chamfered pad's copper outlines (Pad.polygons), stamped for its
///         rectangle
///   keepouts [(layer mask, polygon, holes)]: the rule areas no track may cross
///   order: the layers in the Python's order (the ball's home first), as board layer indices
///   npads Q x 3 (cell x, cell y, board layer mask: the layers it is joined on) of the net's pads
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn cage_test(
    view: (f64, f64, f64, f64),
    w: usize,
    h: usize,
    step: f64,
    order: Vec<usize>,
    segs: PyReadonlyArray2<f64>,
    seg_layer: PyReadonlyArray1<i64>,
    seg_net: PyReadonlyArray1<i64>,
    seg_keep: PyReadonlyArray1<bool>,
    vias: PyReadonlyArray2<f64>,
    via_net: PyReadonlyArray1<i64>,
    via_keep: PyReadonlyArray1<bool>,
    holes: PyReadonlyArray2<f64>,
    pads: PyReadonlyArray2<f64>,
    pad_mask: PyReadonlyArray1<i64>,
    pad_net: PyReadonlyArray1<i64>,
    pad_polys: Vec<(usize, Vec<(f64, f64)>)>,
    keepouts: Vec<(i64, Vec<(f64, f64)>, Vec<Vec<(f64, f64)>>)>,
    own_net: i64,
    clearance: f64,
    track: f64,
    via: f64,
    open_room: f64,
    own_slack: f64,
    tap_x: Vec<i64>,
    tap_y: Vec<i64>,
    sx: i64,
    sy: i64,
    npads: PyReadonlyArray2<i64>,
) -> bool {
    let cu = Copper {
        segs: segs.as_array(),
        seg_layer: seg_layer.as_array(),
        seg_net: seg_net.as_array(),
        seg_keep: seg_keep.as_array(),
        vias: vias.as_array(),
        via_net: via_net.as_array(),
        via_keep: via_keep.as_array(),
        holes: holes.as_array(),
        pads: pads.as_array(),
        pad_mask: pad_mask.as_array(),
        pad_net: pad_net.as_array(),
        pad_polys: &pad_polys,
        keepouts: &keepouts,
    };
    let (vias, via_net) = (cu.vias, cu.via_net);
    let npads = npads.as_array();
    let ras = Raster { w, h, vx0: view.0, vy0: view.1, step };
    let nl = order.len();
    let (own, free, via_ok) = fields(&ras, &cu, &order, own_net, clearance, track + 2.0 * step, via / 2.0 + step,
                                     open_room, own_slack, &tap_x, &tap_y);
    // the net's own vias in the view: its copper joined across layers there
    let mut own_via = Bits::new(w, h);
    for i in 0..vias.nrows() {
        if via_net[i] != own_net {
            continue;
        }
        let cx = pyint((vias[[i, 0]] - view.0) / step);
        let cy = pyint((vias[[i, 1]] - view.1) / step);
        if cx >= 0 && (cx as usize) < w && cy >= 0 && (cy as usize) < h {
            own_via.set(cx as usize, cy as usize);
        }
    }
    if sx < 0 || sy < 0 || sx as usize >= w || sy as usize >= h {
        return false;
    }
    let (sx, sy) = (sx as usize, sy as usize);
    // the ball's own island: its net's copper from the ball, joined through its own vias
    if !own[0].get(sx, sy) {
        return false;
    }
    let mut island: Vec<Bits> = (0..nl).map(|_| Bits::new(w, h)).collect();
    let mut st: Vec<(u8, u16, u16)> = Vec::new();
    island[0].set(sx, sy);
    st.push((0, sx as u16, sy as u16));
    while let Some((l, x, y)) = st.pop() {
        let (l, x, y) = (l as usize, x as usize, y as usize);
        let mut nb: [(usize, usize); 4] = [(usize::MAX, 0); 4];
        if x > 0 {
            nb[0] = (x - 1, y);
        }
        if x + 1 < w {
            nb[1] = (x + 1, y);
        }
        if y > 0 {
            nb[2] = (x, y - 1);
        }
        if y + 1 < h {
            nb[3] = (x, y + 1);
        }
        for &(x2, y2) in &nb {
            if x2 != usize::MAX && own[l].get(x2, y2) && !island[l].get(x2, y2) {
                island[l].set(x2, y2);
                st.push((l as u8, x2 as u16, y2 as u16));
            }
        }
        if own_via.get(x, y) {
            for l2 in 0..nl {
                if own[l2].get(x, y) && !island[l2].get(x, y) {
                    island[l2].set(x, y);
                    st.push((l2 as u8, x as u16, y as u16));
                }
            }
        }
    }
    // a net whole already -- every pad of it in the ball's own island -- has nothing to reach
    if npads.nrows() > 1 {
        let mut all = true;
        for i in 0..npads.nrows() {
            let (qx, qy, m) = (npads[[i, 0]], npads[[i, 1]], npads[[i, 2]]);
            let mut j = false;
            if qx >= 0 && qy >= 0 && (qx as usize) < w && (qy as usize) < h {
                for l in 0..nl {
                    if (m >> order[l]) & 1 != 0 && island[l].get(qx as usize, qy as usize) {
                        j = true;
                        break;
                    }
                }
            }
            if !j {
                all = false;
                break;
            }
        }
        if all {
            return false;
        }
    }
    // the free room from the ball: is any of it a target -- the rest of the net in the view, or the view's edge?
    if !free[0].get(sx, sy) {
        return true;
    }
    let mut seen: Vec<Bits> = (0..nl).map(|_| Bits::new(w, h)).collect();
    seen[0].set(sx, sy);
    st.clear();
    st.push((0, sx as u16, sy as u16));
    while let Some((l, x, y)) = st.pop() {
        let (l, x, y) = (l as usize, x as usize, y as usize);
        if x == 0 || y == 0 || x + 1 == w || y + 1 == h || (own[l].get(x, y) && !island[l].get(x, y)) {
            return false;
        }
        if via_ok.get(x, y) || own_via.get(x, y) {
            for l2 in 0..nl {
                if free[l2].get(x, y) && !seen[l2].get(x, y) {
                    seen[l2].set(x, y);
                    st.push((l2 as u8, x as u16, y as u16));
                }
            }
        }
        // (pushed last, walked first: on along the row toward the view's left edge)
        let nb = [(x + 1, y, x + 1 < w), (x, y + 1, y + 1 < h), (x, y.wrapping_sub(1), y > 0),
                  (x.wrapping_sub(1), y, x > 0)];
        for &(x2, y2, ok) in &nb {
            if ok && free[l].get(x2, y2) && !seen[l].get(x2, y2) {
                seen[l].set(x2, y2);
                st.push((l as u8, x2 as u16, y2 as u16));
            }
        }
    }
    true
}

/// THE FAR TEST'S VIA SITES, MEASURED ON THE WALLS' OWN SHAPES. The raster's room at a cell is the distance from its
/// centre to the nearest cell centre on foreign copper: it reads a wall up to a cell nearer than it is, and a site's
/// cell centre stands up to half a cell's diagonal off the tap grid's point the route step drops its via on. A gap of
/// a via and its clearances short by 0.025 mm read as a via site, and the far test found a two-pad net's way out
/// through two such vias, 0.075 mm from two lanes at a clearance of 0.1, where the route step found none; a margin of
/// a cell read the other way where an array's dogbone site had 0.018 mm to spare. So a tap cell the raster passes --
/// at the via's need less half a cell's diagonal, which no site the shapes pass fails -- is asked once more, when the
/// walk reaches it: the via, at the tap grid's own point, against every foreign wall in reach on every layer (a
/// track's or a hole's capsule, a via's disc, a pad's rounded rectangle or its outlines, a rule area), each at the
/// clearance
struct ViaSites<'a> {
    cu: &'a Copper<'a>,
    clearance: f64,
    vneed: f64,
    // (the route step's finest grid: a pad's corner keeps half its cell more, a via is held off from its cell)
    fine: f64,
    has_poly: Vec<bool>,
    col_mm: Vec<Vec<f64>>,
    row_mm: Vec<Vec<f64>>,
    // (the walls by bucket: their reach grown by the via's need and the clearance)
    bx0: f64,
    by0: f64,
    bs: f64,
    bw: usize,
    bh: usize,
    buckets: Vec<Vec<(u8, u32)>>,
    memo: std::collections::HashMap<usize, bool>,
}

/// the distance from (px, py) to the segment (x0, y0)-(x1, y1)
#[inline]
fn seg_dist(px: f64, py: f64, x0: f64, y0: f64, x1: f64, y1: f64) -> f64 {
    let (dx, dy) = (x1 - x0, y1 - y0);
    let l2 = dx * dx + dy * dy;
    if l2 < 1e-12 {
        return (px - x0).hypot(py - y0);
    }
    let t = (((px - x0) * dx + (py - y0) * dy) / l2).max(0.0).min(1.0);
    (px - (x0 + t * dx)).hypot(py - (y0 + t * dy))
}

/// the distance from (px, py) to a polygon's outline (and its holes'), negative inside it
fn poly_dist(px: f64, py: f64, poly: &[(f64, f64)], holes: &[Vec<(f64, f64)>]) -> f64 {
    let mut d = f64::INFINITY;
    let mut edges = |p: &[(f64, f64)]| {
        let n = p.len();
        for i in 0..n {
            let (a, b) = (p[i], p[(i + n - 1) % n]);
            d = d.min(seg_dist(px, py, a.0, a.1, b.0, b.1));
        }
    };
    edges(poly);
    for hole in holes {
        if hole.len() >= 3 {
            edges(hole);
        }
    }
    let mut inside = pip(px, py, poly);
    if inside {
        for hole in holes {
            if hole.len() >= 3 && pip(px, py, hole) {
                inside = false;
            }
        }
    }
    if inside {
        -d
    } else {
        d
    }
}

impl<'a> ViaSites<'a> {
    #[allow(clippy::too_many_arguments)]
    fn new(cu: &'a Copper<'a>, ras: &Raster, nl: usize, own_net: i64, clearance: f64, vneed: f64, fine: f64,
           tap_x: &[i64], tap_y: &[i64], tap_mx: &[f64], tap_my: &[f64]) -> ViaSites<'a> {
        let (w, h) = (ras.w, ras.h);
        let mut col_mm: Vec<Vec<f64>> = vec![Vec::new(); w];
        let mut row_mm: Vec<Vec<f64>> = vec![Vec::new(); h];
        for (c, x) in tap_x.iter().zip(tap_mx) {
            if *c >= 0 && (*c as usize) < w {
                col_mm[*c as usize].push(*x);
            }
        }
        for (c, y) in tap_y.iter().zip(tap_my) {
            if *c >= 0 && (*c as usize) < h {
                row_mm[*c as usize].push(*y);
            }
        }
        let mut has_poly = vec![false; cu.pads.nrows()];
        for (i, poly) in cu.pad_polys {
            if *i < has_poly.len() && poly.len() >= 3 {
                has_poly[*i] = true;
            }
        }
        let full: i64 = if nl >= 63 { -1 } else { (1i64 << nl) - 1 };
        let bs = 0.5f64;
        let (bx0, by0) = (ras.vx0, ras.vy0);
        let bw = ((w as f64 * ras.step) / bs).ceil() as usize + 1;
        let bh = ((h as f64 * ras.step) / bs).ceil() as usize + 1;
        let mut vs = ViaSites {
            cu, clearance, vneed, fine, has_poly, col_mm, row_mm, bx0, by0, bs, bw, bh,
            buckets: vec![Vec::new(); bw * bh], memo: std::collections::HashMap::new(),
        };
        let grow = vneed + clearance + fine + 1e-6;
        let put = |vs: &mut ViaSites, kind: u8, i: usize, x0: f64, y0: f64, x1: f64, y1: f64| {
            let gx0 = ((x0 - grow - vs.bx0) / vs.bs).floor().max(0.0) as usize;
            let gy0 = ((y0 - grow - vs.by0) / vs.bs).floor().max(0.0) as usize;
            let gx1 = ((x1 + grow - vs.bx0) / vs.bs).floor();
            let gy1 = ((y1 + grow - vs.by0) / vs.bs).floor();
            if gx1 < 0.0 || gy1 < 0.0 {
                return;
            }
            let (gx1, gy1) = ((gx1 as usize).min(vs.bw - 1), (gy1 as usize).min(vs.bh - 1));
            for gy in gy0..=gy1 {
                for gx in gx0..=gx1 {
                    vs.buckets[gy * vs.bw + gx].push((kind, i as u32));
                }
            }
        };
        for i in 0..cu.segs.nrows() {
            if (cu.seg_layer[i] as usize) >= nl || !cu.seg_keep[i] || cu.seg_net[i] == own_net {
                continue;
            }
            let (x0, y0, x1, y1, r) = (cu.segs[[i, 0]], cu.segs[[i, 1]], cu.segs[[i, 2]], cu.segs[[i, 3]],
                                       cu.segs[[i, 4]]);
            put(&mut vs, 0, i, x0.min(x1) - r, y0.min(y1) - r, x0.max(x1) + r, y0.max(y1) + r);
        }
        for i in 0..cu.vias.nrows() {
            if !cu.via_keep[i] || cu.via_net[i] == own_net {
                continue;
            }
            let (x, y, r) = (cu.vias[[i, 0]], cu.vias[[i, 1]], cu.vias[[i, 2]]);
            put(&mut vs, 1, i, x - r, y - r, x + r, y + r);
        }
        for i in 0..cu.holes.nrows() {
            let (x0, y0, x1, y1, r) = (cu.holes[[i, 0]], cu.holes[[i, 1]], cu.holes[[i, 2]], cu.holes[[i, 3]],
                                       cu.holes[[i, 4]]);
            put(&mut vs, 2, i, x0.min(x1) - r, y0.min(y1) - r, x0.max(x1) + r, y0.max(y1) + r);
        }
        for i in 0..cu.pads.nrows() {
            if cu.pad_mask[i] & full == 0 || cu.pad_net[i] == own_net {
                continue;
            }
            let (x, y, reach) = (cu.pads[[i, 0]], cu.pads[[i, 1]], cu.pads[[i, 4]]);
            put(&mut vs, 3, i, x - reach, y - reach, x + reach, y + reach);
        }
        for (k, (mask, poly, _hs)) in cu.keepouts.iter().enumerate() {
            if mask & full == 0 || poly.len() < 3 {
                continue;
            }
            let (mut a, mut b, mut c, mut d) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY, f64::NEG_INFINITY);
            for &(x, y) in poly {
                a = a.min(x);
                b = b.min(y);
                c = c.max(x);
                d = d.max(y);
            }
            put(&mut vs, 4, k, a, b, c, d);
        }
        vs
    }

    /// the room of a via at (px, py) against the wall `(kind, i)`: its distance less the clearance
    fn room(&self, px: f64, py: f64, kind: u8, i: usize) -> f64 {
        let cu = self.cu;
        let d = match kind {
            0 => seg_dist(px, py, cu.segs[[i, 0]], cu.segs[[i, 1]], cu.segs[[i, 2]], cu.segs[[i, 3]]) - cu.segs[[i, 4]],
            1 => {
                // (the route step stamps a via's keep-out round the cell its centre rounds to, grown by how far the
                // centre stands off that cell)
                let (x, y) = (cu.vias[[i, 0]], cu.vias[[i, 1]]);
                if self.fine > 0.0 {
                    let (cx, cy) = ((x / self.fine).round() * self.fine, (y / self.fine).round() * self.fine);
                    (px - cx).hypot(py - cy) - (x - cx).hypot(y - cy) - cu.vias[[i, 2]]
                } else {
                    (px - x).hypot(py - y) - cu.vias[[i, 2]]
                }
            }
            2 => seg_dist(px, py, cu.holes[[i, 0]], cu.holes[[i, 1]], cu.holes[[i, 2]], cu.holes[[i, 3]])
                - cu.holes[[i, 4]],
            3 => {
                if self.has_poly[i] {
                    let mut d = f64::INFINITY;
                    for (j, poly) in cu.pad_polys {
                        if *j == i && poly.len() >= 3 {
                            d = d.min(poly_dist(px, py, poly, &[]));
                        }
                    }
                    d
                } else {
                    let (cx, cy, sx, sy) = (cu.pads[[i, 0]], cu.pads[[i, 1]], cu.pads[[i, 2]], cu.pads[[i, 3]]);
                    let (tilt, c, s, r) = (cu.pads[[i, 5]] != 0.0, cu.pads[[i, 6]], cu.pads[[i, 7]], cu.pads[[i, 8]]);
                    let (px0, py0) = (px - cx, py - cy);
                    let (qx, qy) = if tilt { (px0 * c - py0 * s, px0 * s + py0 * c) } else { (px0, py0) };
                    // (the rectangle with its corners rounded at r: its signed distance)
                    let r = r.max(0.0).min(sx.min(sy) / 2.0);
                    let (ax, ay) = (qx.abs() - (sx / 2.0 - r), qy.abs() - (sy / 2.0 - r));
                    // (the route step keeps half its cell more off a pad's corner -- for a round pad everywhere but
                    // along its axes; for a square corner the corner's last half cell along each side too)
                    let thr = if r > 0.0 { 0.0 } else { self.fine / 2.0 };
                    let corner = ax > -thr && ay > -thr;
                    ax.max(0.0).hypot(ay.max(0.0)) + ax.max(ay).min(0.0) - r - if corner { self.fine / 2.0 } else { 0.0 }
                }
            }
            _ => {
                let (_m, poly, hs) = &cu.keepouts[i];
                poly_dist(px, py, poly, hs)
            }
        };
        d - self.clearance
    }

    /// whether a via has its room at the tap grid's point (px, py) on every layer
    fn fits_at(&self, px: f64, py: f64) -> bool {
        let gx = ((px - self.bx0) / self.bs).floor();
        let gy = ((py - self.by0) / self.bs).floor();
        if gx < 0.0 || gy < 0.0 || gx as usize >= self.bw || gy as usize >= self.bh {
            return true;
        }
        for &(kind, i) in &self.buckets[gy as usize * self.bw + gx as usize] {
            if self.room(px, py, kind, i as usize) < self.vneed {
                return false;
            }
        }
        true
    }

    /// whether the tap cell (x, y) holds a point where a via has its room (the raster passed it already)
    fn ok(&mut self, x: usize, y: usize, w: usize) -> bool {
        let key = y * w + x;
        if let Some(&v) = self.memo.get(&key) {
            return v;
        }
        let mut v = false;
        'pts: for &py in &self.row_mm[y] {
            for &px in &self.col_mm[x] {
                if self.fits_at(px, py) {
                    v = true;
                    break 'pts;
                }
            }
        }
        self.memo.insert(key, v);
        v
    }
}

/// THE FAR CAGE TEST (awx/route_bus.py `_caged_on`'s second question, `_far_caged`): no track of the finest rung gets
/// from a ball to any of its net's pads off its part, in the box of them all and the ball's part grown by a view --
/// the box's edge no way out. The Python's raster (the slack field per layer at the view's own cell; a cell free
/// where 2 D >= track, a via site a tap-grid cell where a via of the rung has its clearance to every wall on every
/// layer, measured at the tap grid's point on the walls' own shapes (ViaSites); each layer's free room labelled by
/// its sides and the labels joined at the via sites), read here as one walk of the free room FROM THE TARGETS:
/// a ball is free when a cell of its own on a layer it stands on is reached. One call answers every ball of a net
/// and part (`starts`), whose raster is one. cage_test's arrays; besides
///   nl: the board's copper layers, in the board's order
///   tap_mx, tap_my: the tap grid's points (mm) of the cells tap_x, tap_y, in their order
///   fine: the route step's finest grid (mm), whose keep-outs a via site is held to: half its cell more off a pad's
///         corner, a via's keep-out round the cell its centre rounds to (0: the walls' shapes bare)
///   targets T x 4 (cell x, cell y, the half window in cells, layer mask): the net's pads off the part
///   starts  S x 3 (cell x, cell y, layer mask): the balls asked
/// -> for each start, True when it is caged
#[pyfunction]
#[allow(clippy::too_many_arguments)]
pub fn far_cage_test(
    view: (f64, f64, f64, f64),
    w: usize,
    h: usize,
    step: f64,
    nl: usize,
    segs: PyReadonlyArray2<f64>,
    seg_layer: PyReadonlyArray1<i64>,
    seg_net: PyReadonlyArray1<i64>,
    seg_keep: PyReadonlyArray1<bool>,
    vias: PyReadonlyArray2<f64>,
    via_net: PyReadonlyArray1<i64>,
    via_keep: PyReadonlyArray1<bool>,
    holes: PyReadonlyArray2<f64>,
    pads: PyReadonlyArray2<f64>,
    pad_mask: PyReadonlyArray1<i64>,
    pad_net: PyReadonlyArray1<i64>,
    pad_polys: Vec<(usize, Vec<(f64, f64)>)>,
    keepouts: Vec<(i64, Vec<(f64, f64)>, Vec<Vec<(f64, f64)>>)>,
    own_net: i64,
    clearance: f64,
    track: f64,
    via: f64,
    open_room: f64,
    own_slack: f64,
    tap_x: Vec<i64>,
    tap_y: Vec<i64>,
    tap_mx: Vec<f64>,
    tap_my: Vec<f64>,
    fine: f64,
    targets: PyReadonlyArray2<i64>,
    starts: PyReadonlyArray2<i64>,
) -> Vec<bool> {
    let cu = Copper {
        segs: segs.as_array(),
        seg_layer: seg_layer.as_array(),
        seg_net: seg_net.as_array(),
        seg_keep: seg_keep.as_array(),
        vias: vias.as_array(),
        via_net: via_net.as_array(),
        via_keep: via_keep.as_array(),
        holes: holes.as_array(),
        pads: pads.as_array(),
        pad_mask: pad_mask.as_array(),
        pad_net: pad_net.as_array(),
        pad_polys: &pad_polys,
        keepouts: &keepouts,
    };
    let targets = targets.as_array();
    let starts = starts.as_array();
    let ras = Raster { w, h, vx0: view.0, vy0: view.1, step };
    let order: Vec<usize> = (0..nl).collect();
    // (the raster's via sites at the need less half a cell's diagonal: every site the walls' shapes pass among them,
    // each asked of the shapes when the walk reaches it -- ViaSites)
    let vpre = via / 2.0 - step * std::f64::consts::FRAC_1_SQRT_2 - 1e-9;
    let (_own, free, via_ok) =
        fields(&ras, &cu, &order, own_net, clearance, track, vpre, open_room, own_slack, &tap_x, &tap_y);
    let mut sites = ViaSites::new(&cu, &ras, nl, own_net, clearance, via / 2.0, fine, &tap_x, &tap_y, &tap_mx, &tap_my);
    // the walk, from the targets: toward one ball at a time -- the cells nearest it first (buckets by their distance
    // along the rows and columns) -- and no further than the ball; a ball the walk has passed already is reached, and
    // one it ends short of, every cell of the targets' room walked, is caged. Which cells are walked changes nothing
    // of the answer: a ball is free when its cell is of the targets' room
    let mut seen: Vec<Bits> = (0..nl).map(|_| Bits::new(w, h)).collect();
    let mut open: Vec<(u8, u32, u32)> = Vec::new();
    for i in 0..targets.nrows() {
        let (cx, cy, r, m) = (targets[[i, 0]], targets[[i, 1]], targets[[i, 2]], targets[[i, 3]]);
        let (x0, x1) = ((cx - r).max(0), (cx + r).min(w as i64 - 1));
        let (y0, y1) = ((cy - r).max(0), (cy + r).min(h as i64 - 1));
        for l in 0..nl {
            if (m >> l) & 1 == 0 {
                continue;
            }
            for y in y0..=y1 {
                for x in x0..=x1 {
                    let (x, y) = (x as usize, y as usize);
                    if free[l].get(x, y) && !seen[l].get(x, y) {
                        seen[l].set(x, y);
                        open.push((l as u8, x as u32, y as u32));
                    }
                }
            }
        }
    }
    let mut buckets: Vec<Vec<(u8, u32, u32)>> = (0..w + h + 1).map(|_| Vec::new()).collect();
    let mut out = Vec::with_capacity(starts.nrows());
    for i in 0..starts.nrows() {
        let (sx, sy, m) = (starts[[i, 0]], starts[[i, 1]], starts[[i, 2]]);
        if sx < 0 || sy < 0 || sx as usize >= w || sy as usize >= h {
            out.push(true);
            continue;
        }
        let (gx, gy) = (sx as usize, sy as usize);
        let at = |sn: &Vec<Bits>| (0..nl).any(|l| (m >> l) & 1 != 0 && sn[l].get(gx, gy));
        // (a ball with no free cell of its own on a layer it stands on is reached from nowhere)
        let can = (0..nl).any(|l| (m >> l) & 1 != 0 && free[l].get(gx, gy));
        if !can || at(&seen) {
            out.push(!can);
            continue;
        }
        // the cells still to walk from, by their distance to this ball
        let key = |x: u32, y: u32| (x as usize).abs_diff(gx) + (y as usize).abs_diff(gy);
        for b in buckets.iter_mut() {
            open.append(b);
        }
        let mut cur = usize::MAX;
        for &(l, x, y) in &open {
            let k = key(x, y);
            buckets[k].push((l, x, y));
            if k < cur {
                cur = k;
            }
        }
        open.clear();
        let mut reached = false;
        'walk: while cur < buckets.len() {
            let Some((l, x, y)) = buckets[cur].pop() else {
                cur += 1;
                continue;
            };
            let (l, x, y) = (l as usize, x as usize, y as usize);
            if via_ok.get(x, y) && sites.ok(x, y, w) {
                for l2 in 0..nl {
                    if free[l2].get(x, y) && !seen[l2].get(x, y) {
                        seen[l2].set(x, y);
                        buckets[cur].push((l2 as u8, x as u32, y as u32));
                    }
                }
            }
            let nb = [(x + 1, y, x + 1 < w), (x, y + 1, y + 1 < h), (x, y.wrapping_sub(1), y > 0),
                      (x.wrapping_sub(1), y, x > 0)];
            for &(x2, y2, ok) in &nb {
                if ok && free[l].get(x2, y2) && !seen[l].get(x2, y2) {
                    seen[l].set(x2, y2);
                    let k = key(x2 as u32, y2 as u32);
                    buckets[k].push((l as u8, x2 as u32, y2 as u32));
                    if k < cur {
                        cur = k;
                    }
                }
            }
            if x.abs_diff(gx) + y.abs_diff(gy) <= 1 && at(&seen) {
                reached = true;
                break 'walk;
            }
        }
        out.push(!reached);
    }
    out
}
