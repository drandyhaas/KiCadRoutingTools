//! THE ENDS' NEIGHBOURHOOD MODELS, BUILT COMPILED (awx's own-model LNS, awx/ends_lns.py): for a round of the
//! ends search, the neighbourhood's OWN CP-SAT model -- the freed units' options, every aux whose definitions read
//! them (the forward definitions, followed), the rows any of those is in (a generic row, or one of the extra rows
//! named), every other variable a constant at the state's value; a row the constants and the free variables'
//! domains already satisfy left out, a row an enforcement literal held false switches off left out -- written
//! straight out as a SERIALIZED CpModelProto (protobuf wire format): the variables, the rows (linear, enforced), the
//! objective (the free variables' terms), the hint (the state).
//!
//! `reduce`: a variable no row can push off its cheaper bound is fixed there (dual fixing to a fixpoint: no row it
//! is in can break when it falls -- rises -- and the objective does not rise; exact, the reduced model's optimum is
//! the model's); what is fixed is handed back. `question` (vars, coefs, lo, hi): the objective the fewest freed
//! units moved and that one more row (a costly ball's own question: the top rank lower).

use numpy::{IntoPyArray, PyArray1, PyReadonlyArray1};
use pyo3::prelude::*;
use pyo3::types::PyBytes;

const INF59: i64 = 1 << 59;
const BIG62: i64 = 1 << 62;

#[inline]
fn vsize(mut x: u64) -> usize {
    let mut n = 1;
    while x >= 0x80 {
        x >>= 7;
        n += 1;
    }
    n
}

#[inline]
fn put(b: &mut Vec<u8>, mut x: u64) {
    while x >= 0x80 {
        b.push((x as u8) | 0x80);
        x >>= 7;
    }
    b.push(x as u8);
}

#[inline]
fn u32_(x: i32) -> u64 {
    x as i64 as u64 // (an int32 field: sign-extended)
}

#[inline]
fn u64_(x: i64) -> u64 {
    x as u64
}

/// the ends model's rows and variables, kept once (the whole model's CSR arrays), and the work arrays of a build
#[pyclass]
pub struct EndsNbhd {
    nv: usize,
    rp: Vec<i64>,
    rv: Vec<i32>,
    rc: Vec<i64>,
    eo: Vec<i64>,
    ev: Vec<i32>,
    ep: Vec<u8>,
    lb: Vec<i64>,
    ub: Vec<i64>,
    rowok: Vec<u8>,
    vp: Vec<i64>,
    vr: Vec<i32>,
    evp: Vec<i64>,
    er: Vec<i32>,
    fwp: Vec<i64>,
    fwv: Vec<i32>,
    lo: Vec<i64>,
    hi: Vec<i64>,
    obj: Vec<i64>,
    vmark: Vec<i32>,
    idx: Vec<i32>,
    rmark: Vec<i32>,
    vlist: Vec<i32>,
    rlist: Vec<i32>,
    stamp: i32,
    tv: Vec<i32>,
    tc: Vec<i64>,
    te: Vec<i32>,
    b: Vec<u8>,
}

#[pymethods]
impl EndsNbhd {
    /// the model: rows (rp, rv, rc: linear part; eo, ev, ep: enforcement literals, positive?; lb, ub; rowok: a row
    /// the builder may take), each variable's rows (vp, vr; evp, er), its forward definitions (fwp, fwv: the aux
    /// whose definitions read it), its domain (lo, hi) and objective coefficient (obj)
    #[new]
    #[allow(clippy::too_many_arguments)]
    fn new(
        rp: PyReadonlyArray1<i64>, rv: PyReadonlyArray1<i32>, rc: PyReadonlyArray1<i64>, eo: PyReadonlyArray1<i64>,
        ev: PyReadonlyArray1<i32>, ep: PyReadonlyArray1<u8>, lb: PyReadonlyArray1<i64>, ub: PyReadonlyArray1<i64>,
        rowok: PyReadonlyArray1<u8>, vp: PyReadonlyArray1<i64>, vr: PyReadonlyArray1<i32>,
        evp: PyReadonlyArray1<i64>, er: PyReadonlyArray1<i32>, fwp: PyReadonlyArray1<i64>,
        fwv: PyReadonlyArray1<i32>, lo: PyReadonlyArray1<i64>, hi: PyReadonlyArray1<i64>,
        obj: PyReadonlyArray1<i64>,
    ) -> PyResult<Self> {
        let rp = rp.as_slice()?.to_vec();
        let nr = rp.len() - 1;
        let lo = lo.as_slice()?.to_vec();
        let nv = lo.len();
        let mut maxrow = 0usize;
        let eo = eo.as_slice()?.to_vec();
        for r in 0..nr {
            maxrow = maxrow.max((rp[r + 1] - rp[r]) as usize).max((eo[r + 1] - eo[r]) as usize);
        }
        let m = maxrow + 8;
        Ok(EndsNbhd {
            nv,
            rp,
            rv: rv.as_slice()?.to_vec(),
            rc: rc.as_slice()?.to_vec(),
            eo,
            ev: ev.as_slice()?.to_vec(),
            ep: ep.as_slice()?.to_vec(),
            lb: lb.as_slice()?.to_vec(),
            ub: ub.as_slice()?.to_vec(),
            rowok: rowok.as_slice()?.to_vec(),
            vp: vp.as_slice()?.to_vec(),
            vr: vr.as_slice()?.to_vec(),
            evp: evp.as_slice()?.to_vec(),
            er: er.as_slice()?.to_vec(),
            fwp: fwp.as_slice()?.to_vec(),
            fwv: fwv.as_slice()?.to_vec(),
            lo,
            hi: hi.as_slice()?.to_vec(),
            obj: obj.as_slice()?.to_vec(),
            vmark: vec![0; nv],
            idx: vec![-1; nv],
            rmark: vec![0; nr],
            vlist: Vec::with_capacity(nv),
            rlist: Vec::with_capacity(nr),
            stamp: 0,
            tv: vec![0; m],
            tc: vec![0; m],
            te: vec![0; m],
            b: Vec::with_capacity(1 << 20),
        })
    }

    /// The model of freeing `fr` (sorted) and the extra variables / rows: (the serialized CpModelProto, the model's
    /// variables in order (varmap), each one's value where the reduction fixed it (else the int64 minimum: an open
    /// variable, the k-th open one the proto's variable k), its row count, its open variable count)
    #[pyo3(signature = (val, fr, xv, xr, reduce=false, qv=None, qc=None, qlo=0, qhi=0))]
    #[allow(clippy::too_many_arguments)]
    fn build<'py>(
        &mut self, py: Python<'py>, val: PyReadonlyArray1<i64>, fr: PyReadonlyArray1<i32>,
        xv: PyReadonlyArray1<i32>, xr: PyReadonlyArray1<i32>, reduce: bool, qv: Option<PyReadonlyArray1<i32>>,
        qc: Option<PyReadonlyArray1<i64>>, qlo: i64, qhi: i64,
    ) -> PyResult<(Bound<'py, PyBytes>, Bound<'py, PyArray1<i32>>, Bound<'py, PyArray1<i64>>, i32, i32)> {
        let val = val.as_slice()?;
        let fr = fr.as_slice()?;
        let xv = xv.as_slice()?;
        let xr = xr.as_slice()?;
        let qmode = qv.is_some();
        let qv_ = qv.as_ref().map(|a| a.as_slice()).transpose()?.unwrap_or(&[]);
        let qc_ = qc.as_ref().map(|a| a.as_slice()).transpose()?.unwrap_or(&[]);
        let (nrow, nopen, varmap, fixed) = self.core(val, fr, xv, xr, reduce && !qmode, qmode, qv_, qc_, qlo, qhi);
        let bytes = PyBytes::new(py, &self.b);
        Ok((bytes, varmap.into_pyarray(py), fixed.into_pyarray(py), nrow, nopen))
    }
}

impl EndsNbhd {
    #[allow(clippy::too_many_arguments)]
    fn core(
        &mut self, val: &[i64], fr: &[i32], xv: &[i32], xr: &[i32], reduce: bool, qmode: bool, qv: &[i32],
        qc: &[i64], qlo: i64, qhi: i64,
    ) -> (i32, i32, Vec<i32>, Vec<i64>) {
        let c = self;
        let reduce = if reduce { 1 } else { 0 };
        let qmode = if qmode { 1 } else { 0 };
        let nv = c.nv;
        let mdl = (
            std::mem::take(&mut c.rp), std::mem::take(&mut c.rv), std::mem::take(&mut c.rc), std::mem::take(&mut c.eo),
            std::mem::take(&mut c.ev), std::mem::take(&mut c.ep), std::mem::take(&mut c.lb), std::mem::take(&mut c.ub),
            std::mem::take(&mut c.rowok), std::mem::take(&mut c.vp), std::mem::take(&mut c.vr),
            std::mem::take(&mut c.evp), std::mem::take(&mut c.er), std::mem::take(&mut c.fwp),
            std::mem::take(&mut c.fwv), std::mem::take(&mut c.lo), std::mem::take(&mut c.hi),
            std::mem::take(&mut c.obj),
        );
        let rp = &mdl.0[..];
        let rv = &mdl.1[..];
        let rc = &mdl.2[..];
        let eo = &mdl.3[..];
        let ev = &mdl.4[..];
        let ep = &mdl.5[..];
        let lb = &mdl.6[..];
        let ub = &mdl.7[..];
        let rowok = &mdl.8[..];
        let vp = &mdl.9[..];
        let vr = &mdl.10[..];
        let evp = &mdl.11[..];
        let er = &mdl.12[..];
        let fwp = &mdl.13[..];
        let fwv = &mdl.14[..];
        let lo = &mdl.15[..];
        let hi = &mdl.16[..];
        let obj = &mdl.17[..];
        let mut varmap_v: Vec<i32> = Vec::new();
        let mut fixed_v: Vec<i64> = Vec::new();
        c.stamp += 1;
        if c.stamp == i32::MAX {
            c.vmark.iter_mut().for_each(|x| *x = 0);
            c.rmark.iter_mut().for_each(|x| *x = 0);
            c.stamp = 1;
        }
        let st = c.stamp;
        let vmark = &mut c.vmark;
        let idx = &mut c.idx;
        let rmark = &mut c.rmark;
        let vlist = &mut c.vlist;
        let rlist = &mut c.rlist;
        vlist.clear();
        rlist.clear();
        for &v in fr {
            let v = v as usize;
            if vmark[v] != st {
                vmark[v] = st;
                vlist.push(v as i32);
            }
        }
        // the aux that follow from them
        let mut q = 0;
        while q < vlist.len() {
            let v = vlist[q] as usize;
            for k in fwp[v] as usize..fwp[v + 1] as usize {
                let d = fwv[k] as usize;
                if vmark[d] != st {
                    vmark[d] = st;
                    vlist.push(d as i32);
                }
            }
            q += 1;
        }
        for &v in xv {
            let v = v as usize;
            if vmark[v] != st {
                vmark[v] = st;
                vlist.push(v as i32);
            }
        }
        vlist.sort_unstable();
        let n = vlist.len();
        for (k, &v) in vlist.iter().enumerate() {
            idx[v as usize] = k as i32;
            varmap_v.push(v);
        }
        // the rows: the extra rows, and every generic row of any of them
        for &r in xr {
            let r = r as usize;
            if rmark[r] != st {
                rmark[r] = st;
                rlist.push(r as i32);
            }
        }
        for &v in vlist.iter() {
            let v = v as usize;
            for j in vp[v] as usize..vp[v + 1] as usize {
                let r = vr[j] as usize;
                if rowok[r] != 0 && rmark[r] != st {
                    rmark[r] = st;
                    rlist.push(r as i32);
                }
            }
            for j in evp[v] as usize..evp[v + 1] as usize {
                let r = er[j] as usize;
                if rowok[r] != 0 && rmark[r] != st {
                    rmark[r] = st;
                    rlist.push(r as i32);
                }
            }
        }
        rlist.sort_unstable();
        let b = &mut c.b;
        b.clear();
        // the rows folded: the constants summed in, a row switched off or already satisfied left out -- kept compactly
        // (terms by the model's variable index, enforcement as signed literals) for the reduction and the writing
        let tv = &mut c.tv;
        let tc = &mut c.tc;
        let te = &mut c.te;
        let mut kr_p: Vec<usize> = vec![0];
        let mut kr_v: Vec<i32> = Vec::new();
        let mut kr_c: Vec<i64> = Vec::new();
        let mut ke_p: Vec<usize> = vec![0];
        let mut ke_l: Vec<i32> = Vec::new();
        let mut k_lo: Vec<i64> = Vec::new();
        let mut k_hi: Vec<i64> = Vec::new();
        for &r in rlist.iter() {
            let r = r as usize;
            let mut cst: i64 = 0;
            let mut rmin: i64 = 0;
            let mut rmax: i64 = 0;
            let mut nt = 0usize;
            let mut ne = 0usize;
            let mut dead = false;
            for j in rp[r] as usize..rp[r + 1] as usize {
                let u = rv[j] as usize;
                let cf = rc[j];
                if vmark[u] != st {
                    cst += cf * val[u];
                    continue;
                }
                let a = cf * lo[u];
                let bb = cf * hi[u];
                if a < bb {
                    rmin += a;
                    rmax += bb;
                } else {
                    rmin += bb;
                    rmax += a;
                }
                tv[nt] = idx[u];
                tc[nt] = cf;
                nt += 1;
            }
            for j in eo[r] as usize..eo[r + 1] as usize {
                let u = ev[j] as usize;
                if vmark[u] != st {
                    let lit = if ep[j] != 0 { val[u] } else { 1 - val[u] };
                    if lit == 0 {
                        dead = true;
                        break;
                    }
                    continue;
                }
                let s = idx[u];
                te[ne] = if ep[j] != 0 { s } else { -s - 1 };
                ne += 1;
            }
            if dead {
                continue;
            }
            let mut lo2 = if lb[r] > -INF59 { lb[r] - cst } else { -BIG62 };
            let mut hi2 = if ub[r] < INF59 { ub[r] - cst } else { BIG62 };
            if rmin >= lo2 && rmax <= hi2 {
                continue;
            }
            if nt == 0 && ne == 0 {
                continue;
            }
            if lo2 < -BIG62 {
                lo2 = -BIG62;
            }
            if hi2 > BIG62 {
                hi2 = BIG62;
            }
            kr_v.extend_from_slice(&tv[..nt]);
            kr_c.extend_from_slice(&tc[..nt]);
            kr_p.push(kr_v.len());
            ke_l.extend_from_slice(&te[..ne]);
            ke_p.push(ke_l.len());
            k_lo.push(lo2);
            k_hi.push(hi2);
        }
        let nk = k_lo.len();
        // THE REDUCTION (`reduce`): a variable no row can push off its cheaper bound is fixed there -- no row it is in
        // can break when it falls (it rises) and the objective does not rise -- its rows folded, a row then satisfied
        // left out, and so on to a fixpoint. Exact: from any state of the model the fixed values keep every row and
        // the objective no higher, so the reduced model's optimum is the model's. What is fixed is handed back
        let mut fixv: Vec<i64> = vec![i64::MIN; n];
        let mut alive_r: Vec<bool> = vec![true; nk];
        if reduce != 0 {
            let mut vlo: Vec<i64> = vlist.iter().map(|&v| lo[v as usize]).collect();
            let mut vhi: Vec<i64> = vlist.iter().map(|&v| hi[v as usize]).collect();
            let vob: Vec<i64> = vlist.iter().map(|&v| {
                let v = v as usize;
                if qmode != 0 {
                    if fr.binary_search(&(v as i32)).is_ok() && val[v] == 0 { 1 } else { 0 }
                } else {
                    obj[v]
                }
            }).collect();
            // occurrences: var -> (row, position or -1-epos)
            let mut occ_p: Vec<usize> = vec![0; n + 1];
            for k in 0..nk {
                for t in kr_p[k]..kr_p[k + 1] {
                    occ_p[kr_v[t] as usize + 1] += 1;
                }
                for t in ke_p[k]..ke_p[k + 1] {
                    let l = ke_l[t];
                    let s = if l >= 0 { l } else { -l - 1 } as usize;
                    occ_p[s + 1] += 1;
                }
            }
            for i in 0..n {
                occ_p[i + 1] += occ_p[i];
            }
            let mut occ_r: Vec<u32> = vec![0; occ_p[n]];
            let mut fill = occ_p.clone();
            for k in 0..nk {
                for t in kr_p[k]..kr_p[k + 1] {
                    let s = kr_v[t] as usize;
                    occ_r[fill[s]] = k as u32;
                    fill[s] += 1;
                }
                for t in ke_p[k]..ke_p[k + 1] {
                    let l = ke_l[t];
                    let s = if l >= 0 { l } else { -l - 1 } as usize;
                    occ_r[fill[s]] = k as u32;
                    fill[s] += 1;
                }
            }
            // locks
            let mut up: Vec<i32> = vec![0; n];
            let mut dn: Vec<i32> = vec![0; n];
            let lock = |k: usize, up: &mut Vec<i32>, dn: &mut Vec<i32>, d: i32, kr_v: &Vec<i32>, kr_c: &Vec<i64>,
                        ke_l: &Vec<i32>, fixv: &Vec<i64>| {
                let lf = k_lo[k] > -BIG62;
                let hf = k_hi[k] < BIG62;
                for t in kr_p[k]..kr_p[k + 1] {
                    let s = kr_v[t] as usize;
                    if fixv[s] != i64::MIN {
                        continue;
                    }
                    let cf = kr_c[t];
                    if (cf > 0 && hf) || (cf < 0 && lf) {
                        up[s] += d;
                    }
                    if (cf > 0 && lf) || (cf < 0 && hf) {
                        dn[s] += d;
                    }
                }
                for t in ke_p[k]..ke_p[k + 1] {
                    let l = ke_l[t];
                    let s = if l >= 0 { l } else { -l - 1 } as usize;
                    if fixv[s] != i64::MIN {
                        continue;
                    }
                    if l >= 0 {
                        up[s] += d;
                    } else {
                        dn[s] += d;
                    }
                }
            };
            for k in 0..nk {
                lock(k, &mut up, &mut dn, 1, &kr_v, &kr_c, &ke_l, &fixv);
            }
            let mut queue: Vec<usize> = (0..n).collect();
            let mut inq: Vec<bool> = vec![true; n];
            while let Some(s) = queue.pop() {
                inq[s] = false;
                if fixv[s] != i64::MIN {
                    continue;
                }
                let x = if dn[s] == 0 && vob[s] > 0 {
                    vlo[s]
                } else if up[s] == 0 && vob[s] < 0 {
                    vhi[s]
                } else if vob[s] == 0 && dn[s] == 0 {
                    vlo[s]
                } else if vob[s] == 0 && up[s] == 0 {
                    vhi[s]
                } else {
                    continue;
                };
                fixv[s] = x;
                vlo[s] = x;
                vhi[s] = x;
                // its rows: folded; one switched off or satisfied now left out, its other variables' locks released
                for o in occ_p[s]..occ_p[s + 1] {
                    let k = occ_r[o] as usize;
                    if !alive_r[k] {
                        continue;
                    }
                    let mut off = false;
                    let mut en_open = 0;
                    for t in ke_p[k]..ke_p[k + 1] {
                        let l = ke_l[t];
                        let w = if l >= 0 { l } else { -l - 1 } as usize;
                        if fixv[w] == i64::MIN {
                            en_open += 1;
                            continue;
                        }
                        let lit = if l >= 0 { fixv[w] } else { 1 - fixv[w] };
                        if lit == 0 {
                            off = true;
                        }
                    }
                    let mut sat = false;
                    if !off {
                        let mut mn: i64 = 0;
                        let mut mx: i64 = 0;
                        for t in kr_p[k]..kr_p[k + 1] {
                            let w = kr_v[t] as usize;
                            let cf = kr_c[t];
                            let a = cf * vlo[w];
                            let b2 = cf * vhi[w];
                            if a < b2 {
                                mn += a;
                                mx += b2;
                            } else {
                                mn += b2;
                                mx += a;
                            }
                        }
                        sat = mn >= k_lo[k] && mx <= k_hi[k];
                        let _ = en_open;
                    }
                    if off || sat {
                        alive_r[k] = false;
                        // (the row's locks on its open variables released: recount them as if the row were gone)
                        let lf = k_lo[k] > -BIG62;
                        let hf = k_hi[k] < BIG62;
                        for t in kr_p[k]..kr_p[k + 1] {
                            let w = kr_v[t] as usize;
                            if fixv[w] != i64::MIN || w == s {
                                continue;
                            }
                            let cf = kr_c[t];
                            if (cf > 0 && hf) || (cf < 0 && lf) {
                                up[w] -= 1;
                            }
                            if (cf > 0 && lf) || (cf < 0 && hf) {
                                dn[w] -= 1;
                            }
                            if !inq[w] {
                                inq[w] = true;
                                queue.push(w);
                            }
                        }
                        for t in ke_p[k]..ke_p[k + 1] {
                            let l = ke_l[t];
                            let w = if l >= 0 { l } else { -l - 1 } as usize;
                            if fixv[w] != i64::MIN || w == s {
                                continue;
                            }
                            if l >= 0 {
                                up[w] -= 1;
                            } else {
                                dn[w] -= 1;
                            }
                            if !inq[w] {
                                inq[w] = true;
                                queue.push(w);
                            }
                        }
                    }
                }
            }
            let _ = &mut queue;
        }
        // the model's variables renumbered: the open ones
        let mut ren: Vec<i32> = vec![-1; n];
        let mut no = 0i32;
        for s in 0..n {
            if fixv[s] == i64::MIN {
                ren[s] = no;
                no += 1;
            }
        }
        // the variables: field 2, each its domain (IntegerVariableProto field 2, packed int64)
        for s in 0..n {
            if fixv[s] != i64::MIN {
                continue;
            }
            let v = vlist[s] as usize;
            let ps = vsize(u64_(lo[v])) + vsize(u64_(hi[v]));
            let len = 1 + vsize(ps as u64) + ps;
            put(b, (2 << 3) | 2);
            put(b, len as u64);
            put(b, (2 << 3) | 2);
            put(b, ps as u64);
            put(b, u64_(lo[v]));
            put(b, u64_(hi[v]));
        }
        // the rows: field 3, each [enforcement (field 2, packed int32)] + linear (field 12: vars 1, coeffs 2, domain 3)
        let mut kept = 0i32;
        for k in 0..nk {
            if !alive_r[k] {
                continue;
            }
            let mut nt = 0usize;
            let mut ne = 0usize;
            let mut cst: i64 = 0;
            let mut off = false;
            for t in kr_p[k]..kr_p[k + 1] {
                let s = kr_v[t] as usize;
                if fixv[s] != i64::MIN {
                    cst += kr_c[t] * fixv[s];
                } else {
                    tv[nt] = ren[s];
                    tc[nt] = kr_c[t];
                    nt += 1;
                }
            }
            for t in ke_p[k]..ke_p[k + 1] {
                let l = ke_l[t];
                let s = if l >= 0 { l } else { -l - 1 } as usize;
                if fixv[s] != i64::MIN {
                    let lit = if l >= 0 { fixv[s] } else { 1 - fixv[s] };
                    if lit == 0 {
                        off = true;
                    }
                    continue;
                }
                te[ne] = if l >= 0 { ren[s] } else { -ren[s] - 1 };
                ne += 1;
            }
            if off || (nt == 0 && ne == 0) {
                continue;
            }
            let lo2 = if k_lo[k] > -BIG62 { (k_lo[k] - cst).max(-BIG62) } else { -BIG62 };
            let hi2 = if k_hi[k] < BIG62 { (k_hi[k] - cst).min(BIG62) } else { BIG62 };
            let mut sv = 0usize;
            let mut sc = 0usize;
            let mut se = 0usize;
            for i in 0..nt {
                sv += vsize(u32_(tv[i]));
                sc += vsize(u64_(tc[i]));
            }
            for &e in te.iter().take(ne) {
                se += vsize(u32_(e));
            }
            let sd = vsize(u64_(lo2)) + vsize(u64_(hi2));
            let lin = (if nt > 0 { 1 + vsize(sv as u64) + sv + 1 + vsize(sc as u64) + sc } else { 0 })
                + 1 + vsize(sd as u64) + sd;
            let con = (if ne > 0 { 1 + vsize(se as u64) + se } else { 0 }) + 1 + vsize(lin as u64) + lin;
            put(b, (3 << 3) | 2);
            put(b, con as u64);
            if ne > 0 {
                put(b, (2 << 3) | 2);
                put(b, se as u64);
                for &e in te.iter().take(ne) {
                    put(b, u32_(e));
                }
            }
            put(b, (12 << 3) | 2);
            put(b, lin as u64);
            if nt > 0 {
                put(b, (1 << 3) | 2);
                put(b, sv as u64);
                for &x in tv.iter().take(nt) {
                    put(b, u32_(x));
                }
                put(b, (2 << 3) | 2);
                put(b, sc as u64);
                for &x in tc.iter().take(nt) {
                    put(b, u64_(x));
                }
            }
            put(b, (3 << 3) | 2);
            put(b, sd as u64);
            put(b, u64_(lo2));
            put(b, u64_(hi2));
            kept += 1;
        }
        if qmode != 0 && !qv.is_empty() {
            let mut xt: Vec<i32> = Vec::with_capacity(qv.len());
            let mut xc: Vec<i64> = Vec::with_capacity(qv.len());
            let mut cst: i64 = 0;
            for (i, &w) in qv.iter().enumerate() {
                let w = w as usize;
                if vmark[w] == st {
                    let s = idx[w] as usize;
                    if fixv[s] != i64::MIN {
                        cst += qc[i] * fixv[s];
                    } else {
                        xt.push(ren[s]);
                        xc.push(qc[i]);
                    }
                } else {
                    cst += qc[i] * val[w];
                }
            }
            let nt = xt.len();
            let lo2 = (qlo - cst).max(-BIG62);
            let hi2 = (qhi - cst).min(BIG62);
            let mut sv = 0usize;
            let mut sc = 0usize;
            for i in 0..nt {
                sv += vsize(u32_(xt[i]));
                sc += vsize(u64_(xc[i]));
            }
            let sd = vsize(u64_(lo2)) + vsize(u64_(hi2));
            let lin = (if nt > 0 { 1 + vsize(sv as u64) + sv + 1 + vsize(sc as u64) + sc } else { 0 })
                + 1 + vsize(sd as u64) + sd;
            put(b, (3 << 3) | 2);
            put(b, (1 + vsize(lin as u64) + lin) as u64);
            put(b, (12 << 3) | 2);
            put(b, lin as u64);
            if nt > 0 {
                put(b, (1 << 3) | 2);
                put(b, sv as u64);
                for &x in xt.iter() {
                    put(b, u32_(x));
                }
                put(b, (2 << 3) | 2);
                put(b, sc as u64);
                for &x in xc.iter() {
                    put(b, u64_(x));
                }
            }
            put(b, (3 << 3) | 2);
            put(b, sd as u64);
            put(b, u64_(lo2));
            put(b, u64_(hi2));
            kept += 1;
        }
        // (question mode: which of the model's variables are freed units' options now off -- the objective's terms)
        let qobj = |s: usize| -> i64 {
            let v = vlist[s] as usize;
            if qmode != 0 {
                if fr.binary_search(&(v as i32)).is_ok() && val[v] == 0 { 1 } else { 0 }
            } else {
                obj[v]
            }
        };
        // the objective: field 4 (vars 1, coeffs 4), the open variables'
        {
            let mut sv = 0usize;
            let mut sc = 0usize;
            let mut no2 = 0usize;
            for s in 0..n {
                let cf = qobj(s);
                if cf != 0 && fixv[s] == i64::MIN {
                    sv += vsize(u32_(ren[s]));
                    sc += vsize(u64_(cf));
                    no2 += 1;
                }
            }
            if no2 > 0 {
                let len = 1 + vsize(sv as u64) + sv + 1 + vsize(sc as u64) + sc;
                put(b, (4 << 3) | 2);
                put(b, len as u64);
                put(b, (1 << 3) | 2);
                put(b, sv as u64);
                for s in 0..n {
                    if qobj(s) != 0 && fixv[s] == i64::MIN {
                        put(b, u32_(ren[s]));
                    }
                }
                put(b, (4 << 3) | 2);
                put(b, sc as u64);
                for s in 0..n {
                    let cf = qobj(s);
                    if cf != 0 && fixv[s] == i64::MIN {
                        put(b, u64_(cf));
                    }
                }
            }
        }
        // the hint: field 6 (vars 1, values 2), the open variables'
        {
            let mut sv = 0usize;
            let mut sx = 0usize;
            for s in 0..n {
                if fixv[s] == i64::MIN {
                    sv += vsize(u32_(ren[s]));
                    sx += vsize(u64_(val[vlist[s] as usize]));
                }
            }
            let len = 1 + vsize(sv as u64) + sv + 1 + vsize(sx as u64) + sx;
            put(b, (6 << 3) | 2);
            put(b, len as u64);
            put(b, (1 << 3) | 2);
            put(b, sv as u64);
            for s in 0..n {
                if fixv[s] == i64::MIN {
                    put(b, u32_(ren[s]));
                }
            }
            put(b, (2 << 3) | 2);
            put(b, sx as u64);
            for s in 0..n {
                if fixv[s] == i64::MIN {
                    put(b, u64_(val[vlist[s] as usize]));
                }
            }
        }
        fixed_v.extend_from_slice(&fixv[..n]);
        let nopen_ = no;
        for &v in vlist.iter() {
            idx[v as usize] = -1;
        }
        let nrow_ = kept;
        // (the model's arrays put back)
        c.rp = mdl.0; c.rv = mdl.1; c.rc = mdl.2; c.eo = mdl.3; c.ev = mdl.4; c.ep = mdl.5; c.lb = mdl.6;
        c.ub = mdl.7; c.rowok = mdl.8; c.vp = mdl.9; c.vr = mdl.10; c.evp = mdl.11; c.er = mdl.12; c.fwp = mdl.13;
        c.fwv = mdl.14; c.lo = mdl.15; c.hi = mdl.16; c.obj = mdl.17;
        let _ = nv;
        (nrow_, nopen_, varmap_v, fixed_v)
    }
}
