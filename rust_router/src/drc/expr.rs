//! The conditions of a board's own rules: read once, asked of one thing or of two.
//!
//! An answer may be open (`None`): a term this reader does not know, or one on a thing that is not there yet.

#[derive(Clone, Debug, PartialEq)]
pub enum Term {
    Text(String),
    Number(f64),
    /// of A (0) or B (1): a property by its name in small letters
    Of(u8, String),
    /// of A (0), B (1) or both (2): a question with what it is asked with
    Ask(u8, String, Vec<String>),
    /// the layer that is asked about
    Layer,
}

#[derive(Clone, Debug)]
pub enum Cond {
    And(Box<Cond>, Box<Cond>),
    Or(Box<Cond>, Box<Cond>),
    Not(Box<Cond>),
    Cmp(u8, Term, Term),
    Is(Term),
    /// nothing this reader knows
    Open,
}

impl Cond {
    /// does a question with WHAT in its name stand in it
    pub fn asks(&self, what: &str) -> bool {
        let of = |t: &Term| matches!(t, Term::Ask(_, q, _) if q.contains(what));
        match self {
            Cond::And(l, r) | Cond::Or(l, r) => l.asks(what) || r.asks(what),
            Cond::Not(c) => c.asks(what),
            Cond::Cmp(_, l, r) => of(l) || of(r),
            Cond::Is(t) => of(t),
            Cond::Open => false,
        }
    }

    /// is every word of it KNOWN
    pub fn reads(&self, known: &impl Fn(&Term) -> bool) -> bool {
        match self {
            Cond::And(l, r) | Cond::Or(l, r) => l.reads(known) && r.reads(known),
            Cond::Not(c) => c.reads(known),
            Cond::Cmp(_, l, r) => known(l) && known(r),
            Cond::Is(t) => known(t),
            Cond::Open => false,
        }
    }
}

pub const EQ: u8 = 0;
pub const NE: u8 = 1;
pub const LT: u8 = 2;
pub const LE: u8 = 3;
pub const GT: u8 = 4;
pub const GE: u8 = 5;

#[derive(Clone, Debug, PartialEq)]
enum W {
    Op(&'static str),
    Name(String),
    Text(String),
    Number(f64),
}

/// a length or an angle as a rule writes it: a length in mm
pub fn measure(s: &str) -> Option<f64> {
    let s = s.trim();
    let cut = s.find(|c: char| !(c.is_ascii_digit() || matches!(c, '.' | '-' | '+'))).unwrap_or(s.len());
    let v: f64 = s[..cut].parse().ok()?;
    Some(match s[cut..].trim() {
        "" | "mm" | "deg" | "ps" => v,
        "mil" | "mils" | "th" => v * 0.0254,
        "in" | "\"" => v * 25.4,
        "um" => v * 1e-3,
        "nm" => v * 1e-6,
        "cm" => v * 10.0,
        "fs" => v * 1e-3,
        _ => return None,
    })
}

fn words(src: &str) -> Option<Vec<W>> {
    let s = src.as_bytes();
    let (mut i, mut out) = (0, Vec::new());
    while i < s.len() {
        let c = s[i];
        if c.is_ascii_whitespace() {
            i += 1;
        } else if c == b'\'' || c == b'"' {
            // (a text with no closing quote ends with the condition)
            let e = src[i + 1..].find(c as char).map_or(src.len(), |k| i + 1 + k);
            out.push(W::Text(src[i + 1..e].to_string()));
            i = e + 1;
        } else if let Some(op) = ["&&", "||", "==", "!=", "<=", ">="].into_iter().find(|o| src[i..].starts_with(o)) {
            out.push(W::Op(op));
            i += 2;
        } else if let Some(op) = ["(", ")", "!", "<", ">", ",", "+", "-", "*", "/", ";"].into_iter().find(|o| src[i..].starts_with(o)) {
            out.push(W::Op(op));
            i += 1;
        } else if c.is_ascii_digit() || c == b'.' {
            let a = i;
            while i < s.len() && (s[i].is_ascii_alphanumeric() || s[i] == b'.') {
                i += 1;
            }
            out.push(W::Number(measure(&src[a..i])?));
        } else if c.is_ascii_alphabetic() || c == b'_' {
            let a = i;
            while i < s.len() && (s[i].is_ascii_alphanumeric() || matches!(s[i], b'_' | b'.')) {
                i += 1;
            }
            out.push(W::Name(src[a..i].to_string()));
        } else {
            return None;
        }
    }
    Some(out)
}

struct Reader {
    w: Vec<W>,
    i: usize,
}

impl Reader {
    fn is(&self, op: &str) -> bool {
        matches!(self.w.get(self.i), Some(W::Op(o)) if *o == op)
    }
    fn take(&mut self, op: &str) -> bool {
        let y = self.is(op);
        self.i += y as usize;
        y
    }
    // (an `||` binds its two sides before an `&&` does: measured)
    fn all(&mut self) -> Option<Cond> {
        let mut c = self.any()?;
        while self.take("&&") {
            c = Cond::And(Box::new(c), Box::new(self.any()?));
        }
        Some(c)
    }
    fn any(&mut self) -> Option<Cond> {
        let mut c = self.not()?;
        while self.take("||") {
            c = Cond::Or(Box::new(c), Box::new(self.not()?));
        }
        Some(c)
    }
    fn not(&mut self) -> Option<Cond> {
        if self.take("!") {
            return Some(Cond::Not(Box::new(self.not()?)));
        }
        if self.is("(") {
            let at = self.i;
            self.i += 1;
            if let Some(c) = self.all() {
                if self.take(")") {
                    return Some(c);
                }
            }
            self.i = at;
            return None;
        }
        self.cmp()
    }
    fn cmp(&mut self) -> Option<Cond> {
        let l = self.sum()?;
        for (k, op) in ["==", "!=", "<=", ">=", "<", ">"].into_iter().enumerate() {
            if self.take(op) {
                let r = self.sum()?;
                return Some(match (l, r) {
                    (Some(l), Some(r)) => Cond::Cmp([EQ, NE, LE, GE, LT, GT][k], l, r),
                    _ => Cond::Open,
                });
            }
        }
        Some(l.map_or(Cond::Open, Cond::Is))
    }
    /// a term, or Some(None) for a sum this reader does not work out
    fn sum(&mut self) -> Option<Option<Term>> {
        let mut t = self.term()?;
        while ["+", "-", "*", "/"].into_iter().any(|o| self.is(o)) {
            let op = self.w[self.i].clone();
            self.i += 1;
            let r = self.term()?;
            t = match (t, r, op) {
                (Some(Term::Number(a)), Some(Term::Number(b)), W::Op(o)) => Some(Term::Number(match o {
                    "+" => a + b,
                    "-" => a - b,
                    "*" => a * b,
                    _ => a / b,
                })),
                _ => None,
            };
        }
        Some(t)
    }
    fn term(&mut self) -> Option<Option<Term>> {
        if self.take("-") {
            return Some(match self.term()? {
                Some(Term::Number(v)) => Some(Term::Number(-v)),
                _ => None,
            });
        }
        let w = self.w.get(self.i)?.clone();
        self.i += 1;
        match w {
            W::Text(t) => Some(Some(Term::Text(t))),
            W::Number(v) => Some(Some(Term::Number(v))),
            W::Name(n) => {
                let Some((who, what)) = n.split_once('.') else {
                    return Some(if n == "L" { Some(Term::Layer) } else { None });
                };
                let who = match who.to_ascii_uppercase().as_str() {
                    "A" => 0,
                    "B" => 1,
                    "AB" => 2,
                    _ => return None,
                };
                let what = what.to_ascii_lowercase();
                if !self.take("(") {
                    return Some((who < 2).then_some(Term::Of(who, what)));
                }
                let mut with = Vec::new();
                while !self.take(")") {
                    match self.w.get(self.i)? {
                        W::Text(t) => with.push(t.clone()),
                        W::Number(v) => with.push(format!("{v}")),
                        W::Op(",") => {}
                        _ => return None,
                    }
                    self.i += 1;
                }
                Some(Some(Term::Ask(who, what, with)))
            }
            W::Op(_) => None,
        }
    }
}

/// None: no condition at all can be read from SRC
pub fn read(src: &str) -> Option<Cond> {
    let w = words(src)?;
    let mut r = Reader { w, i: 0 };
    let c = r.all()?;
    (r.i == r.w.len()).then_some(c)
}

/// `*` any run, `?` any one character
pub fn fits(pattern: &[u8], text: &[u8]) -> bool {
    let (mut p, mut t, mut star) = (0, 0, None);
    while t < text.len() {
        if p < pattern.len() && pattern[p] == b'*' {
            star = Some((p, t));
            p += 1;
        } else if p < pattern.len() && (pattern[p] == b'?' || pattern[p] == text[t]) {
            p += 1;
            t += 1;
        } else if let Some((sp, st)) = star {
            p = sp + 1;
            t = st + 1;
            star = Some((sp, st + 1));
        } else {
            return false;
        }
    }
    pattern[p..].iter().all(|&c| c == b'*')
}

/// a text against a text as a rule compares them: small and large letters alike, a wildcard only where WILD
pub fn same(a: &str, b: &str, wild: bool) -> bool {
    if wild && b.contains(['*', '?']) {
        return fits(b.to_lowercase().as_bytes(), a.to_lowercase().as_bytes());
    }
    a.eq_ignore_ascii_case(b) || (!a.is_ascii() && a.to_lowercase() == b.to_lowercase())
}
