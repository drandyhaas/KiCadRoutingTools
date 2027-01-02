//! A board file's S-expressions, read in one pass over its bytes: no tree is built, a list nobody asks for is stepped over.

/// What a list holds, one element after the other.
pub enum Tok<'a> {
    /// a list begins: its first word
    List(&'a [u8]),
    /// a bare word or a number
    Atom(&'a [u8]),
    /// a quoted text, its escapes as they stand in the file
    Text(&'a [u8]),
}

pub struct Cur<'a> {
    pub s: &'a [u8],
    pub i: usize,
    pub depth: i32,
}

#[inline]
fn blank(c: u8) -> bool {
    c == b' ' || c == b'\n' || c == b'\t' || c == b'\r'
}

impl<'a> Cur<'a> {
    pub fn new(s: &'a [u8]) -> Self {
        Cur { s, i: 0, depth: 0 }
    }

    #[inline]
    fn ws(&mut self) {
        while self.i < self.s.len() && blank(self.s[self.i]) {
            self.i += 1;
        }
    }

    fn word(&mut self) -> &'a [u8] {
        let a = self.i;
        while self.i < self.s.len() {
            let c = self.s[self.i];
            if blank(c) || c == b'(' || c == b')' {
                break;
            }
            self.i += 1;
        }
        &self.s[a..self.i]
    }

    /// at an opening quote: what is between it and the closing one
    fn quoted(&mut self) -> &'a [u8] {
        self.i += 1;
        let a = self.i;
        while self.i < self.s.len() {
            match self.s[self.i] {
                b'\\' => self.i += 2,
                b'"' => break,
                _ => self.i += 1,
            }
        }
        let t = &self.s[a..self.i.min(self.s.len())];
        self.i += 1;
        t
    }

    /// The next element of the list the cursor is in; None at its end, which is stepped over. After a `List` the cursor is in it.
    pub fn next(&mut self) -> Option<Tok<'a>> {
        self.ws();
        match self.s.get(self.i) {
            None => None,
            Some(b')') => {
                self.i += 1;
                self.depth -= 1;
                None
            }
            Some(b'(') => {
                self.i += 1;
                self.depth += 1;
                self.ws();
                if self.s.get(self.i) == Some(&b'"') {
                    return Some(Tok::List(self.quoted()));
                }
                Some(Tok::List(self.word()))
            }
            Some(b'"') => Some(Tok::Text(self.quoted())),
            _ => Some(Tok::Atom(self.word())),
        }
    }

    /// Out of every list deeper than DEPTH.
    pub fn up_to(&mut self, depth: i32) {
        while self.depth > depth && self.i < self.s.len() {
            match self.s[self.i] {
                b'"' => {
                    self.quoted();
                    continue;
                }
                b'(' => self.depth += 1,
                b')' => self.depth -= 1,
                _ => {}
            }
            self.i += 1;
        }
    }

    /// F on each element of the list the cursor is in; what F leaves unread of a list is stepped over.
    pub fn each<F: FnMut(&mut Cur<'a>, Tok<'a>)>(&mut self, mut f: F) {
        let here = self.depth;
        while let Some(t) = self.next() {
            let inside = matches!(t, Tok::List(_));
            f(self, t);
            if inside {
                self.up_to(here);
            }
        }
    }

    /// the next word or text, None at the list's end (not stepped over) or where a list begins
    pub fn value(&mut self) -> Option<&'a [u8]> {
        self.ws();
        match self.s.get(self.i) {
            None | Some(b')') | Some(b'(') => None,
            Some(b'"') => Some(self.quoted()),
            _ => Some(self.word()),
        }
    }

    pub fn is_text(&mut self) -> bool {
        self.ws();
        self.s.get(self.i) == Some(&b'"')
    }

    /// the next number, a length in mm, in whole nm
    pub fn nm(&mut self) -> Option<i32> {
        self.value().and_then(to_nm)
    }

    pub fn num(&mut self) -> Option<f64> {
        self.value().and_then(to_f64)
    }

    /// `yes` where nothing follows, else whether the word says so
    pub fn yes(&mut self) -> bool {
        match self.value() {
            None => true,
            Some(w) => w == b"yes" || w == b"true",
        }
    }
}

pub fn to_f64(w: &[u8]) -> Option<f64> {
    std::str::from_utf8(w).ok()?.parse().ok()
}

/// A decimal number of mm in nm, rounded as KiCad does, without the way over a float for the usual spelling
pub fn to_nm(w: &[u8]) -> Option<i32> {
    let (neg, d) = match w.first()? {
        b'-' => (true, &w[1..]),
        b'+' => (false, &w[1..]),
        _ => (false, w),
    };
    let (mut v, mut frac, mut seen, mut dot) = (0i64, 0, false, false);
    for (k, &c) in d.iter().enumerate() {
        match c {
            b'0'..=b'9' => {
                seen = true;
                if dot {
                    if frac == 6 {
                        if c >= b'5' {
                            v += 1;
                        }
                        if d[k..].iter().any(|c| !c.is_ascii_digit()) {
                            return to_f64(w).map(|x| (x * 1e6).round() as i32);
                        }
                        break;
                    }
                    frac += 1;
                }
                v = v * 10 + (c - b'0') as i64;
                if v > 1 << 50 {
                    return None;
                }
            }
            b'.' if !dot => dot = true,
            _ => return to_f64(w).map(|x| (x * 1e6).round() as i32),
        }
    }
    if !seen {
        return None;
    }
    for _ in frac..6 {
        v *= 10;
    }
    let v = if neg { -v } else { v };
    Some(v.clamp(i32::MIN as i64, i32::MAX as i64) as i32)
}

/// a quoted text as it reads
pub fn plain(t: &[u8]) -> String {
    if !t.contains(&b'\\') {
        return String::from_utf8_lossy(t).into_owned();
    }
    let (mut out, mut k) = (Vec::with_capacity(t.len()), 0);
    while k < t.len() {
        if t[k] == b'\\' && k + 1 < t.len() {
            k += 1;
            out.push(match t[k] {
                b'n' => b'\n',
                b't' => b'\t',
                b'r' => b'\r',
                c => c,
            });
        } else {
            out.push(t[k]);
        }
        k += 1;
    }
    String::from_utf8_lossy(&out).into_owned()
}
