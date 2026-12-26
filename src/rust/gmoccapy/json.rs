//! Minimal JSON value, serializer and parser (no external crates, offline build).

#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Num(f64),
    Str(String),
    Arr(Vec<Json>),
    Obj(Vec<(String, Json)>),
}

impl Json {
    pub fn from_bool(v: bool) -> Self { Json::Bool(v) }
    pub fn from_str(v: impl Into<String>) -> Self { Json::Str(v.into()) }
    pub fn from_num(v: f64) -> Self { Json::Num(v) }
    pub fn from_string_list(v: &[String]) -> Self {
        Json::Arr(v.iter().map(|s| Json::Str(s.clone())).collect())
    }

    pub fn to_string(&self) -> String {
        let mut s = String::new();
        self.write(&mut s);
        s
    }

    fn write(&self, out: &mut String) {
        match self {
            Json::Null => out.push_str("null"),
            Json::Bool(true) => out.push_str("true"),
            Json::Bool(false) => out.push_str("false"),
            Json::Num(v) => {
                if v.is_finite() {
                    out.push_str(&format!("{:?}", v));
                } else {
                    out.push_str("null");
                }
            }
            Json::Str(s) => write_str(out, s),
            Json::Arr(v) => {
                out.push('[');
                for (i, x) in v.iter().enumerate() {
                    if i > 0 { out.push(','); }
                    x.write(out);
                }
                out.push(']');
            }
            Json::Obj(v) => {
                out.push('{');
                for (i, (k, x)) in v.iter().enumerate() {
                    if i > 0 { out.push(','); }
                    write_str(out, k);
                    out.push(':');
                    x.write(out);
                }
                out.push('}');
            }
        }
    }

    pub fn parse(s: &str) -> Option<Self> {
        let mut p = Parser { b: s.as_bytes(), i: 0 };
        let v = p.value();
        p.ws();
        if p.i == p.b.len() { Some(v) } else { None }
    }

    pub fn as_str(&self) -> Option<&str> {
        match self { Json::Str(s) => Some(s), _ => None }
    }
    pub fn as_f64(&self) -> Option<f64> {
        match self { Json::Num(v) => Some(*v), _ => None }
    }
}

fn write_str(out: &mut String, s: &str) {
    out.push('"');
    for ch in s.chars() {
        match ch {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => out.push_str(&format!("\\u{:04x}", c as u32)),
            c => out.push(c),
        }
    }
    out.push('"');
}

struct Parser<'a> {
    b: &'a [u8],
    i: usize,
}

impl<'a> Parser<'a> {
    fn ws(&mut self) {
        while self.i < self.b.len() && self.b[self.i].is_ascii_whitespace() {
            self.i += 1;
        }
    }
    fn value(&mut self) -> Json {
        self.ws();
        if self.i >= self.b.len() { return Json::Null; }
        match self.b[self.i] {
            b'{' => {
                self.i += 1;
                let mut items = Vec::new();
                self.ws();
                if self.i < self.b.len() && self.b[self.i] == b'}' { self.i += 1; return Json::Obj(items); }
                loop {
                    self.ws();
                    let k = match self.value() { Json::Str(s) => s, _ => return Json::Null };
                    self.ws();
                    if self.i < self.b.len() && self.b[self.i] == b':' { self.i += 1; }
                    let v = self.value();
                    items.push((k, v));
                    self.ws();
                    if self.i < self.b.len() && self.b[self.i] == b',' { self.i += 1; }
                    else { if self.i < self.b.len() { self.i += 1; } break; }
                }
                Json::Obj(items)
            }
            b'[' => {
                self.i += 1;
                let mut items = Vec::new();
                self.ws();
                if self.i < self.b.len() && self.b[self.i] == b']' { self.i += 1; return Json::Arr(items); }
                loop {
                    items.push(self.value());
                    self.ws();
                    if self.i < self.b.len() && self.b[self.i] == b',' { self.i += 1; }
                    else { if self.i < self.b.len() { self.i += 1; } break; }
                }
                Json::Arr(items)
            }
            b'"' => {
                self.i += 1;
                let mut bytes: Vec<u8> = Vec::new();
                while self.i < self.b.len() && self.b[self.i] != b'"' {
                    if self.b[self.i] == b'\\' {
                        self.i += 1;
                        if self.i < self.b.len() {
                            let esc = self.b[self.i];
                            let c = match esc {
                                b'n' => '\n', b'r' => '\r', b't' => '\t',
                                b'"' => '"', b'\\' => '\\',
                                b'u' => {
                                    if self.i + 4 < self.b.len() {
                                        let hex = std::str::from_utf8(&self.b[self.i + 1..self.i + 5]).unwrap_or("");
                                        self.i += 4;
                                        u32::from_str_radix(hex, 16).ok().and_then(char::from_u32).unwrap_or('?')
                                    } else { '?' }
                                }
                                _ => esc as char,
                            };
                            let mut buf = [0u8; 4];
                            bytes.extend_from_slice(c.encode_utf8(&mut buf).as_bytes());
                            self.i += 1;
                            continue;
                        }
                    }
                    bytes.push(self.b[self.i]);
                    self.i += 1;
                }
                if self.i < self.b.len() { self.i += 1; }
                Json::Str(String::from_utf8_lossy(&bytes).into_owned())
            }
            b't' => { self.i += 4; Json::Bool(true) }
            b'f' => { self.i += 5; Json::Bool(false) }
            b'n' => { self.i += 4; Json::Null }
            _ => {
                let start = self.i;
                while self.i < self.b.len() && (self.b[self.i].is_ascii_digit()
                    || matches!(self.b[self.i], b'-' | b'+' | b'.' | b'e' | b'E'))
                { self.i += 1; }
                let text = std::str::from_utf8(&self.b[start..self.i]).unwrap_or("");
                Json::Num(text.parse::<f64>().unwrap_or(0.0))
            }
        }
    }
}
