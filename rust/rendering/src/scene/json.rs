//! Minimal JSON reader for the scene data files.
//!
//! **Why a local copy?** `rendering/Cargo.toml` is owned by the rendering-core
//! agent and this role may only add files under `src/scene/**` and
//! `src/mesh/**`, so the crate cannot gain a `world` dependency from here.
//! This reader is deliberately self-contained (std only) and is equivalent in
//! scope to `world::json`: objects, arrays, strings, finite numbers, booleans
//! and null. It copies no data, only grammar. Duplicate keys keep the last
//! value. Unknown fields are ignored by the layout layer, so visual datasets
//! from other agents can evolve without breaking this parser.

#[derive(Clone, Debug, PartialEq)]
pub enum Json {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<Json>),
    Object(Vec<(String, Json)>),
}

impl Json {
    pub fn get(&self, key: &str) -> Option<&Json> {
        match self {
            Json::Object(entries) => entries.iter().rev().find(|(k, _)| k == key).map(|(_, v)| v),
            _ => None,
        }
    }
    pub fn as_str(&self) -> Option<&str> { if let Json::String(s) = self { Some(s) } else { None } }
    pub fn as_f64(&self) -> Option<f64> { if let Json::Number(n) = self { Some(*n) } else { None } }
    pub fn as_bool(&self) -> Option<bool> { if let Json::Bool(b) = self { Some(*b) } else { None } }
    pub fn as_array(&self) -> Option<&[Json]> { if let Json::Array(a) = self { Some(a) } else { None } }
    /// First object holding any of the supplied keys (used by the tolerant
    /// visual-data reader).
    pub fn get_any(&self, keys: &[&str]) -> Option<&Json> {
        keys.iter().find_map(|k| self.get(k))
    }
    pub fn number_any(&self, keys: &[&str]) -> Option<f64> {
        keys.iter().find_map(|k| self.get(k).and_then(Json::as_f64))
    }
    pub fn string_any(&self, keys: &[&str]) -> Option<&str> {
        keys.iter().find_map(|k| self.get(k).and_then(Json::as_str))
    }
}

/// Parse a JSON document. Errors include a byte offset.
pub fn parse(input: &str) -> Result<Json, String> {
    let mut p = Parser { b: input.as_bytes(), i: 0 };
    p.ws();
    let value = p.value()?;
    p.ws();
    if p.i != p.b.len() { return Err(format!("unexpected trailing data at byte {}", p.i)); }
    Ok(value)
}

struct Parser<'a> { b: &'a [u8], i: usize }

impl<'a> Parser<'a> {
    fn ws(&mut self) {
        while self.i < self.b.len() && matches!(self.b[self.i], b' ' | b'\t' | b'\n' | b'\r') { self.i += 1; }
    }
    fn peek(&self) -> Option<u8> { self.b.get(self.i).copied() }
    fn literal(&mut self, lit: &[u8]) -> Result<(), String> {
        if self.b.get(self.i..self.i + lit.len()) == Some(lit) { self.i += lit.len(); Ok(()) }
        else { Err(format!("invalid literal at byte {}", self.i)) }
    }
    fn value(&mut self) -> Result<Json, String> {
        self.ws();
        let c = self.peek().ok_or_else(|| format!("unexpected end at byte {}", self.i))?;
        match c {
            b'{' => self.object(),
            b'[' => self.array(),
            b'"' => Ok(Json::String(self.string()?)),
            b't' => { self.literal(b"true")?; Ok(Json::Bool(true)) }
            b'f' => { self.literal(b"false")?; Ok(Json::Bool(false)) }
            b'n' => { self.literal(b"null")?; Ok(Json::Null) }
            b'-' | b'0'..=b'9' => self.number(),
            _ => Err(format!("unexpected byte '{}' at byte {}", c as char, self.i)),
        }
    }
    fn object(&mut self) -> Result<Json, String> {
        self.i += 1;
        self.ws();
        let mut out = Vec::new();
        if self.peek() == Some(b'}') { self.i += 1; return Ok(Json::Object(out)); }
        loop {
            self.ws();
            if self.peek() != Some(b'"') { return Err(format!("expected key at byte {}", self.i)); }
            let key = self.string()?;
            self.ws();
            if self.peek() != Some(b':') { return Err(format!("expected ':' at byte {}", self.i)); }
            self.i += 1;
            let v = self.value()?;
            out.push((key, v));
            self.ws();
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(b'}') => { self.i += 1; break; }
                _ => return Err(format!("expected ',' or '}}' at byte {}", self.i)),
            }
        }
        Ok(Json::Object(out))
    }
    fn array(&mut self) -> Result<Json, String> {
        self.i += 1;
        self.ws();
        let mut out = Vec::new();
        if self.peek() == Some(b']') { self.i += 1; return Ok(Json::Array(out)); }
        loop {
            out.push(self.value()?);
            self.ws();
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(b']') => { self.i += 1; break; }
                _ => return Err(format!("expected ',' or ']' at byte {}", self.i)),
            }
        }
        Ok(Json::Array(out))
    }
    fn string(&mut self) -> Result<String, String> {
        self.i += 1;
        let mut out = String::new();
        loop {
            let c = self.peek().ok_or_else(|| "unterminated string".to_owned())?;
            self.i += 1;
            match c {
                b'"' => return Ok(out),
                b'\\' => {
                    let e = self.peek().ok_or_else(|| "unterminated escape".to_owned())?;
                    self.i += 1;
                    match e {
                        b'"' => out.push('"'), b'\\' => out.push('\\'), b'/' => out.push('/'),
                        b'b' => out.push('\u{0008}'), b'f' => out.push('\u{000C}'),
                        b'n' => out.push('\n'), b'r' => out.push('\r'), b't' => out.push('\t'),
                        b'u' => {
                            let cp = self.hex4()?;
                            out.push(char::from_u32(cp).ok_or_else(|| "invalid unicode escape".to_owned())?);
                        }
                        _ => return Err(format!("invalid escape at byte {}", self.i)),
                    }
                }
                0..=0x1f => return Err(format!("control character at byte {}", self.i)),
                _ => {
                    let start = self.i - 1;
                    let len = utf8_len(c);
                    if start + len > self.b.len() { return Err("truncated UTF-8".to_owned()); }
                    let s = std::str::from_utf8(&self.b[start..start + len]).map_err(|_| "invalid UTF-8".to_owned())?;
                    out.push_str(s);
                    self.i = start + len;
                }
            }
        }
    }
    fn hex4(&mut self) -> Result<u32, String> {
        if self.i + 4 > self.b.len() { return Err("truncated unicode escape".to_owned()); }
        let mut v = 0u32;
        for _ in 0..4 {
            let c = self.b[self.i];
            self.i += 1;
            v = v * 16 + match c {
                b'0'..=b'9' => (c - b'0') as u32,
                b'a'..=b'f' => (c - b'a' + 10) as u32,
                b'A'..=b'F' => (c - b'A' + 10) as u32,
                _ => return Err("invalid hex digit".to_owned()),
            };
        }
        Ok(v)
    }
    fn number(&mut self) -> Result<Json, String> {
        let start = self.i;
        if self.peek() == Some(b'-') { self.i += 1; }
        if self.peek() == Some(b'0') { self.i += 1; }
        else {
            let mut any = false;
            while matches!(self.peek(), Some(b'0'..=b'9')) { self.i += 1; any = true; }
            if !any { return Err(format!("invalid number at byte {}", start)); }
        }
        if self.peek() == Some(b'.') {
            self.i += 1;
            let mut any = false;
            while matches!(self.peek(), Some(b'0'..=b'9')) { self.i += 1; any = true; }
            if !any { return Err(format!("invalid fraction at byte {}", start)); }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.i += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) { self.i += 1; }
            let mut any = false;
            while matches!(self.peek(), Some(b'0'..=b'9')) { self.i += 1; any = true; }
            if !any { return Err(format!("invalid exponent at byte {}", start)); }
        }
        let s = std::str::from_utf8(&self.b[start..self.i]).map_err(|_| "invalid number".to_owned())?;
        s.parse::<f64>().map(Json::Number).map_err(|e| format!("invalid number '{s}': {e}"))
    }
}

fn utf8_len(first: u8) -> usize {
    if first < 0x80 { 1 } else if first < 0xE0 { 2 } else if first < 0xF0 { 3 } else { 4 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_ksfo_style_document() {
        let doc = r#"{"schema_version":1,"airport":{"icao":"KSFO","runways":[{"id":"10L/28R","lighted":true,"ends":[{"latitude_deg":37.628742,"longitude_deg":-122.39341}]}],"notes":{"taxiway_geometry":"derived/estimated"}}}"#;
        let root = parse(doc).expect("parse");
        let a = root.get("airport").expect("airport");
        assert_eq!(a.string_any(&["icao"]), Some("KSFO"));
        let r = &a.get("runways").and_then(Json::as_array).unwrap()[0];
        assert_eq!(r.get("lighted").and_then(Json::as_bool), Some(true));
        let ends = r.get("ends").and_then(Json::as_array).unwrap();
        assert_eq!(ends[0].number_any(&["latitude_deg"]), Some(37.628742));
    }

    #[test]
    fn rejects_bad_input_without_panicking() {
        assert!(parse("").is_err());
        assert!(parse("{").is_err());
        assert!(parse("{\"a\":}").is_err());
        assert!(parse("[1,2,]").is_err());
        assert!(parse("1 x").is_err());
        assert!(parse("{\"a\":NaN}").is_err());
    }
}
