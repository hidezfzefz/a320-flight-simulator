//! Minimal, dependency-free JSON reader for the airport datasets.
//!
//! It supports objects, arrays, strings (including the common escapes and
//! backslash-u escapes), numbers, `true`, `false` and `null`. It is deliberately
//! NOT a general-purpose JSON implementation: it is only used for the plain
//! numeric/string datasets shipped with the simulator. Duplicate keys keep
//! the last value.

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
    pub fn as_str(&self) -> Option<&str> {
        if let Json::String(s) = self { Some(s) } else { None }
    }
    pub fn as_f64(&self) -> Option<f64> {
        if let Json::Number(n) = self { Some(*n) } else { None }
    }
    pub fn as_bool(&self) -> Option<bool> {
        if let Json::Bool(b) = self { Some(*b) } else { None }
    }
    pub fn as_array(&self) -> Option<&[Json]> {
        if let Json::Array(a) = self { Some(a) } else { None }
    }
}

/// Parse a JSON document into a `Json` tree. Errors carry a byte offset.
pub fn parse(input: &str) -> Result<Json, String> {
    let mut p = Parser { b: input.as_bytes(), i: 0 };
    p.ws();
    let value = p.value()?;
    p.ws();
    if p.i != p.b.len() {
        return Err(format!("unexpected trailing data at byte {}", p.i));
    }
    Ok(value)
}

struct Parser<'a> {
    b: &'a [u8],
    i: usize,
}

impl<'a> Parser<'a> {
    fn ws(&mut self) {
        while self.i < self.b.len() && matches!(self.b[self.i], b' ' | b'\t' | b'\n' | b'\r') {
            self.i += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.b.get(self.i).copied()
    }

    fn value(&mut self) -> Result<Json, String> {
        self.ws();
        let c = self.peek().ok_or_else(|| format!("unexpected end of input at byte {}", self.i))?;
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

    fn literal(&mut self, lit: &[u8]) -> Result<(), String> {
        if self.b.get(self.i..self.i + lit.len()) == Some(lit) {
            self.i += lit.len();
            Ok(())
        } else {
            Err(format!("invalid literal at byte {}", self.i))
        }
    }

    fn object(&mut self) -> Result<Json, String> {
        self.i += 1; // '{'
        self.ws();
        let mut entries = Vec::new();
        if self.peek() == Some(b'}') {
            self.i += 1;
            return Ok(Json::Object(entries));
        }
        loop {
            self.ws();
            if self.peek() != Some(b'"') {
                return Err(format!("expected string key at byte {}", self.i));
            }
            let key = self.string()?;
            self.ws();
            if self.peek() != Some(b':') {
                return Err(format!("expected ':' at byte {}", self.i));
            }
            self.i += 1;
            let value = self.value()?;
            entries.push((key, value));
            self.ws();
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(b'}') => { self.i += 1; break; }
                _ => return Err(format!("expected ',' or '}}' at byte {}", self.i)),
            }
        }
        Ok(Json::Object(entries))
    }

    fn array(&mut self) -> Result<Json, String> {
        self.i += 1; // '['
        self.ws();
        let mut items = Vec::new();
        if self.peek() == Some(b']') {
            self.i += 1;
            return Ok(Json::Array(items));
        }
        loop {
            let value = self.value()?;
            items.push(value);
            self.ws();
            match self.peek() {
                Some(b',') => self.i += 1,
                Some(b']') => { self.i += 1; break; }
                _ => return Err(format!("expected ',' or ']' at byte {}", self.i)),
            }
        }
        Ok(Json::Array(items))
    }

    fn string(&mut self) -> Result<String, String> {
        self.i += 1; // opening quote
        let mut out = String::new();
        loop {
            let c = self.peek().ok_or_else(|| "unterminated string".to_string())?;
            self.i += 1;
            match c {
                b'"' => return Ok(out),
                b'\\' => {
                    let e = self.peek().ok_or_else(|| "unterminated escape".to_string())?;
                    self.i += 1;
                    match e {
                        b'"' => out.push('"'),
                        b'\\' => out.push('\\'),
                        b'/' => out.push('/'),
                        b'b' => out.push('\u{0008}'),
                        b'f' => out.push('\u{000C}'),
                        b'n' => out.push('\n'),
                        b'r' => out.push('\r'),
                        b't' => out.push('\t'),
                        b'u' => {
                            let cp = self.hex4()?;
                            let ch = char::from_u32(cp)
                                .ok_or_else(|| format!("invalid unicode escape at byte {}", self.i))?;
                            out.push(ch);
                        }
                        _ => return Err(format!("invalid escape '{}' at byte {}", e as char, self.i)),
                    }
                }
                0..=0x1f => return Err(format!("control character in string at byte {}", self.i)),
                _ => {
                    // Copy a whole UTF-8 scalar.
                    let start = self.i - 1;
                    let len = utf8_len(c);
                    if start + len > self.b.len() {
                        return Err("truncated UTF-8 in string".to_string());
                    }
                    let s = std::str::from_utf8(&self.b[start..start + len])
                        .map_err(|_| "invalid UTF-8 in string".to_string())?;
                    out.push_str(s);
                    self.i = start + len;
                }
            }
        }
    }

    fn hex4(&mut self) -> Result<u32, String> {
        if self.i + 4 > self.b.len() {
            return Err("truncated unicode escape".to_string());
        }
        let mut value = 0u32;
        for _ in 0..4 {
            let c = self.b[self.i];
            self.i += 1;
            let digit = match c {
                b'0'..=b'9' => c - b'0',
                b'a'..=b'f' => c - b'a' + 10,
                b'A'..=b'F' => c - b'A' + 10,
                _ => return Err("invalid hex digit in unicode escape".to_string()),
            };
            value = value * 16 + digit as u32;
        }
        Ok(value)
    }

    fn number(&mut self) -> Result<Json, String> {
        let start = self.i;
        if self.peek() == Some(b'-') { self.i += 1; }
        if self.peek() == Some(b'0') {
            self.i += 1;
        } else {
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
        let s = std::str::from_utf8(&self.b[start..self.i])
            .map_err(|_| "invalid number".to_string())?;
        s.parse::<f64>()
            .map(Json::Number)
            .map_err(|e| format!("invalid number '{}': {}", s, e))
    }
}

fn utf8_len(first: u8) -> usize {
    if first < 0x80 { 1 } else if first < 0xE0 { 2 } else if first < 0xF0 { 3 } else { 4 }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_mixed_document() {
        let v = parse(r#"{"schema_version":1,"a":[1,-2.5,3e2,true,false,null,"x\u0020y"],"nested":{"k":0.5}}"#)
            .expect("parse");
        assert_eq!(v.get("schema_version").and_then(Json::as_f64), Some(1.0));
        let arr = v.get("a").and_then(Json::as_array).expect("array");
        assert_eq!(arr.len(), 7);
        assert_eq!(arr[1].as_f64(), Some(-2.5));
        assert_eq!(arr[2].as_f64(), Some(300.0));
        assert_eq!(arr[3].as_bool(), Some(true));
        assert_eq!(arr[6].as_str(), Some("x y"));
        assert_eq!(v.get("nested").and_then(|n| n.get("k")).and_then(Json::as_f64), Some(0.5));
    }

    #[test]
    fn rejects_malformed() {
        assert!(parse("{\"a\":}").is_err());
        assert!(parse("[1, 2").is_err());
        assert!(parse("1 trailing").is_err());
    }
}
