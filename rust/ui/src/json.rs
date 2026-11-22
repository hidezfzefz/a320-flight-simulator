//! Minimal, dependency-free JSON reader/writer used by the UI settings model.
//!
//! This is deliberately *not* a general-purpose JSON implementation: it covers
//! the value types the UI needs (objects, arrays, strings, finite numbers,
//! booleans and null), preserves object keys in sorted order via `BTreeMap`,
//! and never reads the clock, environment or randomness. Using it keeps the
//! `ui` crate std-only and the release build reproducible.
//!
//! Approximation: RFC 8259 compliant for the supported value types, but no
//! duplicate-key policy beyond "last value wins" and no number precision
//! guarantees beyond `f64`.

use std::collections::BTreeMap;
use std::fmt::Write as _;

/// Maximum nesting depth accepted by the reader. Bounds recursion so a hostile
/// settings file cannot exhaust the stack.
const MAX_DEPTH: usize = 64;

#[derive(Clone, Debug, PartialEq)]
pub(crate) enum JsonValue {
    Null,
    Bool(bool),
    Number(f64),
    String(String),
    Array(Vec<JsonValue>),
    Object(BTreeMap<String, JsonValue>),
}

impl JsonValue {
    pub(crate) fn object() -> Self {
        Self::Object(BTreeMap::new())
    }

    pub(crate) fn insert(&mut self, key: &str, value: Self) {
        if let Self::Object(map) = self {
            map.insert(key.to_string(), value);
        }
    }

    pub(crate) fn as_str(&self) -> Option<&str> {
        match self {
            Self::String(s) => Some(s),
            _ => None,
        }
    }

    pub(crate) fn as_bool(&self) -> Option<bool> {
        match self {
            Self::Bool(b) => Some(*b),
            _ => None,
        }
    }

    pub(crate) fn as_f64(&self) -> Option<f64> {
        match self {
            Self::Number(n) => Some(*n),
            _ => None,
        }
    }

    pub(crate) fn as_u32(&self) -> Option<u32> {
        let n = self.as_f64()?;
        if n.is_finite() && n.fract() == 0.0 && (0.0..=u32::MAX as f64).contains(&n) {
            Some(n as u32)
        } else {
            None
        }
    }
}

/// Parse a complete JSON document. Returns a human-readable error on failure.
pub(crate) fn parse(input: &str) -> Result<JsonValue, String> {
    let mut reader = Reader {
        chars: input.chars().collect(),
        pos: 0,
    };
    reader.skip_ws();
    let value = reader.value(0)?;
    reader.skip_ws();
    if reader.pos != reader.chars.len() {
        return Err(format!("unexpected trailing input at character {}", reader.pos));
    }
    Ok(value)
}

/// Serialize deterministically: object keys are emitted in sorted order.
pub(crate) fn stringify(value: &JsonValue) -> String {
    let mut out = String::new();
    write_value(&mut out, value);
    out
}

struct Reader {
    chars: Vec<char>,
    pos: usize,
}

impl Reader {
    fn peek(&self) -> Option<char> {
        self.chars.get(self.pos).copied()
    }

    fn next(&mut self) -> Option<char> {
        let c = self.peek()?;
        self.pos += 1;
        Some(c)
    }

    fn skip_ws(&mut self) {
        while matches!(self.peek(), Some(' ' | '\t' | '\n' | '\r')) {
            self.pos += 1;
        }
    }

    fn expect(&mut self, expected: char) -> Result<(), String> {
        if self.next() == Some(expected) {
            Ok(())
        } else {
            Err(format!("expected '{}' at character {}", expected, self.pos.saturating_sub(1)))
        }
    }

    fn value(&mut self, depth: usize) -> Result<JsonValue, String> {
        if depth > MAX_DEPTH {
            return Err(format!("JSON nesting exceeds {} levels", MAX_DEPTH));
        }
        self.skip_ws();
        match self.peek() {
            Some('{') => self.object(depth + 1),
            Some('[') => self.array(depth + 1),
            Some('"') => self.string().map(JsonValue::String),
            Some('t') => {
                self.keyword("true")?;
                Ok(JsonValue::Bool(true))
            }
            Some('f') => {
                self.keyword("false")?;
                Ok(JsonValue::Bool(false))
            }
            Some('n') => {
                self.keyword("null")?;
                Ok(JsonValue::Null)
            }
            Some('-') | Some('0'..='9') => self.number(),
            Some(c) => Err(format!("unexpected character '{}' at character {}", c, self.pos)),
            None => Err("unexpected end of JSON input".to_string()),
        }
    }

    fn keyword(&mut self, word: &str) -> Result<(), String> {
        for expected in word.chars() {
            if self.next() != Some(expected) {
                return Err(format!("invalid keyword at character {}", self.pos.saturating_sub(1)));
            }
        }
        Ok(())
    }

    fn object(&mut self, depth: usize) -> Result<JsonValue, String> {
        self.expect('{')?;
        let mut map = BTreeMap::new();
        self.skip_ws();
        if self.peek() == Some('}') {
            self.pos += 1;
            return Ok(JsonValue::Object(map));
        }
        loop {
            self.skip_ws();
            if self.peek() != Some('"') {
                return Err(format!("expected object key at character {}", self.pos));
            }
            let key = self.string()?;
            self.skip_ws();
            self.expect(':')?;
            let value = self.value(depth)?;
            map.insert(key, value); // duplicate keys: last one wins
            self.skip_ws();
            match self.next() {
                Some(',') => continue,
                Some('}') => break,
                _ => return Err(format!("expected ',' or '}}' at character {}", self.pos.saturating_sub(1))),
            }
        }
        Ok(JsonValue::Object(map))
    }

    fn array(&mut self, depth: usize) -> Result<JsonValue, String> {
        self.expect('[')?;
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(']') {
            self.pos += 1;
            return Ok(JsonValue::Array(items));
        }
        loop {
            items.push(self.value(depth)?);
            self.skip_ws();
            match self.next() {
                Some(',') => continue,
                Some(']') => break,
                _ => return Err(format!("expected ',' or ']' at character {}", self.pos.saturating_sub(1))),
            }
        }
        Ok(JsonValue::Array(items))
    }

    fn string(&mut self) -> Result<String, String> {
        self.expect('"')?;
        let mut out = String::new();
        loop {
            let c = self.next().ok_or_else(|| "unterminated JSON string".to_string())?;
            match c {
                '"' => return Ok(out),
                '\\' => {
                    let escaped = self.next().ok_or_else(|| "unterminated JSON escape".to_string())?;
                    match escaped {
                        '"' => out.push('"'),
                        '\\' => out.push('\\'),
                        '/' => out.push('/'),
                        'b' => out.push('\u{0008}'),
                        'f' => out.push('\u{000c}'),
                        'n' => out.push('\n'),
                        'r' => out.push('\r'),
                        't' => out.push('\t'),
                        'u' => {
                            let first = self.hex4()?;
                            let code = if (0xD800..=0xDBFF).contains(&first) {
                                if self.next() != Some('\\') || self.next() != Some('u') {
                                    return Err("missing low surrogate".to_string());
                                }
                                let second = self.hex4()?;
                                if !(0xDC00..=0xDFFF).contains(&second) {
                                    return Err("invalid low surrogate".to_string());
                                }
                                0x10000 + ((first - 0xD800) << 10) + (second - 0xDC00)
                            } else if (0xDC00..=0xDFFF).contains(&first) {
                                return Err("unexpected low surrogate".to_string());
                            } else {
                                first
                            };
                            out.push(char::from_u32(code).ok_or_else(|| "invalid code point".to_string())?);
                        }
                        other => return Err(format!("invalid escape '\\{}'", other)),
                    }
                }
                c if (c as u32) < 0x20 => {
                    return Err("unescaped control character in string".to_string());
                }
                c => out.push(c),
            }
        }
    }

    fn hex4(&mut self) -> Result<u32, String> {
        let mut value = 0u32;
        for _ in 0..4 {
            let c = self.next().ok_or_else(|| "incomplete \\u escape".to_string())?;
            let digit = c.to_digit(16).ok_or_else(|| "invalid hex digit in \\u escape".to_string())?;
            value = value * 16 + digit;
        }
        Ok(value)
    }

    fn number(&mut self) -> Result<JsonValue, String> {
        let start = self.pos;
        if self.peek() == Some('-') {
            self.pos += 1;
        }
        match self.peek() {
            Some('0') => self.pos += 1,
            Some('1'..='9') => {
                while matches!(self.peek(), Some('0'..='9')) {
                    self.pos += 1;
                }
            }
            _ => return Err(format!("invalid number at character {}", start)),
        }
        if self.peek() == Some('.') {
            self.pos += 1;
            if !matches!(self.peek(), Some('0'..='9')) {
                return Err("expected digit after decimal point".to_string());
            }
            while matches!(self.peek(), Some('0'..='9')) {
                self.pos += 1;
            }
        }
        if matches!(self.peek(), Some('e' | 'E')) {
            self.pos += 1;
            if matches!(self.peek(), Some('+' | '-')) {
                self.pos += 1;
            }
            if !matches!(self.peek(), Some('0'..='9')) {
                return Err("expected digit in exponent".to_string());
            }
            while matches!(self.peek(), Some('0'..='9')) {
                self.pos += 1;
            }
        }
        let text: String = self.chars[start..self.pos].iter().collect();
        let n: f64 = text.parse().map_err(|_| "invalid number".to_string())?;
        if !n.is_finite() {
            return Err("number outside finite f64 range".to_string());
        }
        Ok(JsonValue::Number(n))
    }
}

fn write_value(out: &mut String, value: &JsonValue) {
    match value {
        JsonValue::Null => out.push_str("null"),
        JsonValue::Bool(b) => out.push_str(if *b { "true" } else { "false" }),
        JsonValue::Number(n) => out.push_str(&format_number(*n)),
        JsonValue::String(s) => write_string(out, s),
        JsonValue::Array(items) => {
            out.push('[');
            for (i, item) in items.iter().enumerate() {
                if i != 0 {
                    out.push(',');
                }
                write_value(out, item);
            }
            out.push(']');
        }
        JsonValue::Object(map) => {
            out.push('{');
            for (i, (key, value)) in map.iter().enumerate() {
                if i != 0 {
                    out.push(',');
                }
                write_string(out, key);
                out.push(':');
                write_value(out, value);
            }
            out.push('}');
        }
    }
}

fn format_number(n: f64) -> String {
    if n == 0.0 {
        return "0".to_string();
    }
    if n.fract() == 0.0 {
        if n >= i64::MIN as f64 && n <= i64::MAX as f64 {
            return format!("{}", n as i64);
        }
        return format!("{:.0}", n);
    }
    format!("{}", n)
}

fn write_string(out: &mut String, s: &str) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            '\u{0008}' => out.push_str("\\b"),
            '\u{000c}' => out.push_str("\\f"),
            c if (c as u32) < 0x20 => {
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn parses_and_round_trips_nested_values() {
        let text = r#"{"b":[true,false,null,1.5],"a":{"x":"line\n\"quote\""}}"#;
        let value = parse(text).expect("valid JSON");
        let again = parse(&stringify(&value)).expect("serialized JSON is valid");
        assert_eq!(value, again);
    }

    #[test]
    fn rejects_trailing_garbage_and_bad_escapes() {
        assert!(parse("{} x").is_err());
        assert!(parse("{\"a\":}").is_err());
        assert!(parse(r#""\q""#).is_err());
        assert!(parse("1e999").is_err());
    }

    #[test]
    fn object_keys_are_sorted_deterministically() {
        let mut value = JsonValue::object();
        value.insert("z", JsonValue::Bool(true));
        value.insert("a", JsonValue::Number(1.0));
        assert_eq!(stringify(&value), "{\"a\":1,\"z\":true}");
    }
}
