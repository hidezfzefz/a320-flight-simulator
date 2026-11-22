//! Versioned flight save/load using a tiny, dependency-free JSON reader/writer.
//!
//! ## Why floats are strings
//!
//! JSON numbers do not guarantee a bit-exact round trip through every parser,
//! and a hand-written float parser would be both large and error-prone. Every
//! `f64` in this format is therefore stored as a **16-character lowercase hex
//! string of its IEEE-754 bit pattern** (`f64::to_bits()`), e.g.
//! `"3ff0000000000000"` for `1.0`. Decoding uses `f64::from_bits()`, so
//! `-0.0`, subnormals, infinities and NaN payloads are preserved exactly.
//! Integers and booleans use ordinary JSON values.
//!
//! The schema is versioned: [`SCHEMA_VERSION`] is currently 1. Unknown future
//! versions are rejected with `SimError::InvalidConfiguration` rather than
//! silently misread.

use sim_types::state::{
    A320PhysicsState, AircraftState, ApState, ElectricalState, EngineSummary, FuelSummary,
    GearSummary, HydraulicSummary, NavState, WeatherState,
};
use sim_types::SimError;

/// Current save-file schema version.
pub const SCHEMA_VERSION: u32 = 1;

// ---------------------------------------------------------------- JSON value

#[derive(Clone, Debug, PartialEq)]
enum Json {
    Null,
    Bool(bool),
    Number(String),
    String(String),
    Array(Vec<Json>),
    Object(Vec<(String, Json)>),
}

type Obj = Vec<(String, Json)>;

fn jobj(fields: Vec<(&str, Json)>) -> Json {
    Json::Object(
        fields
            .into_iter()
            .map(|(k, v)| (k.to_string(), v))
            .collect(),
    )
}

fn jf(v: f64) -> Json {
    Json::String(format!("{:016x}", v.to_bits()))
}

fn jfs<const N: usize>(v: [f64; N]) -> Json {
    Json::Array(v.iter().map(|&x| jf(x)).collect())
}

fn ji(v: i32) -> Json {
    Json::Number(v.to_string())
}

fn jis<const N: usize>(v: [i32; N]) -> Json {
    Json::Array(v.iter().map(|&x| ji(x)).collect())
}

fn ju(v: u64) -> Json {
    Json::Number(v.to_string())
}

fn ju8(v: u8) -> Json {
    Json::Number(v.to_string())
}

fn jb(v: bool) -> Json {
    Json::Bool(v)
}

fn jbs<const N: usize>(v: [bool; N]) -> Json {
    Json::Array(v.iter().map(|&x| jb(x)).collect())
}

fn write_json(j: &Json, out: &mut String) {
    match j {
        Json::Null => out.push_str("null"),
        Json::Bool(v) => out.push_str(if *v { "true" } else { "false" }),
        Json::Number(s) => out.push_str(s),
        Json::String(s) => write_json_string(s, out),
        Json::Array(items) => {
            out.push('[');
            for (i, item) in items.iter().enumerate() {
                if i != 0 {
                    out.push(',');
                }
                write_json(item, out);
            }
            out.push(']');
        }
        Json::Object(fields) => {
            out.push('{');
            for (i, (key, value)) in fields.iter().enumerate() {
                if i != 0 {
                    out.push(',');
                }
                write_json_string(key, out);
                out.push(':');
                write_json(value, out);
            }
            out.push('}');
        }
    }
}

fn write_json_string(s: &str, out: &mut String) {
    out.push('"');
    for c in s.chars() {
        match c {
            '"' => out.push_str("\\\""),
            '\\' => out.push_str("\\\\"),
            '\u{08}' => out.push_str("\\b"),
            '\u{0c}' => out.push_str("\\f"),
            '\n' => out.push_str("\\n"),
            '\r' => out.push_str("\\r"),
            '\t' => out.push_str("\\t"),
            c if (c as u32) < 0x20 => {
                use std::fmt::Write;
                let _ = write!(out, "\\u{:04x}", c as u32);
            }
            c => out.push(c),
        }
    }
    out.push('"');
}

// --------------------------------------------------------------- JSON parser

struct Parser<'a> {
    bytes: &'a [u8],
    pos: usize,
}

impl<'a> Parser<'a> {
    fn new(s: &'a str) -> Self {
        Parser {
            bytes: s.as_bytes(),
            pos: 0,
        }
    }

    fn err(&self, msg: &str) -> SimError {
        SimError::InvalidConfiguration(format!("invalid flight JSON at byte {}: {}", self.pos, msg))
    }

    fn skip_ws(&mut self) {
        while self.pos < self.bytes.len()
            && matches!(self.bytes[self.pos], b' ' | b'\t' | b'\n' | b'\r')
        {
            self.pos += 1;
        }
    }

    fn peek(&self) -> Option<u8> {
        self.bytes.get(self.pos).copied()
    }

    fn expect(&mut self, expected: u8) -> Result<(), SimError> {
        self.skip_ws();
        if self.peek() == Some(expected) {
            self.pos += 1;
            Ok(())
        } else {
            Err(self.err(&format!("expected '{}'", expected as char)))
        }
    }

    fn parse(mut self) -> Result<Json, SimError> {
        self.skip_ws();
        let value = self.parse_value()?;
        self.skip_ws();
        if self.pos != self.bytes.len() {
            return Err(self.err("trailing data after top-level value"));
        }
        Ok(value)
    }

    fn parse_value(&mut self) -> Result<Json, SimError> {
        self.skip_ws();
        match self.peek() {
            Some(b'{') => self.parse_object(),
            Some(b'[') => self.parse_array(),
            Some(b'"') => Ok(Json::String(self.parse_string()?)),
            Some(b't') => {
                self.parse_literal(b"true")?;
                Ok(Json::Bool(true))
            }
            Some(b'f') => {
                self.parse_literal(b"false")?;
                Ok(Json::Bool(false))
            }
            Some(b'n') => {
                self.parse_literal(b"null")?;
                Ok(Json::Null)
            }
            Some(b'-' | b'0'..=b'9') => self.parse_number(),
            _ => Err(self.err("unexpected token")),
        }
    }

    fn parse_literal(&mut self, lit: &[u8]) -> Result<(), SimError> {
        if self.bytes[self.pos..].starts_with(lit) {
            self.pos += lit.len();
            Ok(())
        } else {
            Err(self.err("invalid literal"))
        }
    }

    fn parse_number(&mut self) -> Result<Json, SimError> {
        let start = self.pos;
        if self.peek() == Some(b'-') {
            self.pos += 1;
        }
        match self.peek() {
            Some(b'0') => self.pos += 1,
            Some(b'1'..=b'9') => {
                while matches!(self.peek(), Some(b'0'..=b'9')) {
                    self.pos += 1;
                }
            }
            _ => return Err(self.err("invalid number")),
        }
        if self.peek() == Some(b'.') {
            self.pos += 1;
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err(self.err("invalid fraction"));
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        if matches!(self.peek(), Some(b'e' | b'E')) {
            self.pos += 1;
            if matches!(self.peek(), Some(b'+' | b'-')) {
                self.pos += 1;
            }
            if !matches!(self.peek(), Some(b'0'..=b'9')) {
                return Err(self.err("invalid exponent"));
            }
            while matches!(self.peek(), Some(b'0'..=b'9')) {
                self.pos += 1;
            }
        }
        let raw = std::str::from_utf8(&self.bytes[start..self.pos]).map_err(|_| self.err("invalid number"))?;
        Ok(Json::Number(raw.to_string()))
    }

    fn parse_string(&mut self) -> Result<String, SimError> {
        self.expect(b'"')?;
        let mut out: Vec<u8> = Vec::new();
        loop {
            let b = match self.peek() {
                Some(b) => b,
                None => return Err(self.err("unterminated string")),
            };
            self.pos += 1;
            match b {
                b'"' => {
                    return String::from_utf8(out).map_err(|_| self.err("invalid UTF-8 in string"));
                }
                b'\\' => {
                    let e = match self.peek() {
                        Some(e) => e,
                        None => return Err(self.err("unterminated escape")),
                    };
                    self.pos += 1;
                    match e {
                        b'"' => out.push(b'"'),
                        b'\\' => out.push(b'\\'),
                        b'/' => out.push(b'/'),
                        b'b' => out.push(0x08),
                        b'f' => out.push(0x0c),
                        b'n' => out.push(b'\n'),
                        b'r' => out.push(b'\r'),
                        b't' => out.push(b'\t'),
                        b'u' => {
                            let first = self.parse_hex4()?;
                            let scalar = if (0xd800..=0xdbff).contains(&first) {
                                // High surrogate: require a following \uXXXX low surrogate.
                                if self.peek() != Some(b'\\')
                                    || self.bytes.get(self.pos + 1) != Some(&b'u')
                                {
                                    return Err(self.err("missing low surrogate"));
                                }
                                self.pos += 2;
                                let second = self.parse_hex4()?;
                                if !(0xdc00..=0xdfff).contains(&second) {
                                    return Err(self.err("invalid low surrogate"));
                                }
                                0x10000
                                    + ((u32::from(first) - 0xd800) << 10)
                                    + (u32::from(second) - 0xdc00)
                            } else {
                                u32::from(first)
                            };
                            let c = char::from_u32(scalar).ok_or_else(|| self.err("invalid codepoint"))?;
                            let mut buf = [0u8; 4];
                            out.extend_from_slice(c.encode_utf8(&mut buf).as_bytes());
                        }
                        _ => return Err(self.err("invalid escape")),
                    }
                }
                0x00..=0x1f => return Err(self.err("unescaped control character")),
                _ => out.push(b),
            }
        }
    }

    fn parse_hex4(&mut self) -> Result<u16, SimError> {
        if self.pos + 4 > self.bytes.len() {
            return Err(self.err("truncated unicode escape"));
        }
        let mut value = 0u16;
        for _ in 0..4 {
            let b = self.bytes[self.pos];
            self.pos += 1;
            let digit = match b {
                b'0'..=b'9' => b - b'0',
                b'a'..=b'f' => b - b'a' + 10,
                b'A'..=b'F' => b - b'A' + 10,
                _ => return Err(self.err("invalid unicode escape")),
            };
            value = value * 16 + u16::from(digit);
        }
        Ok(value)
    }

    fn parse_array(&mut self) -> Result<Json, SimError> {
        self.expect(b'[')?;
        let mut items = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b']') {
            self.pos += 1;
            return Ok(Json::Array(items));
        }
        loop {
            items.push(self.parse_value()?);
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b']') => {
                    self.pos += 1;
                    return Ok(Json::Array(items));
                }
                _ => return Err(self.err("expected ',' or ']'")),
            }
        }
    }

    fn parse_object(&mut self) -> Result<Json, SimError> {
        self.expect(b'{')?;
        let mut fields = Vec::new();
        self.skip_ws();
        if self.peek() == Some(b'}') {
            self.pos += 1;
            return Ok(Json::Object(fields));
        }
        loop {
            self.skip_ws();
            let key = self.parse_string()?;
            self.expect(b':')?;
            let value = self.parse_value()?;
            fields.push((key, value));
            self.skip_ws();
            match self.peek() {
                Some(b',') => {
                    self.pos += 1;
                }
                Some(b'}') => {
                    self.pos += 1;
                    return Ok(Json::Object(fields));
                }
                _ => return Err(self.err("expected ',' or '}'")),
            }
        }
    }
}

// ----------------------------------------------------------- typed accessors

fn as_obj<'a>(j: &'a Json, path: &str) -> Result<&'a Obj, SimError> {
    match j {
        Json::Object(o) => Ok(o),
        _ => Err(SimError::InvalidConfiguration(format!(
            "{}: expected object",
            path
        ))),
    }
}

fn field<'a>(o: &'a Obj, key: &str, path: &str) -> Result<&'a Json, SimError> {
    o.iter()
        .find(|(k, _)| k == key)
        .map(|(_, v)| v)
        .ok_or_else(|| {
            SimError::InvalidConfiguration(format!("{}: missing field '{}'", path, key))
        })
}

fn fld_obj<'a>(o: &'a Obj, key: &str, path: &str) -> Result<&'a Obj, SimError> {
    let child = format!("{}.{}", path, key);
    as_obj(field(o, key, path)?, &child)
}

fn as_str<'a>(j: &'a Json, path: &str) -> Result<&'a str, SimError> {
    match j {
        Json::String(s) => Ok(s),
        _ => Err(SimError::InvalidConfiguration(format!(
            "{}: expected string",
            path
        ))),
    }
}

fn as_bool(j: &Json, path: &str) -> Result<bool, SimError> {
    match j {
        Json::Bool(v) => Ok(*v),
        _ => Err(SimError::InvalidConfiguration(format!(
            "{}: expected boolean",
            path
        ))),
    }
}

fn as_number<'a>(j: &'a Json, path: &str) -> Result<&'a str, SimError> {
    match j {
        Json::Number(s) => Ok(s),
        _ => Err(SimError::InvalidConfiguration(format!(
            "{}: expected number",
            path
        ))),
    }
}

fn as_array<'a>(j: &'a Json, path: &str) -> Result<&'a Vec<Json>, SimError> {
    match j {
        Json::Array(a) => Ok(a),
        _ => Err(SimError::InvalidConfiguration(format!(
            "{}: expected array",
            path
        ))),
    }
}

fn get_f64(o: &Obj, key: &str, path: &str) -> Result<f64, SimError> {
    let p = format!("{}.{}", path, key);
    let s = as_str(field(o, key, path)?, &p)?;
    let bits = u64::from_str_radix(s, 16)
        .map_err(|_| SimError::InvalidConfiguration(format!("{}: invalid f64 bits '{}'", p, s)))?;
    Ok(f64::from_bits(bits))
}

fn get_i32(o: &Obj, key: &str, path: &str) -> Result<i32, SimError> {
    let p = format!("{}.{}", path, key);
    as_number(field(o, key, path)?, &p)?
        .parse::<i32>()
        .map_err(|_| SimError::InvalidConfiguration(format!("{}: invalid i32", p)))
}

fn get_u64(o: &Obj, key: &str, path: &str) -> Result<u64, SimError> {
    let p = format!("{}.{}", path, key);
    as_number(field(o, key, path)?, &p)?
        .parse::<u64>()
        .map_err(|_| SimError::InvalidConfiguration(format!("{}: invalid u64", p)))
}

fn get_u8(o: &Obj, key: &str, path: &str) -> Result<u8, SimError> {
    let p = format!("{}.{}", path, key);
    as_number(field(o, key, path)?, &p)?
        .parse::<u8>()
        .map_err(|_| SimError::InvalidConfiguration(format!("{}: invalid u8", p)))
}

fn get_bool(o: &Obj, key: &str, path: &str) -> Result<bool, SimError> {
    let p = format!("{}.{}", path, key);
    as_bool(field(o, key, path)?, &p)
}

fn get_arr<'a>(o: &'a Obj, key: &str, path: &str) -> Result<&'a Vec<Json>, SimError> {
    let p = format!("{}.{}", path, key);
    as_array(field(o, key, path)?, &p)
}

fn get_f64s<const N: usize>(o: &Obj, key: &str, path: &str) -> Result<[f64; N], SimError> {
    let p = format!("{}.{}", path, key);
    let arr = get_arr(o, key, path)?;
    if arr.len() != N {
        return Err(SimError::InvalidConfiguration(format!(
            "{}: expected {} elements, got {}",
            p,
            N,
            arr.len()
        )));
    }
    let mut out = [0.0f64; N];
    for (i, item) in arr.iter().enumerate() {
        let s = as_str(item, &p)?;
        let bits = u64::from_str_radix(s, 16).map_err(|_| {
            SimError::InvalidConfiguration(format!("{}[{}]: invalid f64 bits", p, i))
        })?;
        out[i] = f64::from_bits(bits);
    }
    Ok(out)
}

fn get_i32s<const N: usize>(o: &Obj, key: &str, path: &str) -> Result<[i32; N], SimError> {
    let p = format!("{}.{}", path, key);
    let arr = get_arr(o, key, path)?;
    if arr.len() != N {
        return Err(SimError::InvalidConfiguration(format!(
            "{}: expected {} elements, got {}",
            p,
            N,
            arr.len()
        )));
    }
    let mut out = [0i32; N];
    for (i, item) in arr.iter().enumerate() {
        out[i] = as_number(item, &p)?
            .parse::<i32>()
            .map_err(|_| SimError::InvalidConfiguration(format!("{}[{}]: invalid i32", p, i)))?;
    }
    Ok(out)
}

fn get_u8s<const N: usize>(o: &Obj, key: &str, path: &str) -> Result<[u8; N], SimError> {
    let p = format!("{}.{}", path, key);
    let arr = get_arr(o, key, path)?;
    if arr.len() != N {
        return Err(SimError::InvalidConfiguration(format!(
            "{}: expected {} elements, got {}",
            p,
            N,
            arr.len()
        )));
    }
    let mut out = [0u8; N];
    for (i, item) in arr.iter().enumerate() {
        out[i] = as_number(item, &p)?
            .parse::<u8>()
            .map_err(|_| SimError::InvalidConfiguration(format!("{}[{}]: invalid u8", p, i)))?;
    }
    Ok(out)
}

fn get_bools<const N: usize>(o: &Obj, key: &str, path: &str) -> Result<[bool; N], SimError> {
    let p = format!("{}.{}", path, key);
    let arr = get_arr(o, key, path)?;
    if arr.len() != N {
        return Err(SimError::InvalidConfiguration(format!(
            "{}: expected {} elements, got {}",
            p,
            N,
            arr.len()
        )));
    }
    let mut out = [false; N];
    for (i, item) in arr.iter().enumerate() {
        out[i] = as_bool(item, &p)?;
    }
    Ok(out)
}

// ----------------------------------------------------------- state shipping

fn physics_to_json(p: &A320PhysicsState) -> Json {
    jobj(vec![
        ("position_ned", jfs(p.position_ned)),
        ("velocity_ned", jfs(p.velocity_ned)),
        ("uvw", jfs(p.uvw)),
        ("quat", jfs(p.quat)),
        ("pqr", jfs(p.pqr)),
        ("mass_kg", jf(p.mass_kg)),
        ("cg_offset", jfs(p.cg_offset)),
        ("inertia", jfs(p.inertia)),
        ("elevator_rad", jf(p.elevator_rad)),
        ("aileron_rad", jf(p.aileron_rad)),
        ("rudder_rad", jf(p.rudder_rad)),
        ("spoiler", jf(p.spoiler)),
        ("flap_rad", jf(p.flap_rad)),
        ("slat_rad", jf(p.slat_rad)),
        ("throttle", jfs(p.throttle)),
        ("gear_position", jf(p.gear_position)),
        ("brake", jfs(p.brake)),
        ("steering_rad", jf(p.steering_rad)),
        ("parking_brake", ji(p.parking_brake)),
        ("on_ground", ji(p.on_ground)),
        ("rho_kg_m3", jf(p.rho_kg_m3)),
        ("temperature_k", jf(p.temperature_k)),
        ("pressure_pa", jf(p.pressure_pa)),
        ("speed_of_sound", jf(p.speed_of_sound)),
        ("wind_ned", jfs(p.wind_ned)),
        ("turbulence_ned", jfs(p.turbulence_ned)),
        ("ground_elevation_m", jf(p.ground_elevation_m)),
        ("qbar_pa", jf(p.qbar_pa)),
        ("alpha_rad", jf(p.alpha_rad)),
        ("beta_rad", jf(p.beta_rad)),
        ("tas_m_s", jf(p.tas_m_s)),
        ("eas_m_s", jf(p.eas_m_s)),
        ("mach", jf(p.mach)),
        ("lift_n", jf(p.lift_n)),
        ("drag_n", jf(p.drag_n)),
        ("side_force_n", jf(p.side_force_n)),
        ("pitch_mom", jf(p.pitch_mom)),
        ("roll_mom", jf(p.roll_mom)),
        ("yaw_mom", jf(p.yaw_mom)),
        ("n1", jfs(p.n1)),
        ("n2", jfs(p.n2)),
        ("egt_c", jfs(p.egt_c)),
        ("fuel_flow_kg_s", jfs(p.fuel_flow_kg_s)),
        ("thrust_n", jfs(p.thrust_n)),
        ("oil_pressure_psi", jfs(p.oil_pressure_psi)),
        ("vibration", jfs(p.vibration)),
        ("engine_running", jis(p.engine_running)),
        ("accel_body", jfs(p.accel_body)),
        ("gear_compression", jfs(p.gear_compression)),
        ("wheel_speed", jfs(p.wheel_speed)),
        ("g_load", jf(p.g_load)),
        ("contact", ji(p.contact)),
    ])
}

fn physics_from_json(j: &Json, path: &str) -> Result<A320PhysicsState, SimError> {
    let o = as_obj(j, path)?;
    Ok(A320PhysicsState {
        position_ned: get_f64s(o, "position_ned", path)?,
        velocity_ned: get_f64s(o, "velocity_ned", path)?,
        uvw: get_f64s(o, "uvw", path)?,
        quat: get_f64s(o, "quat", path)?,
        pqr: get_f64s(o, "pqr", path)?,
        mass_kg: get_f64(o, "mass_kg", path)?,
        cg_offset: get_f64s(o, "cg_offset", path)?,
        inertia: get_f64s(o, "inertia", path)?,
        elevator_rad: get_f64(o, "elevator_rad", path)?,
        aileron_rad: get_f64(o, "aileron_rad", path)?,
        rudder_rad: get_f64(o, "rudder_rad", path)?,
        spoiler: get_f64(o, "spoiler", path)?,
        flap_rad: get_f64(o, "flap_rad", path)?,
        slat_rad: get_f64(o, "slat_rad", path)?,
        throttle: get_f64s(o, "throttle", path)?,
        gear_position: get_f64(o, "gear_position", path)?,
        brake: get_f64s(o, "brake", path)?,
        steering_rad: get_f64(o, "steering_rad", path)?,
        parking_brake: get_i32(o, "parking_brake", path)?,
        on_ground: get_i32(o, "on_ground", path)?,
        rho_kg_m3: get_f64(o, "rho_kg_m3", path)?,
        temperature_k: get_f64(o, "temperature_k", path)?,
        pressure_pa: get_f64(o, "pressure_pa", path)?,
        speed_of_sound: get_f64(o, "speed_of_sound", path)?,
        wind_ned: get_f64s(o, "wind_ned", path)?,
        turbulence_ned: get_f64s(o, "turbulence_ned", path)?,
        ground_elevation_m: get_f64(o, "ground_elevation_m", path)?,
        qbar_pa: get_f64(o, "qbar_pa", path)?,
        alpha_rad: get_f64(o, "alpha_rad", path)?,
        beta_rad: get_f64(o, "beta_rad", path)?,
        tas_m_s: get_f64(o, "tas_m_s", path)?,
        eas_m_s: get_f64(o, "eas_m_s", path)?,
        mach: get_f64(o, "mach", path)?,
        lift_n: get_f64(o, "lift_n", path)?,
        drag_n: get_f64(o, "drag_n", path)?,
        side_force_n: get_f64(o, "side_force_n", path)?,
        pitch_mom: get_f64(o, "pitch_mom", path)?,
        roll_mom: get_f64(o, "roll_mom", path)?,
        yaw_mom: get_f64(o, "yaw_mom", path)?,
        n1: get_f64s(o, "n1", path)?,
        n2: get_f64s(o, "n2", path)?,
        egt_c: get_f64s(o, "egt_c", path)?,
        fuel_flow_kg_s: get_f64s(o, "fuel_flow_kg_s", path)?,
        thrust_n: get_f64s(o, "thrust_n", path)?,
        oil_pressure_psi: get_f64s(o, "oil_pressure_psi", path)?,
        vibration: get_f64s(o, "vibration", path)?,
        engine_running: get_i32s(o, "engine_running", path)?,
        accel_body: get_f64s(o, "accel_body", path)?,
        gear_compression: get_f64s(o, "gear_compression", path)?,
        wheel_speed: get_f64s(o, "wheel_speed", path)?,
        g_load: get_f64(o, "g_load", path)?,
        contact: get_i32(o, "contact", path)?,
    })
}

fn engine_to_json(e: &EngineSummary) -> Json {
    jobj(vec![
        ("n1", jf(e.n1)),
        ("n2", jf(e.n2)),
        ("egt_c", jf(e.egt_c)),
        ("fuel_flow_kg_s", jf(e.fuel_flow_kg_s)),
        ("thrust_n", jf(e.thrust_n)),
        ("running", jb(e.running)),
        ("fuel_on", jb(e.fuel_on)),
        ("starter", jb(e.starter)),
        ("igniter", jb(e.igniter)),
    ])
}

fn engine_from_json(j: &Json, path: &str) -> Result<EngineSummary, SimError> {
    let o = as_obj(j, path)?;
    Ok(EngineSummary {
        n1: get_f64(o, "n1", path)?,
        n2: get_f64(o, "n2", path)?,
        egt_c: get_f64(o, "egt_c", path)?,
        fuel_flow_kg_s: get_f64(o, "fuel_flow_kg_s", path)?,
        thrust_n: get_f64(o, "thrust_n", path)?,
        running: get_bool(o, "running", path)?,
        fuel_on: get_bool(o, "fuel_on", path)?,
        starter: get_bool(o, "starter", path)?,
        igniter: get_bool(o, "igniter", path)?,
    })
}

fn state_to_json(s: &AircraftState) -> Json {
    jobj(vec![
        ("t", jf(s.t)),
        ("physics", physics_to_json(&s.physics)),
        (
            "engines",
            Json::Array(s.engines.iter().map(engine_to_json).collect()),
        ),
        (
            "electrical",
            jobj(vec![
                ("battery_v", jf(s.electrical.battery_v)),
                ("battery_soc", jf(s.electrical.battery_soc)),
                ("ac_bus_1_v", jf(s.electrical.ac_bus_1_v)),
                ("ac_bus_2_v", jf(s.electrical.ac_bus_2_v)),
                ("dc_bus_1_v", jf(s.electrical.dc_bus_1_v)),
                ("dc_bus_2_v", jf(s.electrical.dc_bus_2_v)),
                ("apu_running", jb(s.electrical.apu_running)),
                ("apu_gen_on", jb(s.electrical.apu_gen_on)),
                ("external_power", jb(s.electrical.external_power)),
                ("gen_1_on", jb(s.electrical.gen_1_on)),
                ("gen_2_on", jb(s.electrical.gen_2_on)),
            ]),
        ),
        (
            "fuel",
            jobj(vec![
                ("total_kg", jf(s.fuel.total_kg)),
                ("outer_left_kg", jf(s.fuel.outer_left_kg)),
                ("inner_left_kg", jf(s.fuel.inner_left_kg)),
                ("center_kg", jf(s.fuel.center_kg)),
                ("inner_right_kg", jf(s.fuel.inner_right_kg)),
                ("outer_right_kg", jf(s.fuel.outer_right_kg)),
                ("pumps_on", jb(s.fuel.pumps_on)),
            ]),
        ),
        (
            "hydraulic",
            jobj(vec![("pressure_pa", jfs(s.hydraulic.pressure_pa))]),
        ),
        (
            "gear",
            jobj(vec![
                ("position", jf(s.gear.position)),
                ("doors_open", jf(s.gear.doors_open)),
                ("down_and_locked", jbs(s.gear.down_and_locked)),
                ("brakes", jfs(s.gear.brakes)),
                ("parking_brake", jb(s.gear.parking_brake)),
                ("steering_rad", jf(s.gear.steering_rad)),
            ]),
        ),
        (
            "autoflight",
            jobj(vec![
                ("engaged", jb(s.autoflight.engaged)),
                ("flight_director_on", jb(s.autoflight.flight_director_on)),
                ("auto_thrust", jb(s.autoflight.auto_thrust)),
                ("selected_heading_deg", jf(s.autoflight.selected_heading_deg)),
                ("selected_altitude_ft", jf(s.autoflight.selected_altitude_ft)),
                ("selected_speed_kt", jf(s.autoflight.selected_speed_kt)),
                ("active_lateral_mode", ju8(s.autoflight.active_lateral_mode)),
                ("active_vertical_mode", ju8(s.autoflight.active_vertical_mode)),
                ("armed_lateral_mode", ju8(s.autoflight.armed_lateral_mode)),
                ("armed_vertical_mode", ju8(s.autoflight.armed_vertical_mode)),
            ]),
        ),
        (
            "nav",
            jobj(vec![
                ("latitude_deg", jf(s.nav.latitude_deg)),
                ("longitude_deg", jf(s.nav.longitude_deg)),
                ("heading_true_deg", jf(s.nav.heading_true_deg)),
                ("track_deg", jf(s.nav.track_deg)),
                ("ground_speed_kt", jf(s.nav.ground_speed_kt)),
                ("active_waypoint", {
                    let mut a = Vec::new();
                    for &v in &s.nav.active_waypoint {
                        a.push(ju8(v));
                    }
                    Json::Array(a)
                }),
                ("route_len", ju(s.nav.route_len as u64)),
            ]),
        ),
        (
            "weather",
            jobj(vec![
                ("wind_direction_deg", jf(s.weather.wind_direction_deg)),
                ("wind_speed_kt", jf(s.weather.wind_speed_kt)),
                ("visibility_m", jf(s.weather.visibility_m)),
                ("cloud_base_m", jf(s.weather.cloud_base_m)),
                ("precipitation_mm_h", jf(s.weather.precipitation_mm_h)),
                ("turbulence", jf(s.weather.turbulence)),
                ("temperature_c", jf(s.weather.temperature_c)),
                ("qnh_pa", jf(s.weather.qnh_pa)),
            ]),
        ),
        ("warnings", ju(s.warnings)),
        ("failure_active", jb(s.failure_active)),
    ])
}

fn state_from_json(j: &Json, path: &str) -> Result<AircraftState, SimError> {
    let o = as_obj(j, path)?;

    let engines_json = get_arr(o, "engines", path)?;
    if engines_json.len() != 2 {
        return Err(SimError::InvalidConfiguration(format!(
            "{}: expected 2 engines",
            path
        )));
    }
    let engines = [
        engine_from_json(&engines_json[0], &format!("{}.engines[0]", path))?,
        engine_from_json(&engines_json[1], &format!("{}.engines[1]", path))?,
    ];

    let e = fld_obj(o, "electrical", path)?;
    let ep = format!("{}.electrical", path);
    let electrical = ElectricalState {
        battery_v: get_f64(e, "battery_v", &ep)?,
        battery_soc: get_f64(e, "battery_soc", &ep)?,
        ac_bus_1_v: get_f64(e, "ac_bus_1_v", &ep)?,
        ac_bus_2_v: get_f64(e, "ac_bus_2_v", &ep)?,
        dc_bus_1_v: get_f64(e, "dc_bus_1_v", &ep)?,
        dc_bus_2_v: get_f64(e, "dc_bus_2_v", &ep)?,
        apu_running: get_bool(e, "apu_running", &ep)?,
        apu_gen_on: get_bool(e, "apu_gen_on", &ep)?,
        external_power: get_bool(e, "external_power", &ep)?,
        gen_1_on: get_bool(e, "gen_1_on", &ep)?,
        gen_2_on: get_bool(e, "gen_2_on", &ep)?,
    };

    let f = fld_obj(o, "fuel", path)?;
    let fp = format!("{}.fuel", path);
    let fuel = FuelSummary {
        total_kg: get_f64(f, "total_kg", &fp)?,
        outer_left_kg: get_f64(f, "outer_left_kg", &fp)?,
        inner_left_kg: get_f64(f, "inner_left_kg", &fp)?,
        center_kg: get_f64(f, "center_kg", &fp)?,
        inner_right_kg: get_f64(f, "inner_right_kg", &fp)?,
        outer_right_kg: get_f64(f, "outer_right_kg", &fp)?,
        pumps_on: get_bool(f, "pumps_on", &fp)?,
    };

    let h = fld_obj(o, "hydraulic", path)?;
    let hydraulic = HydraulicSummary {
        pressure_pa: get_f64s(h, "pressure_pa", &format!("{}.hydraulic", path))?,
    };

    let g = fld_obj(o, "gear", path)?;
    let gp = format!("{}.gear", path);
    let gear = GearSummary {
        position: get_f64(g, "position", &gp)?,
        doors_open: get_f64(g, "doors_open", &gp)?,
        down_and_locked: get_bools(g, "down_and_locked", &gp)?,
        brakes: get_f64s(g, "brakes", &gp)?,
        parking_brake: get_bool(g, "parking_brake", &gp)?,
        steering_rad: get_f64(g, "steering_rad", &gp)?,
    };

    let a = fld_obj(o, "autoflight", path)?;
    let ap = format!("{}.autoflight", path);
    let autoflight = ApState {
        engaged: get_bool(a, "engaged", &ap)?,
        flight_director_on: get_bool(a, "flight_director_on", &ap)?,
        auto_thrust: get_bool(a, "auto_thrust", &ap)?,
        selected_heading_deg: get_f64(a, "selected_heading_deg", &ap)?,
        selected_altitude_ft: get_f64(a, "selected_altitude_ft", &ap)?,
        selected_speed_kt: get_f64(a, "selected_speed_kt", &ap)?,
        active_lateral_mode: get_u8(a, "active_lateral_mode", &ap)?,
        active_vertical_mode: get_u8(a, "active_vertical_mode", &ap)?,
        armed_lateral_mode: get_u8(a, "armed_lateral_mode", &ap)?,
        armed_vertical_mode: get_u8(a, "armed_vertical_mode", &ap)?,
    };

    let n = fld_obj(o, "nav", path)?;
    let np = format!("{}.nav", path);
    let nav = NavState {
        latitude_deg: get_f64(n, "latitude_deg", &np)?,
        longitude_deg: get_f64(n, "longitude_deg", &np)?,
        heading_true_deg: get_f64(n, "heading_true_deg", &np)?,
        track_deg: get_f64(n, "track_deg", &np)?,
        ground_speed_kt: get_f64(n, "ground_speed_kt", &np)?,
        active_waypoint: get_u8s(n, "active_waypoint", &np)?,
        route_len: usize::try_from(get_u64(n, "route_len", &np)?).map_err(|_| {
            SimError::InvalidConfiguration(format!("{}: route_len out of range", np))
        })?,
    };

    let w = fld_obj(o, "weather", path)?;
    let wp = format!("{}.weather", path);
    let weather = WeatherState {
        wind_direction_deg: get_f64(w, "wind_direction_deg", &wp)?,
        wind_speed_kt: get_f64(w, "wind_speed_kt", &wp)?,
        visibility_m: get_f64(w, "visibility_m", &wp)?,
        cloud_base_m: get_f64(w, "cloud_base_m", &wp)?,
        precipitation_mm_h: get_f64(w, "precipitation_mm_h", &wp)?,
        turbulence: get_f64(w, "turbulence", &wp)?,
        temperature_c: get_f64(w, "temperature_c", &wp)?,
        qnh_pa: get_f64(w, "qnh_pa", &wp)?,
    };

    Ok(AircraftState {
        t: get_f64(o, "t", path)?,
        physics: physics_from_json(field(o, "physics", path)?, &format!("{}.physics", path))?,
        engines,
        electrical,
        fuel,
        hydraulic,
        gear,
        autoflight,
        nav,
        weather,
        warnings: get_u64(o, "warnings", path)?,
        failure_active: get_bool(o, "failure_active", path)?,
    })
}

/// A versioned saved flight.
#[derive(Clone, Copy, Debug)]
pub struct SavedFlight {
    pub schema_version: u32,
    pub sim_time: f64,
    pub state: AircraftState,
}

impl SavedFlight {
    pub fn new(sim_time: f64, state: AircraftState) -> Self {
        Self {
            schema_version: SCHEMA_VERSION,
            sim_time,
            state,
        }
    }

    /// Serialize to a JSON string.
    pub fn to_json(&self) -> String {
        let root = jobj(vec![
            ("schema_version", ju(u64::from(self.schema_version))),
            ("sim_time", jf(self.sim_time)),
            ("state", state_to_json(&self.state)),
        ]);
        let mut out = String::new();
        write_json(&root, &mut out);
        out
    }

    /// Parse a JSON string produced by [`Self::to_json`].
    pub fn from_json(json: &str) -> Result<Self, SimError> {
        let root = Parser::new(json).parse()?;
        let o = as_obj(&root, "root")?;
        let version = get_u64(o, "schema_version", "root")?;
        if version != u64::from(SCHEMA_VERSION) {
            return Err(SimError::InvalidConfiguration(format!(
                "unsupported flight schema version {} (expected {})",
                version, SCHEMA_VERSION
            )));
        }
        let sim_time = get_f64(o, "sim_time", "root")?;
        let state = state_from_json(field(o, "state", "root")?, "root.state")?;
        Ok(Self {
            schema_version: SCHEMA_VERSION,
            sim_time,
            state,
        })
    }
}

/// Serialize a simulation time and state to a versioned JSON string.
pub fn save_flight(sim_time: f64, state: &AircraftState) -> String {
    SavedFlight::new(sim_time, *state).to_json()
}

/// Parse a versioned JSON flight string.
pub fn load_flight(json: &str) -> Result<SavedFlight, SimError> {
    SavedFlight::from_json(json)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn tricky_state() -> AircraftState {
        let mut s = AircraftState::default();
        s.t = f64::from_bits(0x8000_0000_0000_0000); // -0.0
        s.physics = A320PhysicsState::parked();
        s.physics.position_ned = [
            f64::from_bits(0x8000_0000_0000_0000), // -0.0
            f64::from_bits(0x7ff0_0000_0000_0001), // signalling-ish NaN payload
            f64::MIN_POSITIVE,                     // subnormal-adjacent
        ];
        s.physics.velocity_ned[0] = f64::MIN_POSITIVE / 2.0; // true subnormal
        s.physics.mach = f64::INFINITY;
        s.physics.tas_m_s = f64::NEG_INFINITY;
        s.physics.n1[0] = f64::from_bits(0xfff8_0000_0000_0042); // negative NaN payload
        s.physics.engine_running = [1, -2];
        s.engines[0] = EngineSummary {
            n1: std::f64::consts::PI,
            n2: -0.0,
            egt_c: 1.0 / 3.0,
            fuel_flow_kg_s: f64::MAX,
            thrust_n: 120_000.0,
            running: true,
            fuel_on: true,
            starter: false,
            igniter: true,
        };
        s.warnings = u64::MAX;
        s.failure_active = true;
        s.nav.route_len = 7;
        s.nav.active_waypoint = [1, 2, 3, 4, 5, 6, 255, 0];
        s
    }

    #[test]
    fn save_load_round_trip_is_bit_exact() {
        let original = tricky_state();
        let json = save_flight(-0.0, &original);
        assert!(json.starts_with('{'));
        let loaded = load_flight(&json).expect("parse saved flight");

        assert_eq!(loaded.schema_version, SCHEMA_VERSION);
        assert_eq!(loaded.sim_time.to_bits(), (-0.0f64).to_bits());
        assert_eq!(loaded.state.t.to_bits(), original.t.to_bits());
        // NaN != NaN under PartialEq, so compare canonical bit hashes instead.
        assert_eq!(
            crate::replay::hash_physics_state(&loaded.state.physics),
            crate::replay::hash_physics_state(&original.physics)
        );
        assert_eq!(
            crate::replay::hash_aircraft_state(&loaded.state),
            crate::replay::hash_aircraft_state(&original)
        );
        assert_eq!(
            loaded.state.engines[0].n2.to_bits(),
            original.engines[0].n2.to_bits()
        );
        assert_eq!(loaded.state.nav, original.nav);
        assert_eq!(loaded.state.warnings, original.warnings);
        assert_eq!(loaded.state.failure_active, original.failure_active);
        assert_eq!(
            loaded.state.physics.position_ned[1].to_bits(),
            original.physics.position_ned[1].to_bits()
        );
        assert_eq!(
            loaded.state.physics.velocity_ned[0].to_bits(),
            original.physics.velocity_ned[0].to_bits()
        );
        assert_eq!(loaded.state.physics.n1[0].to_bits(), original.physics.n1[0].to_bits());
    }

    #[test]
    fn replay_hash_survives_save_load() {
        use crate::replay::hash_aircraft_state;
        let original = tricky_state();
        let json = save_flight(1.25, &original);
        let loaded = load_flight(&json).unwrap();
        assert_eq!(
            hash_aircraft_state(&original),
            hash_aircraft_state(&loaded.state)
        );
    }

    #[test]
    fn default_state_round_trip() {
        let s = AircraftState::default();
        let json = save_flight(0.0, &s);
        let loaded = load_flight(&json).unwrap();
        // Default contains only finite values/zeros, so structural equality works.
        assert_eq!(loaded.state, s);
    }

    #[test]
    fn malformed_and_unversioned_json_is_rejected() {
        assert!(load_flight("not json").is_err());
        assert!(load_flight("{\"schema_version\":999}").is_err());
        let json = save_flight(0.0, &AircraftState::default());
        let broken = json.replacen("\"schema_version\":1", "\"schema_version\":42", 1);
        assert!(load_flight(&broken).is_err());
        let truncated = &json[..json.len() / 2];
        assert!(load_flight(truncated).is_err());
    }

    #[test]
    fn json_reader_handles_escapes() {
        let parsed = Parser::new("\"a\\n\\u0041\\ud83d\\ude00\"").parse().unwrap();
        assert_eq!(parsed, Json::String("a\nA😀".to_string()));
    }
}
