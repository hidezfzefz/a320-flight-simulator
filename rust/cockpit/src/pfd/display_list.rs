//! Backend-neutral display list shared by the PFD, ND and ECAM renderers.
//!
//! Ownership note: this file lives under `pfd/` because that is an owned path
//! of the cockpit-display role, but the types below are deliberately display
//! agnostic and are re-used by `crate::nd` and `crate::ecam`.
//!
//! Coordinate convention: a normalised view `[0, 1] x [0, 1]`, origin at the
//! top-left, y increasing downwards. A backend (ASCII, software rasteriser,
//! wgpu, web canvas, ...) maps that rectangle onto its own viewport.
//!
//! Every numeric/string/flag value in a [`DisplayValue`] is copied from an
//! [`instruments::InstrumentData`] snapshot produced by
//! `instruments::compute_instruments(&AircraftState)`. Geometry constants in
//! the renderers are presentation layout only; no displayed measurement is a
//! literal constant. Each value records the state fields it came from and a
//! [`Truth`] label so a renderer or a test can tell real readings from the
//! fallbacks that the instruments layer had to apply.

use instruments::InstrumentData;

/// Which electronic display produced a list.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Screen {
    Pfd,
    Nd,
    Ecam,
}

impl Screen {
    pub fn as_str(self) -> &'static str {
        match self {
            Self::Pfd => "PFD",
            Self::Nd => "ND",
            Self::Ecam => "ECAM",
        }
    }
}

/// Semantic colour role. A backend maps these onto its own palette; no RGB or
/// device-specific colour type is embedded in the display list.
#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum Color {
    Primary,
    Secondary,
    Accent,
    Warning,
    Caution,
    Advisory,
}

#[derive(Copy, Clone, Debug, PartialEq, Eq)]
pub enum TextAlign {
    Start,
    Center,
    End,
}

/// Placement and styling of a text item, in normalised view coordinates.
#[derive(Copy, Clone, Debug, PartialEq)]
pub struct TextLayout {
    pub x: f64,
    pub y: f64,
    pub size: f64,
    pub align: TextAlign,
    pub color: Color,
}

/// A drawable primitive. All coordinates are normalised `[0, 1]` view space;
/// angles are degrees measured clockwise from screen-up.
#[derive(Clone, Debug, PartialEq)]
pub enum Shape {
    Line {
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        color: Color,
        width: f64,
    },
    Rect {
        x: f64,
        y: f64,
        w: f64,
        h: f64,
        color: Color,
        filled: bool,
        width: f64,
    },
    Circle {
        cx: f64,
        cy: f64,
        r: f64,
        color: Color,
        filled: bool,
        width: f64,
    },
    Polyline {
        points: Vec<(f64, f64)>,
        color: Color,
        width: f64,
    },
    Arc {
        cx: f64,
        cy: f64,
        r: f64,
        start_deg: f64,
        end_deg: f64,
        color: Color,
        width: f64,
    },
}

/// A string to draw. `value_id` links the text back to a [`DisplayValue`];
/// `None` means a static scale mark or panel annotation.
#[derive(Clone, Debug, PartialEq)]
pub struct TextItem {
    pub text: String,
    pub layout: TextLayout,
    pub value_id: Option<String>,
}

#[derive(Clone, Debug, PartialEq)]
pub enum DisplayItem {
    Shape(Shape),
    Text(TextItem),
}

/// Provenance of one displayed value.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum Truth {
    /// The primary state field was valid; instruments used it directly.
    Real,
    /// Instruments could not use the primary field and substituted another
    /// state field or a clamped value. The note is copied verbatim so a
    /// renderer can mark the reading as degraded instead of hiding it.
    Fallback { reason: String },
}

impl Truth {
    pub fn is_fallback(&self) -> bool {
        matches!(self, Self::Fallback { .. })
    }
}

/// One displayed reading, with stable id and full provenance.
#[derive(Clone, Debug, PartialEq)]
pub struct DisplayValue {
    /// Stable machine-readable id, e.g. `pfd.ias` or `ecam.n1_1`. Alert rows
    /// use ids derived from the alert id, so this is an owned string.
    pub id: String,
    /// Short human label used by the ASCII fallback and renderer legends.
    pub label: &'static str,
    /// The exact string drawn in the display list.
    pub text: String,
    pub unit: &'static str,
    /// Underlying number, when the reading is numeric. Booleans and strings
    /// expose `None` and are compared through `text`.
    pub numeric: Option<f64>,
    /// Named `AircraftState` field(s) this reading is derived from, via
    /// `instruments::compute_instruments`.
    pub sources: &'static [&'static str],
    pub truth: Truth,
    /// Documented modelling/display approximation (not a missing value).
    pub approximation: Option<&'static str>,
}

/// A complete, drawable description of one display for one state snapshot.
#[derive(Clone, Debug, PartialEq)]
pub struct DisplayList {
    pub screen: Screen,
    pub items: Vec<DisplayItem>,
    pub values: Vec<DisplayValue>,
    /// Caveats emitted by the instruments layer, carried through verbatim.
    pub notes: Vec<String>,
}

impl DisplayList {
    pub fn value(&self, id: &str) -> Option<&DisplayValue> {
        self.values.iter().find(|v| v.id == id)
    }

    pub fn real_values(&self) -> Vec<&DisplayValue> {
        self.values
            .iter()
            .filter(|v| !v.truth.is_fallback())
            .collect()
    }

    pub fn fallback_values(&self) -> Vec<&DisplayValue> {
        self.values
            .iter()
            .filter(|v| v.truth.is_fallback())
            .collect()
    }

    /// Text fallback used by the CLI and by tests. Every registered value is
    /// printed with its provenance, so a test can verify that what the
    /// renderer would draw is exactly what the instruments computed.
    pub fn ascii(&self) -> String {
        let mut out = format!("=== {} display list (ASCII fallback) ===\n", self.screen.as_str());
        for v in &self.values {
            let unit = if v.unit.is_empty() {
                String::new()
            } else {
                format!(" {}", v.unit)
            };
            let truth = match &v.truth {
                Truth::Real => "real".to_string(),
                Truth::Fallback { reason } => format!("FALLBACK({})", reason),
            };
            let approx = match v.approximation {
                Some(a) => format!("  approximation={}", a),
                None => String::new(),
            };
            out.push_str(&format!(
                "{:<26} {:>14}{}  [{}]  sources={}{}\n",
                v.id,
                v.text,
                unit,
                truth,
                v.sources.join(","),
                approx
            ));
        }
        for note in &self.notes {
            out.push_str(&format!("note: {}\n", note));
        }
        out
    }
}

/// Accumulates display items and their provenance records while rendering.
#[derive(Default)]
pub struct DisplayBuilder {
    pub items: Vec<DisplayItem>,
    pub values: Vec<DisplayValue>,
}

impl DisplayBuilder {
    pub fn new() -> Self {
        Self::default()
    }

    pub fn shape(&mut self, shape: Shape) {
        self.items.push(DisplayItem::Shape(shape));
    }

    pub fn line(
        &mut self,
        x1: f64,
        y1: f64,
        x2: f64,
        y2: f64,
        color: Color,
        width: f64,
    ) {
        self.shape(Shape::Line {
            x1,
            y1,
            x2,
            y2,
            color,
            width,
        });
    }

    pub fn rect(&mut self, x: f64, y: f64, w: f64, h: f64, color: Color, filled: bool) {
        self.shape(Shape::Rect {
            x,
            y,
            w,
            h,
            color,
            filled,
            width: 0.002,
        });
    }

    pub fn circle(&mut self, cx: f64, cy: f64, r: f64, color: Color, filled: bool) {
        self.shape(Shape::Circle {
            cx,
            cy,
            r,
            color,
            filled,
            width: 0.002,
        });
    }

    pub fn polyline(&mut self, points: Vec<(f64, f64)>, color: Color, width: f64) {
        self.shape(Shape::Polyline {
            points,
            color,
            width,
        });
    }

    pub fn arc(
        &mut self,
        cx: f64,
        cy: f64,
        r: f64,
        start_deg: f64,
        end_deg: f64,
        color: Color,
        width: f64,
    ) {
        self.shape(Shape::Arc {
            cx,
            cy,
            r,
            start_deg,
            end_deg,
            color,
            width,
        });
    }

    /// Static annotation (scale mark, panel title). It is drawable but is not
    /// a measurement, so it is never registered as a [`DisplayValue`].
    pub fn annotation(&mut self, text: impl Into<String>, layout: TextLayout) {
        self.items.push(DisplayItem::Text(TextItem {
            text: text.into(),
            layout,
            value_id: None,
        }));
    }

    fn reading(
        &mut self,
        id: &str,
        label: &'static str,
        text: String,
        unit: &'static str,
        numeric: Option<f64>,
        layout: TextLayout,
        sources: &'static [&'static str],
        truth: Truth,
        approximation: Option<&'static str>,
    ) {
        self.values.push(DisplayValue {
            id: id.to_string(),
            label,
            text: text.clone(),
            unit,
            numeric,
            sources,
            truth,
            approximation,
        });
        self.items.push(DisplayItem::Text(TextItem {
            text,
            layout,
            value_id: Some(id.to_string()),
        }));
    }

    /// Registers and draws a floating-point reading.
    #[allow(clippy::too_many_arguments)]
    pub fn number(
        &mut self,
        id: &str,
        label: &'static str,
        value: f64,
        unit: &'static str,
        digits: usize,
        layout: TextLayout,
        sources: &'static [&'static str],
        truth: Truth,
        approximation: Option<&'static str>,
    ) {
        self.reading(
            id,
            label,
            format!("{:.*}", digits, value),
            unit,
            Some(value),
            layout,
            sources,
            truth,
            approximation,
        );
    }

    /// Registers and draws an integer reading.
    #[allow(clippy::too_many_arguments)]
    pub fn integer(
        &mut self,
        id: &str,
        label: &'static str,
        value: f64,
        unit: &'static str,
        layout: TextLayout,
        sources: &'static [&'static str],
        truth: Truth,
        approximation: Option<&'static str>,
    ) {
        self.reading(
            id,
            label,
            format!("{:.0}", value),
            unit,
            Some(value),
            layout,
            sources,
            truth,
            approximation,
        );
    }

    /// Registers and draws an ON/OFF reading.
    #[allow(clippy::too_many_arguments)]
    pub fn flag(
        &mut self,
        id: &str,
        label: &'static str,
        value: bool,
        layout: TextLayout,
        sources: &'static [&'static str],
        truth: Truth,
        approximation: Option<&'static str>,
    ) {
        self.reading(
            id,
            label,
            if value { "ON".to_string() } else { "OFF".to_string() },
            "",
            None,
            layout,
            sources,
            truth,
            approximation,
        );
    }

    /// Registers and draws a textual reading (mode annunciator, waypoint,
    /// alert message). The text itself is produced by the instruments layer.
    #[allow(clippy::too_many_arguments)]
    pub fn text(
        &mut self,
        id: &str,
        label: &'static str,
        value: String,
        layout: TextLayout,
        sources: &'static [&'static str],
        truth: Truth,
        approximation: Option<&'static str>,
    ) {
        self.reading(
            id,
            label,
            value,
            "",
            None,
            layout,
            sources,
            truth,
            approximation,
        );
    }

    pub fn finish(self, screen: Screen, notes: Vec<String>) -> DisplayList {
        DisplayList {
            screen,
            items: self.items,
            values: self.values,
            notes,
        }
    }
}

/// Returns a fallback label when instruments recorded the given note fragment.
/// The note is copied verbatim so no fallback reason is invented here.
pub fn truth_from_notes(data: &InstrumentData, needle: &str) -> Truth {
    match data.notes.iter().find(|note| note.contains(needle)) {
        Some(note) => Truth::Fallback {
            reason: note.clone(),
        },
        None => Truth::Real,
    }
}

/// Layout helper: text at a point, left-aligned, normal size.
pub fn label_layout(x: f64, y: f64, color: Color) -> TextLayout {
    TextLayout {
        x,
        y,
        size: 0.026,
        align: TextAlign::Start,
        color,
    }
}

/// Layout helper: a larger reading, right-aligned (for tapes and gauges).
pub fn reading_layout(x: f64, y: f64, color: Color) -> TextLayout {
    TextLayout {
        x,
        y,
        size: 0.036,
        align: TextAlign::End,
        color,
    }
}
