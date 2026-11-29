//! Rasteriser tests: pixel-level primitives plus proof that mutating aircraft
//! state changes the pixels of each of the three cockpit screens.

use instruments::compute_instruments;

use super::font::glyph;
use super::{
    render_display, render_ecam_texture, render_nd_texture, render_pfd_texture,
    render_screen_texture, Palette, Rasterizer, RgbaTexture, DEFAULT_TEXTURE_SIZE,
    GPU_ROW_ALIGNMENT,
};
use crate::ecam::EcamView;
use crate::nd::NdView;
use crate::pfd::display_list::{
    Color, DisplayItem, DisplayList, Screen, Shape, TextAlign, TextItem, TextLayout,
};
use crate::pfd::test_support::{fallback_state, flight_state, rotate_pitch};
use crate::pfd::PfdView;

fn raster() -> Rasterizer {
    Rasterizer::new(512, 512)
}

fn diff(a: &RgbaTexture, b: &RgbaTexture) -> usize {
    a.diff_pixels(b)
}

fn list(items: Vec<DisplayItem>) -> DisplayList {
    DisplayList { screen: Screen::Pfd, items, values: Vec::new(), notes: Vec::new() }
}

fn text(text: &str, x: f64, y: f64, size: f64, align: TextAlign, color: Color) -> DisplayItem {
    DisplayItem::Text(TextItem {
        text: text.to_string(),
        layout: TextLayout { x, y, size, align, color },
        value_id: None,
    })
}

#[test] // raster unit test: RGBA8 buffer layout
fn texture_is_packed_rgba_and_opaque() {
    let tex = RgbaTexture::new(4, 3, [1, 2, 3, 255]);
    assert_eq!(tex.dimensions(), (4, 3));
    assert_eq!(tex.as_rgba().len(), 4 * 3 * 4);
    assert_eq!(tex.bytes_per_row(), 16);
    assert!(tex.as_rgba().as_chunks::<4>().0.iter().all(|p| *p == [1, 2, 3, 255]));
    assert_eq!(tex.pixel(3, 2), Some([1, 2, 3, 255]));
    assert_eq!(tex.pixel(4, 2), None);
    assert_eq!(RgbaTexture::new(0, 0, [0, 0, 0, 255]).dimensions(), (1, 1));
}

#[test] // raster unit test: row-aligned RGBA upload
fn padded_rows_are_wgpu_upload_compatible() {
    let tex = RgbaTexture::new(7, 3, [9, 8, 7, 255]);
    let padded = tex.padded_rgba(GPU_ROW_ALIGNMENT);
    assert_eq!(padded.len(), 3 * GPU_ROW_ALIGNMENT);
    for row in 0..3 {
        let start = row * GPU_ROW_ALIGNMENT;
        assert_eq!(&padded[start..start + tex.bytes_per_row()],
                   &tex.as_rgba()[row * tex.bytes_per_row()..(row + 1) * tex.bytes_per_row()]);
        assert!(padded[start + tex.bytes_per_row()..start + GPU_ROW_ALIGNMENT]
            .iter().all(|&b| b == 0));
    }
}

#[test] // raster unit test: RGBA palette roles
fn palette_roles_are_distinct_and_fully_opaque() {
    let p = Palette::COCKPIT;
    let roles = [p.background, p.primary, p.secondary, p.accent, p.warning, p.caution, p.advisory];
    let mut seen = std::collections::HashSet::new();
    for role in roles {
        assert_eq!(role[3], 255);
        assert!(seen.insert(role), "duplicate palette colour {role:?}");
    }
    assert_eq!(p.color(Color::Warning), p.warning);
    assert_eq!(p.color(Color::Caution), p.caution);
    assert_eq!(p.color(Color::Advisory), p.advisory);
}

#[test] // raster unit test: bitmap font coverage
fn font_covers_all_printable_ascii() {
    for byte in 32u8..=126 {
        assert!(glyph(byte).is_some(), "missing glyph for {byte}");
    }
    assert!(glyph(0).is_none());
    assert!(glyph(200).is_none());
}

#[test] // raster unit test: filled-rectangle pixels
fn filled_rect_uses_the_semantic_colour() {
    let list = list(vec![DisplayItem::Shape(Shape::Rect {
        x: 0.2, y: 0.2, w: 0.4, h: 0.4, color: Color::Warning, filled: true, width: 0.0,
    })]);
    let tex = raster().render(&list);
    assert_eq!(tex.pixel(205, 205), Some(Palette::COCKPIT.warning));
    assert_eq!(tex.pixel(20, 20), Some(Palette::COCKPIT.background));
    assert!(tex.pixels_other_than(Palette::COCKPIT.background) > 40_000);
}

#[test] // raster unit test: vector primitive pixels
fn line_rect_circle_and_polyline_all_draw_pixels() {
    let items = vec![
        DisplayItem::Shape(Shape::Line {
            x1: 0.1, y1: 0.1, x2: 0.9, y2: 0.1, color: Color::Primary, width: 0.004,
        }),
        DisplayItem::Shape(Shape::Rect {
            x: 0.1, y: 0.2, w: 0.8, h: 0.2, color: Color::Secondary, filled: false, width: 0.003,
        }),
        DisplayItem::Shape(Shape::Circle {
            cx: 0.5, cy: 0.5, r: 0.15, color: Color::Accent, filled: false, width: 0.004,
        }),
        DisplayItem::Shape(Shape::Polyline {
            points: vec![(0.2, 0.8), (0.4, 0.7), (0.6, 0.9), (0.8, 0.8)],
            color: Color::Advisory, width: 0.005,
        }),
    ];
    let tex = raster().render(&list(items));
    assert!(tex.pixels_other_than(Palette::COCKPIT.background) > 1_000);
}

#[test] // raster unit test: circle fill pixels
fn filled_circle_differs_from_outline_only_circle() {
    let filled = list(vec![DisplayItem::Shape(Shape::Circle {
        cx: 0.5, cy: 0.5, r: 0.2, color: Color::Primary, filled: true, width: 0.0,
    })]);
    let outline = list(vec![DisplayItem::Shape(Shape::Circle {
        cx: 0.5, cy: 0.5, r: 0.2, color: Color::Primary, filled: false, width: 0.004,
    })]);
    let a = raster().render(&filled);
    let b = raster().render(&outline);
    assert_eq!(a.pixel(256, 256), Some(Palette::COCKPIT.primary));
    assert_eq!(b.pixel(256, 256), Some(Palette::COCKPIT.background));
    assert!(diff(&a, &b) > 10_000);
}

#[test] // raster unit test: arc raster pixels
fn arc_sweep_changes_where_ink_lands() {
    let arc = |start, end| {
        list(vec![DisplayItem::Shape(Shape::Arc {
            cx: 0.5, cy: 0.5, r: 0.3, start_deg: start, end_deg: end,
            color: Color::Accent, width: 0.006,
        })])
    };
    let a = raster().render(&arc(0.0, 90.0));
    let b = raster().render(&arc(180.0, 270.0));
    assert!(a.pixels_other_than(Palette::COCKPIT.background) > 100);
    assert!(diff(&a, &b) > 100);
}

#[test] // raster unit test: text raster alignment
fn text_is_drawn_and_alignment_changes_pixels() {
    let start = raster().render(&list(vec![text("123", 0.5, 0.4, 0.08, TextAlign::Start, Color::Primary)]));
    let center = raster().render(&list(vec![text("123", 0.5, 0.4, 0.08, TextAlign::Center, Color::Primary)]));
    let end = raster().render(&list(vec![text("123", 0.5, 0.4, 0.08, TextAlign::End, Color::Primary)]));
    assert!(start.pixels_other_than(Palette::COCKPIT.background) > 100);
    assert!(diff(&start, &center) > 100);
    assert!(diff(&center, &end) > 100);
}

#[test] // raster unit test: glyph and colour pixels
fn glyph_and_colour_changes_change_text_pixels() {
    let eight = raster().render(&list(vec![text("8", 0.3, 0.2, 0.1, TextAlign::Start, Color::Primary)]));
    let one = raster().render(&list(vec![text("1", 0.3, 0.2, 0.1, TextAlign::Start, Color::Primary)]));
    let red = raster().render(&list(vec![text("8", 0.3, 0.2, 0.1, TextAlign::Start, Color::Warning)]));
    assert!(diff(&eight, &one) > 100);
    assert!(diff(&eight, &red) > 100);
    // Unknown printable bytes get the '?' fallback instead of panicking.
    let _ = raster().render(&list(vec![text("~", 0.1, 0.1, 0.03, TextAlign::Start, Color::Primary)]));
}

#[test] // raster unit test: non-finite pixel safety
fn non_finite_geometry_is_skipped_without_panicking() {
    let list = list(vec![
        DisplayItem::Shape(Shape::Line {
            x1: f64::NAN, y1: 0.1, x2: 0.9, y2: f64::INFINITY,
            color: Color::Warning, width: 0.01,
        }),
        DisplayItem::Shape(Shape::Circle {
            cx: 0.5, cy: 0.5, r: f64::NAN, color: Color::Warning, filled: true, width: 0.0,
        }),
        DisplayItem::Shape(Shape::Rect {
            x: 0.1, y: 0.1, w: -0.2, h: f64::NEG_INFINITY,
            color: Color::Warning, filled: true, width: 0.01,
        }),
        text("NaN", f64::NAN, 0.5, 0.05, TextAlign::Start, Color::Warning),
    ]);
    let tex = raster().render(&list);
    assert_eq!(tex.pixels_other_than(Palette::COCKPIT.background), 0);
}

#[test] // raster unit test: deterministic raster output
fn rendering_is_deterministic_and_handles_resize() {
    let state = flight_state();
    let mut r = raster();
    let first = r.render_pfd(&state);
    let second = r.render_pfd(&state);
    assert_eq!(first.as_rgba(), second.as_rgba());

    r.resize(64, 32);
    assert_eq!(r.dimensions(), (64, 32));
    let small = r.render_pfd(&state);
    assert_eq!(small.dimensions(), (64, 32));
    assert!(small.pixels_other_than(Palette::COCKPIT.background) > 20);

    r.resize(0, 10_000);
    assert_eq!(r.dimensions(), (1, 4_096));
    assert_eq!(r.render_nd(&state).dimensions(), (1, 4_096));
}

#[test] // raster unit test: PFD state-to-pixel sensitivity
fn pfd_pixels_follow_airspeed_and_attitude() {
    let base = flight_state();
    let mut changed = base;
    changed.physics.eas_m_s += 40.0;
    rotate_pitch(&mut changed, 15.0);
    let a = raster().render_pfd(&base);
    let b = raster().render_pfd(&changed);
    assert!(diff(&a, &b) > 100, "PFD pixels did not follow state ({} changed)", diff(&a, &b));
}

#[test] // raster unit test: ND state-to-pixel sensitivity
fn nd_pixels_follow_heading_and_waypoint() {
    let base = flight_state();
    let mut changed = base;
    changed.nav.heading_true_deg = 40.0;
    changed.nav.active_waypoint = *b"KLAX    ";
    let a = raster().render_nd(&base);
    let b = raster().render_nd(&changed);
    assert!(diff(&a, &b) > 100, "ND pixels did not follow state ({} changed)", diff(&a, &b));
}

#[test] // raster unit test: ECAM state-to-pixel sensitivity
fn ecam_pixels_follow_engine_and_warning_state() {
    let base = flight_state();
    let mut changed = base;
    changed.engines[0].n1 = 12.0;
    changed.engines[0].running = false;
    changed.warnings = 1;
    let a = raster().render_ecam(&base);
    let b = raster().render_ecam(&changed);
    assert!(diff(&a, &b) > 100, "ECAM pixels did not follow state ({} changed)", diff(&a, &b));
}

#[test] // raster unit test: fallback state pixels
fn fallback_state_changes_pfd_and_nd_pixels() {
    let base = flight_state();
    let fallback = fallback_state();
    let r = raster();
    assert!(diff(&r.render_pfd(&base), &r.render_pfd(&fallback)) > 100);
    assert!(diff(&r.render_nd(&base), &r.render_nd(&fallback)) > 50);
}

#[test] // raster unit test: screen dispatch pixels
fn screen_dispatch_and_one_shot_helpers_agree() {
    let state = flight_state();
    let data = compute_instruments(&state);
    let r = raster();
    for screen in [Screen::Pfd, Screen::Nd, Screen::Ecam] {
        let via_data = r.render_data(&data, screen);
        let via_state = render_screen_texture(&state, screen, 512, 512);
        assert_eq!(via_data.as_rgba(), via_state.as_rgba(), "dispatch mismatch for {screen:?}");
    }
    // The stable one-shot helpers use Rasterizer::default()'s dimensions.
    let default_r = Rasterizer::default();
    assert_eq!(render_pfd_texture(&state).as_rgba(), default_r.render_pfd(&state).as_rgba());
    assert_eq!(render_nd_texture(&state).as_rgba(), default_r.render_nd(&state).as_rgba());
    assert_eq!(render_ecam_texture(&state).as_rgba(), default_r.render_ecam(&state).as_rgba());

    let list = crate::pfd::render_pfd(&state);
    assert_eq!(render_display(&list, 512, 512).as_rgba(), r.render_pfd(&state).as_rgba());
}

#[test] // raster A1 contract: one-shot helpers return default-sized opaque textures
fn one_shot_helpers_return_default_sized_gpu_ready_textures() {
    let state = flight_state();
    for tex in [
        render_pfd_texture(&state),
        render_nd_texture(&state),
        render_ecam_texture(&state),
    ] {
        assert_eq!(tex.dimensions(), (DEFAULT_TEXTURE_SIZE, DEFAULT_TEXTURE_SIZE));
        assert_eq!(
            tex.as_rgba().len(),
            DEFAULT_TEXTURE_SIZE as usize * DEFAULT_TEXTURE_SIZE as usize * 4
        );
        assert!(tex.as_rgba().as_chunks::<4>().0.iter().all(|p| p[3] == 255));

        // A1 uploads `padded_rgba(GPU_ROW_ALIGNMENT)` with that stride.
        let padded = tex.padded_rgba(GPU_ROW_ALIGNMENT);
        let stride = padded.len() / tex.height() as usize;
        assert_eq!(stride % GPU_ROW_ALIGNMENT, 0, "padded stride is not GPU aligned");
        assert!(stride >= tex.bytes_per_row());
    }
}

#[test] // raster A1 contract: one-shot PFD pixels follow state
fn one_shot_pfd_texture_pixels_follow_state() {
    let base = flight_state();
    let mut changed = base;
    changed.physics.eas_m_s += 40.0;
    rotate_pitch(&mut changed, 15.0);
    let a = render_pfd_texture(&base);
    let b = render_pfd_texture(&changed);
    let changed_pixels = a.diff_pixels(&b);
    assert!(changed_pixels > 100, "PFD one-shot pixels did not follow state ({changed_pixels})");
    assert_ne!(a.padded_rgba(GPU_ROW_ALIGNMENT), b.padded_rgba(GPU_ROW_ALIGNMENT));
}

#[test] // raster A1 contract: one-shot ND pixels follow state
fn one_shot_nd_texture_pixels_follow_state() {
    let base = flight_state();
    let mut changed = base;
    changed.nav.heading_true_deg = 40.0;
    changed.nav.active_waypoint = *b"KLAX    ";
    let a = render_nd_texture(&base);
    let b = render_nd_texture(&changed);
    let changed_pixels = a.diff_pixels(&b);
    assert!(changed_pixels > 100, "ND one-shot pixels did not follow state ({changed_pixels})");
    assert_ne!(a.padded_rgba(GPU_ROW_ALIGNMENT), b.padded_rgba(GPU_ROW_ALIGNMENT));
}

#[test] // raster A1 contract: one-shot ECAM pixels follow state
fn one_shot_ecam_texture_pixels_follow_state() {
    let base = flight_state();
    let mut changed = base;
    changed.engines[0].n1 = 12.0;
    changed.engines[0].running = false;
    changed.warnings = 1;
    let a = render_ecam_texture(&base);
    let b = render_ecam_texture(&changed);
    let changed_pixels = a.diff_pixels(&b);
    assert!(changed_pixels > 100, "ECAM one-shot pixels did not follow state ({changed_pixels})");
    assert_ne!(a.padded_rgba(GPU_ROW_ALIGNMENT), b.padded_rgba(GPU_ROW_ALIGNMENT));
}

#[test] // raster unit test: view-to-display-list agreement
fn view_handles_match_the_free_renderers() {
    let state = flight_state();
    let data = compute_instruments(&state);
    assert_eq!(PfdView::new().render(&data), crate::pfd::render_pfd_data(&data));
    assert_eq!(NdView::new().render(&data), crate::nd::render_nd_data(&data));
    assert_eq!(EcamView::new().render(&data), crate::ecam::render_ecam_data(&data));
    assert_eq!(PfdView::new().render_state(&state), crate::pfd::render_pfd(&state));
    assert!(!PfdView::new().ascii(&data).is_empty());
}

