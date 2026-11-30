//! Headless tests for the menu -> textured-quad conversion.

use super::*;
use cockpit::pfd::display_list::{DisplayItem, TextLayout};
use ui::{Screen, UiState, WeatherPreset};

#[test]
fn menu_pixels_depend_on_ui_state() {
    let base = UiState::new();
    let text_a = ui::render_menu(&base);
    let quad_a = render_menu_quad(&base);

    assert_eq!(quad_a.text(), text_a);
    assert_eq!(quad_a, render_menu_quad(&base), "rasterisation must be deterministic");
    assert!(quad_a.is_gpu_ready(), "{:?}", quad_a);
    assert!(quad_a.non_background_pixels() > 100, "menu text was not rasterised");

    // Changing only the B2 screen changes the uploaded pixels.
    let mut navigated = UiState::new();
    navigated.navigate(Screen::AircraftSelection).unwrap();
    let quad_b = render_menu_quad(&navigated);
    assert_ne!(text_a, ui::render_menu(&navigated));
    assert_ne!(quad_a.text(), quad_b.text());
    assert_ne!(
        quad_a.rgba(),
        quad_b.rgba(),
        "menu pixels must depend on UiState"
    );
}

#[test]
fn menu_pixels_reflect_flight_setup_values() {
    let mut changed = UiState::new();
    changed
        .flight_setup_mut()
        .set_weather(WeatherPreset::Thunderstorm)
        .unwrap();
    let plain = render_menu_quad(&UiState::new());
    let storm = render_menu_quad(&changed);
    assert!(plain.text().contains("Clear"));
    assert!(storm.text().contains("Thunderstorm"));
    assert_ne!(plain.rgba(), storm.rgba());
}

#[test]
fn padded_upload_layout_and_quad_uvs_are_gpu_ready() {
    let quad = render_menu_quad(&UiState::new());
    let (w, h) = quad.dimensions();
    assert_eq!((w, h), (DEFAULT_MENU_WIDTH_PX, DEFAULT_MENU_HEIGHT_PX));
    assert_eq!(quad.bytes_per_row() as usize, (w as usize * 4).div_ceil(256) * 256);
    assert_eq!(quad.bytes_per_row() as usize % cockpit::raster::GPU_ROW_ALIGNMENT, 0);
    assert_eq!(quad.rgba().len(), quad.bytes_per_row() as usize * h as usize);
    assert_eq!(quad.uv_rect(), [0.0, 0.0, 1.0, 1.0]);
    // B1's buffers are fully opaque.
    assert!(quad.rgba().chunks_exact(4).all(|p| p[3] == 255));
}

#[test]
fn display_list_keeps_every_menu_line_as_static_annotation() {
    let state = UiState::new();
    let text = ui::render_menu(&state);
    let (list, line_count) = menu_display_list(&text, 1024, 1024);
    let non_empty: Vec<&str> = text.lines().filter(|l| !l.is_empty()).collect();
    assert_eq!(line_count, text.lines().count());
    let annotations: Vec<&str> = list
        .items
        .iter()
        .filter_map(|item| match item {
            DisplayItem::Text(text_item) => Some(text_item.text.as_str()),
            _ => None,
        })
        .collect();
    assert_eq!(annotations, non_empty, "no menu line may be dropped or rewritten");
    assert!(list.items.len() > annotations.len(), "a quad border should be present");
    assert!(list.values.is_empty(), "menu text is annotation, not an instrument reading");
    assert!(list
        .items
        .iter()
        .filter_map(|item| match item {
            DisplayItem::Text(t) => Some(t.layout),
            _ => None,
        })
        .all(|layout: TextLayout| {
            (0.0..=1.0).contains(&layout.x)
                && (0.0..=1.0).contains(&layout.y)
                && layout.size > 0.0
        }));
}

#[test]
fn custom_renderer_size_and_blank_text_are_handled() {
    let renderer = MenuRenderer::new(128, 64);
    assert_eq!(renderer.dimensions(), (128, 64));
    let quad = renderer.render_text("ONE\nTWO\n");
    assert_eq!(quad.dimensions(), (128, 64));
    assert_eq!(quad.line_count(), 2);
    assert!(quad.is_gpu_ready());
    assert!(quad.non_background_pixels() > 0);

    // A rasteriser that clamps dimensions still reports the real size.
    let clamped = MenuRenderer::new(999_999, 0).render_text("A");
    assert_eq!(clamped.dimensions().0, cockpit::raster::MAX_TEXTURE_DIMENSION);
    assert_eq!(clamped.dimensions().1, 1);
    assert!(clamped.is_gpu_ready());
}
