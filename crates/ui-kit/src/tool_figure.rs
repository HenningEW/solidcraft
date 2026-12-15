//! A side view of a cutting tool, drawn from an outline the caller works out from the tool's numbers.
//! The tool library and its editor show it beside the fields. Colours come from the theme tokens.
use egui::{Pos2, Rect, Shape, Stroke, pos2, vec2};
use solidcraft_theme::Tokens;

/// What to draw: the closed outline (millimetres, axis at x = 0, tip at y = 0, shank upwards) and
/// the part of it that carries the flutes.
pub struct ToolFigure<'a> {
    pub outline: &'a [[f64; 2]],
    /// Where the flutes start and end, measured from the tip.
    pub flutes: [f64; 2],
    /// The widest part and the overall length, the figure's extent in millimetres.
    pub width: f64,
    pub height: f64,
    /// The cutting radius, for the flute lines and the diameter dimension.
    pub radius: f64,
    /// Texts of the two dimensions shown beside the tool; empty ones are left out.
    pub diameter_label: &'a str,
    pub flute_label: &'a str,
}

/// Draw `figure` in a new area of `size` and say where it went. The name is the accessible text.
pub fn tool_figure(ui: &mut egui::Ui, name: &str, figure: &ToolFigure<'_>, size: egui::Vec2) -> egui::Response {
    let (rect, response) = ui.allocate_exact_size(size, egui::Sense::hover());
    response.widget_info(|| egui::WidgetInfo::labeled(egui::Role::Image, ui.is_enabled(), name));
    paint(ui, rect, figure);
    solidcraft_ui_registry::publish_rect("dialog:tool_figure", rect);
    response
}

fn paint(ui: &egui::Ui, area: Rect, figure: &ToolFigure<'_>) {
    let t = Tokens::get();
    let painter = ui.painter_at(area);
    painter.rect(area, t.radius_lg, t.field, t.control_border_stroke(t.control_border), egui::StrokeKind::Inside);
    if !(figure.width.is_finite() && figure.height.is_finite() && figure.width > 0.0 && figure.height > 0.0) || figure.outline.len() < 3 {
        return;
    }
    // The dimensions sit to the right of the tool: keep room for them, and for the heads.
    let room = if figure.diameter_label.is_empty() && figure.flute_label.is_empty() { t.space_12 } else { t.space_24 * 2.0 };
    let font = egui::FontId::proportional(t.font_small);
    // Under the tip: the dimension line, a gap, the label (measured from the font) and a margin.
    let below = if figure.diameter_label.is_empty() {
        t.space_24
    } else {
        let label = painter.layout_no_wrap(figure.diameter_label.to_owned(), font.clone(), t.form_dim);
        (t.space_12 + t.space_4 + label.size().y + t.space_8).max(t.space_24)
    };
    let inner = Rect::from_min_max(pos2(area.left() + t.space_12, area.top() + t.space_24), pos2(area.right() - room, area.bottom() - below));
    if inner.width() <= 1.0 || inner.height() <= 1.0 {
        return;
    }
    let scale = (f64::from(inner.width()) / figure.width).min(f64::from(inner.height()) / figure.height) as f32;
    let centre_x = inner.center().x;
    let at = |x: f64, y: f64| pos2(centre_x + x as f32 * scale, inner.bottom() - y as f32 * scale);
    let points: Vec<Pos2> = figure.outline.iter().map(|[x, y]| at(*x, *y)).collect();
    let stroke = Stroke::new(t.control_border_stroke(t.form_ink).width.max(1.5), t.form_ink);
    // The shank, then the flutes over it, each in its own fill.
    painter.add(Shape::convex_polygon(points.clone(), t.control_fill, Stroke::NONE));
    let [from, to] = figure.flutes;
    let flute_area = Rect::from_min_max(at(-figure.width, to), at(figure.width, 0.0));
    let cut = painter.with_clip_rect(flute_area.intersect(area));
    cut.add(Shape::convex_polygon(points.clone(), t.selected_bg, Stroke::NONE));
    // Helical flutes read as slanted lines across the cutting part.
    let step = (figure.radius * 1.6).max(f64::EPSILON);
    let mut y = from.max(0.0);
    while y < to {
        cut.line_segment([at(-figure.radius, y), at(figure.radius, y + figure.radius * 0.7)], Stroke::new(1.0, t.form_primary));
        y += step;
    }
    painter.add(Shape::closed_line(points, stroke));
    let dimension = Stroke::new(1.0, t.form_dim);
    if !figure.diameter_label.is_empty() {
        // Across the tool, just under its tip.
        let y = inner.bottom() + t.space_12;
        let (a, b) = (pos2(at(-figure.radius, 0.0).x, y), pos2(at(figure.radius, 0.0).x, y));
        painter.line_segment([a, b], dimension);
        painter.line_segment([a - vec2(0.0, t.space_4), a + vec2(0.0, t.space_4)], dimension);
        painter.line_segment([b - vec2(0.0, t.space_4), b + vec2(0.0, t.space_4)], dimension);
        painter.text(pos2(centre_x, y + t.space_4), egui::Align2::CENTER_TOP, figure.diameter_label, font.clone(), t.form_dim);
    }
    if !figure.flute_label.is_empty() {
        // Along the flutes, right of the tool.
        let x = at(figure.width / 2.0, 0.0).x + t.space_12;
        let (a, b) = (pos2(x, at(0.0, 0.0).y), pos2(x, at(0.0, to).y));
        painter.line_segment([a, b], dimension);
        painter.line_segment([a - vec2(t.space_4, 0.0), a + vec2(t.space_4, 0.0)], dimension);
        painter.line_segment([b - vec2(t.space_4, 0.0), b + vec2(t.space_4, 0.0)], dimension);
        painter.text(pos2(x + t.space_6, a.y.midpoint(b.y)), egui::Align2::LEFT_CENTER, figure.flute_label, font, t.form_dim);
    }
}
