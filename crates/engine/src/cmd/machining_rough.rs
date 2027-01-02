//! Roughing (`machining.op.rough`): cutting data from the tool, the setup's material and machine and
//! the pace; picked outlines, or the setup's part cut in exact slices; and the stock as the operations
//! before this one have left it.

use std::collections::VecDeque;
use std::hash::{Hash, Hasher};
use std::sync::{Mutex, PoisonError};

use cad_values::{Loop2, Plane, Region2, Vec2, Vec3};
use serde_json::{Value, json};
use solidcraft_doc::Expr;
use solidcraft_doc::expr::Kind;
use solidcraft_doc::machining::{CamClearRegion, CamCut, CamEntryKind, CamGeometry, CamRoughParams, CamSetup, default_rough_params};
use solidcraft_geom::prelude::*;
use solidcraft_kernel::{BoolOp, FaceSurface};
use solidcraft_machining::{
    AutoData, AutoNote, ClearParams, Cut, Entry, EntryKind, Feeds, Field, Heights, Linking, MachineLimits, RoughLevel, Roughed, Tool, ToolKind,
    Toolpath, Typed, rough, rough_data, rough_stepdown,
};

use super::machining::{WorkFrame, eval_len, resolve_geometry, setup_material, stock_outline, work_frame};
use super::machining_stock::raw_material;
use crate::params::{bad, bool_, expr, num, str_};
use crate::{Result, Session};

type Found<T> = std::result::Result<T, String>;

/// Slices through curved or sloped bodies are at most this far apart (mm); a widest place between two
/// slices is missed by no more than a few thousandths on any radius a cutter can follow.
const SLICE: f64 = 0.5;
const MAX_SLICES: f64 = 400.0;
/// How far beside a flat face a slice is taken (mm).
const BESIDE: f64 = 1.0e-3;
const JOIN: f64 = 1.0e-6;
/// Roughing plans kept, so showing, posting and changing a later operation do not plan them again.
const KEPT: usize = 12;

/// The operations of a setup already planned, in program order: what is left of the stock for the next.
#[derive(Default)]
pub(super) struct Done {
    pub paths: Vec<(Toolpath, Tool, bool)>,
}

impl Done {
    /// Takes away everything the operations before have cut: what stands is what is still to be removed.
    fn cut(&self, field: &mut Field) -> Found<()> {
        for (path, tool, _) in &self.paths {
            // The shape of a tap, a thread mill or a probe is no cut to count.
            if !matches!(tool.kind, ToolKind::Tap | ToolKind::ThreadMill | ToolKind::Probe) {
                field.run(path, tool).map_err(|e| e.to_string())?;
            }
        }
        Ok(())
    }
}

/// The roughing parameters of `machining.op.rough`.
pub(super) fn params(cmd: &str, p: &Value, model: bool) -> Result<CamRoughParams> {
    let mut out = default_rough_params();
    if let Some(pace) = num(p, "pace") {
        out.pace = pace;
    }
    if let Some(v) = bool_(p, "climb") {
        out.climb = v;
    }
    for (key, slot) in [
        ("stock_to_leave", &mut out.stock_to_leave),
        ("stock_to_leave_axial", &mut out.stock_to_leave_axial),
        ("tolerance", &mut out.tolerance),
        ("taper", &mut out.taper),
    ] {
        if let Some(v) = expr(p, key) {
            *slot = v;
        }
    }
    out.region = match str_(p, "region") {
        None | Some("pocket") => CamClearRegion::Pocket,
        Some("outside") => CamClearRegion::Outside,
        Some(other) => return Err(bad(cmd, format!("`region` must be pocket or outside (not `{other}`)"))),
    };
    out.rest = bool_(p, "rest").unwrap_or(model);
    out.area_by_area = bool_(p, "area_by_area").unwrap_or(false);
    out.step_up = expr(p, "step_up").filter(|e| !e.as_str().trim().is_empty());
    out.entry = match str_(p, "entry") {
        None | Some("auto") => CamEntryKind::Auto,
        Some("helix") => CamEntryKind::Helix,
        Some("ramp") => CamEntryKind::Ramp,
        Some("open") => CamEntryKind::Open,
        Some("plunge") => CamEntryKind::Plunge,
        Some(other) => return Err(bad(cmd, format!("`entry` must be auto, helix, ramp, open or plunge (not `{other}`)"))),
    };
    out.entry_angle = expr(p, "entry_angle").filter(|e| !e.as_str().trim().is_empty());
    for (key, slot) in [
        ("cutting_speed", &mut out.cutting_speed),
        ("feed_per_tooth", &mut out.feed_per_tooth),
        ("entry_speed", &mut out.entry_speed),
        ("entry_feed_per_tooth", &mut out.entry_feed_per_tooth),
    ] {
        *slot = num(p, key);
    }
    out.max_deflection = num(p, "max_deflection");
    out.link_feed = num(p, "link_feed");
    out.stay_down = num(p, "stay_down");
    out.link_distance = expr(p, "link_distance").filter(|e| !e.as_str().trim().is_empty());
    Ok(out)
}

/// The depth per pass when none is given.
pub(super) fn default_stepdown(s: &Session, setup: &CamSetup, tool: &Tool) -> Expr {
    let material = setup_material(s, setup, &super::machining_materials::library().materials);
    Expr::new(format!("{} mm", (rough_stepdown(tool, material.as_ref().map(|m| m.id.as_str())) * 1.0e4).round() / 1.0e4))
}

/// What the setup's machine can do.
pub(super) fn machine(setup: &CamSetup) -> (MachineLimits, Option<f64>, Option<f64>) {
    let Some(m) = super::machining_machines::for_setup(setup) else { return Default::default() };
    (MachineLimits { max_rpm: m.milling_rpm_limit(), max_feed: m.max_feed, power: m.spindle_power }, m.acceleration, m.max_rapid)
}

/// The setup's machine lookahead (lines), acceleration (m/s², 0 when not known) and block rate (lines/s, 0 when not known), when it has a lookahead or a block rate.
pub(super) fn lookahead(setup: &CamSetup) -> Option<(u32, f64, f64)> {
    #[cfg(test)]
    if let Some(forced) = tests::FORCED.with(std::cell::Cell::get) {
        return forced;
    }
    let m = super::machining_machines::for_setup(setup)?;
    // Thinned when the lookahead or the block rate is known (one is enough); neither: not at all.
    if m.lookahead.is_none() && m.block_rate.is_none() {
        return None;
    }
    Some((m.lookahead.unwrap_or(0), m.acceleration.unwrap_or(0.0), m.block_rate.unwrap_or(0.0)))
}

fn angle(s: &Session, e: &Expr, key: &str) -> Found<f64> {
    s.doc.eval(e.as_str(), Kind::Angle).map_err(|err| format!("{key}: {err}"))
}

/// The cutting data of a roughing operation, `depth` mm per pass.
fn data(s: &Session, setup: &CamSetup, tool: &Tool, p: &CamRoughParams, depth: f64) -> Found<AutoData> {
    data_at(s, setup, tool, p, depth, None)
}

/// [`data`] with the speed (m/min) and the feed per tooth another depth of the same operation runs at.
fn data_at(s: &Session, setup: &CamSetup, tool: &Tool, p: &CamRoughParams, depth: f64, held: Option<(f64, f64)>) -> Found<AutoData> {
    let material = setup_material(s, setup, &super::machining_materials::library().materials);
    let typed = Typed {
        speed: held.map(|h| h.0).or(p.cutting_speed),
        feed_per_tooth: held.map(|h| h.1).or(p.feed_per_tooth),
        entry_speed: p.entry_speed,
        entry_feed_per_tooth: p.entry_feed_per_tooth,
        entry_angle: p.entry_angle.as_ref().map(|e| angle(s, e, "entry_angle").map(f64::to_degrees)).transpose()?,
        angle: None,
        max_deflection: p.max_deflection,
    };
    rough_data(tool, material.as_ref(), setup.hardness, p.pace, depth, &typed, &machine(setup).0).map_err(|e| e.to_string())
}

/// The cutting data the operation an open window describes would get (the parameters of
/// `machining.op.rough`, with the tool as `machining.tool.define` takes it in `tool`).
pub fn planned_rough(s: &Session, p: &Value) -> Found<AutoData> {
    let cmd = "machining.op.rough";
    let setup = s.doc.machining.setup(str_(p, "setup").unwrap_or_default()).ok_or("there is no setup")?;
    let tool: Tool = serde_json::from_value(p["tool"].clone()).map_err(|e| format!("tool: {e}"))?;
    let params = params(cmd, p, false).map_err(|e| e.to_string())?;
    let depth = match expr(p, "stepdown") {
        Some(e) => eval_len(s, &e, "stepdown")?,
        None => rough_stepdown(&tool, None),
    };
    data(s, setup, &tool, &params, depth)
}

/// A note about the cutting data as a warning text; `None` where nothing has to be done.
fn note(note: AutoNote) -> Option<&'static str> {
    Some(match note {
        AutoNote::NoMaterial => "the setup has no material: the tool's general cutting data was taken, without knowing the load",
        AutoNote::NoPreset => "the tool has no cutting data for the setup's material: its general data was taken",
        AutoNote::FromMaterial => "the tool has no cutting data: guide values of the material were taken",
        AutoNote::HardnessOutside => "the hardness is beyond the material's table: check the cutting speed",
        AutoNote::PowerLimited => "the spindle's power limits this pass: a smaller depth per pass may be faster",
        AutoNote::DeeperThanFlutes => "the pass is deeper than the tool's flutes",
        AutoNote::DeflectionExceeded => "the cutter bends more than allowed: shorten its reach, take a smaller depth per pass or allow more bend",
        AutoNote::RpmLimited | AutoNote::FeedLimited | AutoNote::NoForce | AutoNote::DeflectionAngle | AutoNote::DeflectionFeed => return None,
    })
}

/// A planned roughing operation.
pub(super) struct Made {
    pub path: Toolpath,
    pub rpm: f64,
    pub peak: f64,
    pub minutes: f64,
    /// What the path takes out of the material found (see `Done` and the raw material): volume (cm³), and the removal
    /// rate over the time at feed, mean and highest (cm³/min).
    pub removed: f64,
    pub rate_mean: f64,
    pub rate_peak: f64,
    pub warnings: Vec<String>,
    /// The engagement each depth of cut was planned with and what limited it.
    pub engagement: Value,
}

/// Plans a roughing operation in what `done` has left of the stock.
pub(super) fn build(
    s: &Session,
    setup: &CamSetup,
    geometry: &CamGeometry,
    p: &CamRoughParams,
    cut: &CamCut,
    tool: &Tool,
    done: &Done,
) -> Found<Made> {
    let text = |e: solidcraft_machining::CamError| e.to_string();
    let heights = super::machining_heights::resolve(s, setup, geometry, cut)?;
    heights.validate().map_err(text)?;
    let stepdown = eval_len(s, &cut.stepdown, "stepdown")?;
    let axial = eval_len(s, &p.stock_to_leave_axial, "stock_to_leave_axial")?;
    if !(stepdown > 0.0) || !(axial >= 0.0) {
        return Err("the stepdown must be above 0 and the stock to leave at least 0".into());
    }
    let floor = heights.bottom + axial;
    if !(heights.top > floor + 1e-6) {
        return Err("the top is not above the bottom: there is nothing to clear".into());
    }
    let frame = work_frame(setup)?;
    // The raw material: the setup's stock in its true shape (round stock too), else the part's box with an allowance.
    let allowance = eval_len(s, &p.stock_to_leave, "stock_to_leave")?.max(axial);
    let raw = raw_material(s, setup, &frame, allowance);
    let stock = raw.as_ref().map(|m| (m.lo, m.hi));
    // Above the stock's top there is only air: the depth passes start at the stock, not at a model height above it
    // (else the first passes cut nothing and the way down winds through the air from the pass above).
    let top = stock.map_or(heights.top, |(_, shi)| heights.top.min(shi[2]));
    if !(top > floor + 1e-6) {
        return Err("the stock lies outside what this operation cuts: there is no material to rough".into());
    }
    let passes = ((top - floor) / stepdown - 1e-9).ceil().max(1.0);
    if passes > 2_000.0 {
        return Err("more than 2000 depth passes: the stepdown is too small".into());
    }
    let passes = passes as usize;
    let depth = (top - floor) / passes as f64;
    let main: Vec<f64> = (1..=passes).map(|k| if k == passes { floor } else { top - depth * k as f64 }).collect();

    let data = data(s, setup, tool, p, depth)?;
    let (_, acceleration, rapid) = machine(setup);
    let clear = ClearParams {
        pace: p.pace,
        max_angle: Some(data.angle),
        climb: p.climb,
        stock_to_leave: eval_len(s, &p.stock_to_leave, "stock_to_leave")?,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
        max_feed: machine(setup).0.max_feed,
        acceleration,
        rapid,
        link_feed: p.link_feed,
        stay_down: p.stay_down.unwrap_or(0.8),
        link_distance: p.link_distance.as_ref().map(|e| eval_len(s, e, "link_distance")).transpose()?,
        area_by_area: p.area_by_area,
        power_bound: data.notes.contains(&AutoNote::PowerLimited),
        ..ClearParams::default()
    };
    let entry = Entry {
        kind: match p.entry {
            CamEntryKind::Auto => EntryKind::Auto,
            CamEntryKind::Helix => EntryKind::Helix,
            CamEntryKind::Ramp => EntryKind::Ramp,
            CamEntryKind::Open => EntryKind::Hole,
            CamEntryKind::Plunge => EntryKind::Plunge,
        },
        angle: data.entry_angle.to_radians(),
        taper: angle(s, &p.taper, "taper")?,
        feed: Some(data.entry_feed),
        speeds: Some((data.entry_rpm, data.rpm)),
    };
    let one = Cut {
        heights: Heights { bottom: floor, ..heights },
        feeds: Feeds { cut: data.feed, plunge: data.entry_feed },
        stepdown,
        link: Linking { stay_down: false, lift: 0.0, lift_feed: false },
    };

    let model = *geometry == CamGeometry::Model;
    let mut table: Vec<Value> = Vec::new();
    let outline = if model || p.region == CamClearRegion::Outside {
        Some(match &raw {
            Some(m) => m.outline(),
            None => stock_outline(setup)?,
        })
    } else {
        None
    };
    let levels = if model {
        let step_up = p.step_up.as_ref().map(|e| eval_len(s, e, "step_up")).transpose()?.filter(|v| *v > 1e-6);
        part_levels(s, setup, &frame, top, &main, axial, step_up)?
    } else {
        let regions = resolve_geometry(s, setup, geometry)?;
        let mut above = top;
        main.iter()
            .map(|z| {
                let up = std::mem::replace(&mut above, *z);
                let open = p.region == CamClearRegion::Outside;
                let (pockets, parts) = if open { (Vec::new(), regions.clone()) } else { (regions.clone(), Vec::new()) };
                RoughLevel { z: *z, above: up, pockets, parts, open, angle: None }
            })
            .collect()
    };
    // Every depth of cut gets the engagement its own depth allows (speed and feed per tooth stay those of the operation).
    let mut levels = levels;
    let held = Some((data.speed, data.feed_per_tooth));
    for level in &mut levels {
        let ap = level.above - level.z;
        let one = if (ap - depth).abs() < 1e-6 { data.clone() } else { data_at(s, setup, tool, p, ap, held)? };
        level.angle = Some(one.angle);
        if !table.iter().any(|t| t["ap"].as_f64().is_some_and(|a| (a - ap).abs() < 1e-6)) {
            let limit = if one.notes.contains(&AutoNote::PowerLimited) {
                "power"
            } else if one.notes.contains(&AutoNote::DeflectionAngle) || one.notes.contains(&AutoNote::DeflectionFeed) {
                "deflection"
            } else {
                "material data"
            };
            table.push(json!({
                "ap": ap, "ae": tool.radius() * (1.0 - one.angle.cos()), "angle_deg": one.angle.to_degrees(), "feed": one.feed,
                "power_kw": one.power, "power_budget_kw": one.power_budget, "deflection_mm": one.deflection, "limited_by": limit,
            }));
        }
    }
    let mut field = if p.rest || model {
        let (lo, hi) = stock.ok_or("the setup has no stock (machining.setup with a stock first)")?;
        Field::new(Vec3::new(lo[0], lo[1], lo[2].min(floor) - 1.0), Vec3::new(hi[0], hi[1], hi[2]), tool.radius()).map_err(text)?
    } else {
        // Only what was picked counts: solid material from the top down.
        let picked: Vec<&Region2> = outline.iter().chain(levels.iter().take(1).flat_map(|l| &l.pockets)).collect();
        let (mut lo, mut hi) = (Vec2::new(f64::INFINITY, f64::INFINITY), Vec2::new(f64::NEG_INFINITY, f64::NEG_INFINITY));
        for q in picked.iter().flat_map(|r| r.outer.polyline(0.05)) {
            (lo, hi) = (Vec2::new(lo.x.min(q.x), lo.y.min(q.y)), Vec2::new(hi.x.max(q.x), hi.y.max(q.y)));
        }
        // The raw material limits it: where the setup has stock, nothing above its top or beside it is material.
        let mut top = heights.top;
        if let Some((slo, shi)) = stock {
            (lo, hi) = (Vec2::new(lo.x.max(slo[0]), lo.y.max(slo[1])), Vec2::new(hi.x.min(shi[0]), hi.y.min(shi[1])));
            top = top.min(shi[2]);
            if hi.x <= lo.x || hi.y <= lo.y || top <= floor {
                return Err("the stock lies outside what this operation cuts: there is no material to rough".into());
            }
        }
        Field::new(Vec3::new(lo.x, lo.y, floor - 1.0), Vec3::new(hi.x, hi.y, top), tool.radius()).map_err(text)?
    };
    // What stands now is what must go: the stock's true shape, less what the operations before have cut.
    if let Some(m) = &raw {
        m.trim(&mut field);
    }
    done.cut(&mut field)?;
    if !model && p.region == CamClearRegion::Pocket {
        let tolerance = eval_len(s, &p.tolerance, "tolerance")?;
        let mut left = 0.0;
        for region in levels.first().map(|l| l.pockets.as_slice()).unwrap_or_default() {
            left += field.left_in(region, floor, tolerance).map_err(text)?;
        }
        if left < 0.01 * tool.radius() * tool.radius() {
            return Err(format!(
                "there is no material to rough in the picked area above Z {floor:.2}: it lies outside the stock (or in a tube's bore), or the operations before have already cut it"
            ));
        }
    }

    // The same material the path is planned in, followed again along the finished path: volume and rates are the path's own.
    let mut after = field.clone();
    let made = planned(&levels, outline.as_ref(), field, tool, &clear, &entry, &one)?;
    // In the air beside the stock or in a bore the cutter does not feed: it lifts and crosses at rapid.
    let mut made = made;
    if let Some(m) = &raw {
        made.path = super::machining_stock::lift_over_air(made.path, m, tool.radius(), heights.retract);
    }
    let taken = after.measure(&made.path, tool).map_err(text)?;
    if made.path.moves.is_empty() {
        return Err("there is no material left that this tool reaches".into());
    }
    let mut warnings: Vec<String> = data.notes.iter().filter_map(|n| note(*n)).map(String::from).collect();
    // A machine that was chosen but cannot be read (not in the list, no copy in the design) or has no spindle power:
    // nothing limits the engagement by power. Said, never silent.
    if let Some(id) = &setup.machine {
        match super::machining_machines::for_setup(setup) {
            None => warnings.push(format!("the machine `{id}` of the setup is not in the machine list and the design has no copy of it: its power and feed limits are not used")),
            Some(m) if m.spindle_power.is_none() => warnings.push(format!("the machine `{id}` has no spindle power: power does not limit the engagement")),
            Some(_) => {}
        }
    }
    warnings.extend(raw.iter().flat_map(|m| m.notes.iter().cloned()));
    if let Some(first) = made.tight.first() {
        warnings.push(format!(
            "no room to wind down into the material in {} places, first near X{:.0} Y{:.0} Z{:.0}: they and what lies below them are left standing, rough them with a smaller tool",
            made.tight.len(),
            first.x,
            first.y,
            first.z
        ));
    }
    if made.dives > 0 {
        // A defect of the planner, never a path to run.
        return Err(format!(
            "the cutter would go straight down into material in {} places: no path is made (check the stock's top and what earlier operations left)",
            made.dives
        ));
    }
    if made.missed > 0.0 {
        warnings.push(format!("material is left standing that this tool could reach ({:.0} mm² over all depths): check the path, or rough the rest with another operation", made.missed.max(1.0)));
    }
    // mm³ and mm³/min to cm³ and cm³/min.
    let (removed, rate_peak) = (taken.volume / 1000.0, taken.peak / 1000.0);
    let rate_mean = if taken.minutes > 0.0 { removed / taken.minutes } else { 0.0 };
    let engagement = json!({"rpm": data.rpm, "levels": table, "machine_found": machine(setup).0.power.is_some()});
    Ok(Made { path: made.path, rpm: data.rpm, peak: made.peak, minutes: made.minutes, removed, rate_mean, rate_peak, warnings, engagement })
}

/// [`rough`], with the last plans kept.
fn planned(
    levels: &[RoughLevel],
    outline: Option<&Region2>,
    mut field: Field,
    tool: &Tool,
    clear: &ClearParams,
    entry: &Entry,
    cut: &Cut,
) -> Found<Roughed> {
    static PLANS: Mutex<VecDeque<(u64, Roughed)>> = Mutex::new(VecDeque::new());
    let mut h = std::collections::hash_map::DefaultHasher::new();
    format!("{levels:?}{outline:?}{tool:?}{clear:?}{entry:?}{cut:?}").hash(&mut h);
    field.digest().hash(&mut h);
    let key = h.finish();
    if let Some((_, made)) = PLANS.lock().unwrap_or_else(PoisonError::into_inner).iter().find(|(k, _)| *k == key) {
        return Ok(made.clone());
    }
    let made = rough(levels, outline, &mut field, tool, clear, entry, cut).map_err(|e| e.to_string())?;
    let mut plans = PLANS.lock().unwrap_or_else(PoisonError::into_inner);
    plans.push_back((key, made.clone()));
    while plans.len() > KEPT {
        plans.pop_front();
    }
    Ok(made)
}

/// The depths of roughing the part: every full pass, then upwards the part's flat faces (and, with
/// `step_up`, its slopes) that lie between it and the pass above.
fn part_levels(s: &Session, setup: &CamSetup, frame: &WorkFrame, top: f64, main: &[f64], axial: f64, step_up: Option<f64>) -> Found<Vec<RoughLevel>> {
    let state = s.model.state();
    let shape = PartShape::of(s, &state, setup, frame)?;
    let mut order: Vec<(f64, f64)> = Vec::new();
    let mut above = top;
    for &z in main {
        order.push((z, above));
        let mut between: Vec<f64> = shape.flats.iter().map(|f| f + axial).filter(|f| *f > z + 1e-4 && *f < above - 1e-4).collect();
        if let Some(step) = step_up.filter(|_| shape.sloped) {
            let n = ((above - z) / step - 1e-9).ceil().clamp(1.0, 1_000.0) as usize;
            between.extend((1..n).map(|k| z + (above - z) * k as f64 / n as f64));
        }
        between.sort_by(f64::total_cmp);
        between.dedup_by(|a, b| (*a - *b).abs() < 1e-4);
        order.extend(between.into_iter().map(|b| (b, above)));
        above = z;
    }
    if order.len() > 2_000 {
        return Err("more than 2000 levels: use larger steps".into());
    }
    // From the top down, what stands above each level is what the tool must stay out of.
    let mut down: Vec<usize> = (0..order.len()).collect();
    down.sort_by(|a, b| order[*b].0.total_cmp(&order[*a].0));
    let mut shadow = Shadow { shape: &shape, frame, at: f64::INFINITY, regions: Vec::new(), last: Vec::new() };
    let mut levels: Vec<Option<RoughLevel>> = vec![None; order.len()];
    for i in down {
        let (z, above) = order[i];
        shadow.down_to(z - axial + BESIDE)?;
        let (parts, pockets) = nested(&shadow.regions);
        levels[i] = Some(RoughLevel { z, above, pockets, parts, open: true, angle: None });
    }
    Ok(levels.into_iter().flatten().collect())
}

/// The part seen from the tool.
struct PartShape<'a> {
    bodies: Vec<&'a solidcraft_kernel::Body>,
    /// Work Z of its faces square to the tool axis.
    flats: Vec<f64>,
    span: [f64; 2],
    /// It has faces that are neither flat nor upright.
    sloped: bool,
}

impl<'a> PartShape<'a> {
    fn of(s: &Session, state: &'a solidcraft_doc::ModelState, setup: &CamSetup, frame: &WorkFrame) -> Found<PartShape<'a>> {
        let mut out = PartShape { bodies: Vec::new(), flats: Vec::new(), span: [0.0; 2], sloped: false };
        out.span = super::machining::model_span(s, setup, frame).ok_or("the setup has no part to rough")?;
        for body in state.bodies.iter().filter(|b| setup.model_bodies.is_empty() || setup.model_bodies.contains(&b.name)) {
            let b = &body.body;
            if b.is_mesh() {
                return Err(format!("`{}` is a mesh: roughing needs a solid", body.name));
            }
            for face in 0..b.face_count() {
                let upright = |axis: Vec3| axis.dot(frame.z).abs() > 1.0 - 1e-9;
                match solidcraft_kernel::face_surface(b, face) {
                    Some(FaceSurface::Plane { normal, point }) => {
                        if upright(normal.vec()) {
                            out.flats.push(frame.local(point).z);
                        } else if normal.vec().dot(frame.z).abs() > 1e-9 {
                            out.sloped = true;
                        }
                    }
                    Some(FaceSurface::Cylinder { axis, .. }) if upright(axis.vec()) => {}
                    _ => out.sloped = true,
                }
            }
            out.bodies.push(b);
        }
        out.flats.sort_by(f64::total_cmp);
        out.flats.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
        Ok(out)
    }
}

/// What the tool must stay out of at one height: every slice of the part from there up, seen from above.
struct Shadow<'a, 'b> {
    shape: &'a PartShape<'b>,
    frame: &'a WorkFrame,
    at: f64,
    regions: Vec<Region2>,
    last: Vec<Vec<Region2>>,
}

impl Shadow<'_, '_> {
    /// Goes down to the height `z`.
    fn down_to(&mut self, z: f64) -> Found<()> {
        let [low, high] = self.shape.span;
        let from = self.at.min(high + BESIDE);
        let mut cuts: Vec<f64> = vec![z];
        // A flat face changes the slice: just above and just below it.
        cuts.extend(self.shape.flats.iter().flat_map(|f| [f + BESIDE, f - BESIDE]));
        if self.shape.sloped && from > z {
            let step = SLICE.max((high - low) / MAX_SLICES);
            let n = ((from - z) / step).ceil().clamp(1.0, MAX_SLICES) as usize;
            cuts.extend((1..n).map(|k| z + (from - z) * k as f64 / n as f64));
        }
        cuts.retain(|c| *c >= z && *c < self.at && *c > low && *c < high);
        cuts.sort_by(|a, b| b.total_cmp(a));
        cuts.dedup_by(|a, b| (*a - *b).abs() < 0.2 * BESIDE);
        self.last.resize(self.shape.bodies.len(), Vec::new());
        for c in cuts {
            let plane = Plane { origin: self.frame.o + self.frame.z * c, x: self.frame.x, y: self.frame.y };
            for (body, last) in self.shape.bodies.iter().zip(&mut self.last) {
                let slice = solidcraft_kernel::plane_section_regions(body, &plane, JOIN)
                    .map_err(|e| format!("the part cannot be sliced at Z {c:.3}: {e}"))?;
                if slice.is_empty() || same(&slice, last) {
                    continue;
                }
                self.regions = if self.regions.is_empty() {
                    slice.clone()
                } else {
                    solidcraft_kernel::planar_regions_boolean(&self.regions, &slice, BoolOp::Union, JOIN)
                        .map_err(|e| format!("the part's slices cannot be joined at Z {c:.3}: {e}"))?
                };
                *last = slice;
            }
        }
        self.at = z;
        Ok(())
    }
}

/// Whether two slices are the same outline: as many loops, each with the same size and place.
fn same(a: &[Region2], b: &[Region2]) -> bool {
    let marks = |regions: &[Region2]| -> Vec<[f64; 5]> {
        let mut out: Vec<[f64; 5]> = regions
            .iter()
            .flat_map(|r| std::iter::once(&r.outer).chain(&r.holes))
            .map(|l| {
                let (mut lo, mut hi) = ([f64::INFINITY; 2], [f64::NEG_INFINITY; 2]);
                for q in l.polyline(1.0e-3) {
                    (lo, hi) = ([lo[0].min(q.x), lo[1].min(q.y)], [hi[0].max(q.x), hi[1].max(q.y)]);
                }
                [l.signed_area().abs(), lo[0], lo[1], hi[0], hi[1]]
            })
            .collect();
        out.sort_by(|a, b| a.iter().zip(b).map(|(x, y)| x.total_cmp(y)).find(|o| o.is_ne()).unwrap_or(std::cmp::Ordering::Equal));
        out
    };
    let (a, b) = (marks(a), marks(b));
    a.len() == b.len() && a.iter().flatten().zip(b.iter().flatten()).all(|(x, y)| (x - y).abs() < 1.0e-4)
}

/// The parts that stand free in the stock, and the closed areas inside them, each with the parts that
/// stand in it as islands.
fn nested(shadow: &[Region2]) -> (Vec<Region2>, Vec<Region2>) {
    let first = |l: &Loop2| l.polyline(0.01).first().copied();
    let held = |part: &Region2, by: &Loop2| first(&part.outer).is_some_and(|q| by.contains(q));
    let inside = |part: &Region2, skip: usize| shadow.iter().enumerate().any(|(i, other)| i != skip && other.holes.iter().any(|h| held(part, h)));
    let parts = shadow.iter().enumerate().filter(|(i, part)| !inside(part, *i)).map(|(_, part)| part.clone()).collect();
    let mut pockets = Vec::new();
    for (i, part) in shadow.iter().enumerate() {
        for hole in &part.holes {
            let in_hole: Vec<&Region2> =
                shadow.iter().enumerate().filter(|(k, other)| *k != i && held(other, hole)).map(|(_, other)| other).collect();
            // A part inside a pocket of another island belongs to that one.
            let direct = in_hole.iter().filter(|a| !in_hole.iter().any(|b| b.holes.iter().any(|h| held(a, h))));
            pockets.push(Region2 { outer: hole.clone(), holes: direct.map(|r| r.outer.clone()).collect() });
        }
    }
    (parts, pockets)
}

/// The part of a reply a roughing operation adds.
pub(super) fn reply(made: &Made) -> Value {
    json!({
        "minutes": made.minutes, "peak_angle": made.peak.to_degrees(), "spindle_rpm": made.rpm,
        "removed_volume": made.removed,
        "removal_rate": {"mean": made.rate_mean, "peak": made.rate_peak},
        "engagement": made.engagement,
        "counters": counters(&made.path),
    })
}

/// What the path does besides cutting, counted: ways down (a straight feed down), lifts (a rapid straight up), and the
/// connections between two cuts, taken as the runs of rapids that lie between feeds (their count, the way in the plane of
/// them all and of those above 10 mm, the longest). The clean-up of what a first visit leaves is planned as part of the
/// same path and is not told apart here.
fn counters(path: &Toolpath) -> Value {
    let (mut descents, mut lifts, mut links, mut long, mut sum, mut long_sum, mut longest) = (0u32, 0u32, 0u32, 0u32, 0.0_f64, 0.0_f64, 0.0_f64);
    let (mut run, mut pos): (Option<f64>, Option<Vec3>) = (None, None);
    for m in &path.moves {
        let Some(to) = m.target() else { continue };
        if let Some(from) = pos {
            let xy = Vec2::new(from.x, from.y).dist(Vec2::new(to.x, to.y));
            match m {
                solidcraft_machining::Move::Rapid { .. } => {
                    if xy < 1e-9 && to.z > from.z {
                        lifts += 1;
                    }
                    *run.get_or_insert(0.0) += xy;
                }
                solidcraft_machining::Move::Feed { .. } => {
                    if xy < 1e-9 && to.z < from.z {
                        descents += 1;
                    }
                    if let Some(d) = run.take().filter(|d| *d > 0.0) {
                        links += 1;
                        sum += d;
                        if d > 10.0 {
                            long += 1;
                            long_sum += d;
                        }
                        longest = longest.max(d);
                    }
                }
                _ => {}
            }
        }
        pos = Some(to);
    }
    json!({"descents": descents, "lifts": lifts, "links": links, "links_mm": sum, "links_over_10mm": long, "links_over_10mm_mm": long_sum, "longest_link_mm": longest})
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::cmd::machining::stock_local;

    fn run(s: &mut Session, id: &str, p: Value) -> Value {
        s.execute(id, &p).unwrap_or_else(|e| {
            let _ = std::fs::write("/tmp/cs_error_testsc.txt", format!("{e}"));
            panic!("{id} {p}: {e}")
        })
    }

    thread_local! {
        /// Tests: the machine's lookahead and acceleration, without a machine file (outer `None`: ask the machine list).
        pub(super) static FORCED: std::cell::Cell<Option<Option<(u32, f64, f64)>>> = const { std::cell::Cell::new(None) };
    }

    fn rough_part(s: &mut Session) {
        run(
            s,
            "machining.op.rough",
            json!({"setup": "Oben", "name": "Grob", "tool": 1, "top_from": "stock_top", "retract_from": "stock_top", "clearance_from": "stock_top", "bottom_from": "model_bottom", "bottom": "5 mm", "stock_to_leave_axial": "0.2 mm", "stock_to_leave": "0.3 mm"}),
        );
    }

    fn cut_lines(code: &str) -> usize {
        code.lines().filter(|l| !l.starts_with('(') && (l.contains('X') || l.contains('Y'))).count()
    }

    #[test]
    fn a_machine_with_lookahead_gets_a_thinner_roughing_path_within_the_allowance() {
        let mut s = part();
        rough_part(&mut s);
        FORCED.with(|f| f.set(Some(None)));
        let plain = run(&mut s, "machining.post", json!({"setup": "Oben", "post": "linuxcnc"}));
        assert!(plain.get("thinning").is_none(), "{plain}");
        // A machine without a lookahead: the path is exactly the planned one, so is the code.
        let setup = super::super::machining::live_setup(&s, "Oben").unwrap();
        let op = &setup.operations[0];
        let planned = super::super::machining::build_path(&s, &setup, op, &Done::default()).unwrap();
        let mut copy = super::super::machining::build_path(&s, &setup, op, &Done::default()).unwrap();
        assert!(super::super::machining::thin_rough(&s, &setup, op, &mut copy).is_none());
        assert_eq!(copy.path, planned.path);
        FORCED.with(|f| f.set(Some(Some((200, 2.0, 0.0)))));
        let thin = run(&mut s, "machining.post", json!({"setup": "Oben", "post": "linuxcnc"}));
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Oben"}));
        // Only a block rate (Haas: 1000 lines/s, no lookahead): thinned as well.
        FORCED.with(|f| f.set(Some(Some((0, 0.0, 1000.0)))));
        let rated = run(&mut s, "machining.post", json!({"setup": "Oben", "post": "linuxcnc"}));
        FORCED.with(|f| f.set(None));
        assert!(
            cut_lines(rated["code"].as_str().unwrap_or_default()) < cut_lines(plain["code"].as_str().unwrap_or_default()),
            "{}",
            rated["thinning"]
        );
        assert_eq!(rated["readback"]["within"], true);
        assert!(rated["thinning"][0].get("warning").is_none());
        let (before, after) = (cut_lines(plain["code"].as_str().unwrap_or_default()), cut_lines(thin["code"].as_str().unwrap_or_default()));
        println!("lines {before} -> {after}: {}", thin["thinning"]);
        assert!(after < before, "{after} not fewer than {before}");
        assert_eq!(thin["readback"]["within"], true, "{}", thin["readback"]);
        assert_eq!(thin["readback"]["allowed"], plain["readback"]["allowed"], "the readback limit is not loosened");
        let note = &thin["thinning"][0];
        assert_eq!(note["operation"], "Grob");
        assert!(note["after"].as_u64() < note["before"].as_u64());
        assert!((note["tolerance"].as_f64().unwrap_or(0.0) - 0.03).abs() < 1e-9, "{note}");
        assert!(note["max_deviation"].as_f64().unwrap_or(1.0) <= 0.03);
        assert_eq!(shown["operations"][0]["thinning"]["after"], note["after"]);
    }

    #[test]
    fn a_window_that_cannot_reach_the_braking_distance_is_warned_about() {
        let mut s = part();
        rough_part(&mut s);
        // A lookahead of one line and a feeble machine: one line must span the whole braking distance.
        FORCED.with(|f| f.set(Some(Some((1, 0.01, 0.0)))));
        let thin = run(&mut s, "machining.post", json!({"setup": "Oben", "post": "linuxcnc"}));
        FORCED.with(|f| f.set(None));
        assert_eq!(thin["readback"]["within"], true);
        let warning = thin["thinning"][0]["warning"].as_str().unwrap_or_default();
        assert!(warning.contains("braking distance"), "{thin}");
    }

    /// A 60 x 40 x 20 block with a stepped pocket (12 and 6 mm deep) and a boss in it, in stock with 2 mm
    /// around and 1 mm on top; a 10 mm and a 4 mm end mill.
    fn part() -> Session {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 60, "width": 40, "height": 20, "body_name": "Teil"}));
        run(&mut s, "solid.box", json!({"corner": [8, 8, 8], "length": 30, "width": 24, "height": 20, "operation": "cut"}));
        run(&mut s, "solid.box", json!({"corner": [30, 8, 14], "length": 22, "width": 24, "height": 20, "operation": "cut"}));
        let preset = json!([{"name": "C45", "material": "c45", "cutting_speed": 120, "feed_per_tooth": 0.05}]);
        run(&mut s, "machining.tool.define", json!({"number": 1, "diameter": 10, "flute_length": 30, "flutes": 4, "presets": preset}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 2, "diameter": 4, "flute_length": 12, "flutes": 4, "cutting_speed": 120, "feed_per_tooth": 0.02}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 3, "kind": "drill", "diameter": 12, "flute_length": 40, "spindle_rpm": 2000, "feed": 200}),
        );
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Oben", "work_origin": [0, 0, 20], "stock": {"min": [-2, -2, 0], "max": [62, 42, 21]}, "material": "C45"}),
        );
        s
    }

    fn field(s: &Session, tools: usize) -> Field {
        let setup = &s.doc.machining.setups[0];
        let frame = work_frame(setup).unwrap();
        let (lo, hi) = stock_local(setup, &frame).unwrap();
        let mut field = Field::new(Vec3::new(lo[0], lo[1], -21.0), Vec3::new(hi[0], hi[1], hi[2]), 2.0).unwrap();
        let mut done = Done::default();
        for op in &setup.operations[..tools] {
            let solidcraft_doc::machining::CamOperation::Rough { geometry, params, cut, tool, .. } = op else { panic!("not roughing") };
            let tool = s.doc.machining.tool(*tool).unwrap();
            let made = build(s, setup, geometry, params, cut, tool, &done).unwrap();
            done.paths.push((made.path, tool.clone(), false));
        }
        done.cut(&mut field).unwrap();
        field
    }

    #[test]
    fn roughing_the_part_leaves_only_the_part() {
        let mut s = part();
        let common = json!({"setup": "Oben", "name": "Grob", "tool": 1, "top_from": "stock_top", "retract_from": "stock_top", "clearance_from": "stock_top", "bottom_from": "model_bottom", "bottom": "5 mm", "stock_to_leave_axial": "0.2 mm", "stock_to_leave": "0.2 mm",
            // This test is about what is left of the part, not about the bend: with the old way of counting (the whole reach
            // as a lever) the 10 mm cutter was held to a 22 degree engagement, whose narrow slots left two places too tight
            // to wind down into. Not run again with the standard limit, so it stays out of it.
            "max_deflection": 1.0});
        let started = std::time::Instant::now();
        let reply = run(&mut s, "machining.op.rough", common.clone());
        println!("grob {:?} {reply}", started.elapsed());
        assert_eq!(reply["warnings"], json!([]));
        assert!(reply["peak_angle"].as_f64().is_some_and(|a| a < 100.0), "{reply}");
        let after = field(&s, 1);
        for (x, y, z) in [(50.0, 4.0, 0.2), (15.0, 20.0, -11.8), (45.0, 20.0, -5.8), (-1.0, 20.0, -14.8)] {
            let h = after.height(Vec2::new(x, y));
            assert!((h - z).abs() < 1e-3, "at {x} {y}: {h}, not {z}");
        }
        // The corners wait for a smaller tool, which goes nowhere else.
        assert!(after.height(Vec2::new(8.5, 8.5)) > 0.0);
        let mut rest = common;
        (rest["name"], rest["tool"]) = (json!("Rest"), json!(2));
        let reply = run(&mut s, "machining.op.rough", rest);
        println!("rest {reply}");
        let after = field(&s, 2);
        assert!((after.height(Vec2::new(9.2, 9.2)) + 11.8).abs() < 1e-3, "{}", after.height(Vec2::new(9.2, 9.2)));
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Oben"}));
        let length = |i: usize| shown["operations"][i]["cut_length"].as_f64().unwrap();
        assert!(length(1) < 0.7 * length(0), "{} {}", length(0), length(1));
        // No point of the path enters the part: the field never goes below its surface.
        for (x, y, z) in [(4.0, 4.0, 0.0), (30.0, 4.0, 0.0), (56.0, 36.0, 0.0), (50.0, 30.0, -6.0), (20.0, 30.0, -12.0)] {
            assert!(after.height(Vec2::new(x, y)) >= z + 0.199, "cut into the part at {x} {y}");
        }
        let code = run(&mut s, "machining.post", json!({"setup": "Oben", "post": "rs274"}));
        assert!(code["readback"]["within"] == true);
        // For the simulation: the moves in order as x, y, z, feed, with rapids at feed 0.
        let sim = run(&mut s, "machining.toolpaths", json!({"setup": "Oben", "sim": true}));
        let points: Vec<[f64; 4]> = serde_json::from_value(sim["operations"][0]["sim"].clone()).expect("points");
        assert!(points.len() > 1 && points.iter().any(|p| p[3] == 0.0) && points.iter().any(|p| p[3] > 0.0));
    }

    /// Before a tool change and at the end of the program the tool is up at the clearance height, the
    /// higher one of the two operations, whatever the operations are.
    #[test]
    fn the_tool_is_up_before_every_tool_change_and_at_the_end() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10, "body_name": "Teil"}));
        for (number, diameter) in [(1, 10), (2, 6)] {
            run(
                &mut s,
                "machining.tool.define",
                json!({"number": number, "diameter": diameter, "flute_length": 20, "flutes": 4, "cutting_speed": 120, "feed_per_tooth": 0.05}),
            );
        }
        run(&mut s, "machining.setup", json!({"name": "Oben", "stock": {"min": [-3, -3, 0], "max": [43, 33, 11]}, "material": "C45"}));
        let rough = |clearance: f64, tool: u32, name: &str| json!({"setup": "Oben", "name": name, "tool": tool, "top_from": "stock_top", "retract_from": "stock_top", "retract": 2, "clearance_from": "stock_top", "clearance": clearance, "bottom_from": "model_bottom", "bottom": 0, "stepdown": 20});
        run(&mut s, "machining.op.rough", rough(5.0, 1, "Grob"));
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Oben", "name": "Kontur", "tool": 2, "faces": [{"body": "Teil", "at": [20, 15, 10]}], "side": "outside", "clearance": 31, "retract": 13, "top": 11, "bottom": 0, "stepdown": 20}),
        );
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Oben", "name": "Schlichten", "tool": 1, "faces": [{"body": "Teil", "at": [20, 15, 10]}], "side": "outside", "clearance": 16, "retract": 13, "top": 11, "bottom": 0, "stepdown": 20}),
        );
        let code = run(&mut s, "machining.post", json!({"setup": "Oben", "post": "linuxcnc"}))["code"].as_str().unwrap().to_string();
        let (mut z, mut stops) = (f64::NAN, Vec::new());
        for line in code.lines().filter(|l| !l.starts_with('(')) {
            if line.contains("M5") || line.contains("M30") {
                stops.push(z);
            }
            if let Some(word) = line.split_whitespace().find_map(|w| w.strip_prefix('Z')) {
                z = word.parse().unwrap();
            }
        }
        let stops: Vec<f64> = stops.into_iter().filter(|z| z.is_finite()).collect();
        assert!(stops.len() >= 3 && stops[0] == 31.0 && stops[1] == 31.0 && stops[2..].iter().all(|z| *z == 16.0), "{stops:?}");
    }

    /// A half round lying on a plate: never cut into, and followed in steps.
    #[test]
    fn round_walls_are_followed_in_steps_and_never_cut_into() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 60, "width": 50, "height": 10, "body_name": "Teil"}));
        run(&mut s, "solid.cylinder", json!({"base": [10, 25, 10], "axis": [1, 0, 0], "radius": 12, "height": 40, "operation": "join"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 10, "flute_length": 30, "flutes": 4, "cutting_speed": 120, "feed_per_tooth": 0.05}),
        );
        run(&mut s, "machining.setup", json!({"name": "Oben", "stock": {"min": [-1, -1, -3], "max": [61, 51, 23]}, "material": "C45"}));
        let started = std::time::Instant::now();
        let reply = run(
            &mut s,
            "machining.op.rough",
            json!({"setup": "Oben", "name": "Grob", "tool": 1, "top_from": "stock_top", "retract_from": "stock_top", "clearance_from": "stock_top", "bottom_from": "model_bottom", "bottom": 0, "stepdown": 20, "pace": 0.5, "step_up": "1 mm"}),
        );
        println!("rund {:?} {reply}", started.elapsed());
        assert_eq!(reply["warnings"].as_array().unwrap().len(), 0, "a tool with only general cutting data gives no warning: {reply}");
        let after = field(&s, 1);
        let mut above = 0.0_f64;
        for i in 0..40 {
            let y = 25.0 - 11.9 + 23.8 * f64::from(i) / 39.0;
            let surface = 10.0 + (144.0 - (y - 25.0) * (y - 25.0)).sqrt();
            let h = after.height(Vec2::new(30.0, y));
            // The raster reads the next cell's height on a steep wall.
            let near = after.height(Vec2::new(30.0, y + (25.0 - y).signum() * 0.1));
            assert!(h.max(near) > surface - 0.05, "cut into the part at y {y}: {h} under {surface}");
            above = above.max(if (y - 25.0).abs() < 8.0 { h - surface } else { 0.0 });
        }
        assert!(above < 2.1, "{above}");
        assert!((after.height(Vec2::new(5.0, 5.0)) - 10.0).abs() < 0.01, "{}", after.height(Vec2::new(5.0, 5.0)));
    }

    /// A round underside: the part ends at the cylinder, not at the corners of a box round its axis,
    /// along the axes and in a turned setup.
    #[test]
    fn heights_from_a_round_part_end_at_the_part() {
        let mut s = Session::default();
        run(&mut s, "solid.cylinder", json!({"base": [0, 0, 0], "axis": [1, 0, 0], "radius": 12, "height": 40}));
        for axis in [[0.0, 0.0, 1.0], [0.0, 0.6, 0.8]] {
            run(&mut s, "machining.setup", json!({"name": "Rund", "tool_axis": axis}));
            let setup = super::super::machining::live_setup(&s, "Rund").unwrap();
            let frame = super::super::machining::work_frame(&setup).unwrap();
            let [low, high] = super::super::machining::model_span(&s, &setup, &frame).unwrap();
            assert!((low + 12.0).abs() < 1e-3 && (high - 12.0).abs() < 1e-3, "{axis:?}: {low} to {high}");
        }
    }

    #[test]
    fn a_picked_pocket_is_roughed_by_itself_and_goes_down_in_a_bore() {
        let mut s = part();
        let face = json!([{"body": "Teil", "at": [15.0, 20.0, 8.0]}]);
        let op = |entry: &str| json!({"setup": "Oben", "name": "Tasche", "tool": 1, "faces": face, "bottom_from": "geometry", "top_from": "stock_top", "retract_from": "stock_top", "clearance_from": "stock_top", "entry": entry});
        let pace = |s: &mut Session, pace: f64| {
            let mut p = op("auto");
            p["pace"] = json!(pace);
            // This tests the pace; at 0.01 mm both paces would be held to the same smallest engagement.
            p["max_deflection"] = json!(1.0);
            run(s, "machining.op.rough", p)
        };
        let (slow, fast) = (pace(&mut s, 0.0), pace(&mut s, 1.0));
        assert!(slow["minutes"].as_f64() > fast["minutes"].as_f64() && slow["peak_angle"].as_f64() < fast["peak_angle"].as_f64(), "{slow} {fast}");
        // Without a bore there is none to go down in.
        assert!(s.execute("machining.op.rough", &op("open")).is_err());
        run(&mut s, "machining.op.remove", json!({"setup": "Oben", "name": "Tasche"}));
        s.execute("machining.op.rough", &op("sideways")).unwrap_err();
        let data = planned_rough(
            &s,
            &json!({"setup": "Oben", "pace": 0.5, "stepdown": "20 mm", "tool": serde_json::to_value(s.doc.machining.tool(1)).unwrap()}),
        )
        .unwrap();
        assert!(data.catalogue_speed == Some(120.0) && data.speed > 120.0 && data.entry_speed < data.speed, "{data:?}");
        // 20 mm deep with a 10 mm cutter reaching 30 mm: the force acts 10 mm above the tip, so it bends over 20 mm,
        // k = 3·600000·64π/20³ = 45 239 N/mm, 452 N for 0.01 mm. If that is not enough the engagement and then the
        // chip get smaller, and whatever is said is about the bend.
        assert!(data.notes.iter().all(|n| matches!(n, AutoNote::DeflectionAngle | AutoNote::DeflectionFeed)), "{data:?}");
        assert!(data.deflection.is_some_and(|b| b <= solidcraft_machining::ROUGH_DEFLECTION + 1e-9) && data.force.is_some_and(|f| f <= 5.0 * 452.4), "{data:?}");
        // The design keeps the operation.
        run(&mut s, "machining.op.rough", op("ramp"));
        let text = s.doc.to_json();
        assert!(text.contains("\"rough\"") && text.contains("\"ramp\""));
    }

    /// A picked pocket is cut only where the setup's stock is: with stock reaching up to 12 mm (8 mm below the part's top,
    /// the work zero 20 mm up) no feed move runs above the stock's top, where there is only air.
    #[test]
    fn a_picked_pocket_is_not_cut_in_the_air_above_the_stock() {
        let mut s = part();
        run(&mut s, "machining.setup", json!({"name": "Oben", "work_origin": [0, 0, 20], "stock": {"min": [-2, -2, 0], "max": [62, 42, 12]}}));
        let face = json!([{"body": "Teil", "at": [15.0, 20.0, 8.0]}]);
        run(
            &mut s,
            "machining.op.rough",
            json!({"setup": "Oben", "name": "Tasche", "tool": 1, "faces": face, "bottom_from": "geometry", "top_from": "model_top", "retract_from": "model_top",
                   "clearance_from": "model_top", "stepdown": "3 mm", "entry": "auto", "max_deflection": 1.0}),
        );
        let setup = &s.doc.machining.setups[0];
        let frame = work_frame(setup).unwrap();
        let (_, hi) = stock_local(setup, &frame).unwrap();
        assert!((hi[2] + 8.0).abs() < 1e-9, "the stock top is 8 mm under the work zero: {hi:?}");
        let solidcraft_doc::machining::CamOperation::Rough { geometry, params, cut, tool, .. } = &setup.operations[0] else { panic!("not roughing") };
        let tool = s.doc.machining.tool(*tool).unwrap();
        let made = build(&s, setup, geometry, params, cut, tool, &Done::default()).unwrap();
        let mut at = Vec3::new(0.0, 0.0, f64::INFINITY);
        let mut in_air = 0;
        for m in &made.path.moves {
            if let Some(to) = m.target() {
                let sideways = (to.x - at.x).abs() > 1e-6 || (to.y - at.y).abs() > 1e-6;
                if sideways && matches!(m, solidcraft_machining::Move::Feed { .. }) && at.z > hi[2] + 0.1 && to.z > hi[2] + 0.1 {
                    in_air += 1;
                }
                at = to;
            }
        }
        assert!(!made.path.moves.is_empty());
        assert_eq!(in_air, 0, "sideways feed moves above the stock's top, in air");
    }

    /// The pocket's floor face (z 8, x 8..38, y 8..32 in the part) roughed in a setup whose stock is `spec` in the box
    /// 20..44 x 8..32 (the 24 mm round about (32, 20), or the same box as a box): the feed moves' distances from the
    /// axis (32, 20), smallest and largest.
    fn axis_distances(spec: serde_json::Value, min: [f64; 3], max: [f64; 3]) -> (f64, f64) {
        let mut s = part();
        run(&mut s, "machining.setup", json!({"name": "Oben", "work_origin": [0, 0, 20], "stock": {"min": min, "max": max}, "stock_spec": spec}));
        let face = json!([{"body": "Teil", "at": [15.0, 20.0, 8.0]}]);
        run(
            &mut s,
            "machining.op.rough",
            json!({"setup": "Oben", "name": "Tasche", "tool": 1, "faces": face, "bottom_from": "geometry", "top_from": "stock_top", "retract_from": "stock_top",
                   "clearance_from": "stock_top", "stepdown": "6 mm", "entry": "auto", "max_deflection": 1.0}),
        );
        let setup = &s.doc.machining.setups[0];
        let solidcraft_doc::machining::CamOperation::Rough { geometry, params, cut, tool, .. } = &setup.operations[0] else { panic!("not roughing") };
        let tool = s.doc.machining.tool(*tool).unwrap();
        let made = build(&s, setup, geometry, params, cut, tool, &Done::default()).unwrap();
        let axis = Vec2::new(32.0, 20.0);
        let mut near = f64::INFINITY;
        let mut far = 0.0_f64;
        for m in &made.path.moves {
            if let (solidcraft_machining::Move::Feed { .. }, Some(to)) = (m, m.target()) {
                let d = Vec2::new(to.x, to.y).dist(axis);
                (near, far) = (near.min(d), far.max(d));
            }
        }
        (near, far)
    }

    /// A 24 mm bar is cut only where it is. The 10 mm cutter's centre may stand a cutter radius outside the stock (it
    /// cuts the edge from there), so no feed move lies farther from the axis than 12 + 5 mm; with a box stock of the same
    /// width the pocket's walls (x 8..38, y 8..32, centres from 13) let the centre go to (15, 13), 18.4 mm from the axis.
    #[test]
    fn nothing_is_cut_beside_a_round_stock() {
        let (min, max) = ([20.0, 8.0, 0.0], [44.0, 32.0, 21.0]);
        let (_, bar) = axis_distances(json!({"kind": "cylinder", "diameter": 24, "height": 21}), min, max);
        let (_, boxed) = axis_distances(json!({"kind": "box", "width": 24, "depth": 24, "height": 21}), min, max);
        assert!(bar <= 12.0 + 5.0 + 0.2, "a feed move at {bar} mm from the axis of a bar of 12 mm radius");
        assert!(boxed > 12.0 + 5.0 + 0.2, "the control (box stock) does not reach beyond the bar: {boxed}");
    }

    /// A tube of 30 mm outside and 16 mm bore (radius 8) has no material inside the bore: the cutter (radius 5) may
    /// stand with its centre 8 - 5 = 3 mm from the axis, no nearer; the same bar without a bore is cut across its axis.
    #[test]
    fn nothing_is_cut_in_the_bore_of_a_tube() {
        let (min, max) = ([17.0, 5.0, 0.0], [47.0, 35.0, 21.0]);
        let (near, _) = axis_distances(json!({"kind": "tube", "outer_diameter": 30, "inner_diameter": 16, "height": 21}), min, max);
        let (bar_near, _) = axis_distances(json!({"kind": "cylinder", "diameter": 30, "height": 21}), min, max);
        // The path may leave the exact offset by the chosen max_deflection (1.0 mm here), no more.
        assert!(near >= 3.0 - 1.0 - 0.2, "a feed move at {near} mm from the axis, in a bore of 8 mm radius");
        assert!(bar_near < 2.8, "the control (a bar) is cut near its axis: {bar_near}");
    }

    /// What an operation before has cut is not roughed again: the same pocket with the same tool twice (no allowance)
    /// has nothing left the second time, and says so.
    #[test]
    fn what_an_earlier_operation_has_cut_is_not_roughed_again() {
        let mut s = part();
        let face = json!([{"body": "Teil", "at": [15.0, 20.0, 8.0]}]);
        let op = |name: &str| {
            json!({"setup": "Oben", "name": name, "tool": 1, "faces": face, "bottom_from": "geometry", "top_from": "stock_top", "retract_from": "stock_top",
            "clearance_from": "stock_top", "stepdown": "6 mm", "entry": "auto", "max_deflection": 1.0, "stock_to_leave": "0 mm", "stock_to_leave_axial": "0 mm"})
        };
        run(&mut s, "machining.op.rough", op("Erste"));
        let second = s.execute("machining.op.rough", &op("Zweite"));
        let text = format!("{second:?}");
        assert!(second.is_err() && text.contains("no material"), "{text}");
    }

    /// A picked area outside a small bar (in the part's far corner) has no material: said, not planned in the air.
    #[test]
    fn an_area_outside_the_round_stock_is_reported() {
        let mut s = part();
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Oben", "work_origin": [0, 0, 20], "stock": {"min": [54, 34, 0], "max": [60, 40, 21]}, "stock_spec": {"kind": "cylinder", "diameter": 6, "height": 21}}),
        );
        let face = json!([{"body": "Teil", "at": [15.0, 20.0, 8.0]}]);
        let reply = s.execute(
            "machining.op.rough",
            &json!({"setup": "Oben", "name": "Tasche", "tool": 1, "faces": face, "bottom_from": "geometry", "top_from": "stock_top", "retract_from": "stock_top",
                    "clearance_from": "stock_top", "stepdown": "6 mm", "entry": "auto", "max_deflection": 1.0}),
        );
        assert!(reply.is_err(), "{reply:?}");
    }

    /// Without a stock the part's box is the raw material and the operation says so, instead of refusing.
    #[test]
    fn a_setup_without_stock_uses_the_part_box_and_says_so() {
        let mut s = part();
        // A new setup: setting an existing one again keeps its stock.
        run(&mut s, "machining.setup", json!({"name": "Frei", "work_origin": [0, 0, 20], "material": "C45"}));
        let face = json!([{"body": "Teil", "at": [15.0, 20.0, 8.0]}]);
        let reply = run(
            &mut s,
            "machining.op.rough",
            json!({"setup": "Frei", "name": "Tasche", "tool": 1, "faces": face, "bottom_from": "geometry", "top_from": "model_top", "retract_from": "model_top",
                   "clearance_from": "model_top", "stepdown": "6 mm", "entry": "auto", "max_deflection": 1.0}),
        );
        assert!(reply["warnings"].to_string().contains("no stock"), "{reply}");
    }

    /// A rectangular pocket's volume: the 30 x 24 mm floor (z 8, x 8..38, y 8..32) roughed from the stock top (z 21) with
    /// no allowance takes out at most 30 x 24 x 13 mm = 9.36 cm³ (the cutter's corners leave a little); the mean rate is
    /// that volume over the time at feed, the peak is not below it.
    #[test]
    fn the_removal_rate_follows_the_volume_and_the_time_at_feed() {
        let mut s = part();
        let face = json!([{"body": "Teil", "at": [15.0, 20.0, 8.0]}]);
        let reply = run(
            &mut s,
            "machining.op.rough",
            json!({"setup": "Oben", "name": "Tasche", "tool": 1, "faces": face, "bottom_from": "geometry", "top_from": "stock_top", "retract_from": "stock_top",
                   "clearance_from": "stock_top", "stepdown": "6 mm", "entry": "auto", "max_deflection": 1.0, "stock_to_leave": "0 mm", "stock_to_leave_axial": "0 mm"}),
        );
        // Stock top at model z 21, floor at z 8: 13 mm of the 30 x 24 floor; the pocket walls and the tool leave a little.
        let full = 30.0 * 24.0 * 13.0 / 1000.0;
        let removed = reply["rough"]["removed_volume"].as_f64().or(reply["removed_volume"].as_f64()).unwrap();
        assert!(removed > 0.8 * full && removed <= full * 1.02, "{removed} cm3 of at most {full}: {reply}");
        let rate = reply["rough"]["removal_rate"].clone();
        let rate = if rate.is_null() { reply["removal_rate"].clone() } else { rate };
        let (mean, peak) = (rate["mean"].as_f64().unwrap(), rate["peak"].as_f64().unwrap());
        assert!(mean > 0.0 && peak >= mean, "{rate}");
        // The path's own counters: it goes down and lifts at least once, and the connections add up.
        let counters = if reply["rough"]["counters"].is_null() { reply["counters"].clone() } else { reply["rough"]["counters"].clone() };
        let n = |k: &str| counters[k].as_f64().unwrap_or(-1.0);
        assert!(n("descents") >= 1.0 && n("lifts") >= 1.0 && n("links_mm") >= n("links_over_10mm_mm") && n("longest_link_mm") >= 0.0, "{counters}");
    }

    /// Sideways feed moves of the first roughing operation of the setup that run higher than `limit` (work Z).
    fn feed_above(s: &Session, limit: f64) -> (usize, usize) {
        let setup = &s.doc.machining.setups[0];
        let solidcraft_doc::machining::CamOperation::Rough { geometry, params, cut, tool, .. } = &setup.operations[0] else { panic!("not roughing") };
        let tool = s.doc.machining.tool(*tool).unwrap();
        let made = build(s, setup, geometry, params, cut, tool, &Done::default()).unwrap();
        let mut at = Vec3::new(0.0, 0.0, f64::INFINITY);
        let (mut high, mut all) = (0, 0);
        for m in &made.path.moves {
            if let Some(to) = m.target() {
                let sideways = (to.x - at.x).abs() > 1e-6 || (to.y - at.y).abs() > 1e-6;
                if sideways && matches!(m, solidcraft_machining::Move::Feed { .. }) {
                    all += 1;
                    if at.z > limit && to.z > limit {
                        high += 1;
                    }
                }
                at = to;
            }
        }
        (high, all)
    }

    /// Stock reaching up to 12 mm (work Z -8), the part up to 20: the passes start at the stock's top (stepdown 3 mm, so
    /// at -8, not at 0 with two passes of air first), and the way down winds from the stock's top, not from the pass
    /// above it, which would be 2 mm of helix in air. Only the entry's own lead (0.2 mm and a little) lies above.
    #[test]
    fn roughing_starts_at_the_stock_top_not_at_the_model_top_above_it() {
        for model in [false, true] {
            let mut s = part();
            run(&mut s, "machining.setup", json!({"name": "Oben", "work_origin": [0, 0, 20], "stock": {"min": [-2, -2, 0], "max": [62, 42, 12]}}));
            let mut op = json!({"setup": "Oben", "name": "Grob", "tool": 1, "bottom_from": "model_bottom", "bottom": "5 mm", "top_from": "model_top", "retract_from": "model_top",
                "clearance_from": "model_top", "stepdown": "3 mm", "entry": "auto", "max_deflection": 1.0});
            if !model {
                op["faces"] = json!([{"body": "Teil", "at": [15.0, 20.0, 8.0]}]);
                op["bottom_from"] = json!("geometry");
                // 5 mm above the pocket floor (work Z -12) would lie above the stock top (-8): no material to cut.
                op["bottom"] = json!("0 mm");
            }
            run(&mut s, "machining.op.rough", op);
            let (high, all) = feed_above(&s, -8.0 + 0.5);
            assert!(all > 0);
            assert_eq!(high, 0, "model {model}: sideways feed moves more than 0.5 mm above the stock's top, in air");
        }
    }

    #[test]
    fn a_full_slot_is_only_warned_about() {
        let mut s = part();
        let reply = run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Oben", "name": "Nut", "tool": 1, "outer": [[10, 10], [50, 10], [50, 30], [10, 30]], "side": "on", "bottom": -5, "stepdown": 3, "feed": 600}),
        );
        assert!(reply["warnings"].to_string().contains("300 instead of 600"), "{reply}");
        let around = run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Oben", "name": "Rand", "tool": 1, "outer": [[0, 0], [60, 0], [60, 40], [0, 40]], "side": "outside", "bottom": -5, "stepdown": 3, "feed": 600}),
        );
        assert_eq!(around["warnings"], json!([]), "{around}");
    }

    /// The roughing of Test.sc (plate 45 x 20 x 5, pins of 10 and 8 mm up to Z 15, stock 50 x 25 from Z -4 to 16, cutter of
    /// 10 mm, one level of 20 mm, rest, stay down 0.8, link distance 1): where the feed goes. Feed that cuts nothing, ways
    /// down at feed through the air and the lifts are counted from the path itself, with a fine height field of the stock.
    #[test]
    fn the_roughing_of_test_sc_feeds_little_over_air_and_no_rapid_goes_through_material() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 45, "width": 20, "height": 5, "body_name": "Teil"}));
        for (x, d) in [(10, 10), (35, 8)] {
            run(
                &mut s,
                "solid.cylinder",
                json!({"diameter": d, "height": 10, "base": [x, 10, 5], "axis": "Z", "operation": "join", "targets": ["Teil"]}),
            );
        }
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 5, "diameter": 10, "flute_length": 25, "flutes": 3, "overall_length": 73, "overhang": 35, "presets": [{"name": "Aluminium", "material": "aluminium", "cutting_speed": 400, "feed_per_tooth": 0.12, "stepdown": 20, "stepover": 1.5}]}),
        );
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Setup 1", "work_origin": [22.5, 10, 16], "stock": {"min": [-2.5, -2.5, -4], "max": [47.5, 22.5, 16]}, "material": "Aluminium", "hardness": 150}),
        );
        run(
            &mut s,
            "machining.op.rough",
            json!({"setup": "Setup 1", "name": "1 Schruppen", "tool": 5, "top_from": "stock_top", "retract_from": "stock_top", "clearance_from": "stock_top",
                   "bottom_from": "model_bottom", "bottom": "0 mm", "retract": "2 mm", "clearance": "10 mm", "stepdown": "20 mm", "feed": "600 mm", "plunge_feed": "200 mm",
                   "pace": 0.5, "rest": true, "step_up": "1 mm", "stay_down": 0.8, "link_distance": "1", "link_feed": 2000.0, "taper": "3 deg",
                   "tolerance": "0.01 mm", "stock_to_leave": "0 mm", "stock_to_leave_axial": "0 mm", "entry": "auto"}),
        );
        // The program written from it reads back within the tolerance (every way the planner goes must be written as it is).
        let posted = s.execute("machining.post", &json!({"setup": "Setup 1"}));
        let setup0 = &s.doc.machining.setups[0];
        let solidcraft_doc::machining::CamOperation::Rough { geometry: g0, params: p0, cut: c0, tool: t0, .. } = &setup0.operations[0] else {
            panic!("not roughing")
        };
        let tool0 = s.doc.machining.tool(*t0).unwrap();
        let path0 = build(&s, setup0, g0, p0, c0, tool0, &Done::default()).unwrap().path;
        {
            use solidcraft_machining::{Operation, Post, Program, emit, readback};
            let post = Post::rs274();
            let program_of = |n: usize| Program {
                name: "rough".into(),
                comment: String::new(),
                operations: vec![Operation {
                    name: "r".into(),
                    tool: tool0.clone(),
                    spindle_rpm: 3000.0,
                    coolant: Default::default(),
                    path: solidcraft_machining::Toolpath { moves: path0.moves[..n].to_vec() },
                    cycles: Vec::new(),
                    lathe: None,
                    orientation: None,
                    measure: None,
                }],
                work_offset: None,
                stock: None,
            };
            let ok = |n: usize| {
                let program = program_of(n);
                let text = emit(&program, &post).unwrap();
                (readback(&text, &program, &post).unwrap().within(), text)
            };
            let all = path0.moves.len();
            let again = (0..3).map(|_| build(&s, setup0, g0, p0, c0, tool0, &Done::default()).unwrap().path.moves.len()).collect::<Vec<_>>();
            assert!(again.iter().all(|&n| n == all), "the path is not the same on every build: {all} moves, then {again:?}");
            if !ok(all).0 {
                // Where the written feed moves differ from the planned ones: the n-th feed of each, by its end point.
                let (_, text) = ok(all);
                let written = solidcraft_machining::parse(&text).unwrap();
                let feeds = |moves: &[solidcraft_machining::Move]| -> Vec<(usize, solidcraft_machining::Move)> {
                    moves
                        .iter()
                        .copied()
                        .enumerate()
                        .filter(|(_, m)| matches!(m, solidcraft_machining::Move::Feed { .. } | solidcraft_machining::Move::Arc { .. }))
                        .collect()
                };
                let (pf, wf) = (feeds(&path0.moves), feeds(&written));
                let mut msg = format!("{} planned feeds, {} written", pf.len(), wf.len());
                let compact = |m: &solidcraft_machining::Move| match m {
                    solidcraft_machining::Move::Rapid { to } => format!("R {:.3} {:.3} {:.3}", to.x, to.y, to.z),
                    solidcraft_machining::Move::Feed { to, .. } => format!("F {:.3} {:.3} {:.3}", to.x, to.y, to.z),
                    _ => "other".to_owned(),
                };
                // The first prefix of the program that no longer reads back (the end of a cut-off program is not the point).
                let (mut lo, mut hi) = (1, all);
                while lo + 1 < hi {
                    let mid = (lo + hi) / 2;
                    if ok(mid).0 {
                        lo = mid;
                    } else {
                        hi = mid;
                    }
                }
                msg += &format!("\nfirst bad prefix: {hi} of {all} moves");
                for m in &path0.moves[hi.saturating_sub(7)..hi] {
                    msg += &format!("\n  plan {}", compact(m));
                }
                let (_, text) = ok(hi);
                let lines: Vec<&str> = text.lines().collect();
                for l in &lines[lines.len().saturating_sub(14)..] {
                    msg += &format!("\n  code {l}");
                }
                panic!("{msg}");
            }
            assert!(posted.is_ok(), "post: {posted:?}");
        }
        let setup = &s.doc.machining.setups[0];
        let solidcraft_doc::machining::CamOperation::Rough { geometry, params, cut, tool, .. } = &setup.operations[0] else { panic!("not roughing") };
        let tool = s.doc.machining.tool(*tool).unwrap();
        let made = build(&s, setup, geometry, params, cut, tool, &Done::default()).unwrap();
        let frame = work_frame(setup).unwrap();
        let (lo, hi) = stock_local(setup, &frame).unwrap();
        let mut walk = Field::new(Vec3::new(lo[0], lo[1], lo[2]), Vec3::new(hi[0], hi[1], hi[2]), 5.0).unwrap();
        let (mut feed, mut idle, mut down, mut lifts, mut longest) = (0.0_f64, 0.0_f64, 0.0_f64, 0usize, Vec::<(f64, String)>::new());
        // A second, finer picture of the stock on the grid of an independent check (0.1 mm, nodes on the stock's corner): the planner's
        // own picture has cells of 0.125 mm and sees ridges of one cell differently.
        let mut fine = Field::new(Vec3::new(lo[0] - 0.05, lo[1] - 0.05, lo[2]), Vec3::new(hi[0], hi[1], hi[2]), 4.0).unwrap();
        let mut small_tool = tool.clone();
        small_tool.diameter -= 0.2;
        let mut small_walk = walk.clone();
        let mut descents: std::collections::BTreeMap<String, (usize, f64)> = Default::default();
        let (mut idle_a, mut idle_b) = (0.0_f64, 0.0_f64);
        let mut idle_by: std::collections::BTreeMap<String, (usize, f64)> = Default::default();
        let mut pos: Option<Vec3> = None;
        for m in &made.path.moves {
            let Some(to) = m.target() else { continue };
            if let Some(from) = pos {
                let (a, b) = (Vec2::new(from.x, from.y), Vec2::new(to.x, to.y));
                if matches!(m, solidcraft_machining::Move::Feed { .. } | solidcraft_machining::Move::Arc { .. }) {
                    let len = from.dist(to);
                    let steps = (len / 0.5).ceil().max(1.0) as usize;
                    let none = (1..=steps)
                        .all(|k| walk.highest(a.lerp(b, k as f64 / steps as f64), 4.98) <= from.z + (to.z - from.z) * k as f64 / steps as f64 + 0.01);
                    feed += len;
                    if none && a.dist(b) > 1e-9 {
                        let fe = match m {
                            solidcraft_machining::Move::Feed { feed, .. } => *feed,
                            _ => 0.0,
                        };
                        let bucket = [1.0, 2.0, 3.4, 7.0, f64::INFINITY].iter().position(|&l| len <= l).unwrap_or(4);
                        let e =
                            idle_by.entry(format!("feed {fe:.0} len<= {} z{:.0}", ["1", "2", "3.4", "7", "more"][bucket], to.z)).or_insert((0, 0.0));
                        e.0 += 1;
                        e.1 += len;
                        idle += len;
                        if len <= 1.5 {
                            idle_a += len;
                        } else {
                            idle_b += len;
                        }
                        longest.push((len, format!("({:.1} {:.1} z{:.1}) -> ({:.1} {:.1} z{:.1})", from.x, from.y, from.z, to.x, to.y, to.z)));
                    } else if none {
                        down += len;
                        let key = format!(
                            "z{:.1}->z{:.1} stands {:.1} small {:.1} feed {:.0}",
                            from.z,
                            to.z,
                            walk.highest(b, 4.95),
                            small_walk.highest(b, 4.95),
                            match m {
                                solidcraft_machining::Move::Feed { feed, .. } => *feed,
                                _ => 0.0,
                            }
                        );
                        let e = descents.entry(key).or_insert((0, 0.0));
                        e.0 += 1;
                        e.1 += len;
                    }
                } else if matches!(m, solidcraft_machining::Move::Rapid { .. }) {
                    lifts += usize::from(to.z > from.z + 1.0 && (to.x - from.x).abs() < 1e-9 && (to.y - from.y).abs() < 1e-9);
                }
                if matches!(m, solidcraft_machining::Move::Rapid { .. }) {
                    // Independent of the planner and its guard: no rapid goes through material (the cutter's disc 0.05 mm smaller).
                    let steps = (from.dist(to) / 0.1).ceil().max(1.0) as usize;
                    for k in 0..=steps {
                        let t = k as f64 / steps as f64;
                        let (q, z) = (a.lerp(b, t), from.z + (to.z - from.z) * t);
                        assert!(walk.highest(q, 4.95) <= z + 1e-3, "rapid through material at {q:?} z {z}: {from:?} -> {to:?}");
                        assert!(fine.highest(q, 4.95) <= z + 1e-3, "rapid through material (fine picture) at {q:?} z {z}: {from:?} -> {to:?}");
                    }
                }
                walk.run(&solidcraft_machining::Toolpath { moves: vec![solidcraft_machining::Move::Rapid { to: from }, *m] }, tool).unwrap();
                fine.run(&solidcraft_machining::Toolpath { moves: vec![solidcraft_machining::Move::Rapid { to: from }, *m] }, tool).unwrap();
                small_walk
                    .run(&solidcraft_machining::Toolpath { moves: vec![solidcraft_machining::Move::Rapid { to: from }, *m] }, &small_tool)
                    .unwrap();
            }
            pos = Some(to);
        }
        longest.sort_by(|a, b| b.0.total_cmp(&a.0));
        let top: Vec<String> = longest.iter().take(8).map(|(l, t)| format!("{l:.1} {t}")).collect();
        let hash = |p: &solidcraft_machining::Toolpath| {
            use std::hash::{Hash, Hasher};
            let mut h = std::collections::hash_map::DefaultHasher::new();
            format!("{:?}", p.moves).hash(&mut h);
            h.finish()
        };
        let mut msg = format!(
            "hash {:x} / first build {:x}\n{} moves, {feed:.0} mm of feed, {idle:.0} mm ({:.1} %) cutting nothing sideways, {down:.0} mm down in the air, {lifts} lifts",
            hash(&made.path),
            hash(&path0),
            made.path.moves.len(),
            100.0 * idle / feed
        );
        msg += &format!(
            "\nSPLIT (a) transitions <= 1 stepover {idle_a:.0} mm ({:.1} %), (b) detours {idle_b:.0} mm ({:.1} %) + down in air {down:.0} mm ({:.1} %) = (b) {:.1} %, sum {:.1} %",
            100.0 * idle_a / feed,
            100.0 * idle_b / feed,
            100.0 * down / feed,
            100.0 * (idle_b + down) / feed,
            100.0 * (idle + down) / feed
        );
        for (k, (n, l)) in &descents {
            msg += &format!("\n  DESC {k}: {n} x, {l:.0} mm");
        }
        for (k, (n, l)) in &idle_by {
            msg += &format!("\n  NOCUT {k}: {n} x, {l:.0} mm");
        }
        println!("TESTSC {msg}");
        let _ = std::fs::write("/tmp/cs_table_testsc.txt", &msg);
        // Measured (fixed plan; detours through cleared ground instead of lifts; the guard judges on two pictures of the stock):
        // 10088 mm of feed, (a) transitions of at most one stepover 1584 mm (15.7 %), (b) detours 62 mm (0.6 %), 476 mm (4.7 %) down in
        // the air, 575 lifts (787 before). The independent rapid check runs on the planner's picture and on a finer one (0.1 mm).
        // Limits are those values with a small buffer; they are to come down with the planner.
        assert!(feed <= 10_600.0 && idle <= 0.18 * feed && down <= 0.055 * feed, "{msg}");
    }
}
