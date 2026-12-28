//! `machining.turn.simulate`: the turning operations of a setup run in order on the stock as a solid
//! of revolution (the machining crate's `turn_simulate`): the remaining profile after every operation,
//! the collisions of cutter and holder with the material and the chuck, the volume taken, and the
//! deviation from the finished contour. Read only: nothing is stored and the operations are planned
//! again as `machining.toolpaths` plans them.

use serde_json::Value;
use solidcraft_doc::Expr;
use solidcraft_doc::machining::{CamGrooveOrientation, CamOperation, CamTurnSide};
use solidcraft_machining::turn_simulate::{Collision, Compare, Contour, Cutter, CutterSpec, Deviating, Lathe, Options, Run};
use solidcraft_machining::turn_tool::{TurnSide, turn_tool};
use solidcraft_machining::workholding::{HoldEnd, ZoneRole};
use solidcraft_machining::{Move, Tool};

use super::CommandSpec;
use super::machining::live_setup;
use super::machining_turn::turn_geometry;
use super::machining_turn_ops::{build, len};
use crate::params::{bad, bool_, num, str_};
use crate::schema::machining::{
    TurnCutterOutline, TurnSimCollision, TurnSimDeviation, TurnSimOp, TurnSimRegion, TurnSimRun, TurnSimulateParams, TurnSimulateResult,
};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};

const CONTRACT: TypedContract<TurnSimulateParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[CommandSpec::new("machining.turn.simulate", "Turn Simulation", crate::checked!("machining.turn.simulate", simulate_cmd))
    .icon("settings")
    .noundo()
    .contract(&CONTRACT)
    .output(output_schema_for::<TurnSimulateResult>)
    .params(
        "setup; until? (name of the last operation to run); cell? (mm, column width along the axis, default 0.1); tolerance? (mm, how deep a cutter or holder may stand in material or the chuck, default 0.05); \
         deviation_tolerance? (mm, default 0.15, not below the cell); allowance? (mm left on the contour on purpose; default: the last operation's when it is a roughing, else 0); \
         holder_length? (mm the holder reaches behind the tip, default 50: an assumption, the tool data has no head geometry); max_runs? (default 300); steps? (default true: profile after every operation). \
         The stock is a solid of revolution (cylinder, tube, a box as its hull cylinder); every turning operation of the setup (face, rough, finish, groove, part, drill, thread) cuts it with the shape of its insert, \
         blade, drill or thread tool; milling operations are skipped. A collision is reported and the run goes on: rapid_in_material, holder_in_material, tool_/holder_in_grip|jaws|chuck_body. \
         A holder is only checked where the tool has a shank width (else a note says so). \
         → {setup, cell, stock_volume, remaining_volume, removed_volume, operations: [{name, kind, tool, removed_volume, volume_after, collisions, outline: [[z, r]], bore, runs: [{z_from, z_to, rings: [[r_in, r_out]]}], notes, cutter?: {body, holder: [[dr, dz]]} (the cutter as the simulation checks it, offsets from the programmed point)}], \
         collisions: [{operation, move_index, kind, rapid, at: [r, z], depth, message}], deviation: {max_rest, max_overcut, rest_volume, overcut_volume, regions: [{kind: rest|overcut, z_from, z_to, max, at}], ...}, warnings}",
    )];

/// The expression a parameter is written as: a number or text.
fn expr_of(p: &Value, key: &str) -> Option<Expr> {
    match p.get(key)? {
        Value::Number(n) => Some(Expr::new(n.to_string())),
        Value::String(t) => Some(Expr::new(t.clone())),
        _ => None,
    }
}

fn length(s: &Session, p: &Value, key: &str, lo: f64, hi: f64) -> std::result::Result<Option<f64>, String> {
    let Some(e) = expr_of(p, key) else { return Ok(None) };
    let v = len(s, &e, key)?;
    if v < lo || v > hi {
        return Err(format!("{key} must be between {lo} and {hi} mm (got {v})"));
    }
    Ok(Some(v))
}

fn side(s: CamTurnSide) -> TurnSide {
    match s {
        CamTurnSide::Outside => TurnSide::Outside,
        CamTurnSide::Inside => TurnSide::Inside,
    }
}

fn kind_of(op: &CamOperation) -> &'static str {
    match op {
        CamOperation::TurnFace { .. } => "face",
        CamOperation::TurnRough { .. } => "rough",
        CamOperation::TurnFinish { .. } => "finish",
        CamOperation::TurnGroove { .. } => "groove",
        CamOperation::TurnPart { .. } => "part",
        CamOperation::TurnDrill { .. } => "drill",
        CamOperation::TurnThread { .. } => "thread",
        CamOperation::TurnDriven { .. } => "driven",
        _ => "other",
    }
}

/// The cutter an operation's tool makes, and the side it works on.
fn cutter_of(
    op: &CamOperation,
    tool: &Tool,
    path: &solidcraft_machining::Toolpath,
    holder_length: f64,
) -> std::result::Result<(CutterSpec, TurnSide), String> {
    let data = tool.turning.as_ref();
    let blade = |axial: bool| -> std::result::Result<CutterSpec, String> {
        let d = data.ok_or_else(|| format!("tool {} has no insert data", tool.number))?;
        let width = d.groove_width.or(d.insert.edge_length).ok_or_else(|| format!("tool {}: the insert width is unknown", tool.number))?;
        Ok(CutterSpec::Blade { width, rho: d.insert.corner_radius.unwrap_or(0.0), axial })
    };
    match op {
        CamOperation::TurnFace { params, .. } | CamOperation::TurnRough { params, .. } | CamOperation::TurnFinish { params, .. } => {
            let sd = side(params.side);
            let tt = turn_tool(tool, sd).map_err(|e| e.to_string())?;
            let shank = tt.turning.holder.shank_width.or(tool.shank_diameter);
            Ok((CutterSpec::Insert { wedge: tt.wedge, orientation: tt.orientation, shank, holder_length }, sd))
        }
        CamOperation::TurnGroove { params, .. } => Ok((blade(params.orientation == CamGrooveOrientation::Axial)?, side(params.side))),
        CamOperation::TurnPart { .. } => Ok((blade(false)?, TurnSide::Outside)),
        CamOperation::TurnDrill { .. } => {
            Ok((CutterSpec::Drill { diameter: tool.diameter, tip_angle: tool.tip_angle.unwrap_or(118.0) }, TurnSide::Outside))
        }
        CamOperation::TurnThread { params, .. } => {
            let lead = path.moves.iter().find_map(|m| if let Move::Thread { lead, .. } = m { Some(*lead) } else { None }).unwrap_or(1.0);
            let pitch = lead / f64::from(params.starts.max(1));
            let angle =
                data.and_then(|d| d.thread_profile).unwrap_or(solidcraft_machining::turning::ThreadProfile::IsoMetric).angle().unwrap_or(60.0);
            Ok((CutterSpec::Thread { angle, pitch }, side(params.side)))
        }
        _ => Err("not a turning operation".into()),
    }
}

/// The outline of the outside, and of the bore, of runs: `[z, r]`, stepping at every change.
fn outlines(runs: &[Run]) -> (Vec<[f64; 2]>, Vec<[f64; 2]>) {
    let trace = |pick: &dyn Fn(&Run) -> Option<f64>| {
        let mut out: Vec<[f64; 2]> = Vec::new();
        for run in runs {
            let Some(r) = pick(run) else { continue };
            for z in [run.z0, run.z1] {
                if out.last().is_some_and(|l| (l[0] - z).abs() < 1e-12 && (l[1] - r).abs() < 1e-12) {
                    continue;
                }
                out.push([z, r]);
            }
        }
        // Points on a straight line along z carry nothing.
        let mut slim: Vec<[f64; 2]> = Vec::new();
        for p in out {
            if slim.len() >= 2 {
                let (a, b) = (slim[slim.len() - 2], slim[slim.len() - 1]);
                if (a[1] - b[1]).abs() < 1e-12 && (b[1] - p[1]).abs() < 1e-12 {
                    slim.pop();
                }
            }
            slim.push(p);
        }
        slim
    };
    let outer = trace(&|r| r.rings.iter().map(|x| x.1).fold(None, |a: Option<f64>, v| Some(a.map_or(v, |a| a.max(v)))));
    let bore = trace(&|r| r.rings.first().map(|x| x.0).filter(|v| *v > 1e-9));
    (outer, bore)
}

fn runs_json(runs: &[Run]) -> Vec<TurnSimRun> {
    runs.iter().map(|r| TurnSimRun { z_from: r.z0, z_to: r.z1, rings: r.rings.iter().map(|x| [x.0, x.1]).collect() }).collect()
}

/// The profile of the material as it is now.
fn fill(entry: &mut TurnSimOp, lathe: &Lathe, max_runs: usize) {
    let runs = lathe.runs(0.0, max_runs);
    let (outline, bore) = outlines(&runs);
    entry.outline = outline;
    entry.bore = bore;
    entry.runs = runs_json(&runs);
}

fn collision_json(c: &Collision, name: &str) -> TurnSimCollision {
    let kind = c.kind.name();
    let what = match kind {
        "rapid_in_material" => "the cutter in a rapid move runs into material",
        "holder_in_material" => "the holder runs into material",
        k if k.starts_with("tool_") => "the cutter runs into the workholding",
        _ => "the holder runs into the workholding",
    };
    TurnSimCollision {
        operation: name.into(),
        move_index: c.mv as u32,
        kind: kind.into(),
        rapid: c.rapid,
        at: c.at,
        depth: c.depth,
        message: format!("{name}, move {}: {what} ({kind}) at r {:.3}, z {:.3}, {:.3} mm deep", c.mv, c.at[0], c.at[1], c.depth),
    }
}

fn simulate_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.turn.simulate";
    let params: TurnSimulateParams = serde_json::from_value(p.clone()).map_err(|e| bad(cmd, e.to_string()))?;
    let setup = live_setup(s, &params.setup).map_err(|e| bad(cmd, e))?;
    let geo = turn_geometry(s, &setup, None).map_err(|e| bad(cmd, e))?;
    let (_, rect) = geo.stock.ok_or_else(|| {
        bad(cmd, "the setup has no stock the turning profile can use: define a cylinder or tube stock (or a box) with machining.setup")
    })?;
    let mut warnings = geo.warnings.clone();
    let cell = length(s, p, "cell", 0.01, 100.0).map_err(|e| bad(cmd, e))?.unwrap_or_else(|| Options::cell_for(rect.z1 - rect.z0));
    let tolerance = length(s, p, "tolerance", 0.0, 10.0).map_err(|e| bad(cmd, e))?.unwrap_or(0.05);
    let dev_tol = length(s, p, "deviation_tolerance", 0.0, 100.0).map_err(|e| bad(cmd, e))?.unwrap_or(0.15);
    let holder_length = length(s, p, "holder_length", 0.1, 1000.0).map_err(|e| bad(cmd, e))?.unwrap_or(50.0);
    let allowance_given = length(s, p, "allowance", 0.0, 1000.0).map_err(|e| bad(cmd, e))?;
    let max_runs = match num(p, "max_runs") {
        Some(n) if (1.0..=5000.0).contains(&n) && n.fract() == 0.0 => n as usize,
        Some(_) => return Err(bad(cmd, "`max_runs` must be a whole number from 1 to 5000")),
        None => 300,
    };
    let steps = bool_(p, "steps").unwrap_or(true);
    let until = str_(p, "until").map(str::to_string);
    if let Some(u) = &until
        && !setup.operations.iter().any(|o| o.name() == u)
    {
        return Err(bad(cmd, format!("no operation `{u}` in setup `{}`", params.setup)));
    }
    let zones = setup.workholding.as_ref().map(|h| h.zones(&rect)).unwrap_or_default();
    let chuck_at_max = setup.workholding.as_ref().is_some_and(|h| h.end == HoldEnd::Max);
    let free = setup.workholding.as_ref().map_or(Some((rect.z0, rect.z1)), |h| h.free(&rect));
    let mut lathe = Lathe::new(&rect, zones.clone(), Options { cell, tolerance }).map_err(|e| bad(cmd, e.to_string()))?;
    let stock_run =
        runs_json(&lathe.runs(0.0, 1)).into_iter().next().unwrap_or(TurnSimRun { z_from: rect.z0, z_to: rect.z1, rings: vec![[rect.r0, rect.r1]] });
    let mut ops_json: Vec<TurnSimOp> = Vec::new();
    let mut collisions_json: Vec<TurnSimCollision> = Vec::new();
    let mut seen = 0usize;
    let mut last_allowance: Option<f64> = None;
    let turning: Vec<usize> = (0..setup.operations.len()).filter(|&i| setup.operations[i].is_turning()).collect();
    if turning.len() < setup.operations.len() {
        warnings.push("milling operations of the setup are not simulated here (machining.toolpaths with sim shows them)".into());
    }
    let last_turn = until.as_ref().and_then(|u| setup.operations.iter().position(|o| o.name() == u)).or(turning.last().copied());
    for (n, &i) in turning.iter().enumerate() {
        if last_turn.is_some_and(|l| i > l) {
            break;
        }
        let op = &setup.operations[i];
        let name = op.name().to_string();
        let mut entry = TurnSimOp {
            name: name.clone(),
            kind: kind_of(op).into(),
            tool: op.tool(),
            simulated: false,
            error: None,
            removed_volume: 0.0,
            volume_after: lathe.volume(),
            collisions: 0,
            outline: Vec::new(),
            bore: Vec::new(),
            runs: Vec::new(),
            notes: Vec::new(),
            cutter: None,
        };
        if let CamOperation::TurnDriven { .. } = op {
            // The column model holds rings about the axis: only a hole on the axis is a column. Everything else is not simulated and says so.
            match super::machining_turn_driven::build(s, &setup, op) {
                Ok(made) => {
                    let tool = s.doc.machining.tool(op.tool());
                    let centred = made.plan.work.mode == solidcraft_machining::DrivenMode::Face
                        && made.plan.holes > 0
                        && made.plan.path.moves.iter().filter_map(Move::target).all(|t| t.x.abs() < 1e-9 && t.y.abs() < 1e-9);
                    match (centred, tool) {
                        (true, Some(tool)) => {
                            let spec = CutterSpec::Drill { diameter: tool.diameter, tip_angle: tool.tip_angle.unwrap_or(118.0) };
                            match Cutter::new(&spec, TurnSide::Outside, chuck_at_max) {
                                Ok(cutter) => {
                                    let out = lathe.run(n, &cutter, &made.plan.path);
                                    entry.simulated = true;
                                    entry.removed_volume = out.removed;
                                    entry.collisions = out.collisions as u32;
                                    let (body, holder) = cutter.outlines();
                                    entry.cutter = Some(TurnCutterOutline { body, holder });
                                    entry.notes.push("a hole on the axis: simulated as a drilled column".into());
                                    if steps {
                                        fill(&mut entry, &lathe, max_runs);
                                    }
                                    let (all, _) = lathe.collisions();
                                    for c in all.iter().skip(seen).filter(|c| c.op == n) {
                                        collisions_json.push(collision_json(c, &name));
                                    }
                                    seen = all.len();
                                }
                                Err(e) => entry.error = Some(e.to_string()),
                            }
                        }
                        (_, tool) => {
                            let mut note = String::from(
                                "not simulated: the column model holds solids of revolution, work off the axis is not in it (the stock is unchanged here)",
                            );
                            if let (Some(tool), CamOperation::TurnDriven { params, .. }) = (tool, op)
                                && matches!(
                                    params.kind,
                                    solidcraft_doc::machining::CamDrivenKind::FaceDrill | solidcraft_doc::machining::CamDrivenKind::LateralDrill
                                )
                            {
                                // n holes: the cylinder pi r^2 x depth and the cone of the point, pi r^2 x r / tan(half the tip angle) / 3.
                                let (r, half) = (0.5 * tool.diameter, 0.5 * tool.tip_angle.unwrap_or(118.0).to_radians());
                                let cone = r * cad_geom::det::cos(half) / cad_geom::det::sin(half);
                                let depth = len(s, &params.depth, "depth").unwrap_or(0.0);
                                let volume = made.plan.holes as f64 * std::f64::consts::PI * r * r * (depth + cone / 3.0);
                                note.push_str(&format!(
                                    "; the drilled volume would be about {volume:.1} mm^3 ({} holes, depth {depth:.2} mm and the cone of the point)",
                                    made.plan.holes
                                ));
                            }
                            entry.notes.push(note);
                        }
                    }
                }
                Err(e) => entry.error = Some(e),
            }
            entry.volume_after = lathe.volume();
            ops_json.push(entry);
            continue;
        }
        let planned = build(s, &setup, op).and_then(|built| {
            let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
            let (spec, sd) = cutter_of(op, tool, &built.path, holder_length)?;
            let cutter = Cutter::new(&spec, sd, chuck_at_max).map_err(|e| e.to_string())?;
            Ok((built.path, cutter))
        });
        match planned {
            Ok((path, cutter)) => {
                let out = lathe.run(n, &cutter, &path);
                entry.simulated = true;
                entry.removed_volume = out.removed;
                entry.collisions = out.collisions as u32;
                entry.notes = cutter.notes.clone();
                let (body, holder) = cutter.outlines();
                entry.cutter = Some(TurnCutterOutline { body, holder });
                if steps {
                    fill(&mut entry, &lathe, max_runs);
                }
                last_allowance = match op {
                    CamOperation::TurnRough { params, .. } => params.allowance.as_ref().and_then(|e| len(s, e, "allowance").ok()).or(Some(0.3)),
                    _ => Some(0.0),
                };
                let (all, _) = lathe.collisions();
                for c in all.iter().skip(seen).filter(|c| c.op == n) {
                    collisions_json.push(collision_json(c, &name));
                }
                seen = all.len();
            }
            Err(e) => entry.error = Some(e),
        }
        entry.volume_after = lathe.volume();
        ops_json.push(entry);
    }
    if !steps && let Some(last) = ops_json.iter_mut().rev().find(|o| o.simulated) {
        fill(last, &lathe, max_runs);
    }
    let contour = Contour::new(&geo.loops);
    let deviation = contour.map(|c| {
        let (zlo, zhi) = c.z_range();
        let (flo, fhi) = free.unwrap_or((zlo, zlo));
        let range = (zlo.max(flo), zhi.min(fhi));
        let mut skip: Vec<(f64, f64)> = lathe.threaded().to_vec();
        skip.extend(zones.iter().filter(|z| z.role == ZoneRole::Grip).map(|z| (z.rect.z0, z.rect.z1)));
        let allowance = allowance_given.unwrap_or_else(|| last_allowance.unwrap_or(0.0));
        let tol = dev_tol.max(lathe.cell());
        let d = lathe.deviation(&c, &Compare { allowance, tolerance: tol, z_range: range, skip: skip.clone() });
        TurnSimDeviation {
            allowance,
            tolerance: tol,
            max_rest: d.max_rest,
            rest_at: d.rest_at,
            max_overcut: d.max_overcut,
            overcut_at: d.overcut_at,
            rest_volume: d.rest_volume,
            overcut_volume: d.overcut_volume,
            compared_z: [range.0, range.1],
            skipped_z: skip.iter().map(|x| [x.0, x.1]).collect(),
            regions: d
                .regions
                .iter()
                .map(|r| TurnSimRegion {
                    kind: if r.kind == Deviating::Rest { "rest" } else { "overcut" }.into(),
                    z_from: r.z_from,
                    z_to: r.z_to,
                    max: r.max,
                    at: r.at,
                })
                .collect(),
            regions_truncated: d.regions_truncated,
        }
    });
    let result = TurnSimulateResult {
        setup: params.setup.clone(),
        cell: lathe.cell(),
        stock_volume: lathe.initial_volume(),
        remaining_volume: lathe.volume(),
        removed_volume: lathe.initial_volume() - lathe.volume(),
        stock: stock_run,
        operations: ops_json,
        collisions: collisions_json,
        collisions_truncated: lathe.collisions().1,
        deviation,
        warnings,
    };
    serde_json::to_value(result).map_err(|e| bad(cmd, e.to_string()))
}

#[cfg(test)]
mod tests {
    use serde_json::{Value, json};

    use crate::Session;

    fn run(s: &mut Session, id: &str, p: Value) -> Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    /// A Ø25 x 20 end and a Ø40 x 30 part behind it, zero at the face; the Ø44 stock is 1 mm longer at the front and 20 at the back, where the
    /// chuck holds 20 mm: the part ends where the held stock begins.
    fn lathe(shank: Option<f64>, hand: &str) -> Session {
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": {"origin": [0, 0, 0], "x_dir": [1, 0, 0], "y_dir": [0, 0, 1]}}));
        run(&mut s, "sketch.line", json!({"points": [[0, 0], [12.5, 0], [12.5, -20], [20, -20], [20, -50], [0, -50]], "closed": true}));
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "solid.revolve", json!({"axis": "Z", "angle": "360 deg", "body_name": "Shaft"}));
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Turn", "stock_spec": {"kind": "relative_cylinder", "radial_offset": 2, "front_offset": 1, "back_offset": 20, "round_up": 0},
                   "workholding": {"kind": "chuck", "end": "min", "length": 20, "diameter": 100, "body_length": 30}}),
        );
        let mut holder = json!({"hand": hand, "approach_angle": 93});
        if let Some(w) = shank {
            holder["shank_width"] = json!(w);
            holder["shank_height"] = json!(w);
        }
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "kind": "turning_tool", "cutting_speed": 200, "turning": {"insert": {"code": "DNMG150408"}, "holder": holder}}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 2, "kind": "grooving_tool", "cutting_speed": 120, "feed_per_tooth": 0.08, "turning": {"insert": {"edge_length": 3.0, "corner_radius": 0.0}, "groove_width": 3.0, "holder": {"style": "blade"}}}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 5, "kind": "thread_turning_tool", "cutting_speed": 100, "turning": {"insert": {"edge_length": 6.0, "corner_radius": 0.1}, "thread_profile": "iso_metric", "holder": {"style": "blade"}}}),
        );
        s
    }

    fn ops_of(r: &Value) -> &Vec<Value> {
        r["operations"].as_array().unwrap()
    }

    fn kinds(r: &Value) -> Vec<&str> {
        r["collisions"].as_array().unwrap().iter().map(|c| c["kind"].as_str().unwrap()).collect()
    }

    fn worked(hand: &str) -> Session {
        let mut s = lathe(Some(20.0), hand);
        run(&mut s, "machining.turn.face", json!({"setup": "Turn", "name": "Face", "tool": 1}));
        run(&mut s, "machining.turn.rough", json!({"setup": "Turn", "name": "Rough", "tool": 1, "depth": 2.5, "allowance": 0.5}));
        run(&mut s, "machining.turn.finish", json!({"setup": "Turn", "name": "Finish", "tool": 1}));
        s
    }

    /// The numbers worked out by hand: the Ø44 stock from z -70 to 1 is pi 22^2 x 71 = 107 958 mm^3; facing takes the front mm,
    /// pi 22^2 = 1520.5; roughing and finishing leave the part Ø25 x 20 + Ø40 x 30, 47 515.3 mm^3, so (50 + 0) x pi 22^2 - 47 515.3
    /// = 28 511 mm^3 is theirs; the groove 6 wide from Ø40 to Ø30 is pi (20^2 - 15^2) 6 = 3298.7 (and the part's model has no groove, so
    /// it is an overcut of 5 mm over its 6 mm of Z).
    #[test]
    fn a_turned_shaft_loses_the_volume_worked_out_by_hand() {
        let mut s = worked("right");
        run(&mut s, "machining.turn.groove", json!({"setup": "Turn", "name": "Groove", "tool": 2, "from": -30, "to": -36, "bottom": 30}));
        let r = run(&mut s, "machining.turn.simulate", json!({"setup": "Turn"}));
        let pi = std::f64::consts::PI;
        let close = |v: &Value, want: f64, tol: f64| v.as_f64().is_some_and(|v| (v - want).abs() <= tol);
        assert!(close(&r["stock_volume"], pi * 484.0 * 71.0, 1e-6), "{}", r["stock_volume"]);
        let ops = ops_of(&r);
        assert_eq!(ops.iter().map(|o| o["name"].as_str().unwrap()).collect::<Vec<_>>(), ["Face", "Rough", "Finish", "Groove"]);
        assert!(close(&ops[0]["removed_volume"], pi * 484.0, 8.0), "{}", ops[0]["removed_volume"]);
        // The cutter outlines: an insert with a 20 mm shank has a body and a holder 20 mm wide in r; the blade only a body.
        let extent_r = |o: &Value, key: &str| {
            let rs: Vec<f64> = o["cutter"][key].as_array().unwrap().iter().map(|p| p[0].as_f64().unwrap()).collect();
            rs.iter().copied().fold(f64::NEG_INFINITY, f64::max) - rs.iter().copied().fold(f64::INFINITY, f64::min)
        };
        assert!(close(&serde_json::json!(extent_r(&ops[0], "holder")), 20.0, 1e-6), "{}", ops[0]["cutter"]);
        assert!(!ops[0]["cutter"]["body"].as_array().unwrap().is_empty());
        assert!(
            ops[3]["cutter"]["holder"].as_array().unwrap().is_empty() && !ops[3]["cutter"]["body"].as_array().unwrap().is_empty(),
            "{}",
            ops[3]["cutter"]
        );
        let shaft = ops[1]["removed_volume"].as_f64().unwrap() + ops[2]["removed_volume"].as_f64().unwrap();
        let ideal = pi * 484.0 * 50.0 - pi * (12.5 * 12.5 * 20.0 + 400.0 * 30.0);
        // The insert keeps clear of the held end: the nose centre stops 0.8 (its radius) + 0.1 mm before the grip at z -50, the nose circle's
        // radial exit at the end sweeps up to 0.1 mm before it, so the last 0.1 mm of the Ø40 stays Ø44: pi (22^2 - 20^2) 0.1 = 26.4 mm^3 (and the 11 mm^3 of
        // the inner corner, as before). The nose circle (r 0.8) stops with its centre 0.9 before the grip and leaves the sliver between the circle
        // and the cylinder: (1 - pi/4) 0.8^2 x 2 pi 20 = 17.3 mm^3. Nothing is cut in the held end (before, up to pi 22^2 x 0.8 of it).
        let (strip, sliver, corner) = (pi * (22.0 * 22.0 - 400.0) * 0.1, (1.0 - pi / 4.0) * 0.64 * 2.0 * pi * 20.0, 11.0);
        assert!(shaft > ideal - strip - sliver - corner - 4.0 && shaft < ideal + 5.0, "{shaft} vs {ideal}");
        assert!(close(&ops[3]["removed_volume"], pi * (400.0 - 225.0) * 6.0, 0.003 * 3298.7), "{}", ops[3]["removed_volume"]);
        let total: f64 = ops.iter().map(|o| o["removed_volume"].as_f64().unwrap()).sum();
        assert!(close(&r["removed_volume"], total, 1e-6) && close(&r["remaining_volume"], pi * 484.0 * 71.0 - total, 1e-6));
        // The remaining profile after the last operation: the stepped shaft with the groove, the Ø44 in the chuck.
        let runs = ops[3]["runs"].as_array().unwrap();
        assert!(runs.iter().any(|x| close(&x["rings"][0][1], 15.0, 1e-6) && close(&x["z_from"], -36.0, 0.101)), "{runs:?}");
        assert!(runs.iter().any(|x| close(&x["rings"][0][1], 12.5, 1e-6)), "{runs:?}");
        assert!(ops[3]["outline"].as_array().unwrap().len() >= 8);
        // The deviation from the model: the groove is an overcut of 5 mm; the inner corner's rest is below the nose radius; the 0.1 mm of Ø44
        // before the grip is a rest of 22 - 20 = 2 mm over (about) one cell.
        let d = &r["deviation"];
        assert!(close(&d["max_overcut"], 5.0, 0.11), "{d}");
        assert!(close(&d["max_rest"], 2.0, 0.01), "{d}");
        let regions = d["regions"].as_array().unwrap();
        assert!(regions.iter().any(|g| g["kind"] == "overcut" && close(&g["z_from"], -36.0, 0.2) && close(&g["z_to"], -30.0, 0.2)), "{regions:?}");
        // Two places keep a rest: the 0.1 mm of Ø44 before the grip (2 mm), and the inner corner at z -20, where the nose circle (r 0.8) leaves its
        // fillet: at most 0.8 (sqrt 2 - 1) = 0.331 mm from the corner point along the diagonal, within 0.8 of the corner in z.
        assert!(
            regions.iter().filter(|g| g["kind"] == "rest").all(|g| {
                let (a, b, m) = (g["z_from"].as_f64().unwrap(), g["z_to"].as_f64().unwrap(), g["max"].as_f64().unwrap());
                (a < -49.7 && b <= -49.5) || (a > -20.9 && b < -19.1 && m <= 0.331 + 0.01)
            }),
            "{regions:?}"
        );
        // The stock is held from z -70 to -50: that stretch is not compared.
        assert!(d["skipped_z"].as_array().unwrap().iter().any(|z| close(&z[0], -70.0, 1e-6) && close(&z[1], -50.0, 1e-6)));
        // The right-hand holder stands behind the cut in the air, and the insert keeps its distance from the chuck: no collision of any kind.
        assert!(kinds(&r).is_empty(), "{:?}", r["collisions"]);
        // `until` stops after an operation; `steps: false` gives the profile of the last one only.
        let u = run(&mut s, "machining.turn.simulate", json!({"setup": "Turn", "until": "Rough", "steps": false}));
        assert_eq!(ops_of(&u).len(), 2);
        assert!(ops_of(&u)[0]["runs"].as_array().unwrap().is_empty() && !ops_of(&u)[1]["runs"].as_array().unwrap().is_empty());
        // Nothing is stored: the design is as it was.
        assert_eq!(s.doc.machining.setups[0].operations.len(), 4);
    }

    #[test]
    fn a_holder_of_the_wrong_hand_collides_and_the_right_one_does_not() {
        let right = run(&mut worked("right"), "machining.turn.simulate", json!({"setup": "Turn"}));
        let left = run(&mut worked("left"), "machining.turn.simulate", json!({"setup": "Turn"}));
        assert!(!kinds(&right).contains(&"holder_in_material"));
        // The left-hand holder lies on the chuck side of the nose over stock that is not cut yet.
        let k = kinds(&left);
        assert!(k.contains(&"holder_in_material"), "{k:?}");
        // Without the shank width the holder is not checked, and a note says so.
        let mut s = lathe(None, "left");
        run(&mut s, "machining.turn.rough", json!({"setup": "Turn", "name": "Rough", "tool": 1, "depth": 2.5, "allowance": 0.5}));
        let r = run(&mut s, "machining.turn.simulate", json!({"setup": "Turn"}));
        assert!(!kinds(&r).contains(&"holder_in_material"));
        assert!(ops_of(&r)[0]["notes"].as_array().unwrap().iter().any(|n| n.as_str().unwrap().contains("holder is not checked")));
    }

    #[test]
    fn a_thread_is_cut_by_its_profile_and_left_out_of_the_comparison() {
        let mut s = worked("right");
        run(
            &mut s,
            "machining.turn.thread",
            json!({"setup": "Turn", "name": "Thread", "tool": 5, "diameter": 25, "pitch": 1.5, "z": 0, "length": 15}),
        );
        let r = run(&mut s, "machining.turn.simulate", json!({"setup": "Turn"}));
        let t = &ops_of(&r)[3];
        assert_eq!(t["simulated"], true, "{t}");
        // M25 x 1.5: the depth is 0.6134 x 1.5 = 0.92 mm, a groove of at most (0.1875 + 1.25) / 2 x 0.92 = 0.66 mm^2 about r 12.1: at most 50.2 mm^3 a turn;
        // within 15 mm and the run-out (13 grooves in the stock) that is at most 13 x 50.2 = 653 mm^3, and the deepest pass alone is more than half of it.
        let v = t["removed_volume"].as_f64().unwrap();
        assert!(v > 0.5 * 653.0 && v < 653.0, "{v}");
        // The threaded stretch is no deviation: the part's profile there is the nominal cylinder.
        let skipped = r["deviation"]["skipped_z"].as_array().unwrap();
        assert!(skipped.iter().any(|z| z[0].as_f64().unwrap() < -15.0 && z[1].as_f64().unwrap() > 0.0), "{skipped:?}");
        assert!(r["deviation"]["regions"].as_array().unwrap().iter().all(|g| g["kind"] != "overcut"), "{}", r["deviation"]);
    }

    #[test]
    fn the_numbers_are_expressions_and_hostile_ones_are_refused() {
        let mut s = worked("right");
        run(&mut s, "parameters.add", json!({"name": "c", "expression": "0.5 mm"}));
        let r = run(
            &mut s,
            "machining.turn.simulate",
            json!({"setup": "Turn", "cell": "c / 2", "tolerance": "0.1 mm", "allowance": "c", "holder_length": 30}),
        );
        assert!((r["cell"].as_f64().unwrap() - 0.25).abs() < 1e-9, "{}", r["cell"]);
        assert!((r["deviation"]["allowance"].as_f64().unwrap() - 0.5).abs() < 1e-9);
        // The default allowance after a finishing is 0.
        let r = run(&mut s, "machining.turn.simulate", json!({"setup": "Turn"}));
        assert_eq!(r["deviation"]["allowance"], 0.0);
        for bad in [
            json!({"cell": 0}),
            json!({"cell": -1}),
            json!({"cell": "1e12"}),
            json!({"cell": 0.0001}),
            json!({"cell": "nothing_here"}),
            json!({"tolerance": -0.1}),
            json!({"tolerance": 11}),
            json!({"deviation_tolerance": -1}),
            json!({"allowance": -1}),
            json!({"holder_length": 0}),
            json!({"holder_length": 1e6}),
            json!({"max_runs": 0}),
            json!({"max_runs": 100000}),
            json!({"max_runs": 1.5}),
            json!({"until": "Nope"}),
            json!({"steps": "yes"}),
            json!({"nonsense": 1}),
        ] {
            let mut p = json!({"setup": "Turn"});
            p.as_object_mut().unwrap().extend(bad.as_object().unwrap().clone());
            assert!(s.execute("machining.turn.simulate", &p).is_err(), "{p}");
        }
        assert!(s.execute("machining.turn.simulate", &json!({"setup": "Nope"})).is_err());
        assert!(s.execute("machining.turn.simulate", &json!({})).is_err());
    }

    #[test]
    fn a_drill_makes_the_bore_of_the_profile() {
        let mut s = worked("right");
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 4, "kind": "drill", "diameter": 8, "flute_length": 40, "flutes": 2, "cutting_speed": 30, "feed_per_tooth": 0.04}),
        );
        run(&mut s, "machining.turn.drill", json!({"setup": "Turn", "name": "Drill", "tool": 4, "depth": 20}));
        let r = run(&mut s, "machining.turn.simulate", json!({"setup": "Turn"}));
        let d = ops_of(&r).iter().find(|o| o["name"] == "Drill").unwrap();
        // Ø8 from the stock's front (z 1) 20 mm of full diameter deep, to z -19; the facing took z 0 .. 1 before, so the bore is 19 mm of
        // pi 16 and the cone of the 118° point (h = 4 / tan 59° = 2.403): pi 16 x 19 + pi 16 x 2.403 / 3 = 955.0 + 40.3.
        let v = d["removed_volume"].as_f64().unwrap();
        let want = std::f64::consts::PI * 16.0 * 19.0 + std::f64::consts::PI * 16.0 * (4.0 / cad_geom::det::tan(59f64.to_radians())) / 3.0;
        assert!((v - want).abs() < 0.02 * want, "{v} vs {want}");
        let bore = d["bore"].as_array().unwrap();
        assert!(bore.iter().any(|p| (p[1].as_f64().unwrap() - 4.0).abs() < 1e-6), "{bore:?}");
    }
}
