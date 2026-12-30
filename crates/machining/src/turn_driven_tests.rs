//! Tests of the driven-tool planner and its program text with numbers worked out by hand.

use cad_geom::det;
use cad_values::Vec3;

use crate::machine::Machine;
use crate::program::{Operation, Program};
use crate::tool::{Tool, ToolKind};
use crate::turn_driven::*;
use crate::turn_profile::Rect;
use crate::*;

fn lathe(y: bool) -> Machine {
    let mut m = Machine::new("l", "Lathe");
    m.technologies.turning = true;
    m.lathe.driven_tools = true;
    m.lathe.c_axis = true;
    m.lathe.y_axis = y;
    m
}

fn drill() -> Tool {
    let mut t = Tool::new(7, ToolKind::Drill, 6.0, 40.0);
    t.driven = true;
    t.spindle_rpm = Some(3000.0);
    t.feed = Some(300.0);
    t.tip_angle = Some(118.0);
    t
}

fn mill() -> Tool {
    let mut t = Tool::new(8, ToolKind::FlatEndmill, 4.0, 15.0);
    t.driven = true;
    t.spindle_rpm = Some(6000.0);
    t.feed = Some(400.0);
    t.plunge_feed = Some(100.0);
    t
}

/// Ø40, z -50 to 0, held at z -50 and below (the free end at z 0).
fn stock() -> Rect {
    Rect { r0: 0.0, r1: 20.0, z0: -50.0, z1: 0.0 }
}

fn base<'a>(tool: &'a Tool, machine: Option<&'a Machine>) -> DrivenBase<'a> {
    DrivenBase { stock: stock(), free_z: Some((-45.0, 0.0)), chuck_at_max_z: false, tool, machine }
}

fn targets(p: &DrivenPlan) -> Vec<Vec3> {
    p.path.moves.iter().filter_map(|m| m.target()).collect()
}

fn feeds(p: &DrivenPlan) -> Vec<Vec3> {
    p.path.moves.iter().filter_map(|m| if let Move::Feed { to, .. } = m { Some(*to) } else { None }).collect()
}

fn face_drill(holes: Vec<[f64; 2]>) -> FaceDrillParams {
    FaceDrillParams { common: DrivenCommon::default(), holes, depth: 8.0, peck: None, dwell: 0.0 }
}

#[test]
fn a_bolt_circle_has_its_holes_on_the_circle_at_equal_angles() {
    let h = bolt_circle(6, 40.0, 0.0, [0.0, 0.0]).unwrap();
    assert_eq!(h.len(), 6);
    assert!((h[0][0] - 20.0).abs() < 1e-9 && h[0][1].abs() < 1e-9);
    // 60 degrees: (20 cos 60, 20 sin 60) = (10, 17.3205).
    assert!((h[1][0] - 10.0).abs() < 1e-9 && (h[1][1] - 17.320508075688775).abs() < 1e-9);
    for p in &h {
        assert!((det::sqrt(p[0] * p[0] + p[1] * p[1]) - 20.0).abs() < 1e-9);
    }
    let shifted = bolt_circle(4, 20.0, 45.0, [5.0, 0.0]).unwrap();
    assert!((shifted[0][0] - (5.0 + 10.0 * 0.5f64.sqrt())).abs() < 1e-9);
    assert!(bolt_circle(0, 40.0, 0.0, [0.0, 0.0]).is_err() && bolt_circle(3, f64::NAN, 0.0, [0.0, 0.0]).is_err());
}

#[test]
fn a_driven_operation_needs_a_driven_tool_and_a_machine_that_can() {
    let (t, m, no_y) = (drill(), lathe(true), lathe(false));
    let p = face_drill(vec![[10.0, 0.0]]);
    assert!(plan_face_drill(&base(&t, Some(&m)), &p).is_ok());
    let mut plain = drill();
    plain.driven = false;
    assert!(plan_face_drill(&base(&plain, Some(&m)), &p).unwrap_err().to_string().contains("not a driven tool"));
    assert!(plan_face_drill(&base(&t, None), &p).unwrap_err().to_string().contains("no machine"));
    let mut no_live = lathe(true);
    no_live.lathe.driven_tools = false;
    assert!(plan_face_drill(&base(&t, Some(&no_live)), &p).unwrap_err().to_string().contains("no driven tools"));
    let mut no_c = lathe(true);
    no_c.lathe.c_axis = false;
    assert!(plan_face_drill(&base(&t, Some(&no_c)), &p).unwrap_err().to_string().contains("no C axis"));
    // A Y offset needs the Y axis.
    let lat = LateralDrillParams { common: DrivenCommon::default(), holes: vec![[-20.0, 0.0]], depth: 5.0, peck: None, dwell: 0.0, y_offset: 5.0 };
    assert!(plan_lateral_drill(&base(&t, Some(&no_y)), &lat).unwrap_err().to_string().contains("no Y axis"));
    assert!(plan_lateral_drill(&base(&t, Some(&m)), &lat).is_ok());
    // A turning tool is no driven tool.
    let mut turning = Tool::new(1, ToolKind::TurningTool, 10.0, 10.0);
    turning.driven = true;
    assert!(turning.validate().is_err());
}

#[test]
fn face_holes_go_down_from_the_face_by_their_depth_and_point_with_single_moves() {
    let (t, m) = (drill(), lathe(false));
    let holes = bolt_circle(4, 24.0, 0.0, [0.0, 0.0]).unwrap();
    let plan = plan_face_drill(&base(&t, Some(&m)), &face_drill(holes)).unwrap();
    assert_eq!(plan.holes, 4);
    assert_eq!((plan.rpm, plan.feed), (3000.0, 300.0));
    // The point of a 118 degree drill: r / tan(59 degrees) = 3 / 1.6643 = 1.8025 below the full diameter depth 8.
    let tip = 3.0 / (det::sin(59.0f64.to_radians()) / det::cos(59.0f64.to_radians()));
    let low = targets(&plan).iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!((low + 8.0 + tip).abs() < 0.05 || (low + 8.0).abs() < 1e-6, "{low}");
    // Every hole is at its place; the tool stands on the free face z 0 and travels above it.
    let xs: Vec<(f64, f64)> = feeds(&plan).iter().map(|p| (p.x.round(), p.y.round())).collect();
    for want in [(12.0, 0.0), (0.0, 12.0), (-12.0, 0.0), (0.0, -12.0)] {
        assert!(xs.contains(&want), "{xs:?}");
    }
    assert!(plan.path.moves.iter().all(|m| !matches!(m, Move::Arc { .. } | Move::ArcXz { .. } | Move::Thread { .. })));
    assert!(targets(&plan).iter().any(|p| (p.z - 5.0).abs() < 1e-9), "clearance 5 above the face");
}

#[test]
fn a_face_hole_beyond_the_stock_or_into_the_held_end_is_refused() {
    let (t, m) = (drill(), lathe(false));
    // 18 + 3 = 21 > 20.
    assert!(plan_face_drill(&base(&t, Some(&m)), &face_drill(vec![[18.0, 0.0]])).is_err());
    let mut deep = face_drill(vec![[5.0, 0.0]]);
    deep.depth = 46.0;
    assert!(plan_face_drill(&base(&t, Some(&m)), &deep).is_err(), "the held end starts at -45");
    // The chuck at the other end mirrors the face: Z grows into the material.
    let mut b = base(&t, Some(&m));
    b.chuck_at_max_z = true;
    b.free_z = Some((-50.0, -5.0));
    let plan = plan_face_drill(&b, &face_drill(vec![[5.0, 0.0]])).unwrap();
    let low = targets(&plan).iter().map(|p| p.z).fold(f64::NEG_INFINITY, f64::max);
    assert!(low > -50.0 + 8.0 - 1e-6, "into the material along +Z: {low}");
}

#[test]
fn a_face_pocket_on_the_axis_is_refused_and_one_beside_it_is_milled_inside_its_shape() {
    let (t, m) = (mill(), lathe(false));
    let mut p = FaceMillParams {
        common: DrivenCommon::default(),
        shape: FaceShape::Circle { center: [0.0, 0.0], diameter: 14.0 },
        pocket: true,
        side: crate::params::Side::Inside,
        depth: 3.0,
        stepdown: Some(1.5),
        stepover: None,
        climb: true,
        allowance: 0.0,
        lead_in: Default::default(),
        lead_out: Default::default(),
        sections: Vec::new(),
    };
    // A line through the centre crosses the axis; so does the clearing of a pocket that holds it (its passes run through the middle).
    let through = FaceMillParams {
        pocket: false,
        side: crate::params::Side::On,
        shape: FaceShape::Polygon(vec![[0.0, 0.0], [10.0, 5.0], [10.0, -5.0]]),
        ..p.clone()
    };
    let e = plan_face_mill(&base(&t, Some(&m)), &through).unwrap_err().to_string();
    assert!(e.contains("axis"), "{e}");
    assert!(plan_face_mill(&base(&t, Some(&m)), &p).unwrap_err().to_string().contains("axis"));
    p.shape = FaceShape::Circle { center: [10.0, 0.0], diameter: 12.0 };
    let plan = plan_face_mill(&base(&t, Some(&m)), &p).unwrap();
    // The tool centre stays within radius 6 - 2 = 4 of (10, 0), and reaches z -3 in two levels (-1.5, -3).
    for f in feeds(&plan).iter().filter(|f| f.z < -0.01) {
        assert!((det::sqrt((f.x - 10.0) * (f.x - 10.0) + f.y * f.y)) <= 4.0 + 1e-6, "{f:?}");
    }
    let low = targets(&plan).iter().map(|p| p.z).fold(f64::INFINITY, f64::min);
    assert!((low + 3.0).abs() < 1e-9, "{low}");
    assert!(feeds(&plan).iter().any(|f| (f.z + 1.5).abs() < 1e-9));
    // A contour of a circle around the axis, the tool inside it, never comes near the axis: radius 15 - 2 = 13.
    let c = FaceMillParams { pocket: false, shape: FaceShape::Circle { center: [0.0, 0.0], diameter: 30.0 }, ..p.clone() };
    let plan = plan_face_mill(&base(&t, Some(&m)), &c).unwrap();
    let r = feeds(&plan).iter().map(|f| det::sqrt(f.x * f.x + f.y * f.y)).fold(f64::INFINITY, f64::min);
    assert!((r - 13.0).abs() < 0.02, "{r}");
    assert_eq!(plan.work.mode, DrivenMode::Face);
}

#[test]
fn radial_holes_stand_on_the_surface_at_their_angle_and_z() {
    let (t, m) = (drill(), lathe(true));
    let lat = LateralDrillParams {
        common: DrivenCommon::default(),
        holes: vec![[-20.0, 0.0], [-20.0, 120.0], [-30.0, 240.0]],
        depth: 5.0,
        peck: None,
        dwell: 0.0,
        y_offset: 0.0,
    };
    let plan = plan_lateral_drill(&base(&t, Some(&m)), &lat).unwrap();
    assert_eq!(plan.holes, 3);
    assert_eq!(plan.work.mode, DrivenMode::Lateral);
    // Path (radius, C degrees, Z): the surface is at 20, the clearance 5 above it, the hole 5 deep below it.
    let t_all = targets(&plan);
    assert!(t_all.iter().any(|p| (p.x - 25.0).abs() < 1e-9 && (p.y - 120.0).abs() < 1e-9 && (p.z + 20.0).abs() < 1e-9));
    assert!(t_all.iter().all(|p| p.x <= 25.0 + 1e-9));
    let tip = 3.0 / (det::sin(59.0f64.to_radians()) / det::cos(59.0f64.to_radians()));
    let low = t_all.iter().map(|p| p.x).fold(f64::INFINITY, f64::min);
    assert!((low - (20.0 - 5.0 - tip)).abs() < 0.05 || (low - 15.0).abs() < 1e-6, "{low}");
    assert!(t_all.iter().any(|p| (p.y - 240.0).abs() < 1e-9 && (p.z + 30.0).abs() < 1e-9));
    // With a Y offset of 5 the line meets the surface at sqrt(20^2 - 5^2) = 19.3649.
    let off = LateralDrillParams { y_offset: 5.0, ..lat.clone() };
    let plan = plan_lateral_drill(&base(&t, Some(&m)), &off).unwrap();
    assert!(targets(&plan).iter().any(|p| (p.x - (375.0f64.sqrt() + 5.0)).abs() < 1e-9));
    assert!((plan.work.y_offset - 5.0).abs() < 1e-12);
    // A hole in the held stretch (below -45) is refused, and one deeper than the radius.
    let held = LateralDrillParams { holes: vec![[-46.0, 0.0]], ..lat.clone() };
    assert!(plan_lateral_drill(&base(&t, Some(&m)), &held).is_err());
    let deep = LateralDrillParams { depth: 19.0, ..lat };
    assert!(plan_lateral_drill(&base(&t, Some(&m)), &deep).is_err());
}

#[test]
fn a_groove_on_the_cylinder_goes_down_in_levels_and_turns_at_each() {
    let (t, m) = (mill(), lathe(false));
    let p = LateralMillParams {
        common: DrivenCommon::default(),
        points: vec![[-10.0, 0.0], [-30.0, 90.0]],
        depth: 2.0,
        stepdown: Some(1.0),
        y_offset: 0.0,
    };
    let plan = plan_lateral_mill(&base(&t, Some(&m)), &p).unwrap();
    let f = feeds(&plan);
    // Two levels, x 19 then 18: down on the spot, along, down, back.
    let at: Vec<(f64, f64, f64)> = f.iter().map(|v| (v.x, v.y, v.z)).collect();
    assert_eq!(at, vec![(19.0, 0.0, -10.0), (19.0, 90.0, -30.0), (18.0, 90.0, -30.0), (18.0, 0.0, -10.0)]);
    assert!(
        matches!(plan.path.moves.iter().find(|m| matches!(m, Move::Feed { .. })), Some(Move::Feed { feed, .. }) if (*feed - 100.0).abs() < 1e-9),
        "the plunge feed first"
    );
    // Deeper than the radius is refused, and the held stretch.
    let deep = LateralMillParams { depth: 21.0, ..p.clone() };
    assert!(plan_lateral_mill(&base(&t, Some(&m)), &deep).is_err());
    let held = LateralMillParams { points: vec![[-10.0, 0.0], [-44.0, 90.0]], ..p };
    assert!(plan_lateral_mill(&base(&t, Some(&m)), &held).is_err(), "-44 - 2 is in the grip");
}

fn program_of(plan: &DrivenPlan, tool: &Tool) -> Program {
    Program {
        name: "d".into(),
        comment: String::new(),
        operations: vec![Operation {
            name: "Driven".into(),
            tool: tool.clone(),
            spindle_rpm: plan.rpm,
            coolant: Default::default(),
            path: plan.path.clone(),
            cycles: Vec::new(),
            lathe: Some(LatheSpindle::driven(plan.work)),
            orientation: None,
            measure: None,
        }],
        work_offset: None,
        stock: None,
    }
}

fn lathe_post() -> Post {
    Post { trailing_decimal: true, ..Post::rs274_lathe() }
}

fn has(text: &str, line: &str) {
    assert!(text.lines().any(|l| l == line), "no `{line}` in\n{text}");
}

#[test]
fn a_face_drilling_is_written_with_the_live_tool_the_face_plane_and_feed_per_minute_and_reads_back() {
    let (t, m) = (drill(), lathe(false));
    let plan = plan_face_drill(&base(&t, Some(&m)), &face_drill(bolt_circle(3, 24.0, 90.0, [0.0, 0.0]).unwrap())).unwrap();
    let program = program_of(&plan, &t);
    let text = emit(&program, &lathe_post()).unwrap();
    for line in ["G17", "G98", "P3000 M133", "G112", "G113", "M135", "G18"] {
        has(&text, line);
    }
    // The order: live tool on, the conversion on, off again, live tool stopped; the main spindle is stopped before.
    let at = |s: &str| text.lines().position(|l| l == s).unwrap();
    assert!(at("P3000 M133") < at("G112") && at("G112") < at("G113") && at("G113") < at("M135"), "{text}");
    // The first hole at 90 degrees on radius 12: X0 Y12.
    assert!(text.lines().any(|l| l.starts_with("G1 X0. Y12.")) || text.lines().any(|l| l.contains("X0. Y12.")), "{text}");
    let rb = readback(&text, &program, &lathe_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
    // A wrong hole position or live speed is caught.
    for (from, to) in [("Y12.", "Y11."), ("P3000", "P2500")] {
        let bad = text.replace(from, to);
        assert_ne!(bad, text);
        assert!(readback(&bad, &program, &lathe_post()).map_or(true, |r| !r.within()), "{from}");
    }
    let read = crate::gcode_turn::parse_turn(&text, true).unwrap();
    assert_eq!(read.driven.len(), 1);
    assert_eq!(read.driven[0].rpm, Some(3000.0));
}

#[test]
fn a_radial_drilling_is_written_with_c_and_y_and_reads_back_in_degrees() {
    let (t, m) = (drill(), lathe(true));
    let lat = LateralDrillParams {
        common: DrivenCommon::default(),
        holes: vec![[-20.0, 0.0], [-20.0, 120.0]],
        depth: 5.0,
        peck: None,
        dwell: 0.0,
        y_offset: 4.0,
    };
    let plan = plan_lateral_drill(&base(&t, Some(&m)), &lat).unwrap();
    let program = program_of(&plan, &t);
    let text = emit(&program, &lathe_post()).unwrap();
    // The cylinder with a Y offset is the plane G19; X is the diameter, C in degrees, Y the offset.
    has(&text, "G19");
    assert!(text.lines().any(|l| l.contains("C120.") && l.contains("Y4.") && l.contains("Z-20.")), "{text}");
    assert!(!text.contains("G112"), "no conversion on the cylinder");
    let rb = readback(&text, &program, &lathe_post()).unwrap();
    assert!(rb.within(), "{rb:?}");
    let bad = text.replace("C120.", "C121.");
    assert_ne!(bad, text);
    assert!(readback(&bad, &program, &lathe_post()).map_or(true, |r| !r.within()));
    // Inch: lengths scale, the angle does not.
    let mut inch = lathe_post();
    inch.units = Units::Inch;
    inch.decimals = 5;
    let text = emit(&program, &inch).unwrap();
    assert!(text.lines().any(|l| l.contains("C120.")), "{text}");
    let rb = readback(&text, &program, &inch).unwrap();
    assert!(rb.within(), "{rb:?}");
}

/// The oracle for milling with driven tools: the path a milling strategy plans in the plane of a side of the workpiece, written as a
/// driven tool's, is the path the radial drilling of the driven-tool operations plans for the same hole.
#[test]
fn a_drill_path_in_a_side_plane_is_what_the_radial_drilling_plans() {
    use crate::mill_turn::{Stock, side_to_driven};
    let (t, m) = (drill(), lathe(true));
    let lat = LateralDrillParams { common: DrivenCommon::default(), holes: vec![[-20.0, 90.0]], depth: 5.0, peck: None, dwell: 0.0, y_offset: 0.0 };
    let d7 = plan_lateral_drill(&base(&t, Some(&m)), &lat).unwrap();
    let c = DrivenCommon::default();
    let params = DrillParams {
        cycle: CycleKind::Drill,
        depth: DepthMode::FullDiameter,
        peck: 0.0,
        chip_retract: 0.0,
        dwell: 0.0,
        rpm: 3000.0,
        order: false,
        return_to_r: false,
        expanded: true,
    };
    let cut = Cut {
        heights: Heights { clearance: c.clearance, retract: c.retract, top: 0.0, bottom: -5.0 },
        feeds: Feeds { cut: 300.0, plunge: 150.0 },
        stepdown: 5.0,
        link: Default::default(),
    };
    let (local, _) = crate::drill::drill(&[DrillHole { x: 0.0, y: 0.0, top: 0.0, bottom: -5.0, through: false }], &t, &params, &cut).unwrap();
    // In the side plane the hole is at X' 20 (Z -20), on the centre line (Y' 0), the surface at Z' 20 (the radius).
    let plane = Toolpath {
        moves: local
            .moves
            .iter()
            .map(|m| match *m {
                Move::Rapid { to } => Move::Rapid { to: Vec3::new(20.0, 0.0, 20.0 + to.z) },
                Move::Feed { to, feed } => Move::Feed { to: Vec3::new(20.0, 0.0, 20.0 + to.z), feed },
                other => other,
            })
            .collect(),
    };
    let stock = Stock { r0: 0.0, r1: 20.0, free: (-45.0, 0.0), z_face: 0.0, safe_radius: 25.0, safe_height: 5.0 };
    let mine = side_to_driven(&plane, 90.0, &stock, 5.0).unwrap();
    assert_eq!(mine.work.mode, DrivenMode::Lateral);
    // The first move is the way round the stock; the rest equals the planner's, move for move.
    assert_eq!(&mine.path.moves[1..], &d7.path.moves[..]);
}

/// The same for the end face: a drill path in the plane of the face with the control converting is what the face drilling plans.
#[test]
fn a_drill_path_in_the_end_face_is_what_the_face_drilling_plans() {
    use crate::mill_turn::{FaceOutput, Stock, face_frame, face_to_driven};
    let (t, m) = (drill(), lathe(false));
    let holes = vec![[10.0, 0.0], [0.0, 12.0]];
    let d7 = plan_face_drill(&base(&t, Some(&m)), &face_drill(holes.clone())).unwrap();
    let c = DrivenCommon::default();
    let params = DrillParams {
        cycle: CycleKind::Drill,
        depth: DepthMode::FullDiameter,
        peck: 0.0,
        chip_retract: 0.0,
        dwell: 0.0,
        rpm: 3000.0,
        order: false,
        return_to_r: false,
        expanded: true,
    };
    let cut = Cut {
        heights: Heights { clearance: c.clearance, retract: c.retract, top: 0.0, bottom: -8.0 },
        feeds: Feeds { cut: 300.0, plunge: 150.0 },
        stepdown: 8.0,
        link: Default::default(),
    };
    let hs: Vec<DrillHole> = holes.iter().map(|h| DrillHole { x: h[0], y: h[1], top: 0.0, bottom: -8.0, through: false }).collect();
    let (plane, _) = crate::drill::drill(&hs, &t, &params, &cut).unwrap();
    let stock = Stock { r0: 0.0, r1: 20.0, free: (-45.0, 0.0), z_face: 0.0, safe_radius: 25.0, safe_height: 5.0 };
    let mine = face_to_driven(&plane, &face_frame(0.0, 1.0, 0.0), FaceOutput::Cartesian, &stock, None, 0.01).unwrap();
    assert_eq!(mine.work.mode, DrivenMode::Face);
    assert_eq!(&mine.path.moves[1..], &d7.path.moves[..]);
    // Converted here the same path is a radius and an angle: the second hole (0, 12) is at r 12, C 90.
    let polar = face_to_driven(&plane, &face_frame(0.0, 1.0, 0.0), FaceOutput::Polar, &stock, None, 0.01).unwrap();
    assert_eq!(polar.work.mode, DrivenMode::Polar);
    assert!(polar.path.moves.iter().filter_map(Move::target).any(|p| (p.x - 12.0).abs() < 1e-9 && (p.y - 90.0).abs() < 1e-9));
}
