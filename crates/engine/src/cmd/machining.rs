//! CAM commands: tools, setups, 2D contour/pocket/face operations, and G-code posting through
//! `solidcraft-machining`. Toolpaths are computed at post time and never stored on the design.
//! Geometry is a sketch profile or planar face (or explicit polylines); depths and feeds are
//! expressions evaluated when posting.

use cad_values::{Loop2, Plane, Region2, Seg2, Vec2, Vec3};
use serde_json::{Value, json};
use solidcraft_doc::expr::Kind;
use solidcraft_doc::machining::{
    CamAdaptiveParams, CamChamferParams, CamClearRegion, CamCompensation, CamContourParams, CamCut, CamDepthMode, CamDrillCycle, CamDrillOutput,
    CamDrillParams, CamEdgeRef, CamFaceParams, CamFaceRef, CamFaceStrategy, CamGeometry, CamHeightFrom, CamHolePoint, CamHoleSeed, CamLead,
    CamLeadKind, CamLimit, CamLimitTool, CamOperation, CamOrientation, CamPathSide, CamPocketParams, CamSettings, CamSetup, CamSide, DataSource,
    MAX_OPS, MAX_SETUPS, MAX_TOOLS, PolygonRegion, StockBox, WcsOriginMode, WorkCoordinateSystem, default_adaptive_params, default_chamfer_params,
    default_contour_params, default_cut, default_drill_params, default_face_params, default_pocket_params,
};
use solidcraft_doc::project::resolve_face_indices;
use solidcraft_doc::{Expr, FeatureKind, select_profiles};
use solidcraft_geom::prelude::*;
use solidcraft_machining::{
    AdaptiveParams, Chain, ChamferParams, Compensation, ContourOptions, ContourParams, Coolant, Cut, Cycle, CycleKind, DepthMode, DrillHole,
    DrillParams, FaceParams, FaceStrategy, Feeds, Heights, Lead, LeadKind, Linking, MachineOutput, Material, MaterialLibrary, Operation, PathSide,
    Planned, PocketParams, Post, Program, Side, SidePasses, Tool, ToolKind, ToolMaterial, adaptive, adaptive_outside, chamfer, contour_chains,
    contour_notes, drill, drill_tool_warning, face, pocket, pocket_outside, readback,
};
use solidcraft_machining_js::JsPost;
use solidcraft_sketch::{LinkGeom, LinkKind};

use super::CommandSpec;
use super::machining_rough::Done;
use crate::params::{bad, bool_, expr, num, req_expr, str_, string_list, vec2, vec2_list, vec3};
use crate::schema::machining::{PostParams, PostReadback, PostResult, ThreadOpParams, ThreadOpResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{Result, Session};
use cad_geom::det::DetMath;

const POST_CONTRACT: TypedContract<PostParams> = TypedContract::new();
const THREAD_CONTRACT: TypedContract<ThreadOpParams> = TypedContract::new();

pub static COMMANDS: &[CommandSpec] = &[
    CommandSpec::new("machining.tool.define", "Define Tool", tool_cmd).icon("hole").params(
        "number (1…9999); kind?: flat_endmill|ball_endmill|bull_endmill|chamfer_mill|face_mill|drill|spot_drill|tap|thread_mill|probe|turning_tool|grooving_tool|parting_tool|thread_turning_tool (default flat_endmill); \
         diameter (mm); flute_length (mm); description?; flutes?; spindle_rpm?; feed?; plunge_feed?; stepdown?; stepover?; \
         cutting_speed? (m/min); feed_per_tooth? (mm); hmax? (mm, the thickest chip: the maker's fz for a full slot); entry_speed? (m/min), entry_feed_per_tooth? (mm), entry_angle? (deg): for going down into full material; coolant?; overall_length?; shank_diameter?; corner_radius?; tip_angle? (deg); \
         tip_diameter?; pitch? (mm); thread_teeth?, neck_diameter? (mm), neck_length? (mm, reach): for a thread mill; overhang? (mm, how far it reaches out of the holder, default its flute length), tool_material? (carbide|hss, default carbide: for the bend limit of roughing); \
         turret?, station? (1-99: where the tool sits on a lathe; any kind), driven? (true: a live tool, a mill or a drill that turns in its station, for machining.turn.driven.*), offset_x?, offset_z? (mm: the tool's measured offsets); \
         turning?: {insert: {code? (ISO 1832, e.g. CNMG120408: shape, clearance, tolerance, edge_length, thickness and corner_radius are read from it where not given), shape? (letter A|B|C|D|E|F|H|K|L|M|O|P|R|S|T|V|W, case does not matter), clearance? (deg), tolerance?, edge_length? (mm), thickness? (mm), corner_radius? (mm), material? (carbide|cermet|ceramic|cbn|pcd|hss), coating?, wiper?}, \
         holder: {style? (straight|offset|boring_bar|blade), hand? (right|left|neutral), approach_angle? (deg, kappa), shank_width?, shank_height? (mm; a round bar uses shank_diameter), tip_orientation? (1-9), internal? (can work inside a bore), min_bore? (mm)}, groove_width? (mm), thread_profile? (iso_metric|unified|whitworth|trapezoid|acme|buttress|other)} \
         for kind turning_tool|grooving_tool|parting_tool|thread_turning_tool (diameter and flute_length then default to the shank and the cutting edge; the deepest cut is worked out from the insert size); presets?: [{name, material? (id in the material library), trochoidal?, cutting_speed?, feed_per_tooth?, spindle_rpm?, \
         feed?, plunge_feed?, stepdown?, stepover?, hmax?, entry_speed?, entry_feed_per_tooth?, entry_angle?, coolant?}]: cutting data for single materials",
    ),
    CommandSpec::new("machining.tool.remove", "Remove Tool", tool_remove).icon("delete").params("number"),
    CommandSpec::new("machining.setup", "CAM Setup", setup_cmd).icon("settings").params(
        "name?: Setup 1, Setup 2, … when omitted; work_offset?: 1…6 (the number of the zero point, default 1); \
         tool_axis?: [x,y,z] (programmed +Z, default [0,0,1]); \
         x_axis?: [x,y,z] (programmed +X, square to the tool axis; omitted, derived); \
         default_orientation?: the tilted plane (3+2) the milling operations without their own `orientation` work in, same shape as an operation's `orientation`; null: none; \
         orientation?: {mode: model|z_and_x|z_and_y|x_and_y, z?: {kind: face|edge, body, at: [x,y,z], name?} (a planar face: its outward normal; an edge: its direction), \
         x?, y?: {body, at, name?} (a straight edge, projected square to Z), flip_x?, flip_y?, flip_z?: bool (reverse the picked axis)}: the work frame from picks on the model \
         (the third axis follows right-handed; the reply's `orientation.axes` has the resolved axes; stock is then in work coordinates relative to the zero, made around the model from stock_spec unless given); \
         work_origin?: [x,y,z] mm part zero in the model (default [0,0,0]); \
         stock?: {min:[x,y,z], max:[x,y,z]}; \
         workholding?: {depth? (a vise: the footprint is diameter × depth, mm), kind?: chuck|collet|center|vise|other (default chuck), end?: min|max (the held end of the stock along work Z, default min), length (mm held), diameter (mm, the holder's outer diameter), body_length? (mm behind the stock end, default 0)}, or null for none; kept when omitted (see machining.turn.profile); \
         material?: workpiece material by id or name in the material library (machining.materials.list), or a whole material {id, name, …}; null = the design's material of the setup's bodies (default); \
         hardness?: Brinell HB, 10…1000, null = the usual one of the material (default); delete?: bool \
         → the setup; its `workpiece` says which material counts, from where, and the hardness's factor for the cutting speed",
    ),
    CommandSpec::new("machining.op.contour", "2D Contour", contour_cmd).icon("cut").params(
        "orientation?: {angles?: {A: degrees, …} | face?: {body, at, name?} (the tool follows the face's outward normal), solution?: 0|1 (which of two axis solutions), output?: cartesian|polar (polar only on a machine that can: the end face of a lathe with driven tools is written as a radius and a C angle), approach?: axial|radial (a lathe with driven tools: the end face (default) or a side plane at the C angle given in `angles`), pivot?: [x, y, z] mm (the point the plane turns about, default the work zero), source?: untilted} or null (3+2: the operation works in a plane tilted by the machine's rotary axes; omitted: the setup's default_orientation; see machining.orientation.from_face); setup; name; tool (number); sketch?: id or name, with profiles?: as solid.extrude; faces?: [{body, name, at?}]; \
         or outer: [[x,y],…] (or regions: [{outer, holes?}]); holes?: [[[x,y],…]]; \
         side?: auto|outside|inside|on (default outside; for picked `edges` default auto: the side without part material; outside/inside are relative to the geometry, not the pick order; on: `path_side` says); the reply's `side_detected` tells the side found; climb?: bool (default true); stock_to_leave? (sideways); \
         stock_to_leave_axial? (on the floor, default 0); tolerance?; ramp_angle?: deg (default 0); \
         lead_in?: none|linear|arc (default none), lead_in_size? (arc radius or line length, default 3 mm), lead_in_extension? (straight run square to \
         the contour ahead of an arc), lead_out? / lead_out_size? / lead_out_extension? (default: as the lead-in), overlap? (past the start of a closed \
         contour); passes? (side passes, the last one on the contour, default 1), pass_step? (from one to the next; default the tool's stepover, else a quarter of its diameter), finish_allowance? (what the last pass takes; default a full step), connect_passes? (bool: from one closed pass into the next at depth), spring_passes? (the last pass again, default 0), spring_feed? (mm/min); compensation?: tool (default: SolidCraft offsets by the tool radius) | control (the machine applies the tool's offset, on during the \
         lead-in, off during the lead-out; needs a lead of at least the tool radius); edges? + body: picked body edges forming the contour, see \
         `edges: [[x,y,z]]`, with path_side?: left|right|on (the tool's side looking along the chain, default left); clearance?; retract?; clearance_from?, retract_from?, top_from?, bottom_from?: what the height is measured from (zero|stock_top|stock_bottom|model_top|model_bottom|geometry|top|bottom|retract or {body, at, kind?: face}; default zero); detail?: bool (the window shows every field); stay_down?: bool (links inside cleared ground at the cutting level), lift_height? (lift above the cutting level for a link that cannot stay down, default none: retract height), lift_at_feed?: bool; limit?: {faces|sketch|regions: the area the tool must not leave (only outer loops), tool?: inside (whole tool inside, default)|center|outside (may go over the edge), open?: [edge picks that are no limit]}; auto_feed?: bool (the feed follows the tool's hmax and, for a contour's wall, rz); rz? (µm, the wall's roughness, with auto_feed); top?; bottom (required unless cut given); stepdown?; \
         feed?; plunge_feed?; spindle_rpm?; coolant? (true|false|water|water_through|air|air_through|high_pressure|high_pressure_through); sections? (contour and chamfer: stretches of the part's contour at another feed: [{from?, to? (mm along the contour) | piece_from?, piece_to? | angle_from?, angle_to? (degrees, the slope in the direction of travel), feed: {mode: absolute|percent, value}}]; the feed changes at the start of a stretch)",
    ),
    CommandSpec::new("machining.op.pocket", "2D Pocket", pocket_cmd).icon("hole").params(
        "orientation?: {angles?: {A: degrees, …} | face?: {body, at, name?} (the tool follows the face's outward normal), solution?: 0|1 (which of two axis solutions), output?: cartesian|polar (polar only on a machine that can: the end face of a lathe with driven tools is written as a radius and a C angle), approach?: axial|radial (a lathe with driven tools: the end face (default) or a side plane at the C angle given in `angles`), pivot?: [x, y, z] mm (the point the plane turns about, default the work zero), source?: untilted} or null (3+2: the operation works in a plane tilted by the machine's rotary axes; omitted: the setup's default_orientation; see machining.orientation.from_face); setup; name; tool (number); sketch?: id or name, with profiles?; faces?; or outer/regions; holes?; \
         stepover? (default half the tool diameter); climb? (default true); stock_to_leave? (sideways); stock_to_leave_axial? (floor); tolerance?; ramp_angle?: deg; \
         region?: pocket|outside (default pocket; outside: clear around the picked outlines, inside the setup's stock outline, entered from the open side); \
         clearance?; retract?; clearance_from?, retract_from?, top_from?, bottom_from?: what the height is measured from (zero|stock_top|stock_bottom|model_top|model_bottom|geometry|top|bottom|retract or {body, at, kind?: face}; default zero); detail?: bool (the window shows every field); stay_down?: bool (links inside cleared ground at the cutting level), lift_height? (lift above the cutting level for a link that cannot stay down, default none: retract height), lift_at_feed?: bool; limit?: {faces|sketch|regions: the area the tool must not leave (only outer loops), tool?: inside (whole tool inside, default)|center|outside (may go over the edge), open?: [edge picks that are no limit]}; auto_feed?: bool (the feed follows the tool's hmax and, for a contour's wall, rz); rz? (µm, the wall's roughness, with auto_feed); top?; bottom; stepdown?; feed?; plunge_feed?; spindle_rpm?; coolant? (true|false|water|water_through|air|air_through|high_pressure|high_pressure_through)",
    ),
    CommandSpec::new("machining.op.adaptive", "Adaptive Clear", adaptive_cmd).icon("hole").params(
        "orientation?: {angles?: {A: degrees, …} | face?: {body, at, name?} (the tool follows the face's outward normal), solution?: 0|1 (which of two axis solutions), output?: cartesian|polar (polar only on a machine that can: the end face of a lathe with driven tools is written as a radius and a C angle), approach?: axial|radial (a lathe with driven tools: the end face (default) or a side plane at the C angle given in `angles`), pivot?: [x, y, z] mm (the point the plane turns about, default the work zero), source?: untilted} or null (3+2: the operation works in a plane tilted by the machine's rotary axes; omitted: the setup's default_orientation; see machining.orientation.from_face); setup; name; tool (number); sketch?: id or name, with profiles?; faces?; or outer/regions; holes?; \
         stepover? (default half the tool diameter); climb?; stock_to_leave? (sideways); stock_to_leave_axial? (floor); tolerance?; \
         region?: pocket|outside (default pocket; outside: roughing around the picked outlines from the stock boundary inwards, needs the setup's stock); \
         clearance?; retract?; clearance_from?, retract_from?, top_from?, bottom_from?: what the height is measured from (zero|stock_top|stock_bottom|model_top|model_bottom|geometry|top|bottom|retract or {body, at, kind?: face}; default zero); detail?: bool (the window shows every field); stay_down?: bool (links inside cleared ground at the cutting level), lift_height? (lift above the cutting level for a link that cannot stay down, default none: retract height), lift_at_feed?: bool; limit?: {faces|sketch|regions: the area the tool must not leave (only outer loops), tool?: inside (whole tool inside, default)|center|outside (may go over the edge), open?: [edge picks that are no limit]}; auto_feed?: bool (the feed follows the tool's hmax and, for a contour's wall, rz); rz? (µm, the wall's roughness, with auto_feed); top?; bottom; stepdown?; feed?; plunge_feed?; spindle_rpm?; coolant? (true|false|water|water_through|air|air_through|high_pressure|high_pressure_through) \
         → constant-engagement clearing; narrow slots are crossed, not cleared",
    ),
    CommandSpec::new("machining.op.rough", "Roughing", rough_cmd).icon("cut").params(
        "orientation?: {angles?: {A: degrees, …} | face?: {body, at, name?} (the tool follows the face's outward normal), solution?: 0|1 (which of two axis solutions), output?: cartesian|polar (polar only on a machine that can: the end face of a lathe with driven tools is written as a radius and a C angle), approach?: axial|radial (a lathe with driven tools: the end face (default) or a side plane at the C angle given in `angles`), pivot?: [x, y, z] mm (the point the plane turns about, default the work zero), source?: untilted} or null (3+2: the operation works in a plane tilted by the machine's rotary axes; omitted: the setup's default_orientation; see machining.orientation.from_face); setup; name; tool (number); picked outlines (2D): sketch?: id or name, with profiles?; faces?; or outer/regions; holes?; none of them: the setup's part, cleared around, above and inside \
         (3D, needs the setup's stock); pace?: 0 (gentle: a weak clamping, a fragile part) … 1 (fast: a firm one), default 0.5: engagement angle, chip, cutting speed and entry follow it; \
         region?: pocket|outside (2D, default pocket); rest?: bool (cut only what the setup's operations before this one have left of the stock; default false in 2D, always so in 3D); \
         area_by_area?: bool (finish each pocket or separate area through all its depths before the next, default false: level by level); step_up? (3D: after each full depth, levels this far apart going up along sloped and curved walls; default none); stock_to_leave?; stock_to_leave_axial?; tolerance?; climb?; \
         entry?: auto|helix|ramp|open|plunge (default auto: where there is no material, else helix, else ramp; open: beside the stock or into a bore that is there); entry_angle?: deg (default the tool's, else 3); \
         taper?: deg (default 3: the helix widens towards the top); cutting_speed? (m/min), feed_per_tooth? (mm), entry_speed? (m/min), entry_feed_per_tooth? (mm): instead of the worked out ones; \
         link_feed? (mm/min: between two places of work; default three times the cutting feed); stay_down? 0 (lift for every way longer than link_distance) … 1 (stay down in cleared ground whatever the distance), default 0.3; link_distance? (ways up to this long stay down; default two tool radii); \
         stepdown? (default: the tool's trochoidal one, else two diameters, at most the flutes); clearance?; retract?; clearance_from?, retract_from?, top_from?, bottom_from? (as machining.op.pocket); top?; bottom; coolant? \
         → loops with a constant mean chip and a bounded engagement; feeds and speeds are worked out from the tool's data, the setup's material, hardness and machine; also {minutes, peak_angle (deg), spindle_rpm, removed_volume (cm³ taken out of the material still standing: stock less part less earlier operations), removal_rate {mean, peak} (cm³/min: mean = volume over the time of the feed moves, peak = highest over a stretch of path as long as the cutter is wide, both from the finished path)}",
    ),
    CommandSpec::new("machining.op.face", "Face Milling", face_cmd).icon("cut").params(
        "orientation?: {angles?: {A: degrees, …} | face?: {body, at, name?} (the tool follows the face's outward normal), solution?: 0|1 (which of two axis solutions), output?: cartesian|polar (polar only on a machine that can: the end face of a lathe with driven tools is written as a radius and a C angle), approach?: axial|radial (a lathe with driven tools: the end face (default) or a side plane at the C angle given in `angles`), pivot?: [x, y, z] mm (the point the plane turns about, default the work zero), source?: untilted} or null (3+2: the operation works in a plane tilted by the machine's rotary axes; omitted: the setup's default_orientation; see machining.orientation.from_face); setup; name; tool (number); faces?: [{body, name | at}] (omitted: the outline of the setup's stock); \
         strategy?: zigzag|one_way|spiral (default zigzag); stepover? (default 75% of the tool diameter, at most the diameter); \
         angle?: deg, direction of the passes in the setup's XY (default 0); overrun? (how far the tool passes beyond the outline, default 50% of the \
         tool diameter); stock_to_leave? (on the floor, default 0); finish_stepdown? (depth of the last pass); climb? (default true: decides the direction \
         of one-way passes, spirals and the first zigzag pass); tolerance?; clearance?; retract?; clearance_from?, retract_from?, top_from?, bottom_from?: what the height is measured from (zero|stock_top|stock_bottom|model_top|model_bottom|geometry|top|bottom|retract or {body, at, kind?: face}; default zero); detail?: bool (the window shows every field); stay_down?: bool (links inside cleared ground at the cutting level), lift_height? (lift above the cutting level for a link that cannot stay down, default none: retract height), lift_at_feed?: bool; limit?: {faces|sketch|regions: the area the tool must not leave (only outer loops), tool?: inside (whole tool inside, default)|center|outside (may go over the edge), open?: [edge picks that are no limit]}; auto_feed?: bool (the feed follows the tool's hmax and, for a contour's wall, rz); rz? (µm, the wall's roughness, with auto_feed); \
         top? (default the stock's top in work Z); bottom? (default the model's top in work Z); stepdown? (default the whole depth when it is no more \
         than the tool's stepdown, else the tool's); feed?; plunge_feed?; spindle_rpm?; coolant? (true|false|water|water_through|air|air_through|high_pressure|high_pressure_through) \
         → the tool starts and ends outside the material and never plunges into it",
    ),
    CommandSpec::new("machining.op.drill", "Drilling", drill_cmd).icon("hole").params(
        "orientation?: {angles?: {A: degrees, …} | face?: {body, at, name?} (the tool follows the face's outward normal), solution?: 0|1 (which of two axis solutions), output?: cartesian|polar (polar only on a machine that can: the end face of a lathe with driven tools is written as a radius and a C angle), approach?: axial|radial (a lathe with driven tools: the end face (default) or a side plane at the C angle given in `angles`), pivot?: [x, y, z] mm (the point the plane turns about, default the work zero), source?: untilted} or null (3+2: the operation works in a plane tilted by the machine's rotary axes; omitted: the setup's default_orientation; see machining.orientation.from_face); setup; name; tool (number: drill, spot drill, end mill; a chamfer mill for centre-drilling); seeds: [{body, at: [x,y,z] on the wall of a hole | name, \
         same_diameter?: bool (default true: every reachable hole of that diameter)}] (or faces: the same); diameter_tolerance? (default 0.01); \
         excluded?: [[x,y,z]] (holes taken out again), exclude_seeds?: [{body, at}] (the same, by a point on the wall); cycle?: drill|dwell|peck|chip_break|bore (default drill); \
         depth_mode?: bottom|full_diameter|through|depth (default full_diameter: the full diameter reaches the hole's bottom, the drill point \
         goes deeper); breakthrough? (mm, mode through); depth? (mm below each opening, mode depth); peck? (default 3 mm); chip_retract? (default 0.5 mm); \
         dwell? (s); order?: bool (nearest first from the setup's zero, default true); return_to_r?: bool; output?: cycle|expanded (default cycle; expanded: single blocks, no canned cycle in any post); clearance? (default 10 mm); \
         retract? (R plane, default 2 mm: above each hole's top by retract - top); top? (default 0); feed? (mm/min); spindle_rpm?; coolant? (true|false|water|water_through|air|air_through|high_pressure|high_pressure_through) \
         → holes are recognised from the model again at post time; the post writes canned cycles when it knows them",
    ),
    CommandSpec::new("machining.op.tap", "Tapping", tap_cmd).icon("hole").params(
        "as machining.op.drill, with the tapping cycle: tool must be a tap with a pitch; the feed is the pitch times the spindle speed; \
         depth_mode? default bottom (the thread runs to the bottom of the hole); dwell? at the bottom",
    ),
    CommandSpec::new("machining.op.chamfer", "Chamfer", chamfer_cmd).icon("cut").params(
        "orientation? (3+2, as machining.op.contour); setup; name; tool (a chamfer mill, or a spot drill); faces?: [{body, name | at}] planar faces whose outline is chamfered, or seeds?: [{body, at, \
         same_diameter?}] picked holes whose opening is chamfered; width? (mm on the face, default 0.5; deburring 0.3); tip_offset? (mm the tip goes \
         below the chamfer, default 0); angle? (the chamfer angle you want, default 45 deg: only a check against the tool's tip angle, the chamfer \
         follows the tool); side?: outside|inside (default outside: the picked outline is the part; inside: it is an opening); climb?; tolerance?; \
         clearance?; retract?; clearance_from?, retract_from?, top_from?, bottom_from?: what the height is measured from (zero|stock_top|stock_bottom|model_top|model_bottom|geometry|top|bottom|retract or {body, at, kind?: face}; default zero); top? (height of the edge; default the first face's plane; holes use their own opening); feed?; plunge_feed?; \
         spindle_rpm?; coolant? (true|false|water|water_through|air|air_through|high_pressure|high_pressure_through)",
    ),
    CommandSpec::new("machining.op.thread", "Thread Milling", crate::checked!("machining.op.thread", thread_cmd))
        .icon("hole")
        .contract(&THREAD_CONTRACT)
        .output(output_schema_for::<ThreadOpResult>)
        .params(
            "orientation?: {angles?: {A: degrees, …} | face?: {body, at, name?} (the tool follows the face's outward normal), solution?: 0|1 (which of two axis solutions), output?: cartesian|polar (polar only on a machine that can: the end face of a lathe with driven tools is written as a radius and a C angle), approach?: axial|radial (a lathe with driven tools: the end face (default) or a side plane at the C angle given in `angles`), pivot?: [x, y, z] mm (the point the plane turns about, default the work zero), source?: untilted} or null (3+2: the operation works in a plane tilted by the machine's rotary axes; omitted: the setup's default_orientation; see machining.orientation.from_face); setup; name; tool (number of a thread mill); internal threads: seeds: [{body, at: [x,y,z] on the wall of a hole | name, same_diameter?}], \
             diameter_tolerance?, excluded?, exclude_seeds? (as machining.op.drill); external threads: bosses: [{body, at: [x,y,z] on the cylindrical face | name}]; \
             diameter? (nominal, mm; default the model's thread, else the ISO metric coarse size that fits), pitch? (mm), length? (from the top), hand?: right|left, \
             climb? (default true), passes? (radial, default 2), spring_passes? (default 0), allowance? (mm radially, above 0 cuts deeper), \
             lead_clearance? (mm, external, default 1); feed? (mm/min at the cutting edge); plunge_feed?; spindle_rpm?; clearance?; retract? (above each top by retract - top); \
             clearance_from?; top?; coolant?",
        ),
    CommandSpec::new("machining.op.remove", "Remove CAM Operation", delete_op).icon("delete").params("setup; name"),
    CommandSpec::new("machining.post", "Post Process", crate::checked!("machining.post", post_cmd))
        .icon("export")
        .noundo()
        .contract(&POST_CONTRACT)
        .output(output_schema_for::<PostResult>)
        .params(
            "setup; post?: the name of a post file in the posts folder (JavaScript posts, see js_posts of `machining.list`) | rs274 (the declarative standard post) | name of a post saved on the design (default: the standard post); \
             source?: JavaScript text of a custom post (wins over `post`); properties?: {name: value} overriding the \
             post's `post.properties` defaults; program?: name (default the setup's) → \
             {format, extension, code, post, operations, work_offset, readback, thinning?: [{operation, before, after, tolerance, max_deviation, warning?}]}. A roughing operation of a setup whose machine has a lookahead or a block rate is thinned (see Machine); the code is always read back \
             and checked against the toolpaths (the thinned ones). Turning operations are written by a lathe post only (a post for lathes, see js_posts of `machining.list`: constant surface speed with a speed limit, feed per revolution, threads, tool station and offset; property diameterProgramming, default true); the read-back also checks feed kind, thread lead and spindle state. A milling post refuses them, a lathe post refuses milling; a machine that cannot turn (or has no constant surface speed where an operation uses it) is refused.",
        ),
    CommandSpec::new("machining.toolpaths", "Show Toolpaths", toolpaths_cmd).icon("cut").noundo().params(
        "setup, sim? → {setup, operations: [{name, tool, error?, rapid: [[[x,y,z],…]], feed: [[[x,y,z],…]], cut_length, rapid_length, total_minutes, thinning?: {before, after, tolerance, max_deviation, warning?}, sim?: [[x,y,z,feed],…]}]} \
         in model coordinates, arcs as short lines, for drawing in the view; with sim the moves in order, feed 0 for a rapid, `sim_truncated` (the points stop short of the path) and the reply's `frame` {o,x,y,z} (the work zero and axes in model coordinates) and `stock` {min,max} (in work coordinates), and `marks`: [indices into `sim` of the points that end a program line \
         (an arc is one line, its chords are not marked; approximate: counted as the standard post writes it; drilling cycles and other posts are not modelled, points are in model coordinates)], `lines`: the number of program lines of motion (rapid, line and arc moves) of the whole operation",
    ),
    CommandSpec::new("machining.list", "List CAM", list_cmd).icon("list").noundo().params("→ tools, setups (with operations), saved posts, engine declarative posts and the post files in the posts folder (js_posts)"),
];

/// The tool the parameters of `machining.tool.define` and `machining.library.save_tool` describe.
pub(crate) fn tool_from_params(cmd: &str, p: &Value) -> Result<Tool> {
    let number = num(p, "number")
        .filter(|n| *n >= 1.0 && *n <= 9999.0 && n.fract() == 0.0)
        .map(|n| n as u32)
        .ok_or_else(|| bad(cmd, "`number` must be an integer 1…9999"))?;
    let kind = match str_(p, "kind").unwrap_or("flat_endmill") {
        "flat_endmill" => ToolKind::FlatEndmill,
        "ball_endmill" => ToolKind::BallEndmill,
        "bull_endmill" => ToolKind::BullEndmill,
        "chamfer_mill" => ToolKind::ChamferMill,
        "face_mill" => ToolKind::FaceMill,
        "drill" => ToolKind::Drill,
        "spot_drill" => ToolKind::SpotDrill,
        "tap" => ToolKind::Tap,
        "thread_mill" => ToolKind::ThreadMill,
        "turning_tool" => ToolKind::TurningTool,
        "grooving_tool" => ToolKind::GroovingTool,
        "parting_tool" => ToolKind::PartingTool,
        "thread_turning_tool" => ToolKind::ThreadTurningTool,
        "probe" => ToolKind::Probe,
        other => {
            return Err(bad(
                cmd,
                format!(
                    "unknown tool kind `{other}` (flat_endmill, ball_endmill, bull_endmill, chamfer_mill, face_mill, drill, spot_drill, tap, thread_mill, turning_tool, grooving_tool, parting_tool, thread_turning_tool, probe)"
                ),
            ));
        }
    };
    let turning = turning_from_params(cmd, p, kind)?;
    // A turning tool's size is worked out from its shank and insert when it is not given.
    let (diameter, flute_length) = match (&turning, num(p, "diameter"), num(p, "flute_length")) {
        (Some(t), d, f) => {
            let (rd, rf) = t.reference_size(num(p, "shank_diameter"));
            (d.unwrap_or(rd), f.unwrap_or(rf))
        }
        (None, d, f) => (d.ok_or_else(|| bad(cmd, "`diameter` is required (mm)"))?, f.ok_or_else(|| bad(cmd, "`flute_length` is required (mm)"))?),
    };
    let mut tool = Tool::new(number, kind, diameter, flute_length);
    // A turning tool has one cutting edge: its feed per tooth is the feed per revolution.
    if turning.is_some() {
        tool.flutes = 1;
    }
    tool.turning = turning;
    tool.turret = num(p, "turret").filter(|n| n.fract() == 0.0 && *n >= 0.0 && *n <= 1000.0).map(|n| n as u32);
    tool.station = num(p, "station").filter(|n| n.fract() == 0.0 && *n >= 0.0 && *n <= 1000.0).map(|n| n as u32);
    tool.driven = p.get("driven").and_then(Value::as_bool).unwrap_or(false);
    tool.offset_x = num(p, "offset_x");
    tool.offset_z = num(p, "offset_z");
    if let Some(d) = str_(p, "description") {
        tool.description = d.chars().take(256).collect();
    }
    if let Some(f) = num(p, "flutes").filter(|n| *n >= 1.0 && *n <= 100.0 && n.fract() == 0.0) {
        tool.flutes = f as u32;
    }
    tool.spindle_rpm = num(p, "spindle_rpm");
    tool.feed = num(p, "feed");
    tool.plunge_feed = num(p, "plunge_feed");
    tool.stepdown = num(p, "stepdown");
    tool.stepover = num(p, "stepover");
    tool.cutting_speed = num(p, "cutting_speed");
    tool.feed_per_tooth = num(p, "feed_per_tooth");
    tool.hmax = num(p, "hmax");
    tool.entry_speed = num(p, "entry_speed");
    tool.entry_feed_per_tooth = num(p, "entry_feed_per_tooth");
    tool.entry_angle = num(p, "entry_angle");
    tool.coolant = tool_coolant(cmd, p)?;
    tool.overall_length = num(p, "overall_length");
    tool.shank_diameter = num(p, "shank_diameter");
    tool.corner_radius = num(p, "corner_radius");
    tool.tip_angle = num(p, "tip_angle");
    tool.tip_diameter = num(p, "tip_diameter");
    tool.pitch = num(p, "pitch");
    tool.thread_teeth = num(p, "thread_teeth").filter(|n| *n >= 0.0 && *n <= 1000.0 && n.fract() == 0.0).map(|n| n as u32);
    tool.neck_diameter = num(p, "neck_diameter");
    tool.neck_length = num(p, "neck_length");
    tool.overhang = num(p, "overhang");
    tool.tool_material = match str_(p, "tool_material") {
        None | Some("") => None,
        Some("carbide") => Some(ToolMaterial::Carbide),
        Some("hss") => Some(ToolMaterial::Hss),
        Some(other) => return Err(bad(cmd, format!("`tool_material` must be carbide or hss (not `{other}`)"))),
    };
    if tool.kind == ToolKind::ThreadMill && tool.thread_teeth.is_none() {
        return Err(bad(cmd, "a thread mill needs `thread_teeth`: the number of teeth one above the other (1 for a single point)"));
    }
    tool.presets = parse_value(cmd, p, "presets", Vec::new())?;
    tool.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(tool)
}

/// The keys a `turning` object, its `insert` and its `holder` may hold: anything else is a typing
/// mistake the file format would otherwise swallow.
const TURNING_KEYS: &[&str] = &["insert", "holder", "groove_width", "thread_profile"];
const INSERT_KEYS: &[&str] =
    &["code", "shape", "clearance", "tolerance", "edge_length", "thickness", "corner_radius", "material", "coating", "wiper"];
const HOLDER_KEYS: &[&str] = &["style", "hand", "approach_angle", "shank_width", "shank_height", "tip_orientation", "internal", "min_bore"];

fn only_keys(cmd: &str, what: &str, value: &Value, allowed: &[&str]) -> Result<()> {
    let Some(map) = value.as_object() else { return Ok(()) };
    match map.keys().find(|k| !allowed.contains(&k.as_str())) {
        Some(key) => Err(bad(cmd, format!("`{what}` has no `{key}` (it takes {})", allowed.join(", ")))),
        None => Ok(()),
    }
}

/// The `turning` object of a turning tool, with the numbers its insert code gives filled in where
/// they are not typed. A tool of another kind has none: giving one is an error. The insert of a
/// turning tool must have a code that can be read or an edge length; the inserts of grooving,
/// parting and thread tools often have codes that are no ISO 1832 ones and stay free text.
fn turning_from_params(cmd: &str, p: &Value, kind: ToolKind) -> Result<Option<solidcraft_machining::turning::TurningData>> {
    use solidcraft_machining::turning::TurningData;
    let given = p.get("turning").filter(|v| !v.is_null());
    if !kind.turns() {
        return match given {
            Some(_) => Err(bad(cmd, "`turning` is for the turning kinds (turning_tool, grooving_tool, parting_tool, thread_turning_tool)")),
            None => Ok(None),
        };
    }
    let mut value = given.cloned().unwrap_or_else(|| json!({}));
    only_keys(cmd, "turning", &value, TURNING_KEYS)?;
    only_keys(cmd, "turning.insert", &value["insert"], INSERT_KEYS)?;
    only_keys(cmd, "turning.holder", &value["holder"], HOLDER_KEYS)?;
    // The shape is a letter, written as the maker prints it (C) or in lower case.
    if let Some(shape) = value.pointer_mut("/insert/shape")
        && let Some(letter) = shape.as_str().map(str::to_lowercase)
    {
        *shape = json!(letter);
    }
    let mut data: TurningData = serde_json::from_value(value).map_err(|e| bad(cmd, format!("`turning`: {e}")))?;
    if !data.insert.code.trim().is_empty() {
        data.insert.code = data.insert.code.trim().to_uppercase();
        if let Err(why) = data.insert.fill_from_code()
            && kind == ToolKind::TurningTool
            && data.insert.edge_length.is_none()
        {
            return Err(bad(cmd, format!("`turning.insert.code`: {why}; or give `edge_length`")));
        }
    }
    Ok(Some(data))
}

fn tool_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.tool.define";
    let tool = tool_from_params(cmd, p)?;
    let number = tool.number;
    let doc = s.doc_mut();
    if doc.machining.tools.len() >= MAX_TOOLS && !doc.machining.tools.iter().any(|t| t.number == number) {
        return Err(bad(cmd, format!("a design has at most {MAX_TOOLS} tools")));
    }
    match doc.machining.tools.iter_mut().find(|t| t.number == number) {
        Some(slot) => *slot = tool.clone(),
        None => doc.machining.tools.push(tool.clone()),
    }
    doc.machining.tools.sort_by_key(|t| t.number);
    Ok(json!({"tool": tool}))
}

fn tool_remove(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.tool.remove";
    let number = num(p, "number")
        .filter(|n| *n >= 1.0 && *n <= 9999.0 && n.fract() == 0.0)
        .map(|n| n as u32)
        .ok_or_else(|| bad(cmd, "`number` must be an integer 1…9999"))?;
    let doc = s.doc_mut();
    if doc.machining.setups.iter().any(|setup| setup.operations.iter().any(|op| op.tool() == number)) {
        return Err(bad(cmd, format!("tool {number} is used by an operation")));
    }
    let before = doc.machining.tools.len();
    doc.machining.tools.retain(|t| t.number != number);
    if doc.machining.tools.len() == before {
        return Err(bad(cmd, format!("no tool {number}")));
    }
    Ok(json!({"deleted": number}))
}

fn setup_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.setup";
    let named = str_(p, "name").map(str::trim).filter(|n| !n.is_empty() && n.len() <= 128).map(str::to_string);
    if bool_(p, "delete").unwrap_or(false) {
        let name = named.ok_or_else(|| bad(cmd, "`name` is required to delete a setup"))?;
        let doc = s.doc_mut();
        let before = doc.machining.setups.len();
        doc.machining.setups.retain(|x| x.name != name);
        if doc.machining.setups.len() == before {
            return Err(bad(cmd, format!("no setup `{name}`")));
        }
        doc.machining.forget_hidden(&name, None);
        return Ok(json!({"deleted": name}));
    }
    let name = named.unwrap_or_else(|| s.doc.machining.unused_setup_name());
    let existing = s.doc.machining.setup(&name).cloned();
    let work_offset = num(p, "work_offset").map_or(existing.as_ref().map(|e| e.work_offset).unwrap_or(1), |n| n as u8);
    let tool_axis = match p.get("tool_axis") {
        Some(v) => {
            let a = vec3(v).ok_or_else(|| bad(cmd, "`tool_axis` must be [x, y, z]"))?;
            [a.x, a.y, a.z]
        }
        None => existing.as_ref().map(|e| e.tool_axis).unwrap_or([0.0, 0.0, 1.0]),
    };
    let work_origin = match p.get("work_origin") {
        Some(v) => {
            let a = vec3(v).ok_or_else(|| bad(cmd, "`work_origin` must be [x, y, z]"))?;
            [a.x, a.y, a.z]
        }
        None => existing.as_ref().map(|e| e.work_origin).unwrap_or([0.0, 0.0, 0.0]),
    };
    let x_axis = match p.get("x_axis") {
        Some(v) => {
            let a = vec3(v).ok_or_else(|| bad(cmd, "`x_axis` must be [x, y, z]"))?;
            Some([a.x, a.y, a.z])
        }
        None => existing.as_ref().and_then(|e| e.x_axis),
    };
    let stock = match p.get("stock") {
        None => existing.as_ref().and_then(|e| e.stock),
        Some(v) if v.get("min").is_some() => Some(stock_box(cmd, v)?),
        Some(_) => existing.as_ref().and_then(|e| e.stock),
    };
    let mut setup = CamSetup::new(&name);
    setup.work_offset = work_offset;
    setup.tool_axis = tool_axis;
    setup.x_axis = x_axis;
    setup.work_origin = work_origin;
    setup.stock = stock;
    setup.stock_spec = parse_value(cmd, p, "stock_spec", existing.as_ref().map(|e| e.stock_spec.clone()).unwrap_or_default())?;
    setup.workholding = parse_value(cmd, p, "workholding", existing.as_ref().and_then(|e| e.workholding))?;
    setup.wcs = parse_value(cmd, p, "wcs", existing.as_ref().map(|e| e.wcs.clone()).unwrap_or_default())?;
    setup.wcs_orientation = parse_value(cmd, p, "wcs_orientation", existing.as_ref().map(|e| e.wcs_orientation).unwrap_or_default())?;
    setup.wcs_origin_mode =
        parse_value(cmd, p, "wcs_origin_mode", existing.as_ref().map(|e| e.wcs_origin_mode).unwrap_or(WcsOriginMode::SelectedPoint))?;
    setup.box_point = parse_value(cmd, p, "box_point", existing.as_ref().map(|e| e.box_point).unwrap_or_default())?;
    setup.flip_z = bool_(p, "flip_z").unwrap_or(existing.as_ref().map(|e| e.flip_z).unwrap_or(false));
    setup.flip_x = bool_(p, "flip_x").unwrap_or(existing.as_ref().map(|e| e.flip_x).unwrap_or(false));
    setup.model_bodies = if p.get("model_bodies").is_some() {
        string_list(cmd, p, "model_bodies")?
    } else {
        existing.as_ref().map(|e| e.model_bodies.clone()).unwrap_or_default()
    };
    setup.operation_type = parse_value(cmd, p, "operation_type", existing.as_ref().map(|e| e.operation_type).unwrap_or_default())?;
    setup.default_orientation = match p.get("default_orientation") {
        None => existing.as_ref().and_then(|e| e.default_orientation.clone()),
        Some(Value::Null) => None,
        Some(v) => Some(super::machining_tilt::read(s, cmd, v)?),
    };
    setup.post_opts = parse_value(cmd, p, "post_opts", existing.as_ref().map(|e| e.post_opts.clone()).unwrap_or_default())?;
    setup.machine = match p.get("machine") {
        Some(Value::String(s)) if !s.is_empty() => Some(s.clone()),
        Some(Value::Null) => None,
        Some(_) => return Err(bad(cmd, "`machine` must be a name or null")),
        None => existing.as_ref().and_then(|e| e.machine.clone()),
    };
    // The machine's data is copied into the design when the machine is chosen; later saves keep the
    // design's copy (the list is not allowed to change it silently).
    let kept =
        existing.as_ref().filter(|e| e.machine == setup.machine && e.machine_data.as_ref().is_some_and(|m| Some(&m.id) == setup.machine.as_ref()));
    (setup.machine_data, setup.machine_source) = match (&setup.machine, kept) {
        (None, _) => (None, Default::default()),
        (Some(_), Some(e)) => (e.machine_data.clone(), e.machine_source),
        (Some(id), None) => (super::machining_machines::find(id), Default::default()),
    };
    setup.post = match p.get("post") {
        Some(Value::String(s)) if !s.is_empty() => Some(s.clone()),
        Some(Value::Null) => None,
        Some(_) => return Err(bad(cmd, "`post` must be a name or null")),
        None => existing.as_ref().and_then(|e| e.post.clone()),
    };
    setup.material = match p.get("material") {
        Some(Value::String(text)) if !text.trim().is_empty() => {
            let library = super::machining_materials::library();
            let found = library.find(text).cloned();
            Some(found.ok_or_else(|| bad(cmd, format!("no material `{}` in the material library (machining.materials.list)", text.trim())))?)
        }
        Some(v @ Value::Object(_)) => Some(serde_json::from_value(v.clone()).map_err(|e| bad(cmd, format!("`material`: {e}")))?),
        Some(Value::Null) => None,
        Some(_) => return Err(bad(cmd, "`material` must be a material's name, a material or null")),
        None => existing.as_ref().and_then(|e| e.material.clone()),
    };
    setup.material_source = match (&setup.material, &existing) {
        (None, _) => Default::default(),
        (Some(m), Some(e)) if e.material.as_ref() == Some(m) => e.material_source,
        (Some(m), _) if super::machining_materials::library().materials.iter().any(|x| x == m) => Default::default(),
        (Some(_), _) => DataSource::File,
    };
    setup.hardness = match p.get("hardness") {
        Some(Value::Null) => None,
        Some(_) => Some(num(p, "hardness").ok_or_else(|| bad(cmd, "`hardness` must be a number (HB) or null"))?),
        // A measured hardness belongs to the material it was measured on.
        None => existing.as_ref().filter(|e| e.material.as_ref().map(|m| &m.id) == setup.material.as_ref().map(|m| &m.id)).and_then(|e| e.hardness),
    };
    if let Some(o) = p.get("orientation").filter(|o| !o.is_null()) {
        super::machining_orient::read_orientation(s, cmd, o, &mut setup)?;
    } else if let Some(e) = &existing {
        setup.wcs_picks = e.wcs_picks.clone();
        setup.flip_y = e.flip_y;
    }
    if p.get("wcs").is_some() {
        setup.work_origin = setup.wcs.origin;
        setup.tool_axis = setup.wcs.z_axis();
        setup.x_axis = Some(setup.wcs.x_axis);
    } else if existing.is_none() || p.get("work_origin").is_some() {
        setup.wcs.origin = setup.work_origin;
    }
    if setup.wcs_orientation.from_picks() {
        let axes = super::machining_orient::resolve(s, setup.wcs_orientation, &setup.wcs_picks, [setup.flip_x, setup.flip_y, setup.flip_z])
            .map_err(|e| bad(cmd, e))?;
        super::machining_orient::apply(&mut setup, axes);
        // The stock of a picked orientation is a box in work coordinates: made from `stock_spec`
        // around the model unless given.
        let given = p.get("stock").is_some_and(|v| v.get("min").is_some());
        if !given {
            let frame = work_frame(&setup).map_err(|e| bad(cmd, e))?;
            setup.stock = stock_around_model(s, &setup, &frame);
        }
    } else if existing.as_ref().is_some_and(|e| e.wcs_orientation.from_picks()) && p.get("stock").is_none() {
        // The old stock was in work coordinates: it means nothing in the model; the frame is the model's again.
        setup.stock = None;
        if p.get("x_axis").is_none() {
            setup.x_axis = None;
        }
        if p.get("tool_axis").is_none() {
            setup.tool_axis = [0.0, 0.0, 1.0];
        }
        if p.get("wcs").is_none() {
            setup.wcs = WorkCoordinateSystem { origin: setup.work_origin, ..WorkCoordinateSystem::default() };
        }
    }
    if (1..=6).contains(&setup.post_opts.wcs_offset) && p.get("post_opts").is_some() && p.get("work_offset").is_none() {
        setup.work_offset = setup.post_opts.wcs_offset as u8;
    }
    if let Some(existing) = &existing {
        setup.operations = existing.operations.clone();
    }
    setup.validate().map_err(|e| bad(cmd, e.to_string()))?;
    let doc = s.doc_mut();
    if doc.machining.setups.len() >= MAX_SETUPS && !doc.machining.setups.iter().any(|x| x.name == name) {
        return Err(bad(cmd, format!("a design has at most {MAX_SETUPS} setups")));
    }
    match doc.machining.setups.iter_mut().find(|x| x.name == name) {
        Some(slot) => {
            let operations = std::mem::take(&mut slot.operations);
            *slot = setup.clone();
            slot.operations = operations;
        }
        None => doc.machining.setups.push(setup.clone()),
    }
    Ok(json!({"setup": setup_json(s, s.doc.machining.setup(&name).unwrap_or(&setup))}))
}

/// What the design says the bodies of a setup are made of.
#[derive(Clone, Debug, Default, PartialEq)]
pub struct DesignMaterial {
    /// The one material of the library it is.
    pub known: Option<Material>,
    /// The materials as the design names them, each once; empty when none is assigned.
    pub names: Vec<String>,
}

/// The material the design gives `bodies` (all of them when empty). Only an assigned material
/// counts, and only one the library knows: "Steel" says too little.
pub fn design_material(s: &Session, bodies: &[String], library: &[Material]) -> DesignMaterial {
    let library = MaterialLibrary { format: solidcraft_machining::MATERIALS_FORMAT, materials: library.to_vec() };
    let mut names: Vec<String> = Vec::new();
    let mut every_body = true;
    for body in s.model.state().bodies.iter().filter(|b| bodies.is_empty() || bodies.contains(&b.name)) {
        match s.doc.resolved_body_material(&body.name).map(str::trim).filter(|m| !m.is_empty()) {
            Some(m) if names.iter().any(|n| n.eq_ignore_ascii_case(m)) => {}
            Some(m) => names.push(m.to_owned()),
            None => every_body = false,
        }
    }
    let mut found = names.iter().map(|n| library.find(n));
    let first = found.next().flatten();
    let known = first.filter(|m| every_body && found.all(|other| other.is_some_and(|o| o.id == m.id))).cloned();
    DesignMaterial { known, names }
}

/// The material the planner works with: the setup's own, else the one of `library` the design names.
pub fn setup_material(s: &Session, setup: &CamSetup, library: &[Material]) -> Option<Material> {
    setup.material.clone().or_else(|| design_material(s, &setup.model_bodies, library).known)
}

fn workpiece_json(s: &Session, setup: &CamSetup) -> Value {
    let design = design_material(s, &setup.model_bodies, &super::machining_materials::library().materials);
    let from = if setup.material.is_some() { "setup" } else { "design" };
    let material = setup.material.as_ref().or(design.known.as_ref());
    let hardness = setup.hardness.or_else(|| material.and_then(|m| m.hardness));
    let factor = material.zip(hardness).and_then(|(m, h)| m.speed_factor(h));
    json!({
        "material": material.map(|m| &m.id), "name": material.map(|m| &m.name), "from": from, "design_materials": design.names,
        "hardness": hardness, "speed_factor": factor.map(|f| f.0), "hardness_in_table": factor.map(|f| f.1),
    })
}

fn parse_value<T: serde::de::DeserializeOwned>(cmd: &str, p: &Value, k: &str, fallback: T) -> Result<T> {
    match p.get(k) {
        None => Ok(fallback),
        Some(v) => serde_json::from_value(v.clone()).map_err(|e| bad(cmd, format!("`{k}`: {e}"))),
    }
}

fn stock_box(cmd: &str, v: &Value) -> Result<StockBox> {
    let min = v.get("min").and_then(Value::as_array).filter(|a| a.len() == 3);
    let max = v.get("max").and_then(Value::as_array).filter(|a| a.len() == 3);
    let (Some(min), Some(max)) = (min, max) else {
        return Err(bad(cmd, "`stock` must be {min:[x,y,z], max:[x,y,z]}"));
    };
    let parse = |a: &[Value]| -> Result<[f64; 3]> {
        Ok([
            a[0].as_f64().filter(|x| x.is_finite()).ok_or_else(|| bad(cmd, "stock coordinates must be finite"))?,
            a[1].as_f64().filter(|x| x.is_finite()).ok_or_else(|| bad(cmd, "stock coordinates must be finite"))?,
            a[2].as_f64().filter(|x| x.is_finite()).ok_or_else(|| bad(cmd, "stock coordinates must be finite"))?,
        ])
    };
    let box_ = StockBox { min: parse(min)?, max: parse(max)? };
    box_.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(box_)
}

fn contour_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.contour", OpKind::Contour)
}

fn pocket_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.pocket", OpKind::Pocket)
}

fn face_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.face", OpKind::Face)
}

fn drill_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.drill", OpKind::Drill)
}

fn tap_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.tap", OpKind::Tap)
}

fn chamfer_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.chamfer", OpKind::Chamfer)
}

fn thread_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.thread", OpKind::Thread)
}

fn adaptive_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.adaptive", OpKind::Adaptive)
}

fn rough_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    op_cmd(s, p, "machining.op.rough", OpKind::Rough)
}

/// Which operation `op_cmd` builds.
#[derive(Clone, Copy, PartialEq)]
enum OpKind {
    Contour,
    Pocket,
    Adaptive,
    Rough,
    Face,
    Drill,
    Tap,
    Chamfer,
    Thread,
}

/// A coolant value as `true` (water from outside), `false` or a key of [`Coolant`].
fn coolant_value(cmd: &str, v: &Value) -> Result<Coolant> {
    match v {
        Value::Bool(b) => Ok(if *b { Coolant::Water } else { Coolant::Off }),
        Value::String(key) => Coolant::from_key(key.trim()).ok_or_else(|| {
            let keys: Vec<&str> = Coolant::ALL.iter().map(|c| c.key()).collect();
            bad(cmd, format!("unknown coolant `{key}` (true, false or one of {})", keys.join(", ")))
        }),
        _ => Err(bad(cmd, "`coolant` must be true, false or the name of a coolant")),
    }
}

/// The coolant a tool or one of its presets brings along; none when it says nothing.
pub(super) fn tool_coolant(cmd: &str, p: &Value) -> Result<Option<Coolant>> {
    match p.get("coolant") {
        None | Some(Value::Null) => Ok(None),
        Some(v) => coolant_value(cmd, v).map(Some),
    }
}

/// The operation's coolant: `coolant` as `true` (water from outside), `false` or a key of
/// [`Coolant`]; without it the tool's own choice.
pub(super) fn coolant_param(cmd: &str, p: &Value, tool: Option<Coolant>) -> Result<Coolant> {
    match p.get("coolant") {
        None | Some(Value::Null) => Ok(tool.unwrap_or(Coolant::Off)),
        Some(v) => coolant_value(cmd, v),
    }
}

fn op_label(name: &str) -> String {
    format!("operation `{name}`")
}

/// The coolant a program uses for an operation that asks for `coolant`, and a warning when that is
/// not what was asked: the setup's machine lacks it (see [`solidcraft_machining::Coolants::resolve`]).
/// Never an error: the operation is milled with the next best kind or without. A setup without a
/// machine, or one that is neither in the design nor in the list, gets what was asked. The design's
/// own copy of the machine counts first, as for every other part of the program.
pub(super) fn resolve_coolant(setup: &CamSetup, what: &str, coolant: Coolant) -> (Coolant, Option<String>) {
    if coolant.is_off() {
        return (coolant, None);
    }
    let Some(machine) = super::machining_machines::for_setup(setup) else { return (coolant, None) };
    let used = machine.coolants.resolve(coolant);
    if used == coolant {
        return (coolant, None);
    }
    let note = if used.is_off() {
        format!("{what}: the machine `{}` has no coolant `{}`; milled without coolant", machine.name, coolant.key())
    } else {
        format!("{what}: the machine `{}` has no coolant `{}`; using `{}` instead", machine.name, coolant.key(), used.key())
    };
    (used, Some(note))
}

fn op_cmd(s: &mut Session, p: &Value, cmd: &str, kind: OpKind) -> Result<Value> {
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty() && n.len() <= 128).ok_or_else(|| bad(cmd, "`name` is required"))?.to_string();
    let tool_n =
        num(p, "tool").filter(|n| *n >= 1.0 && n.fract() == 0.0).map(|n| n as u32).ok_or_else(|| bad(cmd, "`tool` must be a tool number"))?;
    let tool = s.doc.machining.tool(tool_n).cloned().ok_or_else(|| bad(cmd, format!("no tool {tool_n} (machining.tool.define first)")))?;
    if tool.kind.turns() {
        return Err(bad(cmd, format!("tool {tool_n} is a turning tool ({}): the milling operations cannot use it", tool.kind.label())));
    }
    let setup = live_setup(s, &setup_name).map_err(|e| bad(cmd, e))?;
    // A machine that turns and has no driven tools has nothing to mill with.
    if let Some(m) = super::machining_machines::for_setup(&setup).filter(|m| !m.can_mill()) {
        return Err(bad(
            cmd,
            format!(
                "machine `{}` cannot mill: it turns and has no driven tools (tick driven tools and the C axis in the machine window, or choose a machine that mills)",
                m.name
            ),
        ));
    }
    // 3+2: the operation's own tilted plane (`null`: none, whatever the setup's default says; absent: the default).
    let orientation = match p.get("orientation") {
        None => None,
        Some(Value::Null) => Some(CamOrientation::untilted()),
        Some(v) => Some(super::machining_tilt::read(s, cmd, v)?),
    };
    // Everything that looks at the part before the operation exists (holes, heights) does so in the plane it works in.
    let mut tilt_notes: Vec<String> = Vec::new();
    let plan_setup = match super::machining_tilt::plan_with(s, &setup, orientation.as_ref()).map_err(|e| bad(cmd, e))? {
        Some((eff, _, notes)) => {
            tilt_notes = notes;
            eff
        }
        None => setup.clone(),
    };
    let face_defaults = if kind == OpKind::Face { Some(face_cut_defaults(s, cmd, p, &plan_setup, &tool)?) } else { None };
    let picks_holes = ["seed", "seeds"].iter().any(|k| p.get(*k).is_some());
    let geometry = if kind == OpKind::Face && !["sketch", "faces", "outer", "regions"].iter().any(|k| p.get(*k).is_some()) {
        CamGeometry::StockTop
    } else if kind == OpKind::Rough && !["sketch", "faces", "outer", "regions"].iter().any(|k| p.get(*k).is_some()) {
        CamGeometry::Model
    } else if kind == OpKind::Thread {
        super::machining_thread::geometry(s, cmd, p, &plan_setup)?
    } else if matches!(kind, OpKind::Drill | OpKind::Tap) || (kind == OpKind::Chamfer && picks_holes) {
        holes_geometry(s, cmd, p, &plan_setup)?
    } else {
        geometry_param(s, cmd, p)?
    };
    let cut_src = match face_defaults {
        Some(d) => d,
        None => {
            let mut src = p.get("cut").unwrap_or(p).clone();
            if let Some(m) = src.as_object_mut() {
                m.entry("bottom").or_insert(json!("0 mm"));
                if kind == OpKind::Rough && !m.contains_key("stepdown") {
                    m.insert("stepdown".into(), json!(super::machining_rough::default_stepdown(s, &plan_setup, &tool).as_str()));
                }
                if kind == OpKind::Chamfer
                    && !m.contains_key("top")
                    && !m.contains_key("top_from")
                    && let Some(z) = first_face_height(s, &plan_setup, &geometry)
                {
                    m.insert("top".into(), json!(format!("{} mm", (z * 1.0e4).round() / 1.0e4)));
                }
            }
            src
        }
    };
    let mut cut = cut_param(s, cmd, &cut_src, &tool)?;
    cut.orientation = orientation;
    if matches!(kind, OpKind::Drill | OpKind::Tap | OpKind::Thread)
        && (cut.from.retract != CamHeightFrom::Zero || cut.from.top != CamHeightFrom::Zero)
    {
        return Err(bad(cmd, "a hole's `retract` counts from its own opening: only `clearance_from` can be given"));
    }
    let mut warnings: Vec<String> = tilt_notes;
    let spindle_rpm = num(p, "spindle_rpm").or(tool.spindle_rpm);
    let coolant = coolant_param(cmd, p, tool.coolant)?;
    warnings.extend(resolve_coolant(&setup, &op_label(&name), coolant).1);
    let op = match kind {
        OpKind::Rough => {
            let params = super::machining_rough::params(cmd, p, geometry == CamGeometry::Model)?;
            CamOperation::Rough { name: name.clone(), tool: tool_n, geometry, params, cut, coolant }
        }
        OpKind::Contour => {
            let mut params = default_contour_params();
            if let Some(side) = str_(p, "side") {
                params.side = parse_side(cmd, side)?;
            } else if matches!(geometry, CamGeometry::Edges { .. }) {
                // Picked edges: the side without part material, found from the body. A `path_side` given on its own
                // keeps its old meaning (`on`: the tool's side is the one `path_side` says).
                params.side = if p.get("path_side").is_some() { CamSide::On } else { CamSide::Auto };
            }
            if let Some(c) = bool_(p, "climb") {
                params.climb = c;
            }
            if let Some(v) = expr(p, "stock_to_leave") {
                params.stock_to_leave = v;
            }
            if let Some(v) = expr(p, "tolerance") {
                params.tolerance = v;
            }
            if let Some(v) = expr(p, "ramp_angle") {
                params.ramp_angle = v;
            }
            if let Some(v) = expr(p, "stock_to_leave_axial") {
                params.stock_to_leave_axial = v;
            }
            contour_options(cmd, p, &mut params)?;
            params.sections = parse_sections(cmd, p)?;
            if params.passes > 1 && params.pass_step.is_none() {
                params.pass_step = Some(Expr::new(format!("{} mm", tool.stepover.unwrap_or(tool.diameter * 0.25))));
            }
            CamOperation::Contour { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
        }
        OpKind::Drill | OpKind::Tap => {
            let tap = kind == OpKind::Tap;
            let mut params = default_drill_params();
            params.cycle = if tap {
                CamDrillCycle::Tap
            } else {
                match str_(p, "cycle").unwrap_or("drill") {
                    "drill" => CamDrillCycle::Drill,
                    "dwell" => CamDrillCycle::Dwell,
                    "peck" => CamDrillCycle::Peck,
                    "chip_break" => CamDrillCycle::ChipBreak,
                    "bore" => CamDrillCycle::Bore,
                    other => return Err(bad(cmd, format!("`cycle` must be drill, dwell, peck, chip_break or bore (not `{other}`)"))),
                }
            };
            params.depth = match str_(p, "depth_mode").unwrap_or(if tap { "bottom" } else { "full_diameter" }) {
                "bottom" => CamDepthMode::Bottom,
                "full_diameter" => CamDepthMode::FullDiameter,
                "through" => CamDepthMode::Through { breakthrough: expr(p, "breakthrough").unwrap_or_else(|| mm_expr(1.0)) },
                "depth" => CamDepthMode::Depth { depth: req_expr(cmd, p, "depth")? },
                other => return Err(bad(cmd, format!("`depth_mode` must be bottom, full_diameter, through or depth (not `{other}`)"))),
            };
            if let Some(v) = expr(p, "peck") {
                params.peck = v;
            }
            if let Some(v) = expr(p, "chip_retract") {
                params.chip_retract = v;
            }
            if let Some(v) = num(p, "dwell") {
                params.dwell = v;
            }
            if let Some(v) = bool_(p, "order") {
                params.order = v;
            }
            if let Some(v) = bool_(p, "return_to_r") {
                params.return_to_r = v;
            }
            params.output = match str_(p, "output") {
                None | Some("cycle") => CamDrillOutput::Cycle,
                Some("expanded") => CamDrillOutput::Expanded,
                Some(other) => return Err(bad(cmd, format!("`output` must be cycle or expanded (not `{other}`)"))),
            };
            let cycle = drill_cycle(params.cycle);
            warnings.extend(drill_tool_warning(&tool, cycle).map(String::from));
            CamOperation::Drill { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
        }
        OpKind::Thread => {
            if tool.kind != ToolKind::ThreadMill {
                return Err(bad(cmd, format!("thread milling needs a thread mill, not a {}", tool.kind.label())));
            }
            let params = super::machining_thread::params(cmd, p)?;
            CamOperation::Thread { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
        }
        OpKind::Chamfer => {
            let mut params = default_chamfer_params();
            if let Some(v) = expr(p, "width") {
                params.width = v;
            }
            if let Some(v) = expr(p, "tip_offset") {
                params.tip_offset = v;
            }
            if let Some(v) = expr(p, "angle") {
                params.angle = v;
            }
            if let Some(side) = str_(p, "side") {
                params.side = match parse_side(cmd, side)? {
                    CamSide::On | CamSide::Auto => return Err(bad(cmd, "`side` must be outside or inside")),
                    other => other,
                };
            }
            if matches!(geometry, CamGeometry::Holes { .. }) {
                params.side = CamSide::Inside;
            }
            if let Some(c) = bool_(p, "climb") {
                params.climb = c;
            }
            if let Some(v) = expr(p, "tolerance") {
                params.tolerance = v;
            }
            params.sections = parse_sections(cmd, p)?;
            warnings.extend(chamfer_angle_warning(s, &tool, &params));
            CamOperation::Chamfer { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
        }
        OpKind::Face => {
            let diameter = tool.diameter;
            let stepover = expr(p, "stepover").unwrap_or_else(|| mm_expr(diameter * 0.75));
            let overrun = expr(p, "overrun").unwrap_or_else(|| mm_expr(diameter * 0.5));
            let mut params = default_face_params(stepover, overrun);
            params.strategy = match str_(p, "strategy").unwrap_or("zigzag") {
                "zigzag" => CamFaceStrategy::Zigzag,
                "one_way" => CamFaceStrategy::OneWay,
                "spiral" => CamFaceStrategy::Spiral,
                other => return Err(bad(cmd, format!("`strategy` must be zigzag, one_way or spiral (not `{other}`)"))),
            };
            if let Some(c) = bool_(p, "climb") {
                params.climb = c;
            }
            if let Some(v) = expr(p, "angle") {
                params.angle = v;
            }
            if let Some(v) = expr(p, "stock_to_leave") {
                params.stock_to_leave = v;
            }
            params.finish_stepdown = expr(p, "finish_stepdown");
            if let Some(v) = expr(p, "tolerance") {
                params.tolerance = v;
            }
            CamOperation::Face { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
        }
        OpKind::Pocket | OpKind::Adaptive => {
            let stepover = match expr(p, "stepover") {
                Some(e) => e,
                None => match tool.stepover {
                    Some(v) => Expr::new(format!("{v} mm")),
                    None => Expr::new(format!("{} mm", tool.diameter * 0.5)),
                },
            };

            if kind == OpKind::Pocket {
                let mut params = default_pocket_params(stepover);
                if let Some(c) = bool_(p, "climb") {
                    params.climb = c;
                }
                if let Some(v) = expr(p, "stock_to_leave") {
                    params.stock_to_leave = v;
                }
                if let Some(v) = expr(p, "tolerance") {
                    params.tolerance = v;
                }
                if let Some(v) = expr(p, "ramp_angle") {
                    params.ramp_angle = v;
                }
                if let Some(v) = expr(p, "stock_to_leave_axial") {
                    params.stock_to_leave_axial = v;
                }
                params.region = clear_region(cmd, p)?;
                CamOperation::Pocket { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
            } else {
                let mut params = default_adaptive_params(stepover);
                if let Some(c) = bool_(p, "climb") {
                    params.climb = c;
                }
                if let Some(v) = expr(p, "stock_to_leave") {
                    params.stock_to_leave = v;
                }
                if let Some(v) = expr(p, "tolerance") {
                    params.tolerance = v;
                }
                if let Some(v) = expr(p, "stock_to_leave_axial") {
                    params.stock_to_leave_axial = v;
                }
                params.region = clear_region(cmd, p)?;
                CamOperation::Adaptive { name: name.clone(), tool: tool_n, geometry, params, cut, spindle_rpm, coolant }
            }
        }
    };
    op.validate().map_err(|e| bad(cmd, e.to_string()))?;
    let mut done = Done::default();
    if matches!(&op, CamOperation::Rough { .. }) {
        let before = setup.operations.iter().position(|o| o.name() == name).unwrap_or(setup.operations.len());
        for earlier in &setup.operations[..before] {
            match build_path(s, &setup, earlier, &done) {
                Ok(built) => built.keep(s, earlier, &mut done),
                Err(e) => warnings.push(format!("`{}` has no toolpath, so its material still counts as there: {e}", earlier.name())),
            }
        }
    }
    let built = build_path(s, &setup, &op, &done).map_err(|e| bad(cmd, e))?;
    warnings.extend(built.warnings);
    let side_detected = contour_side_info(s, &setup, &op);
    let doc = s.doc_mut();
    let setup = doc.machining.setup_mut(&setup_name).ok_or_else(|| bad(cmd, format!("no setup `{setup_name}` (machining.setup first)")))?;
    if let Some(slot) = setup.operations.iter_mut().find(|o| o.name() == name) {
        *slot = op;
    } else {
        if setup.operations.len() >= MAX_OPS {
            return Err(bad(cmd, format!("a setup has at most {MAX_OPS} operations")));
        }
        setup.operations.push(op);
    }
    let mut reply = json!({"setup": setup_name, "operation": name, "warnings": warnings});
    if let (Some(out), Some(info)) = (reply.as_object_mut(), side_detected) {
        out.insert("side_detected".into(), info);
    }
    if let (Some(out), Some(Value::Object(more))) = (reply.as_object_mut(), built.rough) {
        out.extend(more);
    }
    Ok(reply)
}

/// `region?: pocket|outside` of a pocket or adaptive operation.
fn clear_region(cmd: &str, p: &Value) -> Result<CamClearRegion> {
    match str_(p, "region") {
        None | Some("pocket") => Ok(CamClearRegion::Pocket),
        Some("outside") => Ok(CamClearRegion::Outside),
        Some(other) => Err(bad(cmd, format!("`region` must be pocket or outside (not `{other}`)"))),
    }
}

fn drill_cycle(c: CamDrillCycle) -> CycleKind {
    match c {
        CamDrillCycle::Drill => CycleKind::Drill,
        CamDrillCycle::Dwell => CycleKind::Dwell,
        CamDrillCycle::Peck => CycleKind::Peck,
        CamDrillCycle::ChipBreak => CycleKind::ChipBreak,
        CamDrillCycle::Tap => CycleKind::Tap,
        CamDrillCycle::Bore => CycleKind::Bore,
    }
}

/// The picked holes: seeds as `{body, at | name, same_diameter?}` (`seed`, `seeds` or `faces`), the
/// diameter tolerance and the holes left out. The holes as recognised now are stored with them.
pub(super) fn holes_geometry(s: &Session, cmd: &str, p: &Value, setup: &CamSetup) -> Result<CamGeometry> {
    let list: Vec<&Value> = match (p.get("seeds").or_else(|| p.get("faces")), p.get("seed")) {
        (Some(Value::Array(a)), _) => a.iter().collect(),
        (None, Some(one)) => vec![one],
        _ => return Err(bad(cmd, "`seeds` is required: [{body, at: [x,y,z] on the wall of a hole}]")),
    };
    let default_same = bool_(p, "same_diameter").unwrap_or(true);
    let mut seeds = Vec::new();
    for v in list {
        let body = v.get("body").and_then(Value::as_str).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "each seed needs `body`"))?;
        let at = match v.get("at") {
            None => [0.0, 0.0, 0.0],
            Some(a) => {
                let q = vec3(a).ok_or_else(|| bad(cmd, "`at` must be [x, y, z]"))?;
                [q.x, q.y, q.z]
            }
        };
        let name = match v.get("name").and_then(Value::as_str).filter(|n| !n.is_empty()) {
            Some(name) => name.to_string(),
            None if v.get("at").is_some() => {
                let state = s.model.state();
                let model = state.body(body).ok_or_else(|| bad(cmd, format!("no body `{body}`")))?;
                solidcraft_doc::naming::face_name_at_body(model, Vec3::new(at[0], at[1], at[2]))
                    .ok_or_else(|| bad(cmd, format!("no face of `{body}` at the point given")))?
            }
            None => return Err(bad(cmd, "each seed needs `name` or `at`")),
        };
        let same_diameter = v.get("same_diameter").and_then(Value::as_bool).unwrap_or(default_same);
        seeds.push(CamHoleSeed { face: CamFaceRef { body: body.to_string(), name, at }, same_diameter });
    }
    let tolerance = num(p, "diameter_tolerance").unwrap_or(0.01);
    let excluded = match p.get("excluded") {
        None | Some(Value::Null) => Vec::new(),
        Some(Value::Array(a)) => a
            .iter()
            .map(|v| vec3(v).map(|q| [q.x, q.y, q.z]).ok_or_else(|| bad(cmd, "`excluded` must be a list of [x, y, z]")))
            .collect::<Result<Vec<_>>>()?,
        Some(_) => return Err(bad(cmd, "`excluded` must be a list of [x, y, z]")),
    };
    let found = super::machining_holes::find_holes(s, setup, None).map_err(|e| bad(cmd, e))?;
    let mut excluded = excluded;
    if let Some(Value::Array(picks)) = p.get("exclude_seeds") {
        let picks: Vec<(String, [f64; 3])> =
            picks.iter().filter_map(|v| Some((v.get("body")?.as_str()?.to_string(), vec3(v.get("at")?).map(|q| [q.x, q.y, q.z])?))).collect();
        excluded.extend(super::machining_holes::centres_of(&found, &picks));
    }
    let mut geometry = CamGeometry::Holes { seeds, tolerance, excluded, points: Vec::new() };
    geometry.validate().map_err(|e| bad(cmd, e.to_string()))?;
    let chosen = super::machining_holes::select(s, &found, &geometry).map_err(|e| bad(cmd, e))?;
    if chosen.is_empty() {
        return Err(bad(
            cmd,
            "no reachable hole is picked: the seeds are not on a hole's wall, or the tool cannot reach it (machining.holes.find says why)",
        ));
    }
    let stored: Vec<CamHolePoint> = chosen
        .iter()
        .map(|h| CamHolePoint { at: [h.open_at.x, h.open_at.y, h.open_at.z], diameter: h.diameter, depth: h.depth.max(1e-3), through: h.through })
        .collect();
    if let CamGeometry::Holes { points, .. } = &mut geometry {
        *points = stored;
    }
    Ok(geometry)
}

/// Work Z of the first picked planar face, for the height of the edge to chamfer.
fn first_face_height(s: &Session, setup: &CamSetup, geometry: &CamGeometry) -> Option<f64> {
    let CamGeometry::Faces { faces } = geometry else { return None };
    let face = faces.first()?;
    let frame = work_frame(setup).ok()?;
    let state = s.model.state();
    let body = state.body(&face.body)?;
    let (index, ..) = solidcraft_doc::naming::face_on_body(body, &face.name, face.at_vec())?;
    let plane = body.body.planar_face(index)?;
    Some(frame.local(plane.to_world(Vec2::new(0.0, 0.0))).z)
}

/// A warning when the tool's tip angle does not make the chamfer the user asked for.
fn chamfer_angle_warning(s: &Session, tool: &Tool, params: &CamChamferParams) -> Option<String> {
    let wanted = eval_ang(s, &params.angle, "angle").ok()?.to_degrees();
    let half = tool.tip_angle.unwrap_or(90.0) * 0.5;
    ((wanted - half).abs() > 0.5)
        .then(|| format!("the tool's tip angle makes a {half:.1} degree chamfer, not {wanted:.1}: the chamfer follows the tool"))
}

fn mm_expr(v: f64) -> Expr {
    Expr::new(format!("{} mm", (v * 1.0e4).round() / 1.0e4))
}

/// The top of the setup's stock and the top of its model (the bodies the setup names, else all of
/// them), both in the setup's work Z: what face milling starts from and faces down to. `None`
/// when the setup does not exist; either height is `None` when there is no stock or no model.
pub fn face_heights(s: &Session, setup_name: &str) -> Option<(Option<f64>, Option<f64>)> {
    face_heights_in(s, &live_setup(s, setup_name).ok()?)
}

/// [`face_heights`] for a setup in hand (a tilted plane's copy of it, say).
pub(super) fn face_heights_in(s: &Session, setup: &CamSetup) -> Option<(Option<f64>, Option<f64>)> {
    let frame = work_frame(setup).ok()?;
    let stock = stock_local(setup, &frame).map(|(_, hi)| hi[2]);
    let model = model_span(s, setup, &frame).map(|span| span[1]);
    Some((stock.filter(|z| z.is_finite()), model))
}

/// The lowest and the highest point of the setup's part (the bodies it names, else all of them)
/// in work Z.
pub(super) fn model_span(s: &Session, setup: &CamSetup, frame: &WorkFrame) -> Option<[f64; 2]> {
    part_box(s, setup, frame).map(|(lo, hi)| [lo[2], hi[2]])
}

/// The tight box of the setup's part in work coordinates: a height measured from it ends at the part
/// itself, round undersides and turned setups included.
pub(super) fn part_box(s: &Session, setup: &CamSetup, frame: &WorkFrame) -> Option<([f64; 3], [f64; 3])> {
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    let square = [frame.x, frame.y, frame.z].iter().all(|a| [a.x, a.y, a.z].iter().any(|v| v.abs() > 1.0 - 1e-12));
    let WorkFrame { x, y, z, .. } = frame;
    let turn = [[x.x, y.x, z.x, 0.0], [x.y, y.y, z.y, 0.0], [x.z, y.z, z.z, 0.0], [0.0, 0.0, 0.0, 1.0]];
    let o = [frame.o.dot(*x), frame.o.dot(*y), frame.o.dot(*z)];
    let state = s.model.state();
    for body in state.bodies.iter().filter(|b| setup.model_bodies.is_empty() || setup.model_bodies.contains(&b.name)) {
        let turned = if square { None } else { solidcraft_doc::kernel::transform_matrix(&body.body, turn).and_then(|b| b.exact_bounds()).ok() };
        let points: Vec<[f64; 3]> = if let Some(b) = turned {
            if b.is_empty() {
                continue;
            }
            [b.min, b.max].map(|p| [p.x - o[0], p.y - o[1], p.z - o[2]]).to_vec()
        } else {
            let b = body.body.exact_bounds().unwrap_or_else(|_| body.outline_bounds());
            if b.is_empty() {
                continue;
            }
            box_corners([b.min.x, b.min.y, b.min.z], [b.max.x, b.max.y, b.max.z])
                .into_iter()
                .map(|c| {
                    let w = frame.local(c);
                    [w.x, w.y, w.z]
                })
                .collect()
        };
        for p in points {
            for (i, v) in p.into_iter().enumerate() {
                lo[i] = lo[i].min(v);
                hi[i] = hi[i].max(v);
            }
        }
    }
    lo.iter().chain(hi.iter()).all(|v| v.is_finite()).then_some((lo, hi))
}

/// The heights a face operation starts from when none are given: the top of the stock down to
/// the top of the model, and one pass when the depth is no more than the tool's stepdown.
/// Returned as the parameters `cut_param` reads, the given ones kept.
fn face_cut_defaults(s: &Session, cmd: &str, p: &Value, setup: &CamSetup, tool: &Tool) -> Result<Value> {
    let mut out = p.clone();
    let Some(root) = out.as_object_mut() else { return Err(bad(cmd, "the parameters must be an object")) };
    let nested = root.get("cut").is_some_and(Value::is_object);
    let map = if nested { root.get_mut("cut").and_then(Value::as_object_mut) } else { Some(root) };
    let Some(map) = map else { return Err(bad(cmd, "`cut` must be an object")) };
    let (stock_top, model_top) = face_heights_in(s, setup).ok_or_else(|| bad(cmd, format!("setup `{}` has no usable work frame", setup.name)))?;
    let round = |z: f64| Value::String(format!("{} mm", (z * 1.0e4).round() / 1.0e4));
    if ["top_from", "bottom_from"].iter().any(|k| map.contains_key(*k)) {
        map.entry("top").or_insert(json!("0 mm"));
        map.entry("bottom").or_insert(json!("0 mm"));
        return Ok(out);
    }
    if !map.contains_key("top") {
        map.insert("top".into(), round(stock_top.unwrap_or(0.0)));
    }
    if !map.contains_key("bottom") {
        let bottom = model_top.ok_or_else(|| bad(cmd, "`bottom` is required: the setup has no model to face down to"))?;
        map.insert("bottom".into(), round(bottom));
    }
    if !map.contains_key("stepdown") {
        let value_of = |key: &str| match map.get(key) {
            Some(Value::String(t)) => s.doc.eval(t, Kind::Length).ok(),
            Some(v) => v.as_f64(),
            None => None,
        };
        let tool_step = tool.stepdown.unwrap_or(tool.diameter * 0.5);
        if let (Some(top), Some(bottom)) = (value_of("top"), value_of("bottom")) {
            let depth = top - bottom;
            let step = if depth > 1e-9 && depth <= tool_step { depth } else { tool_step };
            map.insert("stepdown".into(), round(step));
        }
    }
    Ok(out)
}

pub(super) fn box_corners(min: [f64; 3], max: [f64; 3]) -> [Vec3; 8] {
    let c = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
    [
        c(min[0], min[1], min[2]),
        c(max[0], min[1], min[2]),
        c(min[0], max[1], min[2]),
        c(max[0], max[1], min[2]),
        c(min[0], min[1], max[2]),
        c(max[0], min[1], max[2]),
        c(min[0], max[1], max[2]),
        c(max[0], max[1], max[2]),
    ]
}

fn parse_side(cmd: &str, side: &str) -> Result<CamSide> {
    match side {
        "outside" => Ok(CamSide::Outside),
        "inside" => Ok(CamSide::Inside),
        "on" => Ok(CamSide::On),
        "auto" => Ok(CamSide::Auto),
        other => Err(bad(cmd, format!("`side` must be auto, outside, inside or on (not `{other}`)"))),
    }
}

pub(super) fn geometry_param(s: &Session, cmd: &str, p: &Value) -> Result<CamGeometry> {
    if p.get("sketch").is_some() {
        let key = super::sketch_key(p.get("sketch")).ok_or_else(|| bad(cmd, "`sketch` must be a sketch id or name"))?;
        let sketch = match s.doc.find_feature(&key) {
            Some(f) if matches!(f.kind, FeatureKind::Sketch { .. }) => f.id,
            _ => return Err(bad(cmd, format!("no sketch `{key}`"))),
        };
        let profiles = super::feature_profiles(p, cmd)?;
        return Ok(CamGeometry::Sketch { sketch, profiles });
    }
    if let Some(arr) = p.get("edges").and_then(Value::as_array) {
        if arr.is_empty() {
            return Err(bad(cmd, "`edges` is empty"));
        }
        let default_body = str_(p, "body").map(str::to_string);
        let state = s.model.state();
        let mut edges = Vec::new();
        for v in arr {
            // `[x, y, z]` (with the top-level `body`) or `{body, at | name}`.
            let (body, at, name) = match v {
                Value::Array(_) => (default_body.clone(), vec3(v), None),
                _ => (
                    v.get("body").and_then(Value::as_str).map(str::to_string).or_else(|| default_body.clone()),
                    v.get("at").and_then(vec3),
                    v.get("name").and_then(Value::as_str).filter(|n| !n.is_empty()).map(str::to_string),
                ),
            };
            let body = body.filter(|b| !b.is_empty()).ok_or_else(|| bad(cmd, "`edges` needs `body` (the body the edges belong to)"))?;
            let model = state.body(&body).ok_or_else(|| bad(cmd, format!("no body `{body}`")))?;
            let at_pt = at.unwrap_or_default();
            let name = match name {
                Some(n) => n,
                None => solidcraft_doc::naming::edge_names_at(model, &[at_pt])
                    .into_iter()
                    .find(|n| !n.is_empty())
                    .ok_or_else(|| bad(cmd, format!("no edge of `{body}` at [{}, {}, {}]", at_pt.x, at_pt.y, at_pt.z)))?,
            };
            edges.push(CamEdgeRef { body, name, at: [at_pt.x, at_pt.y, at_pt.z] });
        }
        return Ok(CamGeometry::Edges { edges });
    }
    if let Some(arr) = p.get("faces").and_then(Value::as_array) {
        if arr.is_empty() {
            return Err(bad(cmd, "`faces` is empty"));
        }
        let mut faces = Vec::new();
        for v in arr {
            let body = v.get("body").and_then(Value::as_str).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "each face needs `body`"))?;
            let at = match v.get("at") {
                None => [0.0, 0.0, 0.0],
                Some(a) => {
                    let p = vec3(a).ok_or_else(|| bad(cmd, "`at` must be [x, y, z]"))?;
                    [p.x, p.y, p.z]
                }
            };
            // A face picked in the view comes as a body and a point on it: its persistent name
            // is looked up here, so the operation follows the face when the model changes.
            let name = match v.get("name").and_then(Value::as_str).filter(|n| !n.is_empty()) {
                Some(name) => name.to_string(),
                None if v.get("at").is_some() => {
                    let state = s.model.state();
                    let model = state.body(body).ok_or_else(|| bad(cmd, format!("no body `{body}`")))?;
                    solidcraft_doc::naming::face_name_at_body(model, Vec3::new(at[0], at[1], at[2]))
                        .ok_or_else(|| bad(cmd, format!("no face of `{body}` at the point given")))?
                }
                None => return Err(bad(cmd, "each face needs `name` or `at`")),
            };
            faces.push(CamFaceRef { body: body.to_string(), name, at });
        }
        return Ok(CamGeometry::Faces { faces });
    }
    Ok(CamGeometry::Polygons { regions: regions_param(cmd, p)? })
}

fn regions_param(cmd: &str, p: &Value) -> Result<Vec<PolygonRegion>> {
    if let Some(arr) = p.get("regions").and_then(Value::as_array) {
        return arr.iter().map(|v| polygon_region(cmd, v)).collect();
    }
    let outer = vec2_list(cmd, p, "outer", solidcraft_doc::machining::MAX_LOOP_POINTS)?;
    if outer.len() < 3 {
        return Err(bad(cmd, "`outer` needs at least 3 points (or pass `sketch`, `faces`, or `regions`)"));
    }
    let holes = match p.get("holes") {
        None => Vec::new(),
        Some(Value::Array(hs)) => hs
            .iter()
            .map(|h| {
                let pts = h.as_array().ok_or_else(|| bad(cmd, "`holes` must be a list of point lists"))?;
                if pts.len() < 3 || pts.len() > solidcraft_doc::machining::MAX_LOOP_POINTS {
                    return Err(bad(cmd, "each hole needs 3 to 10000 points"));
                }
                pts.iter().map(|v| vec2(v).map(|p| [p.x, p.y]).ok_or_else(|| bad(cmd, "hole points must be [x, y]"))).collect::<Result<Vec<_>>>()
            })
            .collect::<Result<Vec<_>>>()?,
        _ => return Err(bad(cmd, "`holes` must be a list of point lists")),
    };
    let region = PolygonRegion { outer: outer.into_iter().map(|p| [p.x, p.y]).collect(), holes };
    region.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(vec![region])
}

fn polygon_region(cmd: &str, v: &Value) -> Result<PolygonRegion> {
    let outer = v
        .get("outer")
        .and_then(Value::as_array)
        .ok_or_else(|| bad(cmd, "each region needs `outer`: [[x,y],…]"))?
        .iter()
        .map(|p| vec2(p).map(|p| [p.x, p.y]).ok_or_else(|| bad(cmd, "region points must be [x, y]")))
        .collect::<Result<Vec<_>>>()?;
    let holes = match v.get("holes") {
        None => Vec::new(),
        Some(Value::Array(hs)) => hs
            .iter()
            .map(|h| {
                h.as_array()
                    .ok_or_else(|| bad(cmd, "holes must be point lists"))?
                    .iter()
                    .map(|p| vec2(p).map(|p| [p.x, p.y]).ok_or_else(|| bad(cmd, "hole points must be [x, y]")))
                    .collect::<Result<Vec<_>>>()
            })
            .collect::<Result<Vec<_>>>()?,
        _ => return Err(bad(cmd, "`holes` must be a list of point lists")),
    };
    let region = PolygonRegion { outer, holes };
    region.validate().map_err(|e| bad(cmd, e.to_string()))?;
    Ok(region)
}

fn cut_param(s: &Session, cmd: &str, p: &Value, tool: &Tool) -> Result<CamCut> {
    let src = p.get("cut").unwrap_or(p);
    let bottom = req_expr(cmd, src, "bottom")?;
    let top = expr(src, "top").unwrap_or_else(|| Expr::new("0 mm"));
    let retract = expr(src, "retract").unwrap_or_else(|| Expr::new("2 mm"));
    let clearance = expr(src, "clearance").unwrap_or_else(|| Expr::new("10 mm"));
    let stepdown = match expr(src, "stepdown") {
        Some(e) => e,
        None => match tool.stepdown {
            Some(v) => Expr::new(format!("{v} mm")),
            None => Expr::new(format!("{} mm", tool.diameter * 0.5)),
        },
    };
    let feed = match expr(src, "feed") {
        Some(e) => e,
        None => match tool.feed {
            Some(v) => Expr::new(format!("{v} mm")),
            None => Expr::new("600 mm"),
        },
    };
    let plunge_feed = match expr(src, "plunge_feed") {
        Some(e) => e,
        None => match tool.plunge_feed {
            Some(v) => Expr::new(format!("{v} mm")),
            None => Expr::new("200 mm"),
        },
    };
    let mut cut = default_cut(bottom, stepdown);
    cut.top = top;
    cut.retract = retract;
    cut.clearance = clearance;
    cut.feed = feed;
    cut.plunge_feed = plunge_feed;
    cut.from = super::machining_heights::params(s, cmd, src)?;
    if let Some(v) = bool_(src, "stay_down") {
        cut.stay_down = v;
    }
    if let Some(v) = bool_(src, "detail") {
        cut.detail = v;
    }
    cut.lift_height = expr(src, "lift_height").filter(|e| !e.as_str().trim().is_empty());
    if let Some(v) = bool_(src, "lift_at_feed") {
        cut.lift_at_feed = v;
    }
    cut.limit = limit_param(s, cmd, src)?;
    cut.auto_feed = bool_(src, "auto_feed").unwrap_or(false);
    // The roughness of the wall, in µm.
    cut.wall_rz = match num(src, "rz") {
        Some(um) if um > 0.0 && um <= 1.0e4 => Some(Expr::new(format!("{} mm", um / 1000.0))),
        Some(_) => return Err(bad(cmd, "`rz` (µm) must be above 0")),
        None => None,
    };
    Ok(cut)
}

/// The `limit` of an operation: `{faces | sketch | regions, tool?: inside|center|outside, open?: [edges]}`.
fn limit_param(s: &Session, cmd: &str, src: &Value) -> Result<Option<CamLimit>> {
    let Some(l) = src.get("limit").filter(|v| v.is_object()) else { return Ok(None) };
    let geometry = geometry_param(s, cmd, l).map_err(|e| bad(cmd, format!("`limit`: {e}")))?;
    if !matches!(geometry, CamGeometry::Sketch { .. } | CamGeometry::Faces { .. } | CamGeometry::Polygons { .. }) {
        return Err(bad(cmd, "`limit` is an area: give `faces`, `sketch` or `regions`"));
    }
    let tool = match str_(l, "tool").unwrap_or("inside") {
        "inside" => CamLimitTool::Inside,
        "center" => CamLimitTool::Center,
        "outside" => CamLimitTool::Outside,
        other => return Err(bad(cmd, format!("`limit.tool` is inside, center or outside, not `{other}`"))),
    };
    let open = match l.get("open").and_then(Value::as_array).filter(|a| !a.is_empty()) {
        Some(arr) => {
            let mut edges = json!({"edges": arr});
            if let Some(body) = l.get("body") {
                edges["body"] = body.clone();
            }
            match geometry_param(s, cmd, &edges)? {
                CamGeometry::Edges { edges } => edges,
                _ => Vec::new(),
            }
        }
        None => Vec::new(),
    };
    Ok(Some(CamLimit { geometry, tool, open }))
}

fn delete_op(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.op.remove";
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let name = str_(p, "name").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`name` is required"))?.to_string();
    let doc = s.doc_mut();
    let setup = doc.machining.setup_mut(&setup_name).ok_or_else(|| bad(cmd, format!("no setup `{setup_name}`")))?;
    let before = setup.operations.len();
    setup.operations.retain(|o| o.name() != name);
    if setup.operations.len() == before {
        return Err(bad(cmd, format!("no operation `{name}` in setup `{setup_name}`")));
    }
    doc.machining.forget_hidden(&setup_name, Some(&name));
    Ok(json!({"deleted": name, "setup": setup_name}))
}

fn post_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.post";
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let setup = live_setup(s, &setup_name).map_err(|e| bad(cmd, e))?;
    if setup.operations.is_empty() {
        return Err(bad(cmd, format!("setup `{setup_name}` has no operations")));
    }
    let properties = match p.get("properties") {
        None | Some(Value::Null) => serde_json::Map::new(),
        Some(Value::Object(m)) => m.clone(),
        Some(_) => return Err(bad(cmd, "`properties` must be an object")),
    };
    let post = match str_(p, "source") {
        Some(source) => ResolvedPost::Js(Box::new(JsPost::load(source).map_err(|e| bad(cmd, e.to_string()))?)),
        None => {
            let named = str_(p, "post").map(str::trim).filter(|n| !n.is_empty()).map(str::to_string);
            let name = named
                .or_else(|| setup.post.clone())
                .or_else(|| super::machining_machines::for_setup(&setup).map(|m| m.post).filter(|n| !n.is_empty()))
                .unwrap_or_else(|| DEFAULT_POST.to_string());
            resolve_post(cmd, &s.doc.machining, str_(p, "posts_dir"), &name)?
        }
    };
    if let ResolvedPost::Declarative(post) = &post {
        post.validate().map_err(|e| bad(cmd, e.to_string()))?;
        if !properties.is_empty() {
            return Err(bad(cmd, "`properties` only apply to JavaScript posts"));
        }
    }
    let program_name = str_(p, "program")
        .map(str::trim)
        .filter(|n| !n.is_empty())
        .or(Some(setup.post_opts.program_name.trim()).filter(|n| !n.is_empty()))
        .unwrap_or(setup.name.as_str())
        .to_string();
    let comment = str_(p, "comment").unwrap_or(setup.post_opts.program_comment.as_str()).trim().to_string();
    let mut program =
        Program { name: program_name, comment, operations: Vec::new(), work_offset: Some(setup.work_offset), stock: setup_stock(&setup) };
    let mut done = Done::default();
    let mut notes: Vec<crate::schema::machining::ThinNote> = Vec::new();
    let mut notes_warnings: Vec<String> = Vec::new();
    let last_rough = setup.operations.iter().rposition(|op| matches!(op, CamOperation::Rough { .. })).unwrap_or(0);
    for (i, op) in setup.operations.iter().enumerate() {
        let tool = s.doc.machining.tool(op.tool()).cloned().ok_or_else(|| bad(cmd, format!("operation `{}` needs tool {}", op.name(), op.tool())))?;
        let mut built = build_path(s, &setup, op, &done).map_err(|e| bad(cmd, e))?;
        if i < last_rough {
            built.keep(s, op, &mut done);
        }
        // Thinned after `keep`: later operations see the planned path, the code gets the thinned one.
        // Readback below compares the code with `program`, i.e. with the thinned path, so its
        // `allowed` stays the post's own precision (never loosened); the thinning's distance from
        // the planned path is bounded and reported separately (`thinning`).
        if let Some(note) = thin_rough(s, &setup, op, &mut built) {
            notes.push(note);
        }
        let (coolant, coolant_note) = resolve_coolant(&setup, &op_label(op.name()), op.coolant());
        let spindle_rpm = built.rpm.unwrap_or_else(|| op_spindle(op, &tool));
        // Up to the next operation's clearance before the way to it (a turning path has no height above a work plane).
        if let (Some(last), Some(height), false) = (program.operations.last_mut(), built.path.start_height(), op.is_turning()) {
            // Two operations in different planes: each ends at its own clearance, a height in the other plane means nothing.
            if last.lathe.is_none() && built.lathe.is_none() && last.orientation == built.orientation {
                last.path.rise_to(height);
            }
        }
        notes_warnings.extend(coolant_note);
        program.operations.push(Operation {
            name: op.name().into(),
            tool,
            spindle_rpm,
            coolant,
            path: built.path,
            cycles: built.cycles,
            lathe: built.lathe,
            orientation: built.orientation,
            measure: built.measure,
        });
    }
    let (code, readback_post, post_name) = match &post {
        ResolvedPost::Declarative(post) => (post.encode(&program), Post::clone(post), post.name.clone()),
        ResolvedPost::Js(post) => {
            let machine = super::machining_machines::for_setup(&setup);
            (post.encode_for(&program, machine.as_ref(), &properties), post.readback_post_with(&properties), post.info().name.clone())
        }
    };
    let code = code.map_err(|e| bad(cmd, e.to_string()))?;
    // A program that changes between milling and turning is read by no reader (each knows one technology): said, not passed off as checked.
    let unchecked = if program.operations.iter().any(|op| op.measure.is_some()) {
        Some("the program has measuring operations: their cycles are the control's and are not read back against the toolpaths".to_owned())
    } else {
        program
            .mixed()
            .then(|| "the program changes between milling and turning: the written code was not read back against the toolpaths".to_owned())
    };
    let rb = match &unchecked {
        Some(_) => None,
        None => Some(readback(&code.text, &program, &readback_post).map_err(|e| bad(cmd, e.to_string()))?),
    };
    if let Some(rb) = &rb
        && !rb.within()
    {
        return Err(bad(cmd, format!("G-code read-back deviation {:.4} mm exceeds allowed {:.4} mm", rb.max_deviation, rb.allowed)));
    }
    notes_warnings.extend(unchecked.clone());
    let result = PostResult {
        format: code.format,
        extension: code.extension,
        code: code.text,
        post: post_name,
        operations: program.operations.len() as u64,
        work_offset: setup.work_offset,
        readback: match &rb {
            Some(rb) => PostReadback {
                max_deviation: rb.max_deviation,
                allowed: rb.allowed,
                cut_length: rb.cut_length,
                cut_minutes: rb.cut_minutes,
                within: rb.within(),
                checked: true,
                unchecked: None,
            },
            None => PostReadback { max_deviation: 0.0, allowed: 0.0, cut_length: 0.0, cut_minutes: 0.0, within: false, checked: false, unchecked },
        },
        thinning: notes,
        warnings: notes_warnings,
    };
    serde_json::to_value(result).map_err(|e| bad(cmd, e.to_string()))
}

/// Thins a roughing operation's path for the machine's lookahead or block rate and says what it
/// did. Only roughing, only when the setup's machine has a lookahead or a block rate; every other
/// operation and machine is left exactly as planned.
///
/// The tolerance is the larger of 0.01 mm and a tenth of the sideways stock to leave. With the
/// usual 0.3 mm allowance that is 0.03 mm and the allowance stays at 90 % or more, so no direction
/// logic (inside or outside the contour) is needed. With an allowance under 0.1 mm the 0.01 mm
/// floor wins and can be more than a tenth of the allowance (0.01 mm of 0.05 mm is 20 %); that is
/// the owner's rule: 0.01 mm is enough.
pub(super) fn thin_rough(s: &Session, setup: &CamSetup, op: &CamOperation, built: &mut Built) -> Option<crate::schema::machining::ThinNote> {
    let CamOperation::Rough { params, cut, name, .. } = op else { return None };
    // A driven tool's path is in radius and angle: nothing to thin by the milling look-ahead.
    if built.lathe.is_some() {
        return None;
    }
    let (lookahead, acceleration, block_rate) = super::machining_rough::lookahead(setup)?;
    let allowance = eval_len(s, &params.stock_to_leave, "stock_to_leave").unwrap_or(0.0);
    let tolerance = (allowance * 0.1).max(0.01);
    let feed = eval_len(s, &cut.feed, "feed").unwrap_or(0.0);
    let start = built.path.moves.iter().find_map(solidcraft_machining::Move::target)?;
    let limits = solidcraft_machining::ThinLimits { lookahead, acceleration, block_rate, feed, tolerance };
    let thinned = solidcraft_machining::thin_path(&built.path.moves, start, &limits);
    let warning = (thinned.short_of_lookahead > 0).then(|| {
        format!(
            "{} windows of {lookahead} lines are still shorter than the braking distance within {tolerance:.3} mm: the machine may run slower than the programmed feed",
            thinned.short_of_lookahead
        )
    });
    let note = crate::schema::machining::ThinNote {
        operation: name.clone(),
        before: thinned.before as u64,
        after: thinned.after as u64,
        tolerance,
        max_deviation: thinned.max_deviation,
        warning: warning.clone(),
    };
    built.path.moves = thinned.moves;
    built.warnings.extend(warning);
    Some(note)
}

/// The post `machining.post` writes with when none is named.
const DEFAULT_POST: &str = "linuxcnc";

/// A post by either mechanism: a declarative one (data) or a JavaScript one (a script).
enum ResolvedPost {
    Declarative(Box<Post>),
    Js(Box<JsPost>),
}

/// The post `name`: a post saved on the design first, then a post file (read fresh from the posts
/// folder or the path given), then the declarative posts of the engine.
fn resolve_post(cmd: &str, cam: &CamSettings, posts_dir: Option<&str>, name: &str) -> Result<ResolvedPost> {
    if let Some(p) = cam.post(name) {
        return Ok(ResolvedPost::Declarative(Box::new(p.clone())));
    }
    if let Some(post) = super::machining_posts::load(cmd, posts_dir, name)? {
        return Ok(ResolvedPost::Js(Box::new(post)));
    }
    Post::builtin(name).map(|p| ResolvedPost::Declarative(Box::new(p))).ok_or_else(|| {
        bad(cmd, format!("unknown post `{name}`: there is no `{name}.js` in the posts folder (see machining.posts.list), no post of that name on the design, and no engine post (have: {})", Post::BUILTIN.join(", ")))
    })
}

/// The setup with its work frame resolved again from its picks (the model may have changed), or
/// why that fails: what every planning entry point works on.
pub(super) fn live_setup(s: &Session, name: &str) -> std::result::Result<CamSetup, String> {
    let setup = s.doc.machining.setup(name).ok_or_else(|| format!("no setup `{name}` (machining.setup first)"))?;
    super::machining_orient::refreshed(s, setup).map_err(|e| format!("setup `{name}`: {e}"))
}

/// The setup's stock as a box in work coordinates (least, greatest corner). With a picked
/// orientation the stock is stored in work coordinates; else it is a model-axis box, taken
/// through the frame.
/// The setup's stock as a box in its work coordinates, for the post's header.
fn setup_stock(setup: &CamSetup) -> Option<solidcraft_machining::StockBounds> {
    let frame = work_frame(setup).ok()?;
    let (min, max) = stock_local(setup, &frame)?;
    // A bar (no tube) is declared as a cylinder.
    let cylinder = super::machining_stock::round_shape(setup, &frame, min, max, None)
        .0
        .filter(|r| r.inner <= 0.0)
        .map(|r| (2.0 * r.outer, [r.centre.x, r.centre.y]));
    min.iter().chain(&max).all(|v| v.is_finite()).then_some(solidcraft_machining::StockBounds { min, max, cylinder })
}

pub(super) fn stock_local(setup: &CamSetup, frame: &WorkFrame) -> Option<([f64; 3], [f64; 3])> {
    let stock = setup.stock?;
    if setup.wcs_orientation.from_picks() {
        return Some((stock.min, stock.max));
    }
    let (mut lo, mut hi) = ([f64::INFINITY; 3], [f64::NEG_INFINITY; 3]);
    for c in box_corners(stock.min, stock.max) {
        let w = frame.local(c);
        for (i, v) in [w.x, w.y, w.z].into_iter().enumerate() {
            lo[i] = lo[i].min(v);
            hi[i] = hi[i].max(v);
        }
    }
    Some((lo, hi))
}

/// The stock the setup's `stock_spec` describes around its model, as a box in work coordinates.
fn stock_around_model(s: &Session, setup: &CamSetup, frame: &WorkFrame) -> Option<StockBox> {
    let (lo, hi) = part_box(s, setup, frame)?;
    use solidcraft_doc::machining::{CamStock, StockOffsetMode};
    match &setup.stock_spec {
        CamStock::Box { width, depth, height, offset } => {
            let (cx, cy) = ((lo[0] + hi[0]) / 2.0 + offset[0], (lo[1] + hi[1]) / 2.0 + offset[1]);
            let z = lo[2] + offset[2];
            Some(StockBox { min: [cx - width / 2.0, cy - depth / 2.0, z], max: [cx + width / 2.0, cy + depth / 2.0, z + height] })
        }
        CamStock::RelativeBox { mode, side_offset, top_offset, bottom_offset, .. } => {
            let (side, top, bottom) = match mode {
                StockOffsetMode::NoAdditional => (0.0, 0.0, 0.0),
                StockOffsetMode::SidesAndTopBottom => (*side_offset, *top_offset, *bottom_offset),
                StockOffsetMode::AllSides => (*side_offset, *side_offset, *side_offset),
            };
            Some(StockBox { min: [lo[0] - side, lo[1] - side, lo[2] - bottom], max: [hi[0] + side, hi[1] + side, hi[2] + top] })
        }
        // A cylinder or tube stands on the middle of the part's box, its axis along work Z (as the setup window makes it).
        CamStock::Cylinder { diameter: d, height } | CamStock::Tube { outer_diameter: d, height, .. } => {
            let (cx, cy) = ((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0);
            Some(StockBox { min: [cx - d / 2.0, cy - d / 2.0, lo[2]], max: [cx + d / 2.0, cy + d / 2.0, lo[2] + height] })
        }
        CamStock::RelativeCylinder { radial_offset, front_offset, back_offset, .. } => {
            let (cx, cy) = ((lo[0] + hi[0]) / 2.0, (lo[1] + hi[1]) / 2.0);
            let reach = (hi[0] - lo[0]).det_hypot(hi[1] - lo[1]) / 2.0 + radial_offset;
            Some(StockBox { min: [cx - reach, cy - reach, lo[2] - back_offset], max: [cx + reach, cy + reach, hi[2] + front_offset] })
        }
        _ => Some(StockBox { min: lo, max: hi }),
    }
}

pub(super) struct WorkFrame {
    pub(super) o: Vec3,
    pub(super) x: Vec3,
    pub(super) y: Vec3,
    pub(super) z: Vec3,
}

impl WorkFrame {
    pub(super) fn local(&self, p: Vec3) -> Vec3 {
        let d = p - self.o;
        Vec3::new(d.dot(self.x), d.dot(self.y), d.dot(self.z))
    }
}

/// Work X and Y for a tool axis. Along a world axis they are world axes too.
fn axes(axis: Vec3) -> Option<(Vec3, Vec3, Vec3)> {
    let z = axis.normalized().filter(|z| z.is_finite())?;
    let x = if z.z.abs() > 1.0 - 1e-9 || z.y.abs() > 1.0 - 1e-9 {
        Vec3::new(1.0, 0.0, 0.0)
    } else if z.x.abs() > 1.0 - 1e-9 {
        Vec3::new(0.0, z.x.signum(), 0.0)
    } else {
        Vec3::new(0.0, 0.0, 1.0).cross(z).normalized()?
    };
    Some((x, z.cross(x), z))
}

pub(super) fn work_frame(setup: &CamSetup) -> std::result::Result<WorkFrame, String> {
    let z = setup.tool_axis_vec().normalized().filter(|z| z.is_finite()).ok_or("the setup's tool axis is not a direction")?;
    let x = match setup.x_axis {
        Some(a) => {
            let x = Vec3::new(a[0], a[1], a[2]).normalized().filter(|x| x.is_finite()).ok_or("the setup's X axis is not a direction")?;
            if x.dot(z).abs() > 1e-6 {
                return Err("the setup's X axis must be square to the tool axis".into());
            }
            x
        }
        None => axes(z).ok_or("the setup's tool axis is not a direction")?.0,
    };
    let y = z.cross(x);
    let y = y.normalized().filter(|y| y.is_finite()).ok_or("the setup's axes do not form a frame")?;
    Ok(WorkFrame { o: setup.work_origin_vec(), x, y, z })
}

/// Sketch-plane regions in a setup's XY. The sketch plane must face along the tool axis.
fn to_setup(plane: &Plane, frame: &WorkFrame, regions: &[Region2]) -> std::result::Result<Vec<Region2>, String> {
    let facing = plane.normal().dot(frame.z);
    if !(facing.abs() > 1.0 - 1e-9) {
        return Err("not supported yet: operations on a sketch or face that is not square to the setup's tool axis".into());
    }
    let mirrored = facing < 0.0;
    let x_axis = plane.dir_to_world(Vec2::new(1.0, 0.0));
    let turn = x_axis.dot(frame.y).det_atan2(x_axis.dot(frame.x));
    let point = |p: Vec2| {
        let w = frame.local(plane.to_world(p));
        Vec2::new(w.x, w.y)
    };
    let seg = |s: &Seg2| match *s {
        Seg2::Line { a, b } => Seg2::Line { a: point(a), b: point(b) },
        Seg2::Arc { center, radius, start, sweep } => Seg2::Arc {
            center: point(center),
            radius,
            start: if mirrored { turn - start } else { turn + start },
            sweep: if mirrored { -sweep } else { sweep },
        },
        Seg2::Cubic { p0, p1, p2, p3 } => Seg2::Cubic { p0: point(p0), p1: point(p1), p2: point(p2), p3: point(p3) },
        Seg2::Conic { a, apex, b, w } => Seg2::Conic { a: point(a), apex: point(apex), b: point(b), w },
        Seg2::Bezier { n, p } => Seg2::Bezier { n, p: p.map(point) },
    };
    let lp = |l: &Loop2| Loop2 { segs: l.segs.iter().map(seg).collect() };
    Ok(regions.iter().map(|r| Region2 { outer: lp(&r.outer), holes: r.holes.iter().map(lp).collect() }).collect())
}

fn outline(geom: &[LinkGeom]) -> std::result::Result<Region2, String> {
    let mut loops: Vec<Loop2> = Vec::new();
    let mut open: Vec<Seg2> = Vec::new();
    for g in geom {
        match *g {
            LinkGeom::Point(_) => {}
            LinkGeom::Line(a, b) => open.push(Seg2::Line { a, b }),
            LinkGeom::Circle(c, r) => loops.push(Loop2::circle(c, r)),
            LinkGeom::Arc { c, a, b } => {
                let (start, end) = ((a - c).angle(), (b - c).angle());
                let sweep = (end - start).rem_euclid(std::f64::consts::TAU);
                open.push(Seg2::Arc { center: c, radius: a.dist(c), start, sweep: if sweep > 1e-12 { sweep } else { std::f64::consts::TAU } });
            }
            LinkGeom::Conic { a, apex, b, rho } if rho > 1e-6 && rho < 1.0 - 1e-6 => open.push(Seg2::Conic { a, apex, b, w: rho / (1.0 - rho) }),
            _ => return Err("not supported yet: faces with elliptical or spline edges".into()),
        }
    }
    if open.len() > 20_000 {
        return Err("the face has too many edges".into());
    }
    const JOIN: f64 = 1e-3;
    let mut used = vec![false; open.len()];
    for first in 0..open.len() {
        if used.get(first).copied().unwrap_or(true) {
            continue;
        }
        let Some(seed) = open.get(first).copied() else { continue };
        if let Some(flag) = used.get_mut(first) {
            *flag = true;
        }
        let mut chain = vec![seed];
        let origin = seed.start();
        let mut end = seed.end();
        while end.dist(origin) > JOIN {
            let next = open.iter().zip(&used).enumerate().filter(|(_, (_, taken))| !**taken).find_map(|(i, (seg, _))| {
                if seg.start().dist(end) <= JOIN {
                    Some((i, *seg))
                } else if seg.end().dist(end) <= JOIN {
                    Some((i, seg.reversed()))
                } else {
                    None
                }
            });
            let Some((i, seg)) = next else { return Err("the face's edges do not form closed loops".into()) };
            if let Some(flag) = used.get_mut(i) {
                *flag = true;
            }
            end = seg.end();
            chain.push(seg);
        }
        loops.push(Loop2 { segs: chain });
    }
    let outer = loops
        .iter()
        .enumerate()
        .max_by(|a, b| a.1.signed_area().abs().total_cmp(&b.1.signed_area().abs()))
        .map(|(i, _)| i)
        .ok_or("the face has no outline")?;
    let outer = loops.remove(outer);
    Ok(Region2 { outer, holes: loops })
}

/// The outline of the setup's stock along the tool axis, in the setup's work plane.
pub(super) fn stock_outline(setup: &CamSetup) -> std::result::Result<Region2, String> {
    let frame = work_frame(setup)?;
    let (low, high) = stock_local(setup, &frame).ok_or("the setup has no stock (machining.setup with a stock first)")?;
    // A cylinder or tube is a circle seen from above (a cylinder made around the part needs the part: its box is used).
    let (round, _) = super::machining_stock::round_shape(setup, &frame, low, high, None);
    Ok(super::machining_stock::outline_of(low, high, round))
}

pub(super) fn resolve_geometry(s: &Session, setup: &CamSetup, source: &CamGeometry) -> std::result::Result<Vec<Region2>, String> {
    let frame = work_frame(setup)?;
    let state = s.model.state();
    match source {
        CamGeometry::Polygons { regions } => regions.iter().map(|r| r.to_region().map_err(|e| e.to_string())).collect(),
        CamGeometry::StockTop => Ok(vec![stock_outline(setup)?]),
        CamGeometry::Model => Err("only roughing works on the whole part".into()),
        CamGeometry::Sketch { sketch, profiles } => {
            let sketch = state.sketch(*sketch).ok_or("its sketch is not built (deleted, rolled back, suppressed or failed)")?;
            let regions = select_profiles(sketch, profiles).map_err(|e| e.to_string())?;
            to_setup(&sketch.plane, &frame, &regions)
        }
        CamGeometry::Holes { .. } => Err("the operation works on holes, not on outlines".into()),
        CamGeometry::Edges { edges } => edge_regions(s, setup, edges),
        CamGeometry::Faces { faces } => {
            let mut regions = Vec::new();
            for face in faces {
                let body = state.body(&face.body).ok_or_else(|| format!("body `{}` is gone", face.body))?;
                let (index, ..) = solidcraft_doc::naming::face_on_body(body, &face.name, face.at_vec())
                    .ok_or_else(|| format!("its face on `{}` is gone", face.body))?;
                let plane = body.body.planar_face(index).ok_or("a picked face is not planar")?;
                let resolved =
                    resolve_face_indices(&state, &plane, LinkKind::Project, &face.body, &[index], &std::collections::BTreeSet::new(), None, false)
                        .map_err(|e| e.to_string())?;
                let region = outline(&resolved.geom)?;
                regions.extend(to_setup(&plane, &frame, &[region])?);
            }
            Ok(regions)
        }
    }
}

/// A face's inner loop is either an opening or the foot of something standing on the face: both look the same in
/// the face. Drops the loops with material above them from `regions` (the picked `faces`, in the setup's work plane),
/// so a path that follows a hole's wall from inside never runs into a boss. Says how many it dropped.
fn drop_boss_loops(s: &Session, setup: &CamSetup, faces: &[CamFaceRef], regions: &mut [Region2]) -> std::result::Result<usize, String> {
    let frame = work_frame(setup)?;
    let state = s.model.state();
    let mut dropped = 0;
    for (face, region) in faces.iter().zip(regions) {
        let body = state.body(&face.body).ok_or_else(|| format!("body `{}` is gone", face.body))?;
        let (index, ..) =
            solidcraft_doc::naming::face_on_body(body, &face.name, face.at_vec()).ok_or_else(|| format!("its face on `{}` is gone", face.body))?;
        let plane = body.body.planar_face(index).ok_or("a picked face is not planar")?;
        let level = frame.local(plane.to_world(Vec2::new(0.0, 0.0))).z;
        let before = region.holes.len();
        region.holes.retain(|hole| {
            let ring = hole.polyline(0.01);
            let n = ring.len();
            let step = (n / 24).max(1);
            // Just inside the loop, just above the face, up the tool axis: anything met stands on it.
            !(0..n).step_by(step).any(|k| {
                let (Some(a), Some(b)) = (ring.get(k), ring.get((k + 1) % n)) else { return false };
                let Some(along) = (*b - *a).normalized() else { return false };
                let (mid, off) = (a.lerp(*b, 0.5), Vec2::new(-along.y, along.x) * 0.05);
                let q = if hole.contains(mid + off) { mid + off } else { mid - off };
                let from = frame.o + frame.x * q.x + frame.y * q.y + frame.z * (level + 0.05);
                state.bodies.iter().any(|b| b.body.ray_meeting(from, frame.z).is_ok_and(|hit| hit.is_some()))
            })
        });
        dropped += before - region.holes.len();
    }
    Ok(dropped)
}

/// The picked body edges in the setup's work plane, joined end to end: lines and circle arcs
/// exactly (arcs square to the tool axis stay arcs), every other curve as short chords.
/// The regions picked edges make together, for the operations that clear an area (pocket, adaptive
/// clearing, roughing): every chain must close; a closed chain inside another is its hole, one inside
/// a hole is a region of its own again. An open chain is refused, never closed by a guess.
fn edge_regions(s: &Session, setup: &CamSetup, edges: &[CamEdgeRef]) -> std::result::Result<Vec<Region2>, String> {
    let mut loops: Vec<(f64, Loop2)> = Vec::new();
    for chain in resolve_chains(s, setup, edges)? {
        if !chain.closed {
            return Err("the picked edges do not close into an outline (Ctrl+click an edge picks its whole contour)".into());
        }
        let ring = Loop2 { segs: chain.segs };
        loops.push((ring.signed_area().abs(), ring));
    }
    loops.sort_by(|a, b| b.0.total_cmp(&a.0));
    let mut regions: Vec<Region2> = Vec::new();
    for (_, ring) in loops {
        let Some(probe) = ring.segs.first().map(|g| g.start()) else { continue };
        match regions.iter_mut().find(|r| r.outer.contains(probe) && !r.holes.iter().any(|h| h.contains(probe))) {
            Some(parent) => parent.holes.push(ring),
            None => regions.push(Region2 { outer: ring, holes: Vec::new() }),
        }
    }
    Ok(regions)
}

fn resolve_chains(s: &Session, setup: &CamSetup, edges: &[CamEdgeRef]) -> std::result::Result<Vec<Chain>, String> {
    Chain::join(&resolve_edge_segs(s, setup, edges)?).map_err(|e| e.to_string())
}

/// The picked edges as lines and arcs in the setup's work XY.
fn resolve_edge_segs(s: &Session, setup: &CamSetup, edges: &[CamEdgeRef]) -> std::result::Result<Vec<Seg2>, String> {
    use solidcraft_kernel::EdgeCurveKind;
    let frame = work_frame(setup)?;
    let state = s.model.state();
    let flat = |p: Vec3| {
        let w = frame.local(p);
        Vec2::new(w.x, w.y)
    };
    let mut segs: Vec<Seg2> = Vec::new();
    for e in edges {
        let body = state.body(&e.body).ok_or_else(|| format!("body `{}` is gone", e.body))?;
        let hit = solidcraft_doc::naming::locate_edge(body, &e.name, e.at_vec()).map_err(|err| format!("an edge of `{}` is gone: {err}", e.body))?;
        let curve = body.body.edge_curve(hit.edge).ok_or("a picked edge has no exact curve")?;
        let [t0, t1] = curve.interval();
        let (Some(p0), Some(p1)) = (curve.point(t0), curve.point(t1)) else { return Err("a picked edge has no end points".into()) };
        match curve.kind() {
            EdgeCurveKind::Line => segs.push(Seg2::Line { a: flat(p0), b: flat(p1) }),
            EdgeCurveKind::Circle { center, axis, radius, span } if axis.vec().dot(frame.z).abs() > 1.0 - 1e-9 => {
                let c = flat(center);
                let turn = if axis.vec().dot(frame.z) > 0.0 { 1.0 } else { -1.0 };
                segs.push(Seg2::Arc { center: c, radius, start: (flat(p0) - c).angle(), sweep: span * turn });
            }
            _ => {
                let n = 96usize;
                let mut prev = flat(p0);
                for k in 1..=n {
                    let t = t0 + (t1 - t0) * k as f64 / n as f64;
                    let q = flat(curve.point(t).ok_or("a picked edge does not evaluate")?);
                    if q.dist(prev) > 1e-9 {
                        segs.push(Seg2::Line { a: prev, b: q });
                    }
                    prev = q;
                }
            }
        }
    }
    Ok(segs)
}

pub(super) fn eval_len(s: &Session, e: &Expr, key: &str) -> std::result::Result<f64, String> {
    s.doc.eval(e.as_str(), Kind::Length).map_err(|err| format!("{key}: {err}"))
}

fn eval_ang(s: &Session, e: &Expr, key: &str) -> std::result::Result<f64, String> {
    s.doc.eval(e.as_str(), Kind::Angle).map_err(|err| format!("{key}: {err}"))
}

fn engine_cut(s: &Session, setup: &CamSetup, geometry: &CamGeometry, cut: &CamCut) -> std::result::Result<Cut, String> {
    let heights = super::machining_heights::resolve(s, setup, geometry, cut)?;
    let feeds = Feeds { cut: eval_len(s, &cut.feed, "feed")?, plunge: eval_len(s, &cut.plunge_feed, "plunge_feed")? };
    let stepdown = eval_len(s, &cut.stepdown, "stepdown")?;
    let lift = match &cut.lift_height {
        Some(e) => eval_len(s, e, "lift_height")?,
        None => 0.0,
    };
    Ok(Cut { heights, feeds, stepdown, link: Linking { stay_down: cut.stay_down, lift, lift_feed: cut.lift_at_feed } })
}

fn engine_contour(s: &Session, p: &CamContourParams) -> std::result::Result<ContourParams, String> {
    Ok(ContourParams {
        side: match p.side {
            CamSide::Outside | CamSide::Auto => Side::Outside,
            CamSide::Inside => Side::Inside,
            CamSide::On => Side::On,
        },
        climb: p.climb,
        stock_to_leave: eval_len(s, &p.stock_to_leave, "stock_to_leave")?,
        stock_to_leave_axial: eval_len(s, &p.stock_to_leave_axial, "stock_to_leave_axial")?,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
        ramp_angle: eval_ang(s, &p.ramp_angle, "ramp_angle")?,
        options: ContourOptions {
            lead_in: engine_lead(s, &p.lead_in, "lead_in")?,
            lead_out: engine_lead(s, p.lead_out.as_ref().unwrap_or(&p.lead_in), "lead_out")?,
            overlap: eval_len(s, &p.overlap, "overlap")?,
            compensation: match p.compensation {
                CamCompensation::Tool => Compensation::Tool,
                CamCompensation::Control => Compensation::Control,
            },
            path_side: match p.path_side {
                CamPathSide::Left => PathSide::Left,
                CamPathSide::Right => PathSide::Right,
                CamPathSide::On => PathSide::On,
            },
            side_passes: SidePasses {
                count: p.passes,
                step: p.pass_step.as_ref().map_or(Ok(0.0), |e| eval_len(s, e, "pass_step"))?,
                finish: p.finish_allowance.as_ref().map_or(Ok(0.0), |e| eval_len(s, e, "finish_allowance"))?,
                connect: p.connect_passes,
                spring: p.spring_passes,
                spring_feed: p.spring_feed.as_ref().map(|e| eval_len(s, e, "spring_feed")).transpose()?,
            },
        },
    })
}

pub(super) fn engine_lead(s: &Session, lead: &CamLead, key: &str) -> std::result::Result<Lead, String> {
    Ok(Lead {
        kind: match lead.kind {
            CamLeadKind::None => LeadKind::None,
            CamLeadKind::Linear => LeadKind::Linear,
            CamLeadKind::Arc => LeadKind::Arc,
        },
        size: eval_len(s, &lead.size, key)?,
        extension: eval_len(s, &lead.extension, key)?,
    })
}

/// The lead-in, lead-out, overlap, compensation and edge-side settings of `machining.op.contour`.
/// The `sections` of a contour or chamfer: stretches of the part's contour with another feed (`from`/`to` mm along
/// the contour, or `piece_from`/`piece_to`, or `angle_from`/`angle_to` degrees; `feed: {mode: absolute|percent, value}`).
fn parse_sections(cmd: &str, p: &Value) -> Result<Vec<solidcraft_doc::machining::CamTurnSection>> {
    let Some(v) = p.get("sections").filter(|v| !v.is_null()) else { return Ok(Vec::new()) };
    let list: Vec<solidcraft_doc::machining::CamTurnSection> = serde_json::from_value(v.clone()).map_err(|e| bad(cmd, format!("`sections`: {e}")))?;
    solidcraft_doc::machining::validate_sections(&list, false).map_err(|e| bad(cmd, e.to_string()))?;
    Ok(list)
}

fn contour_options(cmd: &str, p: &Value, params: &mut CamContourParams) -> Result<()> {
    fn kind(cmd: &str, key: &str, v: &str) -> Result<CamLeadKind> {
        match v {
            "none" => Ok(CamLeadKind::None),
            "linear" => Ok(CamLeadKind::Linear),
            "arc" => Ok(CamLeadKind::Arc),
            other => Err(bad(cmd, format!("`{key}` must be none, linear or arc (not `{other}`)"))),
        }
    }
    if let Some(v) = str_(p, "lead_in") {
        params.lead_in.kind = kind(cmd, "lead_in", v)?;
    }
    if let Some(v) = expr(p, "lead_in_size") {
        params.lead_in.size = v;
    }
    if let Some(v) = expr(p, "lead_in_extension") {
        params.lead_in.extension = v;
    }
    if ["lead_out", "lead_out_size", "lead_out_extension"].iter().any(|k| p.get(*k).is_some()) {
        let mut out = params.lead_in.clone();
        if let Some(v) = str_(p, "lead_out") {
            out.kind = kind(cmd, "lead_out", v)?;
        }
        if let Some(v) = expr(p, "lead_out_size") {
            out.size = v;
        }
        if let Some(v) = expr(p, "lead_out_extension") {
            out.extension = v;
        }
        params.lead_out = Some(out);
    }
    if let Some(v) = expr(p, "overlap") {
        params.overlap = v;
    }
    match str_(p, "compensation") {
        None => {}
        Some("tool" | "solidcraft") => params.compensation = CamCompensation::Tool,
        Some("control" | "machine") => params.compensation = CamCompensation::Control,
        Some(other) => return Err(bad(cmd, format!("`compensation` must be tool or control (not `{other}`)"))),
    }
    for (key, slot, most) in [("passes", &mut params.passes, 100.0), ("spring_passes", &mut params.spring_passes, 20.0)] {
        if let Some(v) = num(p, key) {
            if !(v >= 0.0 && v <= most && v.fract() == 0.0) {
                return Err(bad(cmd, format!("`{key}` must be a whole number from 0 to {most}")));
            }
            *slot = v as u32;
        }
    }
    for (key, slot) in
        [("pass_step", &mut params.pass_step), ("finish_allowance", &mut params.finish_allowance), ("spring_feed", &mut params.spring_feed)]
    {
        if let Some(v) = expr(p, key).filter(|e| !e.as_str().trim().is_empty()) {
            *slot = Some(v);
        }
    }
    if let Some(v) = bool_(p, "connect_passes") {
        params.connect_passes = v;
    }
    match str_(p, "path_side") {
        None => {}
        Some("left") => params.path_side = CamPathSide::Left,
        Some("right") => params.path_side = CamPathSide::Right,
        Some("on") => params.path_side = CamPathSide::On,
        Some(other) => return Err(bad(cmd, format!("`path_side` must be left, right or on (not `{other}`)"))),
    }
    Ok(())
}

fn engine_pocket(s: &Session, p: &CamPocketParams) -> std::result::Result<PocketParams, String> {
    Ok(PocketParams {
        stepover: eval_len(s, &p.stepover, "stepover")?,
        climb: p.climb,
        stock_to_leave: eval_len(s, &p.stock_to_leave, "stock_to_leave")?,
        stock_to_leave_axial: eval_len(s, &p.stock_to_leave_axial, "stock_to_leave_axial")?,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
        ramp_angle: eval_ang(s, &p.ramp_angle, "ramp_angle")?,
    })
}

fn engine_adaptive(s: &Session, p: &CamAdaptiveParams) -> std::result::Result<AdaptiveParams, String> {
    Ok(AdaptiveParams {
        stepover: eval_len(s, &p.stepover, "stepover")?,
        climb: p.climb,
        stock_to_leave: eval_len(s, &p.stock_to_leave, "stock_to_leave")?,
        stock_to_leave_axial: eval_len(s, &p.stock_to_leave_axial, "stock_to_leave_axial")?,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
    })
}

fn engine_face(s: &Session, p: &CamFaceParams) -> std::result::Result<FaceParams, String> {
    Ok(FaceParams {
        strategy: match p.strategy {
            CamFaceStrategy::Zigzag => FaceStrategy::Zigzag,
            CamFaceStrategy::OneWay => FaceStrategy::OneWay,
            CamFaceStrategy::Spiral => FaceStrategy::Spiral,
        },
        stepover: eval_len(s, &p.stepover, "stepover")?,
        angle: eval_ang(s, &p.angle, "angle")?,
        overrun: eval_len(s, &p.overrun, "overrun")?,
        stock_to_leave: eval_len(s, &p.stock_to_leave, "stock_to_leave")?,
        finish_stepdown: p.finish_stepdown.as_ref().map(|e| eval_len(s, e, "finish_stepdown")).transpose()?,
        climb: p.climb,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
    })
}

fn engine_drill(s: &Session, p: &CamDrillParams, rpm: f64) -> std::result::Result<DrillParams, String> {
    Ok(DrillParams {
        cycle: drill_cycle(p.cycle),
        depth: match &p.depth {
            CamDepthMode::Bottom => DepthMode::Bottom,
            CamDepthMode::FullDiameter => DepthMode::FullDiameter,
            CamDepthMode::Through { breakthrough } => DepthMode::Through { breakthrough: eval_len(s, breakthrough, "breakthrough")? },
            CamDepthMode::Depth { depth } => DepthMode::Depth { depth: eval_len(s, depth, "depth")? },
        },
        peck: eval_len(s, &p.peck, "peck")?,
        chip_retract: eval_len(s, &p.chip_retract, "chip_retract")?,
        dwell: p.dwell,
        rpm,
        order: p.order,
        return_to_r: p.return_to_r,
        expanded: p.output == CamDrillOutput::Expanded,
    })
}

fn engine_chamfer(s: &Session, p: &CamChamferParams) -> std::result::Result<ChamferParams, String> {
    Ok(ChamferParams {
        width: eval_len(s, &p.width, "width")?,
        tip_offset: eval_len(s, &p.tip_offset, "tip_offset")?,
        side: match p.side {
            CamSide::Inside => Side::Inside,
            _ => Side::Outside,
        },
        climb: p.climb,
        tolerance: eval_len(s, &p.tolerance, "tolerance")?,
    })
}

/// The spindle speed an operation runs at (also what tapping feeds from).
pub(super) fn op_spindle(op: &CamOperation, tool: &Tool) -> f64 {
    let rpm = match op {
        CamOperation::Contour { spindle_rpm, .. }
        | CamOperation::Pocket { spindle_rpm, .. }
        | CamOperation::Adaptive { spindle_rpm, .. }
        | CamOperation::Face { spindle_rpm, .. }
        | CamOperation::Drill { spindle_rpm, .. }
        | CamOperation::Chamfer { spindle_rpm, .. }
        | CamOperation::Thread { spindle_rpm, .. } => *spindle_rpm,
        // Worked out with its path ([`Built::rpm`]).
        CamOperation::Rough { .. } => None,
        // A touch probe does not turn.
        CamOperation::Measure { .. } => None,
        // Constant surface speed on a lathe: the post writes the cutting speed.
        CamOperation::TurnFace { .. }
        | CamOperation::TurnRough { .. }
        | CamOperation::TurnFinish { .. }
        | CamOperation::TurnGroove { .. }
        | CamOperation::TurnPart { .. }
        | CamOperation::TurnDrill { .. }
        | CamOperation::TurnThread { .. }
        | CamOperation::TurnDriven { .. } => None,
    };
    rpm.or(tool.spindle_rpm).unwrap_or(6000.0)
}

/// The holes a drilling or hole-chamfering operation works on, in the setup's work coordinates,
/// recognised from the model now.
pub(super) fn picked_holes(s: &Session, setup: &CamSetup, geometry: &CamGeometry) -> std::result::Result<Vec<super::machining_holes::Hole>, String> {
    let found = super::machining_holes::find_holes(s, setup, None)?;
    let chosen: Vec<super::machining_holes::Hole> = super::machining_holes::select(s, &found, geometry)?.into_iter().cloned().collect();
    if chosen.is_empty() {
        return Err("no reachable hole is picked any more: the picked faces are gone, or the tool cannot reach the holes".into());
    }
    Ok(chosen)
}

/// The holes the operation's limit lets the tool reach (the whole hole centre at the tool's place by the limit's rule).
fn limit_holes(
    s: &Session,
    setup: &CamSetup,
    op: &CamOperation,
    holes: Vec<super::machining_holes::Hole>,
) -> std::result::Result<Vec<super::machining_holes::Hole>, String> {
    let Some(limit) = &op.mill_cut().limit else { return Ok(holes) };
    let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
    let gate = engine_limit(s, setup, limit)?.gate(tool.radius()).map_err(|e| e.to_string())?;
    let before = holes.len();
    let kept: Vec<_> = holes.into_iter().filter(|h| gate.allows(Vec2::new(h.x, h.y))).collect();
    if kept.is_empty() {
        return Err(format!("the limit leaves none of the {before} holes: they are all outside it"));
    }
    Ok(kept)
}

/// What an operation makes: its toolpath, the canned cycles in it (drilling) and, for roughing, the
/// spindle speed worked out for it and what it asks of the tool.
#[derive(Default)]
pub(super) struct Built {
    pub(super) path: solidcraft_machining::Toolpath,
    cycles: Vec<Cycle>,
    warnings: Vec<String>,
    rpm: Option<f64>,
    rough: Option<Value>,
    /// A turning operation's time (minutes, feeds and rapids): its feeds are mm/rev, which the path's own statistics cannot turn into time.
    turn_minutes: Option<f64>,
    turn: Option<Value>,
    /// A turning operation's spindle: constant surface speed with its limit, or a fixed speed.
    lathe: Option<solidcraft_machining::LatheSpindle>,
    /// The tilted plane a 3+2 operation works in; its path is in that plane's coordinates.
    pub(super) orientation: Option<solidcraft_machining::Orientation>,
    /// A milling operation of a lathe with driven tools: the path as shown (X, Y, Z of the setup; `path` is the driven tool's), and what to tell about it.
    shown: Option<solidcraft_machining::Toolpath>,
    mill_turn: Option<Value>,
    /// A measuring operation's task (its path is what the probe travels; the post writes the measuring cycle).
    measure: Option<solidcraft_machining::MeasureParams>,
}

impl Built {
    /// Remembers the path for the operations after it.
    fn keep(&self, s: &Session, op: &CamOperation, done: &mut Done) {
        // The dexel simulation of milling knows nothing of a lathe's path.
        if op.is_turning() || self.lathe.is_some() || self.measure.is_some() {
            return;
        }
        // The path of a tilted operation is in another plane than the field the later operations cut.
        if self.orientation.is_some() {
            return;
        }
        if let Some(tool) = s.doc.machining.tool(op.tool()) {
            done.paths.push((self.path.clone(), tool.clone(), matches!(op, CamOperation::Drill { .. })));
        }
    }
}

/// How a turning operation runs its spindle, and the speed (rev/min) to name it by: constant surface speed
/// (`css`) of `speed` m/min up to `limit`, whose speed at the biggest diameter of the path is that name; or the fixed speed
/// of the path's first `Spindle` move.
fn turn_spindle(path: &solidcraft_machining::Toolpath, css: bool, speed: f64, limit: Option<f64>) -> (solidcraft_machining::LatheSpindle, f64) {
    use solidcraft_machining::{LatheSpindle, Move};
    let fixed = path.moves.iter().find_map(|m| if let Move::Spindle { rpm } = m { Some(*rpm) } else { None });
    if css && fixed.is_none() {
        let r = path.moves.iter().filter_map(Move::target).map(|p| p.x.abs()).fold(0.01_f64, f64::max);
        let n = 1000.0 * speed / (std::f64::consts::PI * 2.0 * r);
        let n = limit.map_or(n, |l| n.min(l));
        (LatheSpindle::css(speed, limit), n.clamp(1.0, 1.0e6))
    } else {
        (LatheSpindle::fixed(), fixed.unwrap_or(1000.0))
    }
}

/// Plans one operation; `done` holds the ones before it (only roughing looks at them).
/// Every path ends at the clearance height it starts from.
pub(super) fn build_path(s: &Session, setup: &CamSetup, op: &CamOperation, done: &Done) -> std::result::Result<Built, String> {
    let mut built = match super::machining_tilt::plan_in(s, setup, op)? {
        // A tilted plane: the operation is planned as if the setup were that plane. What earlier operations took away is
        // not known in it, so roughing sees the whole stock there.
        Some((eff, tilt, notes)) => {
            let mut built = build_cuts(s, &eff, op, &Done::default())?;
            built.warnings.extend(notes);
            // A lathe with driven tools: the plane path is turned into the driven tool's path (nothing is tilted in the program).
            if super::machining_mill_turn::applies(setup).is_some() {
                if let Some(clearance) = built.path.start_height() {
                    built.path.rise_to(clearance);
                }
                let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
                let rpm = built.rpm.unwrap_or_else(|| op_spindle(op, tool));
                let made = super::machining_mill_turn::finish(s, setup, op, &built.path, rpm, &tilt)?;
                built.shown = Some(made.shown);
                built.path = made.path;
                built.cycles.clear();
                built.lathe = Some(solidcraft_machining::LatheSpindle::driven(made.work));
                built.rpm = Some(made.rpm);
                built.warnings.extend(made.warnings);
                built.mill_turn = Some(made.info);
                return Ok(built);
            }
            if matches!(op, CamOperation::Rough { .. }) && !done.paths.is_empty() {
                built.warnings.push("a tilted roughing operation does not take the material of the operations before it into account".into());
            }
            built.warnings.extend(super::machining_tilt::clearance_warning(s, &eff, op));
            built.orientation = Some(tilt);
            built
        }
        None => build_cuts(s, setup, op, done)?,
    };
    // A turning path has no height above a work plane: it starts and ends at its own safe radius.
    if op.is_turning() {
        return Ok(built);
    }
    if let Some(clearance) = built.path.start_height() {
        built.path.rise_to(clearance);
    }
    Ok(built)
}

fn build_cuts(s: &Session, setup: &CamSetup, op: &CamOperation, done: &Done) -> std::result::Result<Built, String> {
    if let CamOperation::Measure { params, tool, .. } = op {
        let probe = s.doc.machining.tool(*tool).ok_or_else(|| format!("there is no tool {tool}"))?;
        if probe.kind != ToolKind::Probe {
            return Err(format!("tool {tool} is a {}: a measuring operation needs a touch probe", probe.kind.label()));
        }
        let path = params.path().map_err(|e| e.to_string())?;
        // No spindle speed: a probe does not turn.
        return Ok(Built { path, rpm: Some(0.0), measure: Some(*params), ..Built::default() });
    }
    if let CamOperation::TurnDriven { .. } = op {
        let made = super::machining_turn_driven::build(s, setup, op)?;
        let turn = Some(super::machining_turn_driven::info_json(&made.info));
        let (lathe, rpm) = (solidcraft_machining::LatheSpindle::driven(made.plan.work), made.plan.rpm);
        return Ok(Built {
            path: made.plan.path,
            warnings: made.warnings,
            turn_minutes: Some(made.info.minutes),
            turn,
            lathe: Some(lathe),
            rpm: Some(rpm),
            ..Built::default()
        });
    }
    if op.is_turning() {
        let made = super::machining_turn_ops::build(s, setup, op)?;
        let turn = serde_json::to_value(&made.info).ok();
        let (lathe, rpm) = turn_spindle(&made.path, made.info.css, made.info.speed, made.info.rpm_limit);
        return Ok(Built {
            path: made.path,
            warnings: made.warnings,
            turn_minutes: Some(made.info.minutes),
            turn,
            lathe: Some(lathe),
            rpm: Some(rpm),
            ..Built::default()
        });
    }
    if let CamOperation::Rough { geometry, params, cut, tool, .. } = op {
        let tool = s.doc.machining.tool(*tool).ok_or_else(|| format!("there is no tool {tool}"))?;
        let made = super::machining_rough::build(s, setup, geometry, params, cut, tool, done)?;
        let rough = Some(super::machining_rough::reply(&made));
        let mut built = Built { path: made.path, warnings: made.warnings, rpm: Some(made.rpm), rough, ..Built::default() };
        limit_path(s, setup, op, &mut built)?;
        return Ok(built);
    }
    let swapped = tool_compensated(op);
    let (path, cycles, mut warnings) = plan_path(s, setup, swapped.as_ref().unwrap_or(op))?;
    if swapped.is_some() {
        warnings.push("a limit works on the tool centre: the path is compensated in SolidCraft (not G41/G42) so the limit can cut it off".into());
    }
    let mut built = Built { path, cycles, ..Built::default() };
    limit_path(s, setup, op, &mut built)?;
    built.path = chip_feed(s, setup, op, std::mem::take(&mut built.path), &mut warnings);
    built.path = section_feeds(s, setup, op, std::mem::take(&mut built.path), &mut warnings)?;
    warnings.extend(slot_warning(s, setup, op, &built.path));
    warnings.extend(machine_limit_warnings(s, setup, op, &built.path));
    built.warnings.extend(warnings);
    Ok(built)
}

/// A feed or spindle speed above what the setup's machine can do: said, not changed (the control limits it). Roughing works its
/// own values out within the machine's limits and does not come here.
fn machine_limit_warnings(s: &Session, setup: &CamSetup, op: &CamOperation, path: &solidcraft_machining::Toolpath) -> Vec<String> {
    let limits = super::machining_rough::machine(setup).0;
    let mut out = Vec::new();
    // Tapping feeds the pitch times the speed: the spindle speed is what to look at.
    let tapping = matches!(op, CamOperation::Drill { params, .. } if params.cycle == CamDrillCycle::Tap);
    if let Some(max) = limits.max_feed.filter(|_| !tapping) {
        let fastest = path
            .moves
            .iter()
            .filter_map(|m| match *m {
                solidcraft_machining::Move::Feed { feed, .. } | solidcraft_machining::Move::Arc { feed, .. } => Some(feed),
                _ => None,
            })
            .fold(0.0_f64, f64::max);
        if fastest > max * 1.0001 {
            out.push(format!("feed {fastest:.0} mm/min is above the machine's maximum of {max:.0} mm/min: the control will limit it"));
        }
    }
    if let (Some(max), Some(tool)) = (limits.max_rpm, s.doc.machining.tool(op.tool())) {
        let rpm = op_spindle(op, tool);
        if rpm > max * 1.0001 {
            out.push(format!("spindle speed {rpm:.0} rev/min is above the machine's maximum of {max:.0} rev/min: the control will limit it"));
        }
    }
    out
}

/// Cuts the operation's path off at its limit, if it has one. Drilling and hole chamfering filter their holes
/// before planning instead (a cycle cannot be cut in two); thread milling takes no limit yet.
fn limit_path(s: &Session, setup: &CamSetup, op: &CamOperation, built: &mut Built) -> std::result::Result<(), String> {
    let Some(limit) = &op.mill_cut().limit else { return Ok(()) };
    let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
    let holes = matches!(op.mill_geometry(), CamGeometry::Holes { .. });
    if matches!(op, CamOperation::Thread { .. }) {
        built.warnings.push("a limit has no effect on thread milling yet: the thread is made as picked".into());
        return Ok(());
    }
    if holes {
        return Ok(());
    }
    let limit = engine_limit(s, setup, limit)?;
    let cut = engine_cut(s, setup, op.mill_geometry(), op.mill_cut())?;
    let trimmed =
        solidcraft_machining::trim_to_limit(&built.path, tool.radius(), &limit, cut.heights.retract, cut.feeds.plunge).map_err(|e| e.to_string())?;
    if trimmed.cut_off > 0 {
        built.warnings.push(format!("the limit cut off {} pieces of the path", trimmed.cut_off));
    }
    if trimmed.returns > 0 && matches!(op, CamOperation::Rough { .. }) {
        built.warnings.push(format!(
            "after the limit the tool goes straight down in {} places (not by a helix): check them in the simulation",
            trimmed.returns
        ));
    }
    built.path = trimmed.path;
    Ok(())
}

/// The limit as the machining crate takes it.
fn engine_limit(s: &Session, setup: &CamSetup, limit: &CamLimit) -> std::result::Result<solidcraft_machining::Limit, String> {
    let regions = resolve_geometry(s, setup, &limit.geometry)?;
    let open = if limit.open.is_empty() { Vec::new() } else { resolve_edge_segs(s, setup, &limit.open)? };
    Ok(solidcraft_machining::Limit {
        regions,
        position: match limit.tool {
            CamLimitTool::Inside => solidcraft_machining::ToolPosition::Inside,
            CamLimitTool::Center => solidcraft_machining::ToolPosition::Center,
            CamLimitTool::Outside => solidcraft_machining::ToolPosition::Beyond,
        },
        open,
    })
}

/// The feed worked out from the tool's `hmax` and the wall's roughness when the operation asks for it. The width
/// of the cut is taken from the operation (the side step of a contour with side passes, else its stock to leave;
/// the stepover of a pocket, adaptive or face); where it is not known, `hmax` counts as the feed per tooth.
/// Roughing and drilling work their feeds out themselves.
fn chip_feed(
    s: &Session,
    setup: &CamSetup,
    op: &CamOperation,
    mut path: solidcraft_machining::Toolpath,
    warnings: &mut Vec<String>,
) -> solidcraft_machining::Toolpath {
    let cut = op.mill_cut();
    if !cut.auto_feed || matches!(op, CamOperation::Rough { .. } | CamOperation::Drill { .. } | CamOperation::Thread { .. }) {
        return path;
    }
    let Some(tool) = s.doc.machining.tool(op.tool()) else { return path };
    let material = setup_material(s, setup, &super::machining_materials::library().materials);
    let Some(hmax) = tool.hmax_for(material.as_ref().map(|m| m.id.as_str()), false) else {
        warnings.push("automatic feed: the tool has no hmax and no feed per tooth: the feed stays as given".into());
        return path;
    };
    let len = |e: &Expr| eval_len(s, e, "").ok();
    let (ae, wall) = match op {
        CamOperation::Contour { params, .. } => {
            let step = if params.passes > 1 { params.pass_step.as_ref().and_then(len) } else { len(&params.stock_to_leave) };
            (step.filter(|v| *v > 0.0), params.passes <= 1)
        }
        CamOperation::Pocket { params, .. } => (len(&params.stepover), false),
        CamOperation::Adaptive { params, .. } => (len(&params.stepover), false),
        CamOperation::Face { params, .. } => (len(&params.stepover), false),
        _ => (None, false),
    };
    let rz = cut.wall_rz.as_ref().and_then(len).filter(|_| matches!(op, CamOperation::Contour { .. }));
    if ae.is_none() {
        warnings.push(
            "automatic feed: the width of the cut is not known (nothing is left to cut on the wall), the tool's hmax counts as the feed per tooth"
                .into(),
        );
    }
    if rz.is_some() && !wall {
        warnings.push("automatic feed: with side passes the roughness is not applied (the last pass cannot be told from the others)".into());
    }
    let Some(given) = len(&cut.feed) else { return path };
    let data = solidcraft_machining::ChipFeed {
        diameter: tool.diameter,
        flutes: tool.flutes,
        rpm: op_spindle(op, tool),
        hmax,
        ae,
        rz: rz.filter(|_| wall),
        given,
        machine_max: super::machining_rough::machine(setup).0.max_feed,
    };
    if data.apply(&mut path) > 0 && data.solve().is_some_and(|f| f.by_roughness) {
        warnings.push("automatic feed: the roughness of the wall sets the feed per tooth".into());
    }
    path
}

/// The sections of a contour or chamfer operation: stretches of the part's contour cut at another feed. The
/// stretches are measured on the part's contour (the picked edges or the outline of the picked regions), not on
/// the path; the feed is a value or a percentage of the feed the move had (after the automatic feed). A value above
/// what the machine or the tool's cutting data allows is reported, not changed.
fn section_feeds(
    s: &Session,
    setup: &CamSetup,
    op: &CamOperation,
    path: solidcraft_machining::Toolpath,
    warnings: &mut Vec<String>,
) -> std::result::Result<solidcraft_machining::Toolpath, String> {
    let sections = match op {
        CamOperation::Contour { params, .. } => &params.sections,
        CamOperation::Chamfer { params, .. } => &params.sections,
        _ => return Ok(path),
    };
    if sections.is_empty() {
        return Ok(path);
    }
    let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
    let list = super::machining_turn_ops::sections_of(s, sections, 1.0e6)?;
    let contour = match (op, op.mill_geometry()) {
        (CamOperation::Contour { .. }, CamGeometry::Edges { edges }) => {
            solidcraft_machining::section_feed::ContourRef::from_chains(&resolve_chains(s, setup, edges)?, 0.01)
        }
        (_, CamGeometry::Holes { .. }) => return Err("sections are not available for holes: they are cut by one feed".into()),
        _ => solidcraft_machining::section_feed::ContourRef::from_regions(&resolve_geometry(s, setup, op.mill_geometry())?, 0.01),
    }
    .map_err(|e| e.to_string())?;
    let plunge = eval_len(s, &op.mill_cut().plunge_feed, "plunge_feed")?;
    let cutting = eval_len(s, &op.mill_cut().feed, "feed")?;
    let mut feeds: Vec<f64> = path
        .moves
        .iter()
        .filter_map(|m| match *m {
            solidcraft_machining::Move::Feed { feed, .. } | solidcraft_machining::Move::Arc { feed, .. } => Some(feed),
            _ => None,
        })
        .filter(|f| (f - plunge).abs() > 1e-6 || (plunge - cutting).abs() < 1e-6)
        .collect();
    feeds.sort_by(f64::total_cmp);
    feeds.dedup_by(|a, b| (*a - *b).abs() < 1e-6);
    let (path, applied) = solidcraft_machining::section_feed::apply(&path, &contour, &list, &feeds).map_err(|e| e.to_string())?;
    for i in &applied.unused {
        warnings
            .push(format!("section {i} holds no cutting move: it changes nothing (check its range on the contour, {:.2} mm long)", contour.size().0));
    }
    if let Some((i, high)) = applied.highest {
        let rpm = op_spindle(op, tool);
        let data = tool.feed.or_else(|| tool.feed_per_tooth.map(|f| f * f64::from(tool.flutes.max(1)) * rpm));
        if let Some(max) = super::machining_rough::machine(setup).0.max_feed
            && high > max + 1e-9
        {
            warnings.push(format!("section {i} runs at {high:.0} mm/min, above the machine's {max:.0} mm/min"));
        }
        if let Some(d) = data
            && high > d * 1.0001
            && high > cutting * 1.0001
        {
            warnings.push(format!("section {i} runs at {high:.0} mm/min, above the tool's cutting data of {d:.0} mm/min"));
        }
    }
    Ok(path)
}

/// A warning when a pocket or contour runs with the whole cutter in the material: what is asked of it
/// there, and the feed tool makers allow for it. Nothing is changed.
fn slot_warning(s: &Session, setup: &CamSetup, op: &CamOperation, path: &solidcraft_machining::Toolpath) -> Option<String> {
    let tool = s.doc.machining.tool(op.tool())?;
    let outside = match op {
        CamOperation::Pocket { params, .. } => params.region == CamClearRegion::Outside,
        CamOperation::Adaptive { params, .. } => params.region == CamClearRegion::Outside,
        CamOperation::Contour { .. } => true,
        _ => return None,
    };
    let material = if outside { vec![stock_outline(setup).ok()?] } else { resolve_geometry(s, setup, op.mill_geometry()).ok()? };
    let deepest = path.stats().lowest_z?;
    let (peak, share) = solidcraft_machining::deepest_engagement(path, &material, tool, deepest, 2.6).ok()?;
    if peak < 2.6 || share <= 0.0 {
        return None;
    }
    let feed = eval_len(s, &op.mill_cut().feed, "feed").ok()?;
    Some(format!(
        "full slot: the tool stands in the material with its whole width on {:.0} % of the way. Tool makers halve the feed there: {:.0} instead of {feed:.0} mm/min (or take less depth per pass, or rough the place first)",
        (share * 100.0).max(1.0),
        feed * 0.5
    ))
}

/// The toolpath of every operation but roughing.
/// The picked edges of a contour as chains with the tool's side worked out (see `machining_contour_side`).
fn sorted_chains(
    s: &Session,
    setup: &CamSetup,
    edges: &[CamEdgeRef],
    params: &CamContourParams,
    cut: &Cut,
) -> std::result::Result<super::machining_contour_side::Sided, String> {
    let chains = resolve_chains(s, setup, edges)?;
    super::machining_contour_side::sort_chains(
        s,
        setup,
        edges,
        &chains,
        params.side,
        params.path_side,
        params.climb,
        (cut.heights.bottom, cut.heights.top),
    )
}

/// `side_detected` of a contour on picked edges: where the tool stands and what kind of contour it is.
fn contour_side_info(s: &Session, setup: &CamSetup, op: &CamOperation) -> Option<Value> {
    let (CamOperation::Contour { params, .. }, CamGeometry::Edges { edges }) = (op, op.mill_geometry()) else { return None };
    let cut = engine_cut(s, setup, op.mill_geometry(), op.mill_cut()).ok()?;
    sorted_chains(s, setup, edges, params, &cut).ok().map(|sided| sided.info)
}

/// `side_detected` of the stored contour `name` of `setup`, as its reply gave it: what a window shows of the side found.
pub fn contour_side_of(s: &Session, setup: &str, name: &str) -> Option<Value> {
    let setup = live_setup(s, setup).ok()?;
    let op = setup.operations.iter().find(|op| op.name() == name)?;
    contour_side_info(s, &setup, op)
}

/// A contour the control compensates, with a limit: the limit works on the tool centre, so SolidCraft compensates.
fn tool_compensated(op: &CamOperation) -> Option<CamOperation> {
    let CamOperation::Contour { params, .. } = op else { return None };
    if params.compensation != CamCompensation::Control || op.mill_cut().limit.is_none() || matches!(op.mill_geometry(), CamGeometry::Holes { .. }) {
        return None;
    }
    let mut copy = op.clone();
    if let CamOperation::Contour { params, .. } = &mut copy {
        params.compensation = CamCompensation::Tool;
    }
    Some(copy)
}

fn plan_path(
    s: &Session,
    setup: &CamSetup,
    op: &CamOperation,
) -> std::result::Result<(solidcraft_machining::Toolpath, Vec<Cycle>, Vec<String>), String> {
    let cut = engine_cut(s, setup, op.mill_geometry(), op.mill_cut())?;
    let tool = s.doc.machining.tool(op.tool()).ok_or_else(|| format!("there is no tool {}", op.tool()))?;
    match op {
        CamOperation::Drill { params, geometry, .. } => {
            let holes = limit_holes(s, setup, op, picked_holes(s, setup, geometry)?)?;
            let list: Vec<DrillHole> =
                holes.iter().map(|h| DrillHole { x: h.x, y: h.y, top: h.top_z, bottom: h.floor_z, through: h.through }).collect();
            let params = engine_drill(s, params, op_spindle(op, tool))?;
            // The retract height is a distance above every hole's own opening, so only the clearance
            // is a height in the setup: the others are set at the highest opening.
            let rise = cut.heights.retract - cut.heights.top;
            let top = list.iter().map(|h| h.top).fold(f64::NEG_INFINITY, f64::max);
            let heights = Heights { clearance: cut.heights.clearance.max(top + rise), retract: top + rise, top, bottom: top };
            return drill(&list, tool, &params, &Cut { heights, ..cut }).map(|(p, c)| (p, c, Vec::new())).map_err(|e| e.to_string());
        }
        CamOperation::Thread { params, geometry, .. } => {
            let Planned { path, warnings } = super::machining_thread::build(s, setup, geometry, params, &cut, tool)?;
            return Ok((path, Vec::new(), warnings));
        }
        CamOperation::Chamfer { params, geometry: CamGeometry::Holes { .. }, .. } => {
            let holes = limit_holes(s, setup, op, picked_holes(s, setup, op.mill_geometry())?)?;
            let params = engine_chamfer(s, params)?;
            let params = ChamferParams { side: Side::Inside, ..params };
            let mut tops: Vec<f64> = Vec::new();
            for h in &holes {
                if !tops.iter().any(|t| (t - h.top_z).abs() < 1e-6) {
                    tops.push(h.top_z);
                }
            }
            let mut moves = Vec::new();
            for top in tops {
                let circles: Vec<Region2> = holes
                    .iter()
                    .filter(|h| (h.top_z - top).abs() < 1e-6)
                    .map(|h| Region2 { outer: Loop2::circle(Vec2::new(h.x, h.y), h.entry_radius), holes: Vec::new() })
                    .collect();
                let heights = Heights { top, bottom: top, clearance: cut.heights.clearance.max(top), retract: cut.heights.retract.max(top) };
                let part = chamfer(&circles, tool, &params, &Cut { heights, ..cut }).map_err(|e| e.to_string())?;
                moves.extend(part.moves);
            }
            return Ok((solidcraft_machining::Toolpath { moves }, Vec::new(), Vec::new()));
        }
        _ => {}
    }
    if let (CamOperation::Contour { params, .. }, CamGeometry::Edges { edges }) = (op, op.mill_geometry()) {
        let sided = sorted_chains(s, setup, edges, params, &cut)?;
        let mut engine = engine_contour(s, params)?;
        if let Some(side) = sided.path_side {
            engine.options.path_side = side;
        }
        let Planned { path, mut warnings } = contour_chains(&sided.chains, tool, &engine, &cut).map_err(|e| e.to_string())?;
        warnings.extend(sided.warnings);
        return Ok((path, Vec::new(), warnings));
    }
    let mut regions = resolve_geometry(s, setup, op.mill_geometry())?;
    let mut warnings: Vec<String> = Vec::new();
    // Only these two follow a hole's wall from inside; elsewhere a boss's loop rightly keeps the cutter out.
    let follows_holes = match op {
        CamOperation::Contour { params, .. } => params.side != CamSide::Inside,
        CamOperation::Chamfer { .. } => true,
        _ => false,
    };
    let mut bosses = 0;
    if follows_holes && let CamGeometry::Faces { faces } = op.mill_geometry() {
        bosses = drop_boss_loops(s, setup, faces, &mut regions)?;
    }
    let path: std::result::Result<solidcraft_machining::Toolpath, String> = match op {
        CamOperation::Contour { params, .. } => {
            let params = engine_contour(s, params)?;
            contour_notes(&regions, tool, &params, &cut)
                .map(|Planned { path, warnings: w }| {
                    warnings = w;
                    path
                })
                .map_err(|e| e.to_string())
        }
        CamOperation::Pocket { params: cam, .. } => {
            let params = engine_pocket(s, cam)?;
            if cam.region == CamClearRegion::Outside {
                pocket_outside(&regions, &stock_outline(setup)?, tool, &params, &cut).map_err(|e| e.to_string())
            } else {
                pocket(&regions, tool, &params, &cut).map_err(|e| e.to_string())
            }
        }
        CamOperation::Adaptive { params: cam, .. } => {
            let params = engine_adaptive(s, cam)?;
            if cam.region == CamClearRegion::Outside {
                adaptive_outside(&regions, &stock_outline(setup)?, tool, &params, &cut).map_err(|e| e.to_string())
            } else {
                adaptive(&regions, tool, &params, &cut).map_err(|e| e.to_string())
            }
        }
        CamOperation::Face { params, .. } => {
            let params = engine_face(s, params)?;
            face(&regions, tool, &params, &cut).map_err(|e| e.to_string())
        }
        CamOperation::Chamfer { params, .. } => {
            let params = engine_chamfer(s, params)?;
            let mut heights = cut.heights;
            heights.bottom = heights.top;
            chamfer(&regions, tool, &params, &Cut { heights, ..cut }).map_err(|e| e.to_string())
        }
        _ => Err("planned above".into()),
    };
    if bosses > 0 {
        warnings.push(format!(
            "something stands on a picked face in {bosses} places: its foot is not cut along (pick those faces or edges to machine around it)"
        ));
    }
    path.map(|p| (p, Vec::new(), warnings))
}

/// The most points `machining.toolpaths` returns for one setup, so a huge path cannot flood the view.
const MAX_SHOWN_POINTS: usize = 400_000;

/// The polylines of a toolpath in model coordinates: rapid runs, feed runs (every non-rapid move) and plunge runs (the feed moves that change height: plunges, ramps, helixes; also in the feed runs), arcs as short
/// chords (at most 2° or 0.5 mm each).
fn shown_path(frame: &WorkFrame, path: &solidcraft_machining::Toolpath, budget: &mut usize) -> [Vec<Vec<[f64; 3]>>; 3] {
    let world = |p: Vec3| {
        let w = frame.o + frame.x * p.x + frame.y * p.y + frame.z * p.z;
        [w.x, w.y, w.z]
    };
    let mut kinds: [Vec<Vec<[f64; 3]>>; 3] = [Vec::new(), Vec::new(), Vec::new()];
    let mut at: Option<Vec3> = None;
    let mut last_kind: Option<usize> = None;
    let mut last_plunge = false;
    for mv in &path.moves {
        if *budget == 0 {
            break;
        }
        let Some(to) = mv.target() else { continue };
        let rapid = matches!(mv, solidcraft_machining::Move::Rapid { .. });
        let Some(from) = at else {
            at = Some(to);
            continue;
        };
        let kind = usize::from(!rapid);
        let plunging = !rapid && (to.z - from.z).abs() > 1.0e-9;
        let runs = &mut kinds[kind];
        if last_kind != Some(kind) || runs.is_empty() {
            runs.push(vec![world(from)]);
        }
        let Some(run) = runs.last_mut() else { continue };
        let first_new = run.len();
        if let solidcraft_machining::Move::Arc { center, ccw, .. } = *mv {
            let sweep = solidcraft_machining::arc_sweep(from, to, center, ccw);
            let radius = (from.x - center.x).det_hypot(from.y - center.y);
            let start = (from.y - center.y).det_atan2(from.x - center.x);
            let by_angle = (sweep.abs() / 2f64.to_radians()).ceil();
            let by_length = (sweep.abs() * radius / 0.5).ceil();
            let steps = by_angle.max(by_length).clamp(1.0, 720.0) as usize;
            for i in 1..=steps {
                let t = i as f64 / steps as f64;
                let a = start + sweep * t;
                let p = Vec3::new(center.x + radius * a.det_cos(), center.y + radius * a.det_sin(), from.z + (to.z - from.z) * t);
                run.push(world(p));
            }
            *budget = budget.saturating_sub(steps);
        } else if let solidcraft_machining::Move::ArcXz { center, ccw, .. } = *mv {
            // A turning arc in the (X, Z) plane, as many points as the arc needs for 0.5 mm / 2 degrees.
            let sweep = solidcraft_machining::arc_sweep_xz(from, to, center, ccw);
            let radius = (from.x - center.x).det_hypot(from.z - center.y);
            let start = (from.z - center.y).det_atan2(from.x - center.x);
            let steps = (sweep.abs() / 2f64.to_radians()).ceil().max((sweep.abs() * radius / 0.5).ceil()).clamp(1.0, 720.0) as usize;
            for i in 1..=steps {
                let a = start + sweep * (i as f64 / steps as f64);
                run.push(world(Vec3::new(center.x + radius * a.det_cos(), 0.0, center.y + radius * a.det_sin())));
            }
            *budget = budget.saturating_sub(steps);
        } else {
            run.push(world(to));
            *budget = budget.saturating_sub(1);
        }
        // Feed moves that change height (plunges, ramps, helixes) are also listed on their own.
        if plunging {
            let mut piece = vec![world(from)];
            piece.extend(kinds[1].last().into_iter().flat_map(|run| run.iter().skip(first_new).copied()));
            if last_plunge {
                if let Some(run) = kinds[2].last_mut() {
                    run.extend(piece.into_iter().skip(1));
                }
            } else {
                kinds[2].push(piece);
            }
        }
        last_plunge = plunging;
        last_kind = Some(kind);
        at = Some(to);
    }
    kinds
}

/// Approximation: this models the standard post (three decimals, millimeters, arcs on); other posts round, convert or
/// split differently.
/// The axis words the post wrote last, in thousandths of a millimeter: the built-in posts write an axis only when
/// its value changed and write nothing for a move that changes none, so this decides which moves are program lines.
#[derive(Clone, Copy, Debug, Default)]
struct WrittenAxes {
    x: Option<i64>,
    y: Option<i64>,
    z: Option<i64>,
}

impl WrittenAxes {
    /// The post writes the given axes of `to`: whether that makes a line (some value differs from the last one written).
    fn write(&mut self, to: Vec3, xy: bool, z: bool) -> bool {
        let word = |v: f64| (v * 1000.0).round() as i64;
        let mut line = false;
        let mut put = |slot: &mut Option<i64>, v: f64| {
            let w = Some(word(v));
            if *slot != w {
                *slot = w;
                line = true;
            }
        };
        if xy {
            put(&mut self.x, to.x);
            put(&mut self.y, to.y);
        }
        if z {
            put(&mut self.z, to.z);
        }
        line
    }
}

/// The toolpath in order as points `[x, y, z, feed]` in model coordinates for the simulation: `feed` is 0 for a
/// rapid move. Arcs are short chords; at most `budget` points.
///
/// Known approximations of the line marks (not fixed yet): drilling cycles are one line per hole with the
/// standard post, the marks count the expanded moves; a post with other rounding, inch output or
/// `arcs: false` writes other lines than counted here (arcs would be many lines); the feed class uses the
/// model's Z, not the work coordinate's. The shown "Line n: X Y Z" is in model coordinates, not the
/// written work coordinates.
///
/// The second list holds the indices of the points that
/// end a program line, as the built-in posts write them: a straight cut is one line, an arc one line (its chords are
/// not marked), a rapid up to two (they never go diagonally: up first when rising, else across first; a move that
/// changes no written value is no line). A point can be marked twice (the first move of an operation, written as
/// two lines). The third is the number of lines in the whole path, also past the budget. Every operation starts
/// with no axis value written (the posts forget them when an operation begins).
fn sim_path(frame: &WorkFrame, path: &solidcraft_machining::Toolpath, budget: usize) -> (Vec<[f64; 4]>, Vec<usize>, usize) {
    use solidcraft_machining::Move;
    let world = |p: Vec3, feed: f64| {
        let w = frame.o + frame.x * p.x + frame.y * p.y + frame.z * p.z;
        [w.x, w.y, w.z, feed]
    };
    let mut written = WrittenAxes::default();
    let mut out: Vec<[f64; 4]> = Vec::new();
    let mut marks: Vec<usize> = Vec::new();
    let mut lines = 0usize;
    let mut at: Option<Vec3> = None;
    for mv in &path.moves {
        let Some(to) = mv.target() else { continue };
        let drawing = out.len() < budget;
        let feed = match mv {
            Move::Rapid { .. } => 0.0,
            Move::Feed { feed, .. } | Move::Arc { feed, .. } | Move::ArcXz { feed, .. } => feed.max(1.0),
            Move::Thread { lead, .. } => lead.max(0.001),
            _ => 1.0,
        };
        // Marks the last point of `out` as the end of a line, when the post writes one.
        let mut line = |wrote: bool, out: &Vec<[f64; 4]>, marks: &mut Vec<usize>| {
            if wrote {
                lines += 1;
                if drawing {
                    marks.push(out.len().saturating_sub(1));
                }
            }
        };
        let Some(from) = at else {
            if drawing {
                out.push(world(to, 0.0));
            }
            let (first, second) = (written.write(to, true, false), written.write(to, false, true));
            line(first, &out, &mut marks);
            line(second, &out, &mut marks);
            at = Some(to);
            continue;
        };
        match *mv {
            Move::Rapid { .. } => {
                let rising = to.z > from.z;
                let across = Vec3::new(from.x, from.y, to.z);
                let level = Vec3::new(to.x, to.y, from.z);
                let (mid, first_xy) = if rising { (across, false) } else { (level, true) };
                let wrote_first = written.write(to, first_xy, !first_xy);
                if drawing && wrote_first {
                    out.push(world(mid, 0.0));
                }
                line(wrote_first, &out, &mut marks);
                let wrote_second = written.write(to, !first_xy, first_xy);
                if drawing {
                    out.push(world(to, 0.0));
                }
                line(wrote_second, &out, &mut marks);
            }
            Move::Arc { center, ccw, .. } => {
                // An arc that ends where it starts in X and Y is written as a line.
                let word = |v: f64| (v * 1000.0).round() as i64;
                let moved = written.write(to, true, true);
                let wrote = moved || word(to.x) != word(from.x) || word(to.y) != word(from.y);
                if drawing {
                    let sweep = solidcraft_machining::arc_sweep(from, to, center, ccw);
                    let radius = (from.x - center.x).det_hypot(from.y - center.y);
                    let start = (from.y - center.y).det_atan2(from.x - center.x);
                    let steps = ((sweep.abs() / 4f64.to_radians()).ceil().max((sweep.abs() * radius / 1.0).ceil())).clamp(1.0, 360.0) as usize;
                    for i in 1..=steps {
                        let t = i as f64 / steps as f64;
                        let a = start + sweep * t;
                        out.push(world(
                            Vec3::new(center.x + radius * a.det_cos(), center.y + radius * a.det_sin(), from.z + (to.z - from.z) * t),
                            feed,
                        ));
                    }
                }
                line(wrote, &out, &mut marks);
            }
            Move::ArcXz { center, ccw, .. } => {
                // A turning arc: one program line, drawn as points in the (X, Z) plane.
                let wrote = written.write(to, true, true);
                if drawing {
                    let sweep = solidcraft_machining::arc_sweep_xz(from, to, center, ccw);
                    let radius = (from.x - center.x).det_hypot(from.z - center.y);
                    let start = (from.z - center.y).det_atan2(from.x - center.x);
                    let steps = ((sweep.abs() / 4f64.to_radians()).ceil().max((sweep.abs() * radius / 1.0).ceil())).clamp(1.0, 360.0) as usize;
                    for i in 1..=steps {
                        let a = start + sweep * (i as f64 / steps as f64);
                        out.push(world(Vec3::new(center.x + radius * a.det_cos(), 0.0, center.y + radius * a.det_sin()), feed));
                    }
                }
                line(wrote, &out, &mut marks);
            }
            _ => {
                let wrote = written.write(to, true, true);
                if drawing {
                    out.push(world(to, feed));
                }
                line(wrote, &out, &mut marks);
            }
        }
        at = Some(to);
    }
    (out, marks, lines)
}

fn toolpaths_cmd(s: &mut Session, p: &Value) -> Result<Value> {
    let cmd = "machining.toolpaths";
    let setup_name = str_(p, "setup").map(str::trim).filter(|n| !n.is_empty()).ok_or_else(|| bad(cmd, "`setup` is required"))?.to_string();
    let setup = live_setup(s, &setup_name).map_err(|e| bad(cmd, e))?;
    let frame = work_frame(&setup).map_err(|e| bad(cmd, e))?;
    let mut budget = MAX_SHOWN_POINTS;
    let mut operations = Vec::new();
    let mut done = Done::default();
    let last_rough = setup.operations.iter().rposition(|op| matches!(op, CamOperation::Rough { .. })).unwrap_or(0);
    let want_sim = bool_(p, "sim").unwrap_or(false);
    let mut sim_paths: Vec<(usize, solidcraft_machining::Toolpath, WorkFrame, Option<solidcraft_machining::Orientation>)> = Vec::new();
    for (i, op) in setup.operations.iter().enumerate() {
        // The progress window's text; a Cancel there stops the planning between operations, and inside a roughing.
        solidcraft_doc::progress::phase(op.name(), i, setup.operations.len());
        if solidcraft_doc::progress::cancelled() {
            return Err(bad(cmd, "cancelled"));
        }
        let planned = solidcraft_machining::progress::watching(
            |step, steps| {
                solidcraft_doc::progress::stage(step, steps);
                !solidcraft_doc::progress::cancelled()
            },
            || build_path(s, &setup, op, &done),
        );
        match planned {
            Ok(built) => {
                if i < last_rough {
                    built.keep(s, op, &mut done);
                }
                let mut built = built;
                let note = thin_rough(s, &setup, op, &mut built);
                let Built { path, cycles, warnings, rough, turn_minutes, turn, orientation, shown: plane, mill_turn, .. } = built;
                let driven = mill_turn.is_some();
                // A driven tool's path is in radius and angle: the view shows the path in the setup.
                let path = plane.unwrap_or(path);
                // A tilted operation is shown in its own plane.
                let frame = match &orientation {
                    Some(o) => super::machining_tilt::tilted_frame(&frame, o),
                    None => WorkFrame { o: frame.o, x: frame.x, y: frame.y, z: frame.z },
                };
                let stats = path.stats();
                // The whole time of the operation: feeds and dwells, and the rapids at the machine's rate.
                let rapid_rate = super::machining_rough::machine(&setup).2.unwrap_or(5000.0);
                let total_minutes = turn_minutes.unwrap_or(stats.cut_minutes + stats.rapid_length / rapid_rate.max(1.0));
                let [rapid, feed, plunge] = shown_path(&frame, &path, &mut budget);
                // The openings of drilled holes, in model coordinates, for the view's markers.
                let holes: Vec<[f64; 3]> = cycles
                    .iter()
                    .map(|c| {
                        let w = frame.o + frame.x * c.x + frame.y * c.y + frame.z * c.top;
                        [w.x, w.y, w.z]
                    })
                    .collect();
                let mut shown = json!({
                    "name": op.name(), "tool": op.tool(), "rapid": rapid, "feed": feed, "plunge": plunge,
                    "cut_length": stats.cut_length, "rapid_length": stats.rapid_length, "total_minutes": total_minutes, "holes": holes, "warnings": warnings, "rough": rough,
                });
                if let Some(turn) = turn {
                    shown["turn"] = turn;
                }
                if let Some(o) = &orientation {
                    // A lathe setup's material is the body of revolution of `machining.turn.simulate`: milling off the axis is not in it.
                    let lathe = setup.operations.iter().any(CamOperation::is_turning);
                    shown["tilt"] = json!({
                        "angles": o.axes.iter().map(|a| json!({"axis": a.name, "degrees": a.degrees})).collect::<Vec<_>>(),
                        "tool_axis": o.tool_axis, "pivot": o.pivot,
                        "simulated": !lathe,
                        "note": if lathe {
                            "tilted plane: shown in the view, the material removal of this operation is not simulated in a setup that turns"
                        } else {
                            "tilted plane: the material removal is simulated with the tool axis `tool_axis` (setup coordinates); the view and the path are in model coordinates"
                        },
                    });
                }
                if let Some(info) = mill_turn {
                    shown["mill_turn"] = info;
                }
                if let Some(note) = note {
                    shown["thinning"] = json!(note);
                }
                if want_sim && !driven {
                    sim_paths.push((operations.len(), path, frame, orientation));
                }
                operations.push(shown);
            }
            Err(error) => operations.push(json!({"name": op.name(), "tool": op.tool(), "error": error, "rapid": [], "feed": [], "plunge": []})),
        }
    }
    // The simulation follows the program as posted: each operation rises to the next one's clearance first.
    let heights: Vec<Option<f64>> = sim_paths
        .iter()
        .map(|(at, path, _, _)| if setup.operations.get(*at).is_some_and(CamOperation::is_turning) { None } else { path.start_height() })
        .collect();
    let planes: Vec<Option<solidcraft_machining::Orientation>> = sim_paths.iter().map(|(_, _, _, o)| o.clone()).collect();
    for (k, (at, path, op_frame, _)) in sim_paths.iter_mut().enumerate() {
        let turning = setup.operations.get(*at).is_some_and(CamOperation::is_turning);
        // The rise to the next operation's clearance is along this operation's own axis: only when the next one works in the same plane.
        let same_plane = planes.get(k) == planes.get(k + 1);
        if let (Some(Some(height)), false, true) = (heights.get(k + 1), turning, same_plane) {
            path.rise_to(*height);
        }
        let (points, marks, lines) = sim_path(op_frame, path, MAX_SHOWN_POINTS);
        if let Some(shown) = operations.get_mut(*at) {
            // The points stop at the budget while the lines go on counting: more lines than marks says the path is cut short.
            shown["sim_truncated"] = json!(lines > marks.len());
            shown["sim"] = json!(points);
            shown["marks"] = json!(marks);
            shown["lines"] = json!(lines);
        }
    }
    let mut reply = json!({"setup": setup.name, "operations": operations});
    if want_sim {
        // What the material simulation needs to run in the setup's own axes: the work frame (model coordinates of the
        // zero and the three axes) and the stock box in work coordinates.
        reply["frame"] = json!({"o": [frame.o.x, frame.o.y, frame.o.z], "x": [frame.x.x, frame.x.y, frame.x.z], "y": [frame.y.x, frame.y.y, frame.y.z], "z": [frame.z.x, frame.z.y, frame.z.z]});
        if let Some((min, max)) = stock_local(&setup, &frame) {
            reply["stock"] = json!({"min": min, "max": max});
        }
    } else {
        // Kept with the design, which saves them as a cache (`toolpath_cache`): a script or the CLI that plans
        // and saves gives a file that opens without planning, as the window does.
        s.store_toolpaths(&setup_name, &reply);
    }
    Ok(reply)
}

fn list_cmd(s: &mut Session, _p: &Value) -> Result<Value> {
    Ok(json!({
        "tools": s.doc.machining.tools,
        "setups": s.doc.machining.setups.iter().map(|x| setup_json(s, x)).collect::<Vec<_>>(),
        "posts": s.doc.machining.posts.iter().map(|p| p.name.clone()).collect::<Vec<_>>(),
        "builtin_posts": Post::BUILTIN,
        "js_posts": super::machining_posts::names(),
    }))
}

fn setup_json(s: &Session, setup: &CamSetup) -> Value {
    json!({
        "name": setup.name,
        "work_offset": setup.work_offset,
        "tool_axis": setup.tool_axis,
        "x_axis": setup.x_axis,
        "work_origin": setup.work_origin,
        "stock": setup.stock,
        "stock_spec": setup.stock_spec,
        "workholding": setup.workholding,
        "wcs": setup.wcs,
        "orientation": {
            "mode": setup.wcs_orientation, "picks": setup.wcs_picks,
            "flip_x": setup.flip_x, "flip_y": setup.flip_y, "flip_z": setup.flip_z,
            "axes": {"x": setup.wcs.x_axis, "y": setup.wcs.y_axis, "z": setup.wcs.z_axis()},
        },
        "default_orientation": setup.default_orientation,
        "machine": setup.machine,
        "machine_data": setup.machine_data,
        "machine_source": setup.machine_source,
        "material_source": setup.material_source,
        "library": super::machining_machines::library_state(setup),
        "post": setup.post,
        "post_opts": setup.post_opts,
        "material": setup.material,
        "hardness": setup.hardness,
        "workpiece": workpiece_json(s, setup),
        "model_bodies": setup.model_bodies,
        "operations": setup.operations.iter().map(|op| match op {
            CamOperation::Contour { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "contour", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::Pocket { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "pocket", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::Adaptive { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "adaptive", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::Rough { name, tool, geometry, params, cut, coolant } => json!({
                "type": "rough", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "coolant": coolant,
            }),
            CamOperation::Face { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "face", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::Drill { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "drill", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::Chamfer { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "chamfer", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::Thread { name, tool, geometry, params, cut, spindle_rpm, coolant } => json!({
                "type": "thread", "name": name, "tool": tool, "geometry": geometry,
                "params": params, "cut": cut, "spindle_rpm": spindle_rpm, "coolant": coolant,
            }),
            CamOperation::TurnFace { name, tool, params, coolant } => json!({
                "type": "turn_face", "name": name, "tool": tool, "params": params, "coolant": coolant,
            }),
            CamOperation::TurnRough { name, tool, params, coolant } => json!({
                "type": "turn_rough", "name": name, "tool": tool, "params": params, "coolant": coolant,
            }),
            CamOperation::TurnFinish { name, tool, params, coolant } => json!({
                "type": "turn_finish", "name": name, "tool": tool, "params": params, "coolant": coolant,
            }),
            CamOperation::TurnGroove { name, tool, params, coolant } => json!({
                "type": "turn_groove", "name": name, "tool": tool, "params": params, "coolant": coolant,
            }),
            CamOperation::TurnPart { name, tool, params, coolant } => json!({
                "type": "turn_part", "name": name, "tool": tool, "params": params, "coolant": coolant,
            }),
            CamOperation::TurnDrill { name, tool, params, coolant } => json!({
                "type": "turn_drill", "name": name, "tool": tool, "params": params, "coolant": coolant,
            }),
            CamOperation::TurnThread { name, tool, params, coolant } => json!({
                "type": "turn_thread", "name": name, "tool": tool, "params": params, "coolant": coolant,
            }),
            CamOperation::TurnDriven { name, tool, params, coolant } => json!({
                "type": "turn_driven", "name": name, "tool": tool, "params": params, "coolant": coolant,
            }),
            CamOperation::Measure { name, tool, params } => json!({
                "type": "measure", "name": name, "tool": tool, "params": params,
            }),
        }).collect::<Vec<_>>(),
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use serde_json::json;

    fn run(s: &mut Session, id: &str, p: Value) -> Value {
        match s.execute(id, &p) {
            Ok(v) => v,
            Err(e) => panic!("{id} {p}: {e}"),
        }
    }

    #[test]
    fn contour_and_pocket_post_to_verified_gcode() {
        let mut s = Session::default();
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        run(
            &mut s,
            "machining.op.contour",
            json!({
                "setup": "Top", "name": "Outside", "tool": 1,
                "outer": [[0,0],[40,0],[40,30],[0,30]],
                "side": "outside", "bottom": -6, "stepdown": 3,
            }),
        );
        run(
            &mut s,
            "machining.op.pocket",
            json!({
                "setup": "Top", "name": "Pocket", "tool": 1,
                "outer": [[5,5],[35,5],[35,25],[5,25]],
                "stepover": 2.5, "bottom": -3, "stepdown": 3,
            }),
        );
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let gcode = posted["code"].as_str().unwrap();
        assert!(gcode.contains("G21"));
        assert!(gcode.contains("G54"));
        assert!(gcode.contains("M30"));
        assert!(posted["readback"]["within"].as_bool().unwrap());
        assert_eq!(posted["operations"], 2);

        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.machining.tools.len(), 1);
        assert_eq!(cold.doc.machining.setups[0].operations.len(), 2);
        assert!(cold.doc.format_pending.iter().any(|n| n == "machining-milling"));
        let again = run(&mut Session::new(cold.doc.as_ref().clone()), "machining.post", json!({"setup": "Top"}));
        assert!(again["readback"]["within"].as_bool().unwrap());
    }

    /// The marks of the simulation are the program lines: the count of motion lines (G0..G3) the linuxcnc post writes
    /// for each operation equals the operation's marks, arcs counting once.
    #[test]
    fn simulation_marks_match_the_posted_motion_lines() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 12, "flutes": 3, "cutting_speed": 120, "feed_per_tooth": 0.05}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_origin": [0, 0, 10], "stock": {"min": [-3, -3, 0], "max": [43, 33, 11]}}));
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0, 0], [40, 0], [40, 30], [0, 30]], "side": "outside", "bottom": -6, "stepdown": 3}),
        );
        run(
            &mut s,
            "machining.op.pocket",
            json!({"setup": "Top", "name": "Pocket", "tool": 1, "outer": [[5, 5], [35, 5], [35, 25], [5, 25]], "stepover": 2.5, "bottom": -3, "stepdown": 3}),
        );
        run(
            &mut s,
            "machining.op.rough",
            json!({"setup": "Top", "name": "Rough", "tool": 1, "stepdown": 5, "top_from": "stock_top", "retract_from": "stock_top", "clearance_from": "stock_top", "bottom_from": "model_bottom", "bottom": 0}),
        );
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top", "sim": true}));
        let posted = run(&mut s, "machining.post", json!({"setup": "Top", "post": "linuxcnc"}));
        let code = posted["code"].as_str().unwrap();
        // Motion lines of each operation: the lines with an axis word, after its `(name: T…)` comment.
        let is_motion = |line: &str| {
            let rest =
                line.strip_prefix('G').and_then(|r| r.split_once(' ')).filter(|(g, _)| matches!(*g, "0" | "1" | "2" | "3")).map_or(line, |(_, r)| r);
            rest.starts_with(['X', 'Y', 'Z'])
        };
        let mut written: Vec<(String, usize)> = Vec::new();
        for line in code.lines() {
            if let Some(name) = line.strip_prefix('(').and_then(|l| l.split_once(": T")).map(|(n, _)| n) {
                written.push((name.to_string(), 0));
            } else if is_motion(line)
                && let Some(last) = written.last_mut()
            {
                last.1 += 1;
            }
        }
        let shown = shown["operations"].as_array().unwrap();
        assert_eq!(written.len(), 3, "{code}");
        for (op, (name, count)) in shown.iter().zip(&written) {
            assert_eq!(op["name"].as_str().unwrap(), name);
            let marks = op["marks"].as_array().unwrap();
            assert!(marks.len() > 20, "{name}");
            assert_eq!(marks.len(), *count, "{name}: marks against the motion lines of the program");
            assert_eq!(op["lines"].as_u64().unwrap() as usize, *count, "{name}");
            let sim = op["sim"].as_array().unwrap();
            assert!(marks.iter().all(|m| m.as_u64().unwrap() < sim.len() as u64));
            assert_eq!(op["sim_truncated"], false);
        }
    }

    /// With `sim` the reply says where the work zero and axes are in the model and gives the stock in work coordinates:
    /// the zero sits at z = 10, so the stock (model z 0..11) is z -10..1 there.
    #[test]
    fn simulation_reply_has_the_work_frame_and_the_local_stock() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 12, "flutes": 3, "cutting_speed": 120, "feed_per_tooth": 0.05}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_origin": [0, 0, 10], "stock": {"min": [-3, -3, 0], "max": [43, 33, 11]}}));
        run(
            &mut s,
            "machining.op.rough",
            json!({"setup": "Top", "name": "Rough", "tool": 1, "stepdown": 5, "top_from": "stock_top", "retract_from": "stock_top", "clearance_from": "stock_top", "bottom_from": "model_bottom", "bottom": 0}),
        );
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top", "sim": true}));
        let near = |v: &Value, want: [f64; 3]| (0..3).all(|i| (v[i].as_f64().unwrap() - want[i]).abs() < 1e-9);
        assert!(near(&shown["frame"]["o"], [0.0, 0.0, 10.0]) && near(&shown["frame"]["x"], [1.0, 0.0, 0.0]));
        assert!(near(&shown["frame"]["y"], [0.0, 1.0, 0.0]) && near(&shown["frame"]["z"], [0.0, 0.0, 1.0]));
        assert!(near(&shown["stock"]["min"], [-3.0, -3.0, -10.0]) && near(&shown["stock"]["max"], [43.0, 33.0, 1.0]));
        let plain = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        assert!(plain.get("frame").is_none() && plain.get("stock").is_none());
    }

    #[test]
    fn face_op_defaults_to_the_stock_top_faced_down_to_the_model_top() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "kind": "face_mill", "diameter": 20, "flute_length": 10, "spindle_rpm": 3000, "feed": 800, "plunge_feed": 200, "stepdown": 2}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_origin": [0, 0, 10], "stock": {"min": [-1, -1, 0], "max": [41, 31, 11]}}));
        run(&mut s, "machining.op.face", json!({"setup": "Top", "name": "Face", "tool": 1}));
        let listed = run(&mut s, "machining.list", json!({}));
        let op = &listed["setups"][0]["operations"][0];
        assert_eq!(op["type"], "face");
        assert_eq!(op["geometry"]["type"], "stock_top");
        // The stock's top (1 mm above the work zero) down to the model's top (the work zero):
        // one pass, a stepover of 75% and an overrun of 50% of the 20 mm tool.
        assert_eq!(op["cut"]["top"], "1 mm");
        assert_eq!(op["cut"]["bottom"], "0 mm");
        assert_eq!(op["cut"]["stepdown"], "1 mm");
        assert_eq!(op["params"]["stepover"], "15 mm");
        assert_eq!(op["params"]["overrun"], "10 mm");
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        let face = &shown["operations"][0];
        assert!(face["error"].is_null(), "{face}");
        let feed = face["feed"].as_array().unwrap();
        let (mut lowest, mut leftmost, mut rightmost) = (f64::INFINITY, f64::INFINITY, f64::NEG_INFINITY);
        for p in feed.iter().flat_map(|run| run.as_array().unwrap()) {
            lowest = lowest.min(p[2].as_f64().unwrap());
            leftmost = leftmost.min(p[0].as_f64().unwrap());
            rightmost = rightmost.max(p[0].as_f64().unwrap());
        }
        // Model coordinates: the floor is the model's top (Z 10); the passes run 10 mm beyond the stock.
        assert!((lowest - 10.0).abs() < 1e-9 && (leftmost + 11.0).abs() < 1e-6 && (rightmost - 51.0).abs() < 1e-6, "{lowest} {leftmost} {rightmost}");
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        assert!(posted["readback"]["within"].as_bool().unwrap());
        // Spiral, one way and picked heights; the saved design opens again with the operation.
        run(
            &mut s,
            "machining.op.face",
            json!({"setup": "Top", "name": "Spiral", "tool": 1, "strategy": "spiral", "stock_to_leave": 0.2, "bottom": -2, "finish_stepdown": 0.5, "stepdown": 1}),
        );
        run(
            &mut s,
            "machining.op.face",
            json!({"setup": "Top", "name": "OneWay", "tool": 1, "strategy": "one_way", "angle": "90 deg", "climb": false}),
        );
        assert!(run(&mut s, "machining.post", json!({"setup": "Top"}))["readback"]["within"].as_bool().unwrap());
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.machining.setups[0].operations.len(), 3);
        assert!(cold.doc.format_pending.iter().any(|n| n == "machining-face"));
        assert!(s.execute("machining.op.face", &json!({"setup": "Top", "name": "Bad", "tool": 1, "strategy": "wavy"})).is_err());
        assert!(s.execute("machining.op.face", &json!({"setup": "Top", "name": "Bad", "tool": 1, "stepover": 25})).is_err());
    }

    /// A setup with one contour, for the tests of posts.
    fn contour_setup() -> Session {
        let mut s = Session::default();
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "side": "outside", "bottom": -6, "stepdown": 3}),
        );
        s
    }

    #[test]
    fn javascript_posts_write_verified_code() {
        let mut s = contour_setup();
        let default = run(&mut s, "machining.post", json!({"setup": "Top"}));
        assert_eq!(default["post"], "LinuxCNC");
        assert_eq!(default["extension"], "ngc");
        let text = default["code"].as_str().unwrap();
        assert!(text.contains("T1 M6") && text.contains("G43 H1") && text.contains("G54") && text.contains("S8000 M3"), "{text}");
        assert!(default["readback"]["within"].as_bool().unwrap());
        let ngc = run(&mut s, "machining.post", json!({"setup": "Top", "post": "linuxcnc"}));
        assert_eq!(ngc["code"], default["code"]);
        let grbl = run(&mut s, "machining.post", json!({"setup": "Top", "post": "grbl"}));
        let text = grbl["code"].as_str().unwrap();
        assert!(text.contains("M0") && !text.contains("M6") && !text.contains("G43"), "{text}");
        assert!(grbl["readback"]["within"].as_bool().unwrap());
        assert!(grbl["readback"]["max_deviation"].as_f64().unwrap() <= grbl["readback"]["allowed"].as_f64().unwrap());
        let haas = run(&mut s, "machining.post", json!({"setup": "Top", "post": "haas"}));
        let text = haas["code"].as_str().unwrap();
        assert!(text.starts_with('%') && text.contains("T1 M6") && text.contains("G43 H1") && text.contains("G54"), "{text}");
        assert!(haas["readback"]["within"].as_bool().unwrap(), "{}", haas["readback"]);
        // The declarative posts still work next to them.
        {
            let name = "rs274";
            let old = run(&mut s, "machining.post", json!({"setup": "Top", "post": name}));
            assert!(old["readback"]["within"].as_bool().unwrap(), "{name}");
        }
        // Options of the post.
        let tuned = run(&mut s, "machining.post", json!({"setup": "Top", "properties": {"toolLengthComp": false}}));
        assert!(!tuned["code"].as_str().unwrap().contains("G43"));
        assert!(s.execute("machining.post", &json!({"setup": "Top", "properties": {"nope": 1}})).is_err());
        assert!(s.execute("machining.post", &json!({"setup": "Top", "post": "rs274", "properties": {"a": 1}})).is_err());
        assert!(s.execute("machining.post", &json!({"setup": "Top", "post": "nonesuch"})).is_err());
        let listed = run(&mut s, "machining.list", json!({}));
        assert_eq!(
            listed["js_posts"],
            json!(["grbl", "haas", "haas-classic", "haas-lathe", "linuxcnc", "mach3", "sinumerik-840d", "sinumerik-iso-turn"])
        );
    }

    #[test]
    fn a_custom_script_posts_and_a_hostile_one_is_refused() {
        let mut s = contour_setup();
        let mine = "const post = { name: 'Mine', extension: 'txt', units: 'mm', comment: null, properties: {} };\n\
                    function onProgramStart(p) { block('G21', 'G90', 'G17'); }\n\
                    function onRapid(m) { block('G0', 'X' + fmt(m.x), 'Y' + fmt(m.y), 'Z' + fmt(m.z)); }\n\
                    function onLinear(m) { block('G1', 'X' + fmt(m.x), 'Y' + fmt(m.y), 'Z' + fmt(m.z), 'F' + fmt(m.feed)); }\n\
                    function onArc(m) { block(m.ccw ? 'G3' : 'G2', 'X' + fmt(m.x), 'Y' + fmt(m.y), 'I' + fmt(m.i), 'J' + fmt(m.j), 'F' + fmt(m.feed)); }\n\
                    function onProgramEnd() { block('M30'); }";
        let posted = run(&mut s, "machining.post", json!({"setup": "Top", "source": mine}));
        assert_eq!((posted["post"].as_str(), posted["extension"].as_str()), (Some("Mine"), Some("txt")));
        assert!(posted["code"].as_str().unwrap().starts_with("G21 G90 G17\n"));
        assert!(posted["readback"]["within"].as_bool().unwrap());
        // An endless loop is an error and returns quickly, never a hang.
        let started = std::time::Instant::now();
        for body in ["while (true) {}", "function f() { return f() + 1; } f();", "for (;;) { write('x'); }"] {
            let hostile = format!("{mine}\nfunction onOperationStart() {{ {body} }}");
            let err = s.execute("machining.post", &json!({"setup": "Top", "source": hostile})).unwrap_err().to_string();
            assert!(err.contains("machining.post"), "{err}");
        }
        assert!(started.elapsed() < std::time::Duration::from_secs(60), "took {:?}", started.elapsed());
        // Scripts that are not posts, and code the readback cannot accept.
        assert!(s.execute("machining.post", &json!({"setup": "Top", "source": "const post = {"})).is_err());
        assert!(s.execute("machining.post", &json!({"setup": "Top", "source": "1"})).is_err());
        let wrong = mine.replace("fmt(m.x)", "fmt(m.x + 1)");
        assert!(s.execute("machining.post", &json!({"setup": "Top", "source": wrong})).is_err());
    }

    #[test]
    fn adaptive_clears_and_posts_to_verified_gcode() {
        let mut s = Session::default();
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        run(
            &mut s,
            "machining.op.adaptive",
            json!({
                "setup": "Top", "name": "Clear", "tool": 1,
                "outer": [[0,0],[40,0],[40,30],[0,30]],
                "holes": [[[15,10],[25,10],[25,20],[15,20]]],
                "stepover": 2.0, "bottom": -4, "stepdown": 4,
            }),
        );
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let gcode = posted["code"].as_str().unwrap();
        assert!(gcode.contains("G54"));
        assert!(gcode.contains("M30"));
        assert!(posted["readback"]["within"].as_bool().unwrap(), "read back: {}", posted["readback"]);

        // The island survives a save, a reload and a fresh post.
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.machining.setups[0].operations.len(), 1);
        assert!(matches!(cold.doc.machining.setups[0].operations[0], CamOperation::Adaptive { .. }));
        let again = run(&mut Session::new(cold.doc.as_ref().clone()), "machining.post", json!({"setup": "Top"}));
        assert!(again["readback"]["within"].as_bool().unwrap());
    }

    #[test]
    fn adaptive_and_pocket_clear_outside_the_boss_and_link_without_retracting() {
        let mut s = Session::default();
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 2}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -4], "max": [60, 50, 0]}}));
        // No stock, no outside roughing: the error says so.
        run(&mut s, "machining.setup", json!({"name": "Bare", "work_offset": 1}));
        let boss = json!([[10, 10], [50, 10], [50, 40], [10, 40]]);
        let refused = s.execute(
            "machining.op.adaptive",
            &json!({"setup": "Bare", "name": "Rough", "tool": 1, "outer": boss, "region": "outside", "bottom": -4}),
        );
        assert!(refused.is_err());
        let bad = s.execute(
            "machining.op.adaptive",
            &json!({"setup": "Top", "name": "Rough", "tool": 1, "outer": boss, "region": "sideways", "bottom": -4}),
        );
        assert!(bad.is_err());
        run(
            &mut s,
            "machining.op.adaptive",
            json!({"setup": "Top", "name": "Rough", "tool": 1, "outer": boss, "region": "outside", "stepover": 2.0, "bottom": -4,
                   "stay_down": true, "lift_height": "1 mm"}),
        );
        run(
            &mut s,
            "machining.op.pocket",
            json!({"setup": "Top", "name": "Around", "tool": 1, "outer": boss, "region": "outside", "stepover": 2.5, "bottom": -2}),
        );
        let ops = &s.doc.machining.setups[0].operations;
        let CamOperation::Adaptive { params, cut, .. } = &ops[0] else { panic!("not adaptive") };
        assert_eq!(params.region, CamClearRegion::Outside);
        assert!(cut.stay_down && cut.lift_height.as_ref().is_some_and(|e| e.as_str() == "1 mm"));
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        assert!(posted["readback"]["within"].as_bool().unwrap(), "read back: {}", posted["readback"]);
        // The boss survives: no cutting move below the top comes nearer than the tool radius.
        let paths = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        for op in paths["operations"].as_array().unwrap() {
            assert!(op["error"].is_null(), "{op}");
            for run in op["feed"].as_array().unwrap() {
                for p in run.as_array().unwrap() {
                    let (x, y) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap());
                    let (dx, dy) = ((10.0 - x).max(0.0).max(x - 50.0), (10.0 - y).max(0.0).max(y - 40.0));
                    assert!(dx.det_hypot(dy) >= 3.0 - 0.02, "gouge at {p}");
                }
            }
        }
        // Old designs: a pocket, an adaptive and a cut without the new fields load as before.
        let old_adaptive: CamAdaptiveParams = serde_json::from_value(json!({"stepover": "2 mm"})).unwrap();
        assert_eq!(old_adaptive.region, CamClearRegion::Pocket);
        let old_cut: CamCut = serde_json::from_value(json!({"bottom": "-4 mm", "stepdown": "2 mm"})).unwrap();
        assert!(!old_cut.stay_down && old_cut.lift_height.is_none() && !old_cut.lift_at_feed);
        let saved = serde_json::to_value(&old_cut).unwrap();
        assert!(saved.get("stay_down").is_none() && saved.get("lift_height").is_none(), "defaults are not written: {saved}");
        let old_drill: CamDrillParams = serde_json::from_value(json!({"depth": {"mode": "bottom"}})).unwrap();
        assert_eq!(old_drill.output, CamDrillOutput::Cycle);
    }

    #[test]
    fn a_limit_cuts_the_paths_off_and_the_feed_follows_hmax() {
        let mut s = Session::default();
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "flutes": 4, "spindle_rpm": 3000, "feed": 1000, "plunge_feed": 200, "stepdown": 2, "hmax": 0.04}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -4], "max": [60, 40, 0]}}));
        let big = json!([[0, 0], [60, 0], [60, 40], [0, 40]]);
        let (lo, hi) = (|v: &Value| v[0].as_f64().unwrap(), |v: &Value| v[1].as_f64().unwrap());
        let extent = |paths: &Value| {
            let mut e = (f64::MAX, f64::MIN, f64::MAX, f64::MIN);
            for op in paths["operations"].as_array().unwrap() {
                assert!(op["error"].is_null(), "{op}");
                for run in op["feed"].as_array().unwrap() {
                    for p in run.as_array().unwrap() {
                        e = (e.0.min(lo(p)), e.1.max(lo(p)), e.2.min(hi(p)), e.3.max(hi(p)));
                    }
                }
            }
            e
        };
        run(&mut s, "machining.op.pocket", json!({"setup": "Top", "name": "Free", "tool": 1, "outer": big, "stepover": 2.5, "bottom": -1}));
        let free = extent(&run(&mut s, "machining.toolpaths", json!({"setup": "Top"})));
        assert!(free.0 < 5.0 && free.1 > 55.0, "without a limit the pocket reaches its walls: {free:?}");
        run(&mut s, "machining.op.remove", json!({"setup": "Top", "name": "Free"}));
        // The tool centre stays inside 10..50 x 5..35 (the picked area, tool position "center").
        run(
            &mut s,
            "machining.op.pocket",
            json!({"setup": "Top", "name": "Limited", "tool": 1, "outer": big, "stepover": 2.5, "bottom": -1,
                   "limit": {"outer": [[10, 5], [50, 5], [50, 35], [10, 35]], "tool": "center"}}),
        );
        let (x0, x1, y0, y1) = extent(&run(&mut s, "machining.toolpaths", json!({"setup": "Top"})));
        assert!(x0 >= 10.0 - 0.02 && x1 <= 50.0 + 0.02 && y0 >= 5.0 - 0.02 && y1 <= 35.0 + 0.02, "{x0} {x1} {y0} {y1}");
        assert!(x1 > 45.0 && y1 > 30.0, "the cut still reaches the limit: {x1} {y1}");
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        assert!(posted["readback"]["within"].as_bool().unwrap(), "read back: {}", posted["readback"]);
        // The limit and the automatic feed are saved with the cut, and an old cut has neither.
        let CamOperation::Pocket { cut, .. } = &s.doc.machining.setups[0].operations[0] else { panic!("not a pocket") };
        assert!(cut.limit.as_ref().is_some_and(|l| l.tool == CamLimitTool::Center) && !cut.auto_feed);
        let saved = serde_json::to_value(cut).unwrap();
        assert_eq!(serde_json::from_value::<CamCut>(saved).unwrap(), *cut);
        let old: CamCut = serde_json::from_value(json!({"bottom": "-4 mm", "stepdown": "2 mm"})).unwrap();
        let written = serde_json::to_value(&old).unwrap();
        assert!(written.get("limit").is_none() && written.get("auto_feed").is_none() && written.get("wall_rz").is_none(), "{written}");
        // A limit that leaves nothing, or a bad position, is refused.
        // Creating an operation plans its path (as for every operation), so the refusal comes then.
        let nowhere = s.execute("machining.op.pocket", &json!({"setup": "Top", "name": "Nowhere", "tool": 1, "outer": big, "bottom": -1, "limit": {"outer": [[100, 100], [110, 100], [110, 110]]}}));
        assert!(nowhere.is_err_and(|e| e.to_string().contains("limit")), "a limit that leaves nothing is refused when the operation is made");
        assert!(s.execute("machining.op.pocket", &json!({"setup": "Top", "name": "Bad", "tool": 1, "outer": big, "bottom": -1, "limit": {"outer": [[0, 0], [1, 0], [1, 1]], "tool": "left"}})).is_err());
        // Automatic feed: a full slot takes hmax as the feed per tooth: 0.04 * 4 flutes * 3000 rpm = 480 mm/min.
        run(&mut s, "machining.setup", json!({"name": "Feed", "work_offset": 2, "stock": {"min": [0, 0, -4], "max": [60, 40, 0]}}));
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Feed", "name": "Wall", "tool": 1, "outer": big, "bottom": -1, "feed": 1000, "auto_feed": true, "rz": 6.3}),
        );
        let CamOperation::Contour { cut, .. } = &s.doc.machining.setups[1].operations[0] else { panic!("not a contour") };
        assert!(cut.auto_feed && cut.wall_rz.as_ref().is_some_and(|e| e.as_str() == "0.0063 mm"), "{cut:?}");
        let posted = run(&mut s, "machining.post", json!({"setup": "Feed"}));
        let code = posted.to_string();
        assert!(code.contains("F480"), "the wall is cut at the feed from hmax: {code}");
    }

    #[test]
    fn setup_stores_model_bodies_and_wcs() {
        let mut s = Session::default();
        run(
            &mut s,
            "machining.setup",
            json!({
                "name": "Bodies",
                "model_bodies": ["Part"],
                "wcs": {"origin": [1.0, 2.0, 3.0], "x_axis": [1.0, 0.0, 0.0], "y_axis": [0.0, 1.0, 0.0]}
            }),
        );
        assert_eq!(s.doc.machining.setups[0].model_bodies, ["Part"]);
        assert_eq!(s.doc.machining.setups[0].work_origin, [1.0, 2.0, 3.0]);
        assert_eq!(s.doc.machining.setups[0].wcs.origin, [1.0, 2.0, 3.0]);
    }

    #[test]
    fn a_tool_keeps_its_presets_in_the_design() {
        let mut s = Session::default();
        let presets = json!([{"name": "C45", "material": "c45", "cutting_speed": 180.0, "feed_per_tooth": 0.06}, {"name": "Alu", "material": "aluminium", "cutting_speed": 500.0}]);
        run(&mut s, "machining.tool.define", json!({"number": 1, "diameter": 10, "flute_length": 22, "presets": presets}));
        let tool = &s.doc.machining.tools[0];
        assert_eq!((tool.presets.len(), tool.preset_for("aluminium", false)), (2, Some(1)));
        assert!(s.execute("machining.tool.define", &json!({"number": 1, "diameter": 10, "flute_length": 22, "presets": [{"name": ""}]})).is_err());
        assert!(s.execute("machining.tool.define", &json!({"number": 1, "diameter": 10, "flute_length": 22, "presets": "C45"})).is_err());
    }

    #[test]
    fn the_workpiece_comes_from_the_setup_or_else_the_design() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0,0,0], "length": 40, "width": 30, "height": 10, "body_name": "Part"}));
        let piece = |r: Value| r["setup"]["workpiece"].clone();
        let w = piece(run(&mut s, "machining.setup", json!({"name": "Top"})));
        assert_eq!((&w["material"], &w["from"], &w["speed_factor"]), (&Value::Null, &json!("design"), &Value::Null), "{w}");
        // A plain "Steel" is named but not guessed at.
        s.doc_mut().materials.insert("Part".into(), "Steel".into());
        let w = piece(run(&mut s, "machining.setup", json!({"name": "Top"})));
        assert_eq!((&w["material"], &w["design_materials"]), (&Value::Null, &json!(["Steel"])), "{w}");
        s.doc_mut().materials.insert("Part".into(), "Aluminum".into());
        let w = piece(run(&mut s, "machining.setup", json!({"name": "Top"})));
        assert_eq!((&w["material"], &w["from"]), (&json!("aluminium"), &json!("design")), "{w}");
        // The setup's own material wins, with its usual hardness or the measured one.
        let w = piece(run(&mut s, "machining.setup", json!({"name": "Top", "material": "1.7225"})));
        assert_eq!(
            (&w["name"], &w["from"], &w["hardness"], &w["speed_factor"]),
            (&json!("42CrMo4"), &json!("setup"), &json!(300.0), &json!(1.0)),
            "{w}"
        );
        let w = piece(run(&mut s, "machining.setup", json!({"name": "Top", "hardness": 260})));
        assert_eq!((&w["speed_factor"], &w["hardness_in_table"]), (&json!(1.12), &json!(true)), "{w}");
        assert_eq!(piece(run(&mut s, "machining.setup", json!({"name": "Top", "hardness": 450})))["hardness_in_table"], json!(false));
        // Another material drops the hardness measured on the old one; null goes back to the design.
        let r = run(&mut s, "machining.setup", json!({"name": "Top", "material": "C45"}));
        assert_eq!((&r["setup"]["hardness"], &r["setup"]["workpiece"]["hardness"]), (&Value::Null, &json!(250.0)), "{r}");
        let saved = serde_json::to_value(&s.doc.machining).unwrap();
        let again: solidcraft_doc::machining::CamSettings = serde_json::from_value(saved).unwrap();
        assert_eq!(again, s.doc.machining);
        assert_eq!(piece(run(&mut s, "machining.setup", json!({"name": "Top", "material": null})))["material"], json!("aluminium"));
        // A whole material is kept as it is: the design needs no library for it.
        let own = json!({"name": "Top", "material": {"id": "ms58", "name": "Ms58", "hardness": 120.0, "kc1": 700.0, "mc": 0.2}});
        let w = piece(run(&mut s, "machining.setup", own));
        assert_eq!((&w["material"], &w["hardness"], &w["speed_factor"]), (&json!("ms58"), &json!(120.0), &Value::Null), "{w}");
        assert_eq!(s.doc.machining.setups[0].material.as_ref().and_then(|m| m.kc1), Some(700.0));
        for bad in [
            json!({"material": "Unobtainium"}),
            json!({"material": 5}),
            json!({"hardness": "hart"}),
            json!({"hardness": 5}),
            json!({"hardness": 1e9}),
        ] {
            assert!(
                s.execute("machining.setup", &{
                    let mut p = bad.clone();
                    p["name"] = json!("Top");
                    p
                })
                .is_err(),
                "{bad}"
            );
        }
    }

    /// A boss on a face leaves a loop in it, as a hole does; a contour around the face must not go into it.
    #[test]
    fn a_contour_around_a_face_stays_out_of_the_bosses_on_it() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 60, "width": 40, "height": 10, "body_name": "Block"}));
        run(&mut s, "solid.cylinder", json!({"base": [40, 20, 10], "radius": 8, "height": 6, "operation": "join"}));
        run(&mut s, "solid.cylinder", json!({"base": [15, 20, 0], "radius": 6, "height": 10, "operation": "cut"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 4}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        let made = run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Edge", "tool": 1, "faces": [{"body": "Block", "at": [55, 35, 10]}], "side": "outside", "top_from": "geometry", "top": 0, "bottom_from": "model_bottom", "bottom": 4, "retract_from": "model_top", "retract": 2, "clearance_from": "model_top", "clearance": 10}),
        );
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        let points: Vec<[f64; 3]> = ["feed", "plunge"]
            .iter()
            .flat_map(|kind| shown["operations"][0][*kind].as_array().unwrap())
            .flat_map(|run| run.as_array().unwrap().clone())
            .map(|p| [p[0].as_f64().unwrap(), p[1].as_f64().unwrap(), p[2].as_f64().unwrap()])
            .collect();
        assert!(points.iter().any(|p| p[2] < 9.0), "the outline is still cut");
        for p in &points {
            assert!(p[2] >= 16.0 || (p[0] - 40.0).det_hypot(p[1] - 20.0) >= 8.0 + 3.0 - 0.05, "the cutter is in the boss at {p:?}");
        }
        assert!(made["warnings"].as_array().unwrap().iter().any(|w| w.as_str().is_some_and(|w| w.contains("stands on a picked face"))), "{made}");
        // The hole is a real opening: it is still profiled.
        assert!(points.iter().any(|p| (p[0] - 15.0).det_hypot(p[1] - 20.0) < 3.5), "the hole's wall is cut");
    }

    #[test]
    fn heights_follow_what_they_are_measured_from() {
        let mut s = Session::default();
        run(&mut s, "parameters.add", json!({"name": "h", "unit": "mm", "expression": "10"}));
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": "h", "body_name": "Block"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 2}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        let op = json!({"setup": "Top", "name": "Edge", "tool": 1, "faces": [{"body": "Block", "at": [20, 15, 10]}], "side": "outside",
            "top_from": "geometry", "top": 0, "bottom_from": "model_bottom", "bottom": 4, "retract_from": "top", "retract": 2,
            "clearance_from": {"body": "Block", "at": [40, 30, 10]}, "clearance": 8});
        run(&mut s, "machining.op.contour", op.clone());
        let heights = |s: &Session| {
            let setup = &s.doc.machining.setups[0];
            let op = &setup.operations[0];
            super::super::machining_heights::resolve(s, setup, op.mill_geometry(), op.mill_cut()).unwrap()
        };
        let before = heights(&s);
        assert!((before.top - before.bottom - 6.0).abs() < 1e-6 && (before.retract - before.top - 2.0).abs() < 1e-6, "{before:?}");
        assert!((before.clearance - before.top - 8.0).abs() < 1e-6, "{before:?}");
        // The part grows: its top face, its corner and what is measured from them go along.
        run(&mut s, "parameters.change", json!({"name": "h", "expression": "15"}));
        let after = heights(&s);
        assert!((after.top - after.bottom - 11.0).abs() < 1e-6 && (after.clearance - after.top - 8.0).abs() < 1e-6, "{after:?}");
        let saved = serde_json::to_value(&s.doc.machining).unwrap();
        assert_eq!(serde_json::from_value::<CamSettings>(saved).unwrap(), s.doc.machining);
        // Circles, unknown names and points on nothing are refused.
        for (key, value) in [
            ("top_from", json!("top")),
            ("retract_from", json!("retract")),
            ("bottom_from", json!("floor")),
            ("top_from", json!({"body": "Gone", "at": [0, 0, 0]})),
        ] {
            let mut bad = op.clone();
            bad[key] = value;
            assert!(s.execute("machining.op.contour", &bad).is_err(), "{key}");
        }
        // Without references a height counts from the work zero, and nothing new is written.
        let cut = solidcraft_doc::machining::default_cut(Expr::new("-3 mm"), Expr::new("1 mm"));
        assert!(serde_json::to_value(cut).unwrap().get("from").is_none());
    }

    #[test]
    fn setup_keeps_room_for_tool_axis_and_work_origin() {
        let mut s = Session::default();
        run(&mut s, "machining.setup", json!({"name": "Side", "tool_axis": [1, 0, 0], "x_axis": [0, 1, 0], "work_origin": [10, 20, 30]}));
        assert_eq!(s.doc.machining.setups[0].tool_axis, [1.0, 0.0, 0.0]);
        assert_eq!(s.doc.machining.setups[0].x_axis, Some([0.0, 1.0, 0.0]));
        assert_eq!(s.doc.machining.setups[0].work_origin, [10.0, 20.0, 30.0]);
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.machining.setups[0].tool_axis, [1.0, 0.0, 0.0]);
        assert_eq!(cold.doc.machining.setups[0].x_axis, Some([0.0, 1.0, 0.0]));
        assert_eq!(cold.doc.machining.setups[0].work_origin, [10.0, 20.0, 30.0]);
        assert!(s.execute("machining.setup", &json!({"name": "Bad", "tool_axis": [0, 0, 0]})).is_err());
        assert!(s.execute("machining.setup", &json!({"name": "Skew", "x_axis": [0, 0, 1]})).is_err());
    }

    fn gcode_x_words(gcode: &str) -> Vec<i64> {
        gcode
            .split_whitespace()
            .filter_map(|w| w.strip_prefix('X'))
            .filter_map(|n| n.parse::<f64>().ok())
            .map(|x| (x * 100.0).round() as i64)
            .collect()
    }

    fn sketch_outside_gcode(s: &mut Session, setup: Value) -> String {
        run(s, "sketch.create", json!({"plane": "XY"}));
        run(s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [40, 30]}));
        let sketch = s.active_sketch.expect("sketch");
        run(s, "sketch.finish", json!({}));
        run(s, "machining.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20, "feed": 600, "plunge_feed": 200, "stepdown": 3}));
        run(s, "machining.setup", setup);
        run(
            s,
            "machining.op.contour",
            json!({
                "setup": "Top", "name": "Outside", "tool": 1,
                "sketch": sketch, "side": "outside", "bottom": -3, "stepdown": 3,
            }),
        );
        run(s, "machining.post", json!({"setup": "Top"}))["code"].as_str().unwrap().to_string()
    }

    #[test]
    fn work_origin_shifts_sketch_xy_and_offset_writes_g55() {
        let g0 = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top"}));
        let g10 = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top", "work_origin": [10, 0, 0]}));
        let g55 = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top", "work_offset": 2}));
        assert!(g0.contains("G54"), "{g0}");
        assert!(g55.contains("G55"), "{g55}");
        assert!(!g55.contains("G54"), "{g55}");
        let x0 = gcode_x_words(&g0);
        let x10 = gcode_x_words(&g10);
        assert!(!x0.is_empty(), "{g0}");
        assert_ne!(x0, x10, "origin must move posted X\n{g0}\n{g10}");
        let shifted: Vec<i64> = x0.iter().map(|x| x - 1000).collect();
        // The origin shift is exact in geometry, but the posted strings are
        // decimals: a coordinate on a half-hundredth boundary (an arc chord
        // at X-1.005) parses back with the two runs' products rounding on
        // opposite sides of .5, so the comparison carries the post's own
        // one-hundredth precision.
        for (i, (a, b)) in shifted.iter().zip(x10.iter()).enumerate() {
            assert!((a - b).abs() <= 1, "word {i}: X(origin 10) should be X(origin 0) minus 10 mm within a hundredth: {a} vs {b}\n{g0}\n{g10}");
        }
    }

    #[test]
    fn x_axis_rotates_work_xy() {
        let g = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top"}));
        let r = sketch_outside_gcode(&mut Session::default(), json!({"name": "Top", "x_axis": [0, 1, 0]}));
        assert_ne!(gcode_x_words(&g), gcode_x_words(&r), "a work X along model Y must change posted X\n{g}\n{r}");
        assert!(r.contains("G54"), "{r}");
    }

    #[test]
    fn refuses_unknown_tool_and_empty_post() {
        let mut s = Session::default();
        assert!(
            s.execute("machining.op.contour", &json!({"setup": "A", "name": "C", "tool": 1, "outer": [[0,0],[10,0],[10,10]], "bottom": -1})).is_err()
        );
        run(&mut s, "machining.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20}));
        run(&mut s, "machining.setup", json!({"name": "A"}));
        assert!(s.execute("machining.post", &json!({"setup": "A"})).is_err());
        assert!(s.execute("machining.op.remove", &json!({"setup": "A", "name": "missing"})).is_err());
    }

    #[test]
    fn setup_without_name_uses_setup_n() {
        let mut s = Session::default();
        assert_eq!(run(&mut s, "machining.setup", json!({}))["setup"]["name"], "Setup 1");
        assert_eq!(run(&mut s, "machining.setup", json!({}))["setup"]["name"], "Setup 2");
        assert_eq!(s.doc.machining.setups.len(), 2);
        assert!(s.execute("machining.setup", &json!({"delete": true})).is_err());
    }

    #[test]
    fn list_and_delete() {
        let mut s = Session::default();
        run(&mut s, "machining.tool.define", json!({"number": 2, "diameter": 3, "flute_length": 12, "kind": "ball_endmill"}));
        run(&mut s, "machining.setup", json!({"name": "S"}));
        run(&mut s, "machining.op.contour", json!({"setup": "S", "name": "C", "tool": 2, "outer": [[0,0],[20,0],[20,10],[0,10]], "bottom": -2}));
        let list = run(&mut s, "machining.list", json!({}));
        assert_eq!(list["tools"].as_array().unwrap().len(), 1);
        assert_eq!(list["setups"][0]["operations"].as_array().unwrap().len(), 1);
        run(&mut s, "machining.op.remove", json!({"setup": "S", "name": "C"}));
        run(&mut s, "machining.setup", json!({"name": "S", "delete": true}));
        run(&mut s, "machining.tool.remove", json!({"number": 2}));
        assert!(s.doc.machining.is_empty());
    }

    #[test]
    fn sketch_profile_follows_the_design_and_exprs_eval() {
        let mut s = Session::default();
        run(&mut s, "parameters.add", json!({"name": "depth", "expression": "6 mm"}));
        run(&mut s, "sketch.create", json!({"plane": "XY"}));
        run(&mut s, "sketch.rectangle.two_point", json!({"p0": [0, 0], "p1": [40, 30]}));
        let sketch = s.active_sketch.expect("sketch");
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "machining.tool.define", json!({"number": 1, "diameter": 6, "flute_length": 20, "feed": 600, "plunge_feed": 200, "stepdown": 3}));
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        run(
            &mut s,
            "machining.op.contour",
            json!({
                "setup": "Top", "name": "Outside", "tool": 1,
                "sketch": sketch, "side": "outside", "bottom": "-depth", "stepdown": 3,
            }),
        );
        match &s.doc.machining.setups[0].operations[0] {
            CamOperation::Contour { geometry: CamGeometry::Sketch { .. }, cut, .. } => {
                assert_eq!(cut.bottom.as_str(), "-depth");
            }
            other => panic!("{other:?}"),
        }
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let gcode = posted["code"].as_str().unwrap();
        assert!(gcode.contains("Z-6"), "{gcode}");
        assert!(posted["readback"]["within"].as_bool().unwrap());

        run(&mut s, "parameters.change", json!({"name": "depth", "expression": "8 mm"}));
        let again = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let g2 = again["code"].as_str().unwrap();
        assert!(g2.contains("Z-8"), "{g2}");
        assert!(!g2.contains("Z-6"), "{g2}");
    }

    #[test]
    fn circle_sketch_posts_g2_or_g3() {
        // The wall of a circle sketch is true arcs: the planner offsets the
        // curve-true boundary exactly, so the post writes G2/G3.
        let mut s = Session::default();
        run(&mut s, "sketch.create", json!({"plane": "XY"}));
        run(&mut s, "sketch.circle.center", json!({"center": [0, 0], "radius": 10}));
        let sketch = s.active_sketch.expect("sketch");
        run(&mut s, "sketch.finish", json!({}));
        run(&mut s, "machining.tool.define", json!({"number": 1, "diameter": 4, "flute_length": 16, "feed": 400, "plunge_feed": 100, "stepdown": 2}));
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        run(
            &mut s,
            "machining.op.contour",
            json!({
                "setup": "Top", "name": "Boss", "tool": 1,
                "sketch": sketch, "side": "outside", "bottom": -2, "stepdown": 2,
            }),
        );
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let gcode = posted["code"].as_str().unwrap();
        assert!(gcode.contains("G2 ") || gcode.contains("G3 "), "{gcode}");
        assert!(posted["readback"]["within"].as_bool().unwrap());
    }

    #[test]
    fn leads_compensation_and_axial_stock_post_through_the_commands() {
        let mut s = contour_setup();
        // Axial stock to leave raises the floor: -6 + 1.
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "side": "outside",
                   "bottom": -6, "stepdown": 3, "stock_to_leave_axial": 1}),
        );
        let gcode = run(&mut s, "machining.post", json!({"setup": "Top"}))["code"].as_str().unwrap().to_string();
        assert!(gcode.contains("Z-5") && !gcode.contains("Z-6"), "{gcode}");
        // Control compensation needs leads.
        let refused = s.execute(
            "machining.op.contour",
            &json!({"setup": "Top", "name": "Comp", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "bottom": -6, "compensation": "control"}),
        );
        assert!(refused.is_err());
        let made = run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "side": "outside", "bottom": -6,
                   "stepdown": 3, "lead_in": "arc", "lead_in_size": 4, "overlap": 2, "compensation": "control"}),
        );
        assert!(made["warnings"].as_array().unwrap().is_empty(), "{made}");
        let posted = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let code = posted["code"].as_str().unwrap();
        assert!(code.contains("G41 D1") && code.contains("G40\n"), "{code}");
        assert!(posted["readback"]["within"].as_bool().unwrap());
        // GRBL has no cutter compensation: refused with its own message.
        let grbl = s.execute("machining.post", &json!({"setup": "Top", "post": "grbl"}));
        let message = grbl.err().map(|e| e.to_string()).unwrap_or_default();
        assert!(message.contains("compensation"), "{message}");
        // SolidCraft's own compensation posts anywhere, and an old operation without the fields loads.
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "bottom": -6, "lead_in": "arc", "lead_out": "linear", "lead_out_size": 3}),
        );
        assert!(run(&mut s, "machining.post", json!({"setup": "Top", "post": "grbl"}))["readback"]["within"].as_bool().unwrap());
        let old: CamContourParams = serde_json::from_value(json!({})).unwrap();
        assert!(old.lead_out.is_none() && old.compensation == CamCompensation::Tool && old.stock_to_leave_axial.as_str() == "0 mm");
    }

    #[test]
    fn picked_body_edges_form_a_contour_on_the_chosen_side() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10, "body_name": "Block"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 2}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        let edges = json!([[20, 0, 10], [40, 15, 10], [20, 30, 10], [0, 15, 10]]);
        let mut sides = Vec::new();
        for side in ["left", "right"] {
            run(
                &mut s,
                "machining.op.contour",
                json!({"setup": "Top", "name": "Edges", "tool": 1, "body": "Block", "edges": edges, "path_side": side, "clearance": 20, "retract": 12, "top": 10, "bottom": 8, "stepdown": 2,
                       "lead_in": "arc", "lead_in_size": 4}),
            );
            let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
            let feed = shown["operations"][0]["feed"].as_array().unwrap();
            assert!(!feed.is_empty(), "{shown}");
            let (mut near, mut clear) = (0, 0);
            let mut count = 0;
            for run_ in feed {
                for p in run_.as_array().unwrap() {
                    let (x, y) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap());
                    let outside = (x.clamp(0.0, 40.0) - x).det_hypot(y.clamp(0.0, 30.0) - y);
                    let inside = x.min(40.0 - x).min(y).min(30.0 - y);
                    count += 1;
                    // The tool centre keeps 3 mm from the block's wall on one side, the leads further.
                    let distance = if outside > 0.0 { outside } else { inside };
                    clear += usize::from(distance >= 3.0 - 1e-3);
                    near += usize::from((distance - 3.0).abs() < 1e-3);
                }
            }
            assert!(clear == count && near >= 4, "{side}: {near} on the path, {clear} clear of {count}");
            // The two sides are the two sides: one of them is inside the block's outline, one outside.
            sides.push(feed.iter().flat_map(|r| r.as_array().unwrap()).any(|p| {
                let (x, y) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap());
                (0.0..=40.0).contains(&x) && (0.0..=30.0).contains(&y) && x.min(40.0 - x).min(y).min(30.0 - y) >= 3.0 - 1e-3
            }));
            assert!(run(&mut s, "machining.post", json!({"setup": "Top"}))["readback"]["within"].as_bool().unwrap());
        }
        assert_ne!(sides[0], sides[1]);
    }

    /// A plate 40 x 30 x 5 with two pins of 10 mm diameter (centres (10, 15) and (30, 15), up to Z 15), a 10 mm cutter.
    fn plate_with_pins(s: &mut Session) {
        run(s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 5, "body_name": "Plate"}));
        for x in [10, 30] {
            run(
                s,
                "solid.cylinder",
                json!({"diameter": 10, "height": 10, "base": [x, 15, 5], "axis": "Z", "operation": "join", "targets": ["Plate"]}),
            );
        }
        run(
            s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 10, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 5}),
        );
        run(s, "machining.setup", json!({"name": "Top"}));
    }

    fn feed_points(s: &mut Session) -> Vec<(f64, f64)> {
        let shown = run(s, "machining.toolpaths", json!({"setup": "Top"}));
        let feed = shown["operations"][0]["feed"].as_array().unwrap();
        assert!(!feed.is_empty(), "{shown}");
        feed.iter().flat_map(|r| r.as_array().unwrap()).map(|p| (p[0].as_f64().unwrap(), p[1].as_f64().unwrap())).collect()
    }

    #[test]
    fn a_contour_round_pins_runs_outside_whatever_order_the_edges_are_picked_in() {
        let mut s = Session::default();
        plate_with_pins(&mut s);
        let (a, b) = (json!([15, 15, 5]), json!([35, 15, 5]));
        let first = [("auto", None), ("outside", None), ("auto", Some("control")), ("outside", Some("control"))];
        for (side, compensation) in first {
            for edges in [json!([a, b]), json!([b, a])] {
                let mut params = json!({"setup": "Top", "name": "Pins", "tool": 1, "body": "Plate", "edges": edges, "side": side,
                    // With the control compensating, the lead must be at least the tool radius (5 mm).
                    "clearance": 25, "retract": 17, "top": 15, "bottom": 5, "stepdown": 5, "lead_in": "arc", "lead_in_size": 5.1});
                if let Some(c) = compensation {
                    params["compensation"] = json!(c);
                }
                let made = run(&mut s, "machining.op.contour", params);
                assert_eq!(made["side_detected"]["kind"], json!("outside_contour"), "{made}");
                let points = feed_points(&mut s);
                for (x, y) in &points {
                    let d = (x - 10.0).det_hypot(y - 15.0).min((x - 30.0).det_hypot(y - 15.0));
                    // Compensated by the control the path is the pin's contour (5 mm from its centre); else the tool centre (10 mm).
                    let least = if compensation.is_some() { 5.0 } else { 10.0 };
                    assert!(d >= least - 1e-3, "{side} {compensation:?}: ({x}, {y}) is {d} from a pin's centre");
                }
            }
        }
    }

    #[test]
    fn a_contour_round_a_bore_runs_inside_it() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 5, "body_name": "Plate"}));
        run(
            &mut s,
            "solid.cylinder",
            json!({"diameter": 10, "height": 5, "base": [20, 15, 0], "axis": "Z", "operation": "cut", "targets": ["Plate"]}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 4, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 5}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        for name in ["Bore", "Bore again"] {
            let made = run(
                &mut s,
                "machining.op.contour",
                json!({"setup": "Top", "name": name, "tool": 1, "body": "Plate", "edges": [[25, 15, 5]], "clearance": 15, "retract": 8, "top": 5, "bottom": 0, "stepdown": 5}),
            );
            assert_eq!(made["side_detected"]["kind"], json!("inside_contour"), "{made}");
            for (x, y) in feed_points(&mut s) {
                let d = (x - 20.0).det_hypot(y - 15.0);
                assert!(d <= 3.0 + 1e-3, "({x}, {y}) is {d} from the bore's centre: the tool left the bore");
            }
        }
    }

    /// Test.sc: the contour round two pins of tool 5 with the control compensating, written by the Sinumerik post and read back.
    /// The post writes D1 by default (`dMode: one`), or the tool's number (`dMode: tool`): the read-back must hold it to what the post writes.
    #[test]
    fn a_compensated_contour_of_tool_5_is_written_by_the_sinumerik_post_and_read_back() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 5, "body_name": "Plate"}));
        for x in [10, 30] {
            run(
                &mut s,
                "solid.cylinder",
                json!({"diameter": 10, "height": 10, "base": [x, 15, 5], "axis": "Z", "operation": "join", "targets": ["Plate"]}),
            );
        }
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 5, "diameter": 10, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 5}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Pins", "tool": 5, "body": "Plate", "edges": [[15, 15, 5], [35, 15, 5]], "side": "auto", "compensation": "control",
                   "clearance": 25, "retract": 17, "top": 15, "bottom": 5, "stepdown": 5, "lead_in": "arc", "lead_in_size": 5.1}),
        );
        for (properties, wanted) in [(json!({}), "D1"), (json!({"dMode": "one"}), "D1"), (json!({"dMode": "tool"}), "D5")] {
            let posted = run(&mut s, "machining.post", json!({"setup": "Top", "post": "sinumerik-840d", "properties": properties}));
            assert!(posted["readback"]["within"].as_bool().unwrap(), "{properties}: {posted}");
            let code = posted["code"].as_str().unwrap();
            assert!(code.contains(&format!("G42 {wanted}")), "{properties}: {code}");
        }
        // The lead arcs (right after G42, right before G40) carry `;WAB`; the contour's own arcs do not.
        let posted = run(&mut s, "machining.post", json!({"setup": "Top", "post": "sinumerik-840d"}));
        let lines: Vec<&str> = posted["code"].as_str().unwrap().lines().collect();
        let marked: Vec<usize> = (0..lines.len()).filter(|i| lines[*i].ends_with(";WAB")).collect();
        // Two pins, two depth levels (5 mm steps from 15 down to 5), a lead-in and a lead-out each.
        assert_eq!(marked.len(), 8, "{lines:?}");
        for i in marked {
            let after_on = (1..=2).any(|k| i >= k && lines[i - k].starts_with("G42"));
            let before_off = lines.get(i + 1).is_some_and(|l| *l == "G40");
            assert!(lines[i].contains('I') && (after_on || before_off), "line {i} `{}`: {lines:?}", lines[i]);
        }
        let arcs = lines.iter().filter(|l| l.contains('I') && l.contains('J')).count();
        assert!(arcs > 8, "the contour's arcs are written and unmarked: {arcs}");
    }

    /// The Sinumerik post declares the setup's stock to the control's simulation (`WORKPIECE`), and the read-back passes over the line.
    #[test]
    fn the_sinumerik_post_writes_the_raw_part_for_the_controls_simulation() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 20, "height": 5, "body_name": "Plate"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 2}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "stock": {"min": [0, 0, -5], "max": [50, 25, 15]}}));
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Edge", "tool": 1, "body": "Plate", "edges": [[20, 0, 5], [40, 10, 5], [20, 20, 5], [0, 10, 5]], "side": "outside",
                   "clearance": 20, "retract": 12, "top": 5, "bottom": 3, "stepdown": 2}),
        );
        let posted = run(&mut s, "machining.post", json!({"setup": "Top", "post": "sinumerik-840d"}));
        assert!(posted["readback"]["within"].as_bool().unwrap(), "{posted}");
        let code = posted["code"].as_str().unwrap();
        assert!(code.contains("\nWORKPIECE(,,\"\",\"BOX\",112,15,-5,-5,0,0,50,25)\n"), "{code}");
        let head = code.find("G54").unwrap();
        assert!(head < code.find("WORKPIECE").unwrap() && code.find("WORKPIECE").unwrap() < code.find("T1 M6").unwrap(), "{code}");
        let off = run(&mut s, "machining.post", json!({"setup": "Top", "post": "sinumerik-840d", "properties": {"workpiece": false}}));
        assert!(!off["code"].as_str().unwrap().contains("WORKPIECE"), "{off}");
        // A bar as stock is declared as a cylinder: diameter and middle.
        run(
            &mut s,
            "machining.setup",
            json!({"name": "Bar", "stock": {"min": [15, 5, 0], "max": [45, 35, 20]}, "stock_spec": {"kind": "cylinder", "diameter": 30, "height": 20}}),
        );
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Bar", "name": "Edge", "tool": 1, "body": "Plate", "edges": [[20, 0, 5], [40, 10, 5], [20, 20, 5], [0, 10, 5]], "side": "outside",
                   "clearance": 20, "retract": 12, "top": 5, "bottom": 3, "stepdown": 2}),
        );
        let bar = run(&mut s, "machining.post", json!({"setup": "Bar", "post": "sinumerik-840d"}));
        assert!(bar["code"].as_str().unwrap().contains("\nWORKPIECE(,,\"\",\"CYLINDER\",112,20,0,0,30,30,20)\n"), "{bar}");
    }

    /// A feed or spindle speed above the machine's maximum is warned about (and left as it is); within them there is no warning.
    #[test]
    fn a_feed_or_speed_above_the_machines_maximum_is_warned_about() {
        let mut s = Session::default();
        run(
            &mut s,
            "machining.machines.save",
            json!({"id": "limit-warning-mill", "name": "Limit Warning Mill", "max_spindle_rpm": 12000, "max_feed": 2000}),
        );
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 2}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "machine": "limit-warning-mill"}));
        let contour = |s: &mut Session, feed: f64, rpm: f64| {
            run(
                s,
                "machining.op.contour",
                json!({"setup": "Top", "name": "Rim", "tool": 1, "outer": [[0, 0], [40, 0], [40, 30], [0, 30]], "side": "outside", "bottom": -3, "stepdown": 3,
                       "feed": feed, "spindle_rpm": rpm}),
            )
        };
        let warned = |made: &Value, what: &str| made["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap_or("").contains(what));
        let over = contour(&mut s, 4583.7, 12732.0);
        assert!(warned(&over, "feed 4584 mm/min is above the machine's maximum of 2000 mm/min"), "{over}");
        assert!(warned(&over, "spindle speed 12732 rev/min is above the machine's maximum of 12000 rev/min"), "{over}");
        let within = contour(&mut s, 600.0, 8000.0);
        assert!(!warned(&within, "above the machine's maximum"), "{within}");
    }

    #[test]
    fn a_limit_works_with_compensation_in_the_control() {
        let mut s = Session::default();
        plate_with_pins(&mut s);
        let made = run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Pins", "tool": 1, "body": "Plate", "edges": [[15, 15, 5], [35, 15, 5]], "side": "outside", "compensation": "control",
                   "clearance": 25, "retract": 17, "top": 15, "bottom": 5, "stepdown": 5, "lead_in": "arc", "lead_in_size": 5.1,
                   "limit": {"regions": [{"outer": [[-20, -20], [20, -20], [20, 50], [-20, 50]]}], "tool": "center"}}),
        );
        assert!(made["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap_or("").contains("compensated in SolidCraft")), "{made}");
        let points = feed_points(&mut s);
        assert!(points.iter().all(|(x, _)| *x <= 20.0 + 1e-3), "{points:?}");
    }

    #[test]
    fn picked_rounded_edges_with_a_tool_larger_than_the_corner_radius_still_cut_inside_with_a_warning() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10, "body_name": "Block"}));
        run(&mut s, "solid.fillet", json!({"edges": [[0, 0, 5], [40, 0, 5], [40, 30, 5], [0, 30, 5]], "radius": 2, "body": "Block"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 2}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        // Corner arcs of radius 2 at (1.41, 1.41) etc.: the lines' midpoints and the arcs' midpoints on the top.
        let k = 2.0 * (1.0 - std::f64::consts::FRAC_1_SQRT_2);
        let edges =
            json!([[20, 0, 10], [40, 15, 10], [20, 30, 10], [0, 15, 10], [k, k, 10], [40.0 - k, k, 10], [40.0 - k, 30.0 - k, 10], [k, 30.0 - k, 10]]);
        let mut inside_seen = false;
        for side in ["left", "right"] {
            let made = run(
                &mut s,
                "machining.op.contour",
                json!({"setup": "Top", "name": "Edges", "tool": 1, "body": "Block", "edges": edges, "path_side": side, "clearance": 20, "retract": 12, "top": 10, "bottom": 8, "stepdown": 2}),
            );
            let tight = made["warnings"].as_array().unwrap().iter().any(|w| w.as_str().unwrap_or("").contains("tighter than the tool"));
            let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
            let feed = shown["operations"][0]["feed"].as_array().unwrap();
            assert!(!feed.is_empty(), "{shown}");
            let inside = feed.iter().flat_map(|r| r.as_array().unwrap()).any(|p| {
                let (x, y) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap());
                (0.0..=40.0).contains(&x) && (0.0..=30.0).contains(&y)
            });
            // Inside, the tool's centre goes to (3, 3), 3 from both walls; outside nothing is tight.
            assert_eq!(tight, inside, "{side}: {made}");
            inside_seen |= inside;
        }
        assert!(inside_seen);
    }

    #[test]
    fn picked_body_edges_that_close_are_the_area_a_pocket_clears() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10, "body_name": "Block"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 2}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top"}));
        let edges = json!([[20, 0, 10], [40, 15, 10], [20, 30, 10], [0, 15, 10]]);
        run(
            &mut s,
            "machining.op.pocket",
            json!({"setup": "Top", "name": "Area", "tool": 1, "body": "Block", "edges": edges, "clearance": 20, "retract": 12, "top": 10, "bottom": 8, "stepdown": 2, "stepover": 3}),
        );
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
        let feed = shown["operations"][0]["feed"].as_array().unwrap();
        assert!(!feed.is_empty(), "{shown}");
        let (mut count, mut high, mut low) = (0, 0.0_f64, f64::INFINITY);
        for p in feed.iter().flat_map(|r| r.as_array().unwrap()) {
            let (x, y) = (p[0].as_f64().unwrap(), p[1].as_f64().unwrap());
            // The tool centre keeps its 3 mm radius inside the four walls.
            assert!((3.0 - 1e-3..=37.0 + 1e-3).contains(&x) && (3.0 - 1e-3..=27.0 + 1e-3).contains(&y), "({x}, {y}) leaves the outline");
            high = high.max(x);
            low = low.min(x);
            count += 1;
        }
        // And it reaches both ends: the area is cleared, not only a rim.
        assert!(count > 20 && low < 3.5 && high > 36.5, "{count} points from x {low} to {high}");
    }

    fn axes_of(reply: &Value) -> [[f64; 3]; 3] {
        let a = &reply["setup"]["orientation"]["axes"];
        ["x", "y", "z"].map(|k| [0, 1, 2].map(|i| a[k][i].as_f64().unwrap()))
    }

    fn z_words(gcode: &str) -> Vec<f64> {
        gcode.split_whitespace().filter_map(|w| w.strip_prefix('Z')).filter_map(|n| n.parse::<f64>().ok()).collect()
    }

    /// Z is the +X side face's normal, X a picked edge along the part's Z: the frame is right-handed and
    /// orthonormal, the stock is a box in work coordinates, the G-code runs in work Z (the
    /// zero on the side face) and the shown toolpaths lie on the side of the part in the model.
    #[test]
    fn picked_orientation_plans_in_the_work_frame() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10, "body_name": "Block"}));
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
        );
        let side = json!({"name": "Side", "work_origin": [40, 0, 0], "orientation": {"mode": "z_and_x",
            "z": {"kind": "face", "body": "Block", "at": [40, 15, 5]}, "x": {"body": "Block", "at": [40, 0, 5]}}});
        let made = run(&mut s, "machining.setup", side.clone());
        let [x, y, z] = axes_of(&made);
        let dot = |a: [f64; 3], b: [f64; 3]| a[0] * b[0] + a[1] * b[1] + a[2] * b[2];
        let cross = |a: [f64; 3], b: [f64; 3]| [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
        assert_eq!(z, [1.0, 0.0, 0.0]);
        assert!(x[0].abs() < 1e-12 && x[1].abs() < 1e-12 && (x[2].abs() - 1.0).abs() < 1e-12, "X is the edge: {x:?}");
        assert!(dot(x, y).abs() < 1e-12 && cross(x, y).iter().zip(z).all(|(a, b)| (a - b).abs() < 1e-12), "right-handed");
        assert_eq!(made["setup"]["tool_axis"], json!([1.0, 0.0, 0.0]));
        // The stock in work coordinates: 10 across X, 30 across Y, 40 deep; its top is the side face.
        let (lo, hi) = (&made["setup"]["stock"]["min"], &made["setup"]["stock"]["max"]);
        let dim = |i: usize| hi[i].as_f64().unwrap() - lo[i].as_f64().unwrap();
        assert!((dim(0) - 10.0).abs() < 1e-9 && (dim(1) - 30.0).abs() < 1e-9 && (dim(2) - 40.0).abs() < 1e-9, "{lo} {hi}");
        assert!(hi[2].as_f64().unwrap().abs() < 1e-9);
        // Reversing X turns the frame: X and Y reverse, Z stays.
        let mut flipped_setup = side.clone();
        flipped_setup["name"] = json!("Flipped");
        flipped_setup["orientation"]["flip_x"] = json!(true);
        let [fx, fy, fz] = axes_of(&run(&mut s, "machining.setup", flipped_setup));
        assert!(dot(fx, x) < -0.999 && dot(fy, y) < -0.999 && dot(fz, z) > 0.999);
        // A contour on the work plane: the cutting depth is work Z -3 and no word goes above the clearance.
        run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Side", "name": "Around", "tool": 1, "outer": [[-20, -30], [20, -30], [20, 30], [-20, 30]], "side": "on", "bottom": -3, "stepdown": 3}),
        );
        let code = run(&mut s, "machining.post", json!({"setup": "Side"}))["code"].as_str().unwrap().to_string();
        let zs = z_words(&code);
        assert!(!zs.is_empty());
        let low = zs.iter().copied().fold(f64::INFINITY, f64::min);
        assert!((low + 3.0).abs() < 1e-6, "the cut is 3 mm below the zero on the side face: {code}");
        assert!(zs.iter().all(|z| *z <= 20.0), "{code}");
        // Shown in the model: the cut runs 3 mm into the +X face, around the part's side.
        let shown = run(&mut s, "machining.toolpaths", json!({"setup": "Side"}));
        let op = &shown["operations"][0];
        assert!(op["error"].is_null(), "{op}");
        let feed: Vec<&Value> = op["feed"].as_array().unwrap().iter().flat_map(|r| r.as_array().unwrap()).collect();
        assert!(!feed.is_empty());
        let deepest = feed.iter().map(|p| p[0].as_f64().unwrap()).fold(f64::INFINITY, f64::min);
        assert!((deepest - 37.0).abs() < 1e-6, "the cut reaches 3 mm into the +X face: {deepest}");
        for p in feed {
            let x = p[0].as_f64().unwrap();
            // Never into the part deeper than 3 mm; the approach above the face reaches out along +X.
            assert!((37.0 - 1e-6..=60.0).contains(&x), "feed point {p}");
            assert!((-31.0..=60.0).contains(&p[1].as_f64().unwrap()) && (-31.0..=40.0).contains(&p[2].as_f64().unwrap()), "{p}");
        }
        // X parallel to Z is refused; so is an edge that is not straight for Z.
        let mut bad = side.clone();
        bad["name"] = json!("Bad");
        bad["orientation"]["x"] = json!({"body": "Block", "at": [20, 0, 0]});
        let err = s.execute("machining.setup", &bad).unwrap_err().to_string();
        assert!(err.contains("parallel"), "{err}");
        assert!(s.doc.machining.setup("Bad").is_none());
    }

    /// Z from an edge, Y from an edge, and X and Y alone, give right-handed frames; a setup without an
    /// orientation (or with the model's) plans exactly as before and saves no picks.
    #[test]
    fn orientation_modes_agree_and_the_model_orientation_is_unchanged() {
        let mut s = Session::default();
        run(&mut s, "solid.box", json!({"corner": [0, 0, 0], "length": 40, "width": 30, "height": 10, "body_name": "Block"}));
        let pick = |at: Value| json!({"body": "Block", "at": at});
        let one = run(
            &mut s,
            "machining.setup",
            json!({"name": "ZY", "orientation": {"mode": "z_and_y", "z": {"kind": "edge", "body": "Block", "at": [20, 0, 10]}, "y": pick(json!([0, 15, 10]))}}),
        );
        let [x, y, z] = axes_of(&one);
        assert!(z[0].abs() > 0.999 && y[1].abs() > 0.999 && x[2].abs() > 0.999, "{x:?} {y:?} {z:?}");
        let two = run(
            &mut s,
            "machining.setup",
            json!({"name": "XY", "orientation": {"mode": "x_and_y", "x": pick(json!([20, 0, 10])), "y": pick(json!([0, 15, 10]))}}),
        );
        let [x, y, z] = axes_of(&two);
        assert!(x[0].abs() > 0.999 && y[1].abs() > 0.999 && z[2].abs() > 0.999);
        assert!(
            s.execute("machining.setup", &json!({"name": "None", "orientation": {"mode": "z_and_x", "x": pick(json!([20, 0, 10]))}})).is_err(),
            "Z needs a pick"
        );
        // The model's orientation: the same G-code with and without it, and nothing new in the saved setup.
        let mut codes = Vec::new();
        for (name, extra) in [("A", json!({})), ("B", json!({"orientation": {"mode": "model"}}))] {
            let mut setup = json!({"name": name, "work_origin": [0, 0, 10], "stock": {"min": [-1, -1, 0], "max": [41, 31, 11]}});
            setup.as_object_mut().unwrap().extend(extra.as_object().unwrap().clone());
            run(
                &mut s,
                "machining.tool.define",
                json!({"number": 1, "diameter": 6, "flute_length": 20, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
            );
            run(&mut s, "machining.setup", setup);
            run(
                &mut s,
                "machining.op.contour",
                json!({"setup": name, "name": "Outside", "tool": 1, "outer": [[0, 0], [40, 0], [40, 30], [0, 30]], "bottom": -6}),
            );
            codes.push(
                run(&mut s, "machining.post", json!({"setup": name}))["code"]
                    .as_str()
                    .unwrap()
                    .replace("(A)", "")
                    .replace("(B)", "")
                    .replace("A", "")
                    .replace("B", ""),
            );
        }
        assert_eq!(codes[0], codes[1]);
        let saved = serde_json::to_value(s.doc.machining.setup("A").unwrap()).unwrap();
        assert!(saved.get("wcs_picks").is_none() && saved.get("flip_y").is_none());
        let again = run(
            &mut s,
            "machining.setup",
            json!({"name": "B", "orientation": {"mode": "z_and_x", "z": {"kind": "edge", "body": "Block", "at": [20, 0, 10]}, "x": pick(json!([0, 15, 10]))}}),
        );
        assert_eq!(again["setup"]["operations"].as_array().map(Vec::len), Some(1), "the operations stay");
        // Back to the model's: the frame is the model's again.
        let back = run(&mut s, "machining.setup", json!({"name": "B", "orientation": {"mode": "model"}}));
        assert_eq!(back["setup"]["tool_axis"], json!([0.0, 0.0, 1.0]));
        assert!(back["setup"]["x_axis"].is_null());
        // A saved design opens with its picks and plans the same.
        let cold = Session::new(solidcraft_doc::Document::from_json(&s.doc.to_json()).unwrap());
        assert_eq!(cold.doc.machining.setup("ZY").unwrap().wcs_picks, s.doc.machining.setup("ZY").unwrap().wcs_picks);
    }

    #[test]
    fn a_stretch_of_a_contour_or_chamfer_runs_at_its_own_feed() {
        let mut s = Session::default();
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 1, "diameter": 6, "flute_length": 20, "spindle_rpm": 8000, "feed": 600, "plunge_feed": 200, "stepdown": 3}),
        );
        run(&mut s, "machining.setup", json!({"name": "Top", "work_offset": 1, "stock": {"min": [0, 0, -10], "max": [40, 30, 0]}}));
        // 10 to 30 mm along the part's contour at half the feed, the first 5 mm at 550 mm/min.
        let r = run(
            &mut s,
            "machining.op.contour",
            json!({"setup": "Top", "name": "Outside", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "side": "outside", "bottom": -3, "stepdown": 3,
                   "sections": [{"from": 10, "to": 30, "feed": {"mode": "percent", "value": 50}}, {"from": 0, "to": 5, "feed": {"mode": "absolute", "value": 550}}]}),
        );
        assert!(r["warnings"].as_array().is_none_or(|w| w.iter().all(|x| !x.as_str().unwrap_or("").contains("section"))), "{r}");
        let code = run(&mut s, "machining.post", json!({"setup": "Top"}));
        let text = code["code"].as_str().unwrap();
        assert!(text.contains("F300") && text.contains("F550") && text.contains("F600"), "{text}");
        assert!(text.find("F550").unwrap() < text.find("F300").unwrap(), "the first stretch comes before the second: {text}");
        // The stretches belong to the part's contour, not to the path: the feed on the same stretch is the same at the other side passes and the readback keeps within.
        assert!(code["readback"]["within"].as_bool().unwrap());
        // A stretch beyond the contour, a direction, and a bad feed are refused (the plan shows the error).
        for sections in [
            json!([{"from": 400, "to": 500, "feed": {"mode": "percent", "value": 50}}]),
            json!([{"from": 0, "to": 5, "direction": "backward"}]),
            json!([{"from": 0, "to": 5, "feed": {"mode": "percent", "value": 0}}]),
        ] {
            let e = s.execute("machining.op.contour", &json!({"setup": "Top", "name": "Bad", "tool": 1, "outer": [[0,0],[40,0],[40,30],[0,30]], "side": "outside", "bottom": -3, "sections": sections}));
            let refused = e.is_err() || {
                let t = run(&mut s, "machining.toolpaths", json!({"setup": "Top"}));
                t["operations"].as_array().unwrap().iter().any(|o| o["name"] == "Bad" && o.get("error").is_some())
            };
            assert!(refused, "{sections}");
            if let Some(setup) = s.doc_mut().machining.setup_mut("Top") {
                setup.operations.retain(|o| o.name() != "Bad");
            }
        }
        // The chamfer takes the same sections: pieces 0 and 1 of the outline (its first two edges) at 40 % of the feed.
        run(
            &mut s,
            "machining.tool.define",
            json!({"number": 2, "kind": "chamfer_mill", "diameter": 10, "flute_length": 5, "tip_angle": 90, "tip_diameter": 1, "spindle_rpm": 8000, "feed": 500, "plunge_feed": 200}),
        );
        run(
            &mut s,
            "machining.op.chamfer",
            json!({"setup": "Top", "name": "Edge", "tool": 2, "outer": [[0,0],[40,0],[40,30],[0,30]], "side": "outside", "width": 0.5, "sections": [{"piece_from": 0, "piece_to": 1, "feed": {"mode": "percent", "value": 40}}]}),
        );
        let code = run(&mut s, "machining.post", json!({"setup": "Top"}));
        assert!(code["code"].as_str().unwrap().contains("F200"), "40 % of 500: {}", code["code"]);
    }
}
