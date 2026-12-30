//! The Manufacture workspace's ribbon buttons. Each one starts, in the app, what the matching
//! `machining.*` command does with the design and the faces picked in the view; a script or an
//! agent calls those `machining.*` commands directly, so these are refused without an app.

use serde_json::Value;

use super::CommandSpec;
use crate::schema::machining::{ManufactureUiParams, ManufactureUiResult};
use crate::schema::{TypedContract, output_schema_for};
use crate::{EngineError, Result, Session};

const CONTRACT: TypedContract<ManufactureUiParams> = TypedContract::new();

macro_rules! ui_button {
    ($id:literal, $label:literal, $tab:literal, $panel:literal, $icon:literal, $help:literal) => {
        CommandSpec::new($id, $label, crate::checked!($id, refuse))
            .at($tab, $panel)
            .icon($icon)
            .noundo()
            .doc_only()
            .contract(&CONTRACT)
            .output(output_schema_for::<ManufactureUiResult>)
            .params($help)
    };
}

pub static COMMANDS: &[CommandSpec] = &[
    ui_button!(
        "ui.manufacture.setup",
        "Setup",
        "CAM MILLING",
        "SETUP",
        "cam_setup",
        "Open the setup window in the app: machine, work zero, stock and program. With a setup already made it opens on that setup and OK replaces it. Headless callers use machining.setup"
    ),
    ui_button!(
        "ui.manufacture.machines",
        "Machines",
        "CAM MILLING",
        "TOOLS",
        "cam_machine",
        "Open the machine list in the app. Headless callers use machining.machines.list, machining.machines.save and machining.machines.remove"
    ),
    ui_button!(
        "ui.manufacture.tool_library",
        "Tool Library",
        "CAM MILLING",
        "TOOLS",
        "cam_tool_library",
        "Open the tool library in the app. Headless callers use machining.library.list, machining.library.save_tool and machining.library.remove_tool"
    ),
    ui_button!(
        "ui.manufacture.holders",
        "Holders",
        "CAM MILLING",
        "TOOLS",
        "cam_holder_library",
        "Open the holder library in the app: the chucks, collets and vises, each editable; a setup picks one and keeps a copy. Headless callers use machining.holders.list, machining.holders.save and machining.holders.remove"
    ),
    ui_button!(
        "ui.manufacture.posts",
        "Post Library",
        "CAM MILLING",
        "TOOLS",
        "cam_post_library",
        "Open the post library in the app: the post files, each editable. Headless callers use machining.posts.list, machining.posts.read, machining.posts.save and machining.posts.remove"
    ),
    ui_button!(
        "ui.manufacture.materials",
        "Workpiece Materials",
        "CAM MILLING",
        "TOOLS",
        "material",
        "Open the workpiece material library in the app. Headless callers use machining.materials.list, machining.materials.save and machining.materials.remove"
    ),
    ui_button!(
        "ui.manufacture.op.face",
        "Face",
        "CAM MILLING",
        "2D",
        "cam_face",
        "Open the face milling window in the app: tool and cutting data, the stock top or picked faces, heights and options. Headless callers use machining.op.face"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.rough",
        "Roughing",
        "CAM MILLING",
        "2D",
        "cam_rough",
        "Open the roughing window in the app: one function that picks the path itself, a slider from gentle to fast, picked pockets or the whole part, how the tool goes down, rest material. Headless callers use machining.op.rough"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.contour",
        "Contour",
        "CAM MILLING",
        "2D",
        "cam_contour",
        "Open the 2D contour window in the app: tool and cutting data, faces, heights and options. Headless callers use machining.op.contour"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.pocket",
        "Pocket",
        "CAM MILLING",
        "2D",
        "cam_pocket",
        "Open the 2D pocket window in the app: tool and cutting data, faces, heights and options. Headless callers use machining.op.pocket"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.adaptive",
        "Adaptive",
        "CAM MILLING",
        "2D",
        "cam_adaptive",
        "Open the adaptive clearing window in the app: tool and cutting data, faces, heights and options. Headless callers use machining.op.adaptive"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.drill",
        "Drill/Tap",
        "CAM MILLING",
        "DRILLING",
        "cam_drill",
        "Open the drilling and tapping window in the app: drill or tap, tool and cutting data, a picked hole (every reachable hole of its diameter is selected), heights and the cycle (drill, dwell, peck, chip break, bore). Headless callers use machining.holes.find, machining.op.drill and machining.op.tap"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.tap",
        "Tap",
        "CAM MILLING",
        "DRILLING",
        "cam_tap",
        "Open the tapping window in the app: the drilling window with the tapping cycle and the taps of the tool library. Headless callers use machining.op.tap"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.chamfer",
        "Chamfer",
        "CAM MILLING",
        "2D",
        "cam_chamfer",
        "Open the chamfer window in the app: a chamfer mill breaks the edges of picked faces or the openings of picked holes; width, tip offset and a deburring preset. Headless callers use machining.op.chamfer"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.thread",
        "Thread Milling",
        "CAM MILLING",
        "DRILLING",
        "cam_tap",
        "Open the thread milling window in the app: internal threads in picked holes or external ones on picked bosses, tool and cutting data, heights, thread size, passes and hand. Headless callers use machining.op.thread"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.measure",
        "Measure",
        "CAM MILLING",
        "MEASURE",
        "measure",
        "Open the measuring window in the app: a touch probe measures an edge, a surface, a bore or a boss; the result is only reported, sets a work offset or sets the offset of a tool. Headless callers use machining.op.measure"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.op.turn_face",
        "Turn Face",
        "CAM TURNING",
        "TURNING",
        "cam_turn_face",
        "Open the turning facing window in the app: the end face turned flat, tool and cutting data (constant surface speed, spindle limit, feed per revolution), outside or inside, travel direction, relief, leads and contour sections. Headless callers use machining.turn.face"
    )
    .enabled(needs_turning_setup),
    ui_button!(
        "ui.manufacture.op.turn_rough",
        "Turn Rough",
        "CAM TURNING",
        "TURNING",
        "cam_turn_rough",
        "Open the turning roughing window in the app: longitudinal or contour-parallel passes along the part's profile, outside or inside, travel direction, relief, leads, contour sections and cutting data. Headless callers use machining.turn.rough"
    )
    .enabled(needs_turning_setup),
    ui_button!(
        "ui.manufacture.op.turn_finish",
        "Turn Finish",
        "CAM TURNING",
        "TURNING",
        "cam_turn_finish",
        "Open the turning finishing window in the app: one pass along the part's profile, outside or inside, travel direction, relief, leads, contour sections and cutting data. Headless callers use machining.turn.finish"
    )
    .enabled(needs_turning_setup),
    ui_button!(
        "ui.manufacture.op.turn_groove",
        "Turn Groove",
        "CAM TURNING",
        "TURNING",
        "cam_turn_groove",
        "Open the grooving window in the app: a radial or axial groove, outside or in a bore, by its walls and floor or by contour pieces. Headless callers use machining.turn.groove"
    )
    .enabled(needs_turning_setup),
    ui_button!(
        "ui.manufacture.op.turn_part",
        "Part Off",
        "CAM TURNING",
        "TURNING",
        "cam_turn_part",
        "Open the parting-off window in the app: the cut that takes the part off the bar, with chamfer, slower feed near the centre and an optional pin. Headless callers use machining.turn.part"
    )
    .enabled(needs_turning_setup),
    ui_button!(
        "ui.manufacture.op.turn_drill",
        "Turn Drill",
        "CAM TURNING",
        "HOLES",
        "cam_turn_drill",
        "Open the window for drilling along the turning axis in the app: centre drilling, drilling or deep hole drilling from the front face. Headless callers use machining.turn.drill"
    )
    .enabled(needs_turning_setup),
    ui_button!(
        "ui.manufacture.op.turn_thread",
        "Turn Thread",
        "CAM TURNING",
        "HOLES",
        "cam_turn_thread",
        "Open the thread turning window in the app: an outside or inside thread by diameter, pitch, length, starts and passes. Headless callers use machining.turn.thread"
    )
    .enabled(needs_turning_setup),
    ui_button!(
        "ui.manufacture.simulate",
        "Simulate",
        "CAM MILLING",
        "SIMULATION",
        "play",
        "Play the toolpaths of the setup on the part in the app, or stop the running simulation. Headless callers use machining.toolpaths with sim: true"
    )
    .enabled(needs_setup),
    ui_button!(
        "ui.manufacture.post",
        "Make G-code",
        "CAM MILLING",
        "OUTPUT",
        "cam_post",
        "Open the G-code window in the app: the setup, the post (from the machine, changeable), the output file, then make the code. Headless callers use machining.post and machining.posts.list"
    ),
];

/// A turning operation goes to a setup whose machine turns or that has no machine yet: with only a milling machine's setups
/// (or none) its buttons say so instead of opening a window.
fn needs_turning_setup(s: &Session) -> std::result::Result<(), String> {
    needs_setup(s)?;
    if s.doc.machining.setups.iter().any(crate::ribbon::can_turn) { Ok(()) } else { Err("Make a setup on a machine that turns first".into()) }
}

/// An operation belongs to a setup: with none, its buttons say so instead of opening a window.
fn needs_setup(s: &Session) -> std::result::Result<(), String> {
    if s.doc.machining.setups.is_empty() { Err("Make a setup first".into()) } else { Ok(()) }
}

fn refuse(_: &mut Session, _: &Value) -> Result<Value> {
    Err(EngineError::Other("the Manufacture ribbon buttons start in the app; call the machining.* commands instead".into()))
}
