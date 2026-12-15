//! Canned drilling cycles. A [`Cycle`] is one hole as a controller's canned cycle sees it; its
//! plain moves ([`expand`]) are what a post without cycle support writes, what the toolpath
//! shows, and what the G-code reader expands a written `G81` to, so all three agree.

use cad_values::Vec3;
use serde::{Deserialize, Serialize};

use crate::path::Move;

/// How far above the previous peck's depth a peck cycle re-enters at rapid (mm).
pub const PECK_CLEARANCE: f64 = 0.5;
/// How far a chip-break cycle lifts the tool when the operation sets no amount (mm).
pub const CHIP_RETRACT: f64 = 0.5;
/// Most pecks in one hole.
const MAX_PECKS: usize = 10_000;

#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CycleKind {
    /// `G81`: feed to depth, rapid out.
    Drill,
    /// `G82`: as drill, with a dwell at the bottom.
    Dwell,
    /// `G83`: pecks, each retracting fully to the R plane.
    Peck,
    /// `G73`: pecks, each retracting a little to break the chip.
    ChipBreak,
    /// `G84`: rigid tapping, feed in, spindle reversed, feed out.
    Tap,
    /// `G85`: feed in, feed out.
    Bore,
}

impl CycleKind {
    /// The G word of the RS-274 canned cycle.
    pub fn g_code(self) -> u32 {
        match self {
            CycleKind::Drill => 81,
            CycleKind::Dwell => 82,
            CycleKind::Peck => 83,
            CycleKind::ChipBreak => 73,
            CycleKind::Tap => 84,
            CycleKind::Bore => 85,
        }
    }

    pub fn from_g_code(g: i64) -> Option<CycleKind> {
        [CycleKind::Drill, CycleKind::Dwell, CycleKind::Peck, CycleKind::ChipBreak, CycleKind::Tap, CycleKind::Bore]
            .into_iter()
            .find(|k| i64::from(k.g_code()) == g)
    }

    pub fn name(self) -> &'static str {
        match self {
            CycleKind::Drill => "drill",
            CycleKind::Dwell => "dwell",
            CycleKind::Peck => "peck",
            CycleKind::ChipBreak => "chip_break",
            CycleKind::Tap => "tap",
            CycleKind::Bore => "bore",
        }
    }
}

/// One hole of a canned cycle (work coordinates, mm).
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Cycle {
    pub kind: CycleKind,
    pub x: f64,
    pub y: f64,
    /// The level the tool travels at before and, unless `return_to_r`, after the hole.
    pub clearance: f64,
    /// The R plane: rapid motion ends and feed begins here.
    pub retract: f64,
    /// Top of the hole (informational: pecks are counted from the R plane).
    pub top: f64,
    /// Final depth of the tool tip.
    pub bottom: f64,
    /// Depth of one peck (`Peck`, `ChipBreak`); 0 for none.
    pub peck: f64,
    /// Lift of a chip-break cycle (mm).
    pub chip_retract: f64,
    /// Dwell at the bottom (seconds).
    pub dwell: f64,
    /// Feed in (mm/min); for tapping the pitch times the spindle speed.
    pub feed: f64,
    /// Thread pitch (`Tap`).
    pub pitch: Option<f64>,
    /// Return to the R plane after the hole (`G99`) instead of the clearance level (`G98`).
    pub return_to_r: bool,
    /// Where the cycle's plain moves start in the operation's toolpath and how many there are.
    pub first_move: usize,
    pub move_count: usize,
    /// The operation wants this hole as single blocks: a post never sees it as a canned cycle
    /// (no `onCycle`), only as its plain moves; a tap still gets its spindle reversal.
    #[serde(default)]
    pub expanded: bool,
}

impl Cycle {
    /// The level the tool stands at after the hole.
    pub fn end_z(&self) -> f64 {
        if self.return_to_r { self.retract } else { self.clearance.max(self.retract) }
    }

    /// Whether `other` only differs in position: a post writes it as the bare X Y of the previous.
    pub fn same_settings(&self, other: &Cycle) -> bool {
        self.kind == other.kind
            && self.clearance == other.clearance
            && self.retract == other.retract
            && self.bottom == other.bottom
            && self.peck == other.peck
            && self.dwell == other.dwell
            && self.feed == other.feed
            && self.return_to_r == other.return_to_r
    }
}

fn feed_to(to: Vec3, feed: f64) -> Move {
    Move::Feed { to, feed }
}

/// The plain moves of `cycle` from the tool standing at `from` (`None`: at the clearance level
/// over the hole). The first one is a rapid to above the hole, as a controller does.
pub fn expand(cycle: &Cycle, from: Option<Vec3>) -> Vec<Move> {
    let (x, y) = (cycle.x, cycle.y);
    let at = |z: f64| Vec3::new(x, y, z);
    let mut out = Vec::new();
    let start_z = from.map_or(cycle.clearance, |p| p.z.max(cycle.retract));
    if from.is_none_or(|p| (p.x - x).abs() > 1e-9 || (p.y - y).abs() > 1e-9) {
        if from.is_some_and(|p| p.z < start_z) {
            if let Some(p) = from {
                out.push(Move::Rapid { to: Vec3::new(p.x, p.y, start_z) });
            }
        }
        out.push(Move::Rapid { to: at(start_z) });
    }
    if start_z > cycle.retract + 1e-9 {
        out.push(Move::Rapid { to: at(cycle.retract) });
    }
    let (r, z, f) = (cycle.retract, cycle.bottom, cycle.feed);
    match cycle.kind {
        CycleKind::Drill => out.push(feed_to(at(z), f)),
        CycleKind::Dwell => {
            out.push(feed_to(at(z), f));
            out.push(Move::Dwell { seconds: cycle.dwell });
        }
        CycleKind::Bore | CycleKind::Tap => {
            out.push(feed_to(at(z), f));
            if cycle.dwell > 0.0 {
                out.push(Move::Dwell { seconds: cycle.dwell });
            }
            out.push(feed_to(at(r), f));
        }
        CycleKind::Peck | CycleKind::ChipBreak => {
            let q = if cycle.peck > 1e-9 { cycle.peck } else { f64::INFINITY };
            let lift = if cycle.kind == CycleKind::ChipBreak { cycle.chip_retract.max(0.0) } else { 0.0 };
            let mut level = r;
            let mut count = 0;
            while level > z + 1e-9 && count < MAX_PECKS {
                let next = (level - q).max(z);
                if cycle.kind == CycleKind::Peck && level < r - 1e-9 {
                    // Re-enter just above the depth already cut.
                    out.push(Move::Rapid { to: at((level + PECK_CLEARANCE).min(r)) });
                }
                out.push(feed_to(at(next), f));
                level = next;
                count += 1;
                if level > z + 1e-9 {
                    let back = if cycle.kind == CycleKind::Peck { r } else { (level + lift).min(r) };
                    out.push(Move::Rapid { to: at(back) });
                }
            }
        }
    }
    let end = cycle.end_z();
    let last_z = out.iter().rev().find_map(Move::target).map_or(r, |p| p.z);
    if end > last_z + 1e-9 {
        out.push(Move::Rapid { to: at(end) });
    }
    out
}
