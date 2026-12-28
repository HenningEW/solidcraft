//! The parameters of the turning operations (see [`crate::machining::CamOperation`]): what is set on
//! the lathe. Every number is an [`Expr`], as in the milling operations: a number (mm, degrees or a
//! plain number by context) or an expression with the design's parameters (`depth * 2`); the engine
//! evaluates them when it plans the operation and checks the ranges then, since a range depends on
//! what an expression evaluates to. A number left out is worked out by the planner.

use serde::{Deserialize, Deserializer, Serialize};

use crate::{DocError, Expr, Result};

/// A number or text from JSON as the expression's text (`8` is `"8"`), `null` as none.
pub fn de_opt_expr<'de, D: Deserializer<'de>>(d: D) -> std::result::Result<Option<Expr>, D::Error> {
    #[derive(Deserialize)]
    #[serde(untagged)]
    enum Any {
        Num(f64),
        Text(String),
    }
    Ok(match Option::<Any>::deserialize(d)? {
        None => None,
        Some(Any::Num(v)) if v.is_finite() => Some(Expr::new(format!("{v}"))),
        Some(Any::Num(_)) => return Err(serde::de::Error::custom("a number must be finite")),
        Some(Any::Text(t)) => Some(Expr::new(t)),
    })
}

/// [`de_opt_expr`] for a field that always has a value.
pub fn de_expr<'de, D: Deserializer<'de>>(d: D) -> std::result::Result<Expr, D::Error> {
    de_opt_expr(d)?.ok_or_else(|| serde::de::Error::custom("a value is required"))
}

fn check(e: &Expr, label: &str) -> Result<()> {
    let s = e.as_str().trim();
    if s.is_empty() || s.len() > 4096 {
        return Err(DocError::Invalid(format!("turning: {label} must be a non-empty expression")));
    }
    Ok(())
}

fn check_opt(e: &Option<Expr>, label: &str) -> Result<()> {
    e.as_ref().map_or(Ok(()), |e| check(e, label))
}

fn is_zero(n: &u32) -> bool {
    *n == 0
}

/// Which side of the turning contour is worked.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamTurnSide {
    #[default]
    Outside,
    Inside,
}

/// Which way the tool travels: towards the chuck or away from it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamTurnDirection {
    #[default]
    Forward,
    Backward,
}

/// How a roughing operation takes its material off.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamTurnStrategy {
    #[default]
    Longitudinal,
    ContourParallel,
}

/// What the path does where the insert's edges cannot follow the contour.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamTurnRelief {
    Ignore,
    Follow,
    #[default]
    FollowOffset,
}

/// The kind of a lead of a turning contour.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamTurnLeadKind {
    #[default]
    Auto,
    None,
    Arc,
    Line,
}

/// A lead-in or lead-out of a turning contour; no size: the planner chooses.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CamTurnLead {
    #[serde(default)]
    pub kind: CamTurnLeadKind,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub size: Option<Expr>,
}

/// A section's feed: a value in mm/rev (mm/min for a milling operation) or a percentage of the operation's feed.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "mode", rename_all = "snake_case")]
pub enum CamTurnSectionFeed {
    Absolute {
        #[serde(deserialize_with = "de_expr")]
        value: Expr,
    },
    Percent {
        #[serde(deserialize_with = "de_expr")]
        value: Expr,
    },
}

/// A stretch of a contour with its own direction and/or feed (of a turning operation, and of the milling
/// operations that follow a contour, which take no direction). It is named by lengths along the contour
/// (`from`/`to`, mm), by pieces (`piece_from`/`piece_to`) or by the slope of the contour
/// (`angle_from`/`angle_to`, degrees); exactly one of the three ways.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CamTurnSection {
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub from: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub to: Option<Expr>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub piece_from: Option<u32>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub piece_to: Option<u32>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub angle_from: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub angle_to: Option<Expr>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub direction: Option<CamTurnDirection>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub feed: Option<CamTurnSectionFeed>,
}

/// The most sections an operation holds.
pub const MAX_SECTIONS: usize = 64;

impl CamTurnSection {
    /// The structure of a section (the numbers are checked when they are evaluated).
    pub fn validate(&self, i: usize, direction_allowed: bool) -> Result<()> {
        let bad = |what: &str| Err(DocError::Invalid(format!("section {}: {what}", i + 1)));
        let n = u8::from(self.from.is_some() || self.to.is_some())
            + u8::from(self.piece_from.is_some() || self.piece_to.is_some())
            + u8::from(self.angle_from.is_some() || self.angle_to.is_some());
        if n != 1 {
            return bad("name the stretch by lengths, by pieces or by angles (exactly one way)");
        }
        if (self.from.is_some() != self.to.is_some())
            || (self.piece_from.is_some() != self.piece_to.is_some())
            || (self.angle_from.is_some() != self.angle_to.is_some())
        {
            return bad("give both ends of the stretch");
        }
        if self.direction.is_none() && self.feed.is_none() {
            return bad("it sets neither a direction nor a feed");
        }
        if self.direction.is_some() && !direction_allowed {
            return bad("a milling operation has no direction of travel to set: a section sets the feed");
        }
        for (e, label) in [(&self.from, "from"), (&self.to, "to"), (&self.angle_from, "angle_from"), (&self.angle_to, "angle_to")] {
            check_opt(e, label)?;
        }
        if let Some(CamTurnSectionFeed::Absolute { value } | CamTurnSectionFeed::Percent { value }) = &self.feed {
            check(value, "the section's feed")?;
        }
        Ok(())
    }
}

/// The sections of an operation, structure only.
pub fn validate_sections(sections: &[CamTurnSection], direction_allowed: bool) -> Result<()> {
    if sections.len() > MAX_SECTIONS {
        return Err(DocError::Invalid(format!("at most {MAX_SECTIONS} sections")));
    }
    sections.iter().enumerate().try_for_each(|(i, s)| s.validate(i, direction_allowed))
}

fn relief_offset_default() -> Expr {
    Expr::new("3 deg")
}

/// Parameters of the turning operations facing, roughing and finishing. Every number left out is worked out
/// by the planner.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamTurnParams {
    #[serde(default)]
    pub side: CamTurnSide,
    #[serde(default)]
    pub direction: CamTurnDirection,
    #[serde(default)]
    pub strategy: CamTurnStrategy,
    #[serde(default)]
    pub relief: CamTurnRelief,
    /// The margin of `follow_offset` (an angle, a plain number is degrees).
    #[serde(default = "relief_offset_default", deserialize_with = "de_expr")]
    pub relief_offset: Expr,
    /// Depth of a pass (mm); none: from the insert.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub depth: Option<Expr>,
    /// What is left on the contour (mm): across the axis and along it.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub allowance: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub allowance_axial: Option<Expr>,
    /// Feed per revolution (mm/rev) and cutting speed (m/min); none: from tool and material.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub feed: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub speed: Option<Expr>,
    /// A limit of the spindle speed (rev/min) of this operation (G50 S under constant surface speed); the machine's limits hold besides it.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub rpm_limit: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub clearance: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub retract: Option<Expr>,
    #[serde(default)]
    pub lead_in: CamTurnLead,
    #[serde(default)]
    pub lead_out: CamTurnLead,
    /// The profile pieces to work on (first, last, inclusive); none: the whole finished contour.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contour: Option<[u32; 2]>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sections: Vec<CamTurnSection>,
    /// Z of the face to turn to (facing); none: the end of the part.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub face_z: Option<Expr>,
}

impl Default for CamTurnParams {
    fn default() -> Self {
        CamTurnParams {
            side: CamTurnSide::Outside,
            direction: CamTurnDirection::Forward,
            strategy: CamTurnStrategy::Longitudinal,
            relief: CamTurnRelief::FollowOffset,
            relief_offset: relief_offset_default(),
            depth: None,
            allowance: None,
            allowance_axial: None,
            feed: None,
            speed: None,
            rpm_limit: None,
            clearance: None,
            retract: None,
            lead_in: CamTurnLead::default(),
            lead_out: CamTurnLead::default(),
            contour: None,
            sections: Vec::new(),
            face_z: None,
        }
    }
}

impl CamTurnParams {
    /// The structure: expressions are present, the pieces run from a lower to a higher one, the sections
    /// name their stretch one way. Ranges of the numbers are checked when the engine evaluates them.
    pub fn validate(&self) -> Result<()> {
        check(&self.relief_offset, "the relief offset")?;
        for (e, label) in [
            (&self.depth, "depth"),
            (&self.allowance, "allowance"),
            (&self.allowance_axial, "axial allowance"),
            (&self.feed, "feed"),
            (&self.speed, "speed"),
            (&self.rpm_limit, "rpm limit"),
            (&self.clearance, "clearance"),
            (&self.retract, "retract"),
            (&self.face_z, "face_z"),
            (&self.lead_in.size, "lead-in size"),
            (&self.lead_out.size, "lead-out size"),
        ] {
            check_opt(e, label)?;
        }
        if self.contour.is_some_and(|c| c[0] > c[1]) {
            return Err(DocError::Invalid("turning: the contour range runs from a lower to a higher piece".into()));
        }
        validate_sections(&self.sections, true)
    }
}

/// Whether a groove is cut across the axis (into the outside or the bore) or along it (into the end face).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamGrooveOrientation {
    #[default]
    Radial,
    Axial,
}

/// Grooving: a radial groove in the outside or in a bore, or an axial one in the end face.
///
/// The groove is given by its two walls (`from`, `to`: Z of the walls for a radial groove, radii for an
/// axial one) and its bottom (`bottom`: the diameter of a radial groove, the Z of the floor of an axial
/// one), or by `contour`: the pieces of the part's profile that form it (its walls and its floor).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CamTurnGrooveParams {
    #[serde(default)]
    pub side: CamTurnSide,
    #[serde(default)]
    pub orientation: CamGrooveOrientation,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub contour: Option<[u32; 2]>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub from: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub to: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub bottom: Option<Expr>,
    /// What is left on the two walls (mm) for the finishing cut; 0: none (default 0.1).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub finish_allowance: Option<Expr>,
    /// How much the plunges of a wide groove overlap (mm, default 0.2).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub overlap: Option<Expr>,
    /// Depth of a peck before the tool backs off to break the chip (mm); none: automatic.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub peck: Option<Expr>,
    /// How far the tool backs off at a peck (mm, default 0.5).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub chip_retract: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub feed: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub speed: Option<Expr>,
    /// A limit of the spindle speed (rev/min) of this operation (G50 S under constant surface speed); the machine's limits hold besides it.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub rpm_limit: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub clearance: Option<Expr>,
}

impl CamTurnGrooveParams {
    pub fn validate(&self) -> Result<()> {
        for (e, label) in [
            (&self.from, "from"),
            (&self.to, "to"),
            (&self.bottom, "bottom"),
            (&self.finish_allowance, "finish allowance"),
            (&self.overlap, "overlap"),
            (&self.peck, "peck"),
            (&self.chip_retract, "chip retract"),
            (&self.feed, "feed"),
            (&self.speed, "speed"),
            (&self.rpm_limit, "rpm limit"),
            (&self.clearance, "clearance"),
        ] {
            check_opt(e, label)?;
        }
        if self.contour.is_some_and(|c| c[0] > c[1]) {
            return Err(DocError::Invalid("turning: the contour range runs from a lower to a higher piece".into()));
        }
        if self.contour.is_some() && (self.from.is_some() || self.to.is_some() || self.bottom.is_some()) {
            return Err(DocError::Invalid("turning: a groove is given by its contour pieces, or by `from`, `to` and `bottom`, not both".into()));
        }
        if self.contour.is_none() && (self.from.is_none() || self.to.is_none() || self.bottom.is_none()) {
            return Err(DocError::Invalid("turning: a groove needs `from`, `to` and `bottom`, or its contour pieces".into()));
        }
        Ok(())
    }
}

/// Parting off: the cut that takes the part off the bar.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CamTurnPartParams {
    /// Z of the face the part gets at the cut; none: the end of the part towards the chuck.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub z: Option<Expr>,
    /// A 45° chamfer on the part's edge (mm); none: no chamfer.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub chamfer: Option<Expr>,
    /// From this radius on the feed is cut down (mm); none: twice the insert's width.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub slow_from: Option<Expr>,
    /// The feed there as a percentage of the cutting feed (default 50).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub slow_feed_percent: Option<Expr>,
    /// Stop at this radius and leave a pin that breaks off (mm); none: cut through.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub pin: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub feed: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub speed: Option<Expr>,
    /// A limit of the spindle speed (rev/min) of this operation (G50 S under constant surface speed); the machine's limits hold besides it.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub rpm_limit: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub clearance: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub retract: Option<Expr>,
}

impl CamTurnPartParams {
    pub fn validate(&self) -> Result<()> {
        for (e, label) in [
            (&self.z, "z"),
            (&self.chamfer, "chamfer"),
            (&self.slow_from, "slow_from"),
            (&self.slow_feed_percent, "slow_feed_percent"),
            (&self.pin, "pin"),
            (&self.feed, "feed"),
            (&self.speed, "speed"),
            (&self.rpm_limit, "rpm limit"),
            (&self.clearance, "clearance"),
            (&self.retract, "retract"),
        ] {
            check_opt(e, label)?;
        }
        Ok(())
    }
}

/// What a drill in the spindle does.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamTurnDrillKind {
    /// Spot or centre drilling: one stroke, a short dwell.
    Centre,
    /// Drilling in one stroke.
    #[default]
    Drill,
    /// Deep hole drilling: pecks with a retract to break the chip.
    Deep,
}

/// Drilling along the turning axis (X = 0), from the front face of the stock.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamTurnDrillParams {
    #[serde(default)]
    pub kind: CamTurnDrillKind,
    /// Depth of the full diameter below the start face (mm).
    #[serde(deserialize_with = "de_expr")]
    pub depth: Expr,
    /// Z of the start face; none: the front face of the stock.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub z: Option<Expr>,
    /// The depth of a peck (`deep`; none: the drill's diameter) and the retract after it (mm, default 1).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub peck: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub chip_retract: Option<Expr>,
    /// Dwell at the bottom (seconds).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub dwell: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub feed: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub speed: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub clearance: Option<Expr>,
}

impl CamTurnDrillParams {
    pub fn validate(&self) -> Result<()> {
        check(&self.depth, "depth")?;
        for (e, label) in [
            (&self.z, "z"),
            (&self.peck, "peck"),
            (&self.chip_retract, "chip retract"),
            (&self.dwell, "dwell"),
            (&self.feed, "feed"),
            (&self.speed, "speed"),
            (&self.clearance, "clearance"),
        ] {
            check_opt(e, label)?;
        }
        Ok(())
    }
}

/// How a thread is infed.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamThreadInfeed {
    /// Straight in: both flanks cut.
    Radial,
    /// Along the flank (half the flank angle less a reserve): one flank cuts.
    #[default]
    Flank,
}

/// Thread turning, outside or inside.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
pub struct CamTurnThreadParams {
    #[serde(default)]
    pub side: CamTurnSide,
    /// The nominal (major) diameter (mm).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub diameter: Option<Expr>,
    /// The pitch (mm); none: the tool's pitch, else the ISO coarse pitch of the diameter.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub pitch: Option<Expr>,
    /// Z where the thread starts (at full depth) and its length towards the chuck (mm).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub z: Option<Expr>,
    #[serde(default, deserialize_with = "de_expr_len")]
    pub length: Expr,
    /// Number of starts (default 1).
    #[serde(default, skip_serializing_if = "is_zero")]
    pub starts: u32,
    /// Thread depth (mm); none: from the standard profile.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub depth: Option<Expr>,
    #[serde(default)]
    pub infeed: CamThreadInfeed,
    /// The flank infeed's angle is half the flank angle less this (an angle, default 1°).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub flank_reserve: Option<Expr>,
    /// Number of cutting passes; none: from the depth.
    #[serde(default, skip_serializing_if = "is_zero")]
    pub passes: u32,
    /// Passes at full depth after the last cut (default 1).
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub spring_passes: Option<u32>,
    /// Run-in and run-out (mm): the lead before the first thread and the run past its end; none: twice and once the pitch.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub run_in: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub run_out: Option<Expr>,
    /// Spindle speed (rev/min) of the whole thread (a thread is cut at a fixed speed).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub rpm: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub clearance: Option<Expr>,
}

fn de_expr_len<'de, D: Deserializer<'de>>(d: D) -> std::result::Result<Expr, D::Error> {
    Ok(de_opt_expr(d)?.unwrap_or_default())
}

impl CamTurnThreadParams {
    pub fn validate(&self) -> Result<()> {
        check(&self.length, "length")?;
        for (e, label) in [
            (&self.diameter, "diameter"),
            (&self.pitch, "pitch"),
            (&self.z, "z"),
            (&self.depth, "depth"),
            (&self.flank_reserve, "flank reserve"),
            (&self.run_in, "run-in"),
            (&self.run_out, "run-out"),
            (&self.rpm, "rpm"),
            (&self.clearance, "clearance"),
        ] {
            check_opt(e, label)?;
        }
        if self.starts > 8 || self.passes > 200 || self.spring_passes.is_some_and(|n| n > 20) {
            return Err(DocError::Invalid("turning: a thread has at most 8 starts, 200 passes and 20 spring passes".into()));
        }
        Ok(())
    }
}

// ---------------------------------------------------------------------------------------------
// Driven (live) tools

/// What a driven tool does: drilling or milling on the end face (the C axis positions or interpolates the workpiece) or on the
/// cylinder (radial work, the C angle and Z place the tool).
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum CamDrivenKind {
    /// Axial holes in the end face, as listed or on a bolt circle.
    #[default]
    FaceDrill,
    /// A pocket or a contour in the end face.
    FaceMill,
    /// Radial holes in the cylinder at a Z and a C angle.
    LateralDrill,
    /// A groove or a contour on the unrolled cylinder, a line through `(z, c)` points.
    LateralMill,
}

/// A place on the end face in the work coordinates (mm).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamFacePoint {
    #[serde(deserialize_with = "de_expr")]
    pub x: Expr,
    #[serde(deserialize_with = "de_expr")]
    pub y: Expr,
}

/// A place on the unrolled cylinder: Z along the axis (mm) and the C angle (degrees).
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamLateralPoint {
    #[serde(deserialize_with = "de_expr")]
    pub z: Expr,
    #[serde(deserialize_with = "de_expr")]
    pub c: Expr,
}

/// Holes on a bolt circle: `count` holes on the circle of diameter `pcd` about `center` (default the axis), the first at `start_angle`.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamBoltCircle {
    #[serde(deserialize_with = "de_expr")]
    pub count: Expr,
    #[serde(deserialize_with = "de_expr")]
    pub pcd: Expr,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub start_angle: Option<Expr>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub center: Option<CamFacePoint>,
}

/// The shape milled in the end face.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
#[serde(tag = "shape", rename_all = "snake_case")]
pub enum CamDrivenShape {
    Circle {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        center: Option<CamFacePoint>,
        #[serde(deserialize_with = "de_expr")]
        diameter: Expr,
    },
    Rectangle {
        #[serde(default, skip_serializing_if = "Option::is_none")]
        center: Option<CamFacePoint>,
        #[serde(deserialize_with = "de_expr")]
        width: Expr,
        #[serde(deserialize_with = "de_expr")]
        height: Expr,
        /// Turned about its centre (degrees).
        #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
        angle: Option<Expr>,
    },
    Polygon {
        corners: Vec<CamFacePoint>,
    },
}

/// The most places (holes, corners, line points) one driven operation holds.
pub const MAX_DRIVEN_POINTS: usize = 1000;

/// The parameters of a driven-tool operation; `kind` says which of them apply. Every number is an expression; a feed is mm per minute
/// (a live tool is fed per minute), the speed is the live tool's rev/min.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct CamTurnDrivenParams {
    #[serde(default)]
    pub kind: CamDrivenKind,
    /// Face drilling: the holes (`x`, `y`); and/or `bolt_circle`.
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub holes: Vec<CamFacePoint>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub bolt_circle: Option<CamBoltCircle>,
    /// Lateral drilling: the holes (`z`, `c`); lateral milling: the points of the line (`z`, `c`).
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub places: Vec<CamLateralPoint>,
    /// Face milling: the shape.
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub shape: Option<CamDrivenShape>,
    /// Depth below the face or the surface (mm).
    #[serde(deserialize_with = "de_expr")]
    pub depth: Expr,
    /// Drilling: the depth of a peck and the dwell at the bottom (seconds).
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub peck: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub dwell: Option<Expr>,
    /// The tool's line is this far off the axis along Y (mm); needs a machine with a Y axis. Lateral operations only.
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub y_offset: Option<Expr>,
    /// Face milling: clear the whole shape (`true`) or follow its edge.
    #[serde(default)]
    pub pocket: bool,
    #[serde(default)]
    pub side: crate::machining::CamSide,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub stepdown: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub stepover: Option<Expr>,
    #[serde(default = "yes")]
    pub climb: bool,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub allowance: Option<Expr>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_in: Option<crate::machining::CamLead>,
    #[serde(default, skip_serializing_if = "Option::is_none")]
    pub lead_out: Option<crate::machining::CamLead>,
    #[serde(default, skip_serializing_if = "Vec::is_empty")]
    pub sections: Vec<CamTurnSection>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub feed: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub plunge_feed: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub speed: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub clearance: Option<Expr>,
    #[serde(default, deserialize_with = "de_opt_expr", skip_serializing_if = "Option::is_none")]
    pub retract: Option<Expr>,
}

fn yes() -> bool {
    true
}

impl CamTurnDrivenParams {
    /// A set of parameters of `kind` with the depth `depth`, everything else left out.
    pub fn new(kind: CamDrivenKind, depth: Expr) -> CamTurnDrivenParams {
        CamTurnDrivenParams {
            kind,
            holes: Vec::new(),
            bolt_circle: None,
            places: Vec::new(),
            shape: None,
            depth,
            peck: None,
            dwell: None,
            y_offset: None,
            pocket: false,
            side: crate::machining::CamSide::Inside,
            stepdown: None,
            stepover: None,
            climb: true,
            allowance: None,
            lead_in: None,
            lead_out: None,
            sections: Vec::new(),
            feed: None,
            plunge_feed: None,
            speed: None,
            clearance: None,
            retract: None,
        }
    }

    /// The structure: which places the kind needs, how many, and that every expression is there. The numbers are checked when they are evaluated.
    pub fn validate(&self) -> Result<()> {
        let bad = |what: &str| Err(DocError::Invalid(format!("driven tool: {what}")));
        check(&self.depth, "depth")?;
        for (e, label) in [
            (&self.peck, "peck"),
            (&self.dwell, "dwell"),
            (&self.y_offset, "y_offset"),
            (&self.stepdown, "stepdown"),
            (&self.stepover, "stepover"),
            (&self.allowance, "allowance"),
            (&self.feed, "feed"),
            (&self.plunge_feed, "plunge_feed"),
            (&self.speed, "speed"),
            (&self.clearance, "clearance"),
            (&self.retract, "retract"),
        ] {
            check_opt(e, label)?;
        }
        let face_points = |p: &CamFacePoint| check(&p.x, "x").and(check(&p.y, "y"));
        if self.holes.len() > MAX_DRIVEN_POINTS || self.places.len() > MAX_DRIVEN_POINTS {
            return bad(&format!("at most {MAX_DRIVEN_POINTS} places"));
        }
        self.holes.iter().try_for_each(face_points)?;
        for p in &self.places {
            check(&p.z, "z")?;
            check(&p.c, "c")?;
        }
        if let Some(b) = &self.bolt_circle {
            check(&b.count, "count")?;
            check(&b.pcd, "pcd")?;
            check_opt(&b.start_angle, "start_angle")?;
            b.center.as_ref().map_or(Ok(()), face_points)?;
        }
        match &self.shape {
            Some(CamDrivenShape::Circle { center, diameter }) => {
                check(diameter, "diameter")?;
                center.as_ref().map_or(Ok(()), face_points)?;
            }
            Some(CamDrivenShape::Rectangle { center, width, height, angle }) => {
                check(width, "width")?;
                check(height, "height")?;
                check_opt(angle, "angle")?;
                center.as_ref().map_or(Ok(()), face_points)?;
            }
            Some(CamDrivenShape::Polygon { corners }) => {
                if corners.len() < 3 || corners.len() > MAX_DRIVEN_POINTS {
                    return bad("a polygon has 3 to 1000 corners");
                }
                corners.iter().try_for_each(face_points)?;
            }
            None => {}
        }
        for lead in [&self.lead_in, &self.lead_out].into_iter().flatten() {
            check(&lead.size, "lead size")?;
            check(&lead.extension, "lead extension")?;
        }
        validate_sections(&self.sections, false)?;
        match self.kind {
            CamDrivenKind::FaceDrill => {
                if self.holes.is_empty() && self.bolt_circle.is_none() {
                    return bad("face drilling needs `holes` or a `bolt_circle`");
                }
                if !self.places.is_empty() || self.shape.is_some() || self.y_offset.is_some() {
                    return bad("face drilling takes `holes` and `bolt_circle` only (no `places`, `shape` or `y_offset`)");
                }
            }
            CamDrivenKind::FaceMill => {
                if self.shape.is_none() {
                    return bad("face milling needs a `shape`");
                }
                if !self.holes.is_empty() || !self.places.is_empty() || self.bolt_circle.is_some() || self.y_offset.is_some() {
                    return bad("face milling takes a `shape` only (no `holes`, `places`, `bolt_circle` or `y_offset`)");
                }
            }
            CamDrivenKind::LateralDrill => {
                if self.places.is_empty() {
                    return bad("lateral drilling needs `places` (z and the C angle of each hole)");
                }
                if !self.holes.is_empty() || self.bolt_circle.is_some() || self.shape.is_some() {
                    return bad("lateral drilling takes `places` only (no `holes`, `bolt_circle` or `shape`)");
                }
            }
            CamDrivenKind::LateralMill => {
                if self.places.len() < 2 {
                    return bad("lateral milling needs the 2 or more points of its line in `places`");
                }
                if !self.holes.is_empty() || self.bolt_circle.is_some() || self.shape.is_some() {
                    return bad("lateral milling takes `places` only (no `holes`, `bolt_circle` or `shape`)");
                }
            }
        }
        Ok(())
    }
}
