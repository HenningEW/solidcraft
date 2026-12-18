//! Cutting data for roughing, worked out from what the tool's maker says, the material and how firmly
//! the workpiece is held. The maker's cutting speed and feed per tooth are for ordinary milling, with
//! half the cutter in the material; with a small engagement angle the edge stays cooler, so the
//! material's data for trochoidal milling may allow more. Going down into full material everything is
//! slower: only the end cuts, and the chips have no way out.

use std::f64::consts::FRAC_PI_2;

use serde::{Deserialize, Serialize};

use crate::clear::ClearParams;
use crate::cutting::{feed_rate, spindle_speed};
use crate::load::{engagement_for, mean_chip};
use crate::material::{Material, MaterialGroup};
use crate::tool::{CuttingPreset, Tool};
use crate::{CamError, Result, invalid};

/// Below this feed per tooth an edge rubs instead of cutting (shares of the diameter); rubbing heats
/// it and hardens stainless steel.
const LEAST_FEED: f64 = 0.001;
/// How much of the spindle's power roughing may ask for.
const POWER: f64 = 0.8;
/// The smallest engagement angle the power limit goes down to (radians).
const LEAST_ANGLE: f64 = 0.26;

/// What the machine can do, as far as it is known.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct MachineLimits {
    pub max_rpm: Option<f64>,
    /// mm/min
    pub max_feed: Option<f64>,
    /// kW
    pub power: Option<f64>,
}

/// Values the user typed instead of the worked out ones.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct Typed {
    /// Cutting speed (m/min) and feed per tooth (mm).
    pub speed: Option<f64>,
    pub feed_per_tooth: Option<f64>,
    pub entry_speed: Option<f64>,
    pub entry_feed_per_tooth: Option<f64>,
    /// Degrees.
    pub entry_angle: Option<f64>,
    /// The largest engagement angle (radians).
    pub angle: Option<f64>,
}

/// Something about the data the user should know.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum AutoNote {
    /// The setup has no material: only the tool's general data counts.
    NoMaterial,
    /// The tool has no data for the material: its general data was taken.
    NoPreset,
    /// The tool has no data at all: the material's guide values were taken.
    FromMaterial,
    /// The hardness is beyond the material's table.
    HardnessOutside,
    RpmLimited,
    FeedLimited,
    /// The spindle's power lowered the engagement or the speed.
    PowerLimited,
    /// The material has no cutting force: power and force are unknown.
    NoForce,
    /// The pass is deeper than the flutes.
    DeeperThanFlutes,
}

/// Cutting data for roughing.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct AutoData {
    /// Cutting speed (m/min) and spindle speed (rev/min).
    pub speed: f64,
    pub rpm: f64,
    /// The maker's cutting speed it started from.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub catalogue_speed: Option<f64>,
    /// Feed per tooth (mm) and feed (mm/min) with half the cutter in the material: what the feed along
    /// the path is worked out from.
    pub feed_per_tooth: f64,
    pub feed: f64,
    /// The largest engagement angle (radians), and the mean chip it is cut with (mm).
    pub angle: f64,
    pub chip: f64,
    /// Cutting force (N) and power (kW) at that angle.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub force: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub power: Option<f64>,
    pub entry_speed: f64,
    pub entry_rpm: f64,
    pub entry_feed_per_tooth: f64,
    /// The feed of the cutter's centre while it winds down (mm/min).
    pub entry_feed: f64,
    /// Degrees.
    pub entry_angle: f64,
    pub notes: Vec<AutoNote>,
}

/// How deep one roughing pass goes when nobody says: what the maker gives for trochoidal milling, else
/// two diameters, at most the flutes. A deep pass with a small engagement uses the whole edge.
pub fn rough_stepdown(tool: &Tool, material: Option<&str>) -> f64 {
    let preset = material.and_then(|m| tool.preset_for(m, true)).and_then(|i| tool.presets.get(i)).filter(|p| p.trochoidal);
    preset.and_then(|p| p.stepdown).unwrap_or(2.0 * tool.diameter).min(tool.flute_length)
}

/// Cutting data for `tool` in `material` (of `hardness` HB, where measured), `depth` mm per pass, from a
/// gentle (`pace` 0: a weak clamping, a fragile part) to a fast way (1).
pub fn rough_data(tool: &Tool, material: Option<&Material>, hardness: Option<f64>, pace: f64, depth: f64, typed: &Typed, limits: &MachineLimits) -> Result<AutoData> {
    tool.validate()?;
    if !(0.0..=1.0).contains(&pace) || !(depth > 0.0) || !depth.is_finite() {
        return invalid("the pace is between 0 (gentle) and 1 (fast), and the depth above 0");
    }
    let mut notes = Vec::new();
    let d = tool.diameter;
    let params = ClearParams { pace, ..ClearParams::default() };
    let preset: Option<&CuttingPreset> = material.and_then(|m| tool.preset_for(&m.id, true)).and_then(|i| tool.presets.get(i));
    match (material, preset) {
        (None, _) => notes.push(AutoNote::NoMaterial),
        // A tool with only general cutting data has nothing to miss for a material.
        (Some(_), None) if !tool.presets.is_empty() => notes.push(AutoNote::NoPreset),
        _ => {}
    }
    let start = material.and_then(|m| m.start(d, depth, pace));
    let fastest = material.and_then(|m| m.start(d, depth, 1.0)).map(|s| s.speed);
    // The harder the piece, the slower.
    let factor = match (material, hardness) {
        (Some(m), Some(hb)) => match m.speed_factor(hb) {
            Some((f, inside)) => {
                if !inside {
                    notes.push(AutoNote::HardnessOutside);
                }
                f
            }
            None => 1.0,
        },
        _ => 1.0,
    };

    // The maker's data: what the preset says, then the tool's general data.
    let by_speed = |n: Option<f64>| n.and_then(|n| crate::cutting::cutting_speed(n, d));
    let catalogue = preset.and_then(|p| p.cutting_speed.or_else(|| by_speed(p.spindle_rpm))).or(tool.cutting_speed).or_else(|| by_speed(tool.spindle_rpm));
    let special = preset.is_some_and(|p| p.trochoidal);
    let speed = match (typed.speed, catalogue) {
        (Some(v), _) => v,
        // The maker's own values for trochoidal milling count as they are.
        (None, Some(v)) if special => v * factor,
        (None, Some(v)) => (v + (fastest.unwrap_or(v).max(v) - v) * pace) * factor,
        (None, None) => {
            let start = start.ok_or_else(|| CamError::Invalid("the tool has no cutting speed: enter one in the tool library, or choose a material in the setup".into()))?;
            notes.push(AutoNote::FromMaterial);
            start.speed * factor
        }
    };
    let turning = |n: Option<f64>| n.or_else(|| catalogue.and_then(|v| spindle_speed(v, d)));
    let tooth = |feed: Option<f64>, n: Option<f64>| feed.zip(turning(n)).and_then(|(f, n)| crate::cutting::feed_per_tooth(f, tool.flutes, n));
    let listed = preset.and_then(|p| p.feed_per_tooth.or_else(|| tooth(p.feed, p.spindle_rpm))).or(tool.feed_per_tooth).or_else(|| tooth(tool.feed, tool.spindle_rpm));
    let at_half = mean_chip(1.0, FRAC_PI_2);
    let feed_per_tooth = match (typed.feed_per_tooth, listed) {
        (Some(v), _) | (None, Some(v)) => v,
        (None, None) => {
            let start = start.ok_or_else(|| CamError::Invalid("the tool has no feed per tooth: enter one in the tool library, or choose a material in the setup".into()))?;
            if !notes.contains(&AutoNote::FromMaterial) {
                notes.push(AutoNote::FromMaterial);
            }
            start.chip / (at_half * params.chip())
        }
    }
    .max(LEAST_FEED * d);

    let mut rpm = spindle_speed(speed, d).ok_or_else(|| CamError::Invalid("the cutting speed must be above 0".into()))?;
    if let Some(most) = limits.max_rpm
        && rpm > most
    {
        rpm = most;
        notes.push(AutoNote::RpmLimited);
    }
    let mut angle = typed.angle.or(start.map(|s| s.angle)).unwrap_or_else(|| params.angle()).clamp(0.16, 1.5);
    // One engagement for a deeper pass than three diameters is already smaller in the material's data.
    if start.is_none() && depth > 3.0 * d {
        angle = angle.min(engagement_for((0.5 * d * (1.0 - angle.cos())) * (3.0 * d / depth), 0.5 * d));
    }
    let chip = feed_per_tooth * at_half * params.chip();
    let turned = |rpm: f64| std::f64::consts::PI * d * rpm / 1000.0;
    let asks = |angle: f64, rpm: f64| {
        let force = material?.force(chip, angle, tool.flutes, depth)?;
        Some((force, Material::power(force, turned(rpm))))
    };
    if material.is_some() && asks(angle, rpm).is_none() {
        notes.push(AutoNote::NoForce);
    }
    if let (Some((_, power)), Some(spindle)) = (asks(angle, rpm), limits.power)
        && power > POWER * spindle
    {
        // The force grows with the angle: a smaller one first, then a slower spindle.
        notes.push(AutoNote::PowerLimited);
        if typed.angle.is_none() {
            angle = (angle * POWER * spindle / power).max(LEAST_ANGLE.min(angle));
        }
        if let Some((_, power)) = asks(angle, rpm)
            && power > POWER * spindle
        {
            rpm *= POWER * spindle / power;
        }
    }
    let mut feed = feed_rate(feed_per_tooth, tool.flutes, rpm).ok_or_else(|| CamError::Invalid("the feed must be above 0".into()))?;
    if let Some(most) = limits.max_feed
        && feed > most
    {
        feed = most;
        notes.push(AutoNote::FeedLimited);
    }
    if depth > tool.flute_length + 1e-9 {
        notes.push(AutoNote::DeeperThanFlutes);
    }

    // Going down, from gentle over the middle to fast. The shares of an entry against a full slot in
    // tool makers' tables are the fast end; carefully held work goes well below that.
    let between = |v: [f64; 3]| if pace <= 0.5 { v[0] + (v[1] - v[0]) * pace * 2.0 } else { v[1] + (v[2] - v[1]) * (pace * 2.0 - 1.0) };
    let tough = !matches!(material.map(|m| m.group), Some(MaterialGroup::UnalloyedSteel | MaterialGroup::LowAlloySteel));
    let given = |of: fn(&CuttingPreset) -> Option<f64>, general: Option<f64>| preset.and_then(of).or(general);
    let base = turned(rpm).min(catalogue.map_or(f64::INFINITY, |v| v * factor));
    let entry_speed = typed.entry_speed.or(given(|p| p.entry_speed, tool.entry_speed)).unwrap_or_else(|| base * between(if tough { [0.4, 0.5, 0.65] } else { [0.7, 0.85, 1.0] }));
    let entry_feed_per_tooth =
        typed.entry_feed_per_tooth.or(given(|p| p.entry_feed_per_tooth, tool.entry_feed_per_tooth)).unwrap_or_else(|| (feed_per_tooth * between([0.4, 0.55, 0.8])).max(LEAST_FEED * d));
    let mut entry_rpm = spindle_speed(entry_speed, d).ok_or_else(|| CamError::Invalid("the entry's cutting speed must be above 0".into()))?;
    if let Some(most) = limits.max_rpm {
        entry_rpm = entry_rpm.min(most);
    }
    // The feed per tooth counts at the cutter's edge; its centre runs on a smaller circle (0.8 and
    // 1.8 cutter radii in a bore of 1.8 diameters).
    let entry_feed = feed_rate(entry_feed_per_tooth, tool.flutes, entry_rpm).ok_or_else(|| CamError::Invalid("the entry's feed must be above 0".into()))? * 0.8 / 1.8;
    let found = asks(angle, rpm);
    Ok(AutoData {
        speed: turned(rpm),
        rpm,
        catalogue_speed: catalogue,
        feed_per_tooth,
        feed,
        angle,
        chip,
        force: found.map(|f| f.0),
        power: found.map(|f| f.1),
        entry_speed: turned(entry_rpm),
        entry_rpm,
        entry_feed_per_tooth,
        entry_feed: limits.max_feed.map_or(entry_feed, |most| entry_feed.min(most)),
        entry_angle: typed.entry_angle.or(given(|p| p.entry_angle, tool.entry_angle)).unwrap_or(3.0),
        notes,
    })
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::material::MaterialLibrary;
    use crate::tool::ToolKind;

    fn tool() -> Tool {
        let mut tool = Tool::new(1, ToolKind::FlatEndmill, 10.0, 30.0);
        tool.flutes = 4;
        tool.presets = vec![
            CuttingPreset { name: "C45".into(), material: Some("c45".into()), cutting_speed: Some(150.0), feed_per_tooth: Some(0.05), ..Default::default() },
            CuttingPreset { name: "V2A".into(), material: Some("1.4301".into()), cutting_speed: Some(80.0), feed_per_tooth: Some(0.04), ..Default::default() },
            CuttingPreset { name: "V2A tro".into(), material: Some("1.4301".into()), trochoidal: true, cutting_speed: Some(140.0), feed_per_tooth: Some(0.06), ..Default::default() },
        ];
        tool
    }

    #[test]
    fn roughing_starts_from_the_makers_speed_and_goes_up_with_the_pace() {
        let library = MaterialLibrary::default();
        let (c45, v2a) = (library.find("C45"), library.find("1.4301"));
        assert!(c45.is_some() && v2a.is_some());
        let at = |m, hb, pace, limits: &MachineLimits| rough_data(&tool(), m, hb, pace, 15.0, &Typed::default(), limits).unwrap();
        let free = MachineLimits::default();
        let (slow, mid, fast) = (at(c45, None, 0.0, &free), at(c45, None, 0.5, &free), at(c45, None, 1.0, &free));
        assert!((slow.speed - 150.0).abs() < 1e-6 && slow.speed < mid.speed && mid.speed < fast.speed, "{} {} {}", slow.speed, mid.speed, fast.speed);
        assert!(slow.angle < fast.angle && slow.chip < fast.chip && slow.entry_feed < fast.entry_feed);
        // A harder piece is cut slower.
        assert!(at(c45, Some(300.0), 0.5, &free).speed < mid.speed);
        // The maker's trochoidal values stay as they are, whatever the pace.
        assert!((at(v2a, None, 1.0, &free).speed - 140.0).abs() < 1e-6 && (at(v2a, None, 0.0, &free).speed - 140.0).abs() < 1e-6);
        // Going down is slower than the ordinary data, and stainless steel much slower.
        assert!(mid.entry_speed < 150.0 && mid.entry_feed_per_tooth < 0.05);
        assert!(at(v2a, None, 0.5, &free).entry_speed <= 70.0 + 1e-6);
        // The machine bounds it.
        let weak = at(c45, None, 1.0, &MachineLimits { max_rpm: Some(6000.0), max_feed: None, power: Some(0.6) });
        assert!(weak.rpm <= 6000.0 && weak.power.unwrap() <= 0.48 + 1e-9, "{weak:?}");
        assert!(weak.notes.contains(&AutoNote::RpmLimited) && weak.notes.contains(&AutoNote::PowerLimited));
        // What was typed stays.
        let typed = Typed { speed: Some(99.0), entry_feed_per_tooth: Some(0.01), entry_angle: Some(2.0), ..Default::default() };
        let own = rough_data(&tool(), c45, None, 0.5, 15.0, &typed, &free).unwrap();
        assert!((own.speed - 99.0).abs() < 1e-6 && (own.entry_feed_per_tooth - 0.01).abs() < 1e-12 && (own.entry_angle - 2.0).abs() < 1e-12);
        // Without any data there is nothing to start from.
        let bare = Tool::new(1, ToolKind::FlatEndmill, 10.0, 30.0);
        assert!(rough_data(&bare, None, None, 0.5, 10.0, &Typed::default(), &free).is_err());
        assert!(rough_data(&bare, c45, None, 0.5, 10.0, &Typed::default(), &free).unwrap().notes.contains(&AutoNote::FromMaterial));
    }
}
