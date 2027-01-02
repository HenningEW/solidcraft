//! Cutting data for roughing, worked out from what the tool's maker says, the material and how firmly
//! the workpiece is held. The maker's cutting speed and feed per tooth are for ordinary milling, with
//! half the cutter in the material; with a small engagement angle the edge stays cooler, so the
//! material's data for trochoidal milling may allow more. Going down into full material everything is
//! slower: only the end cuts, and the chips have no way out.

use std::f64::consts::FRAC_PI_2;

use serde::{Deserialize, Serialize};

use crate::clear::ClearParams;
use crate::cutting::{feed_rate, spindle_speed};
use crate::load::{engagement_for, feed_factor, mean_chip};
use crate::material::{Material, MaterialGroup};
use crate::stiffness::{ROUGH_DEFLECTION, bending_length, deflection};
use crate::tool::{CuttingPreset, Tool};
use crate::{CamError, Result, invalid};
use cad_geom::det::DetMath;

/// Below this feed per tooth an edge rubs instead of cutting (shares of the diameter); rubbing heats
/// it and hardens stainless steel.
const LEAST_FEED: f64 = 0.001;
/// How much of the spindle's power roughing may ask for.
const POWER: f64 = 0.8;
/// The smallest engagement angle the power limit goes down to (radians).
const LEAST_ANGLE: f64 = 0.26;
/// The smallest engagement angle the power limit may go down to (radians, about 0.01 of the cutter's diameter).
const MIN_ANGLE: f64 = 0.05;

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
    /// How far the cutter may bend sideways (mm); absent: [`ROUGH_DEFLECTION`].
    pub max_deflection: Option<f64>,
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
    /// The spindle's power lowered the engagement or the feed per tooth.
    PowerLimited,
    /// The material has no cutting force: power and force are unknown.
    NoForce,
    /// The pass is deeper than the flutes.
    DeeperThanFlutes,
    /// The cutter would bend more than allowed: the engagement was made smaller.
    DeflectionAngle,
    /// Even the smallest engagement bent it too much: the feed per tooth was lowered as well.
    DeflectionFeed,
    /// It bends more than allowed and nothing could be changed (values were typed).
    DeflectionExceeded,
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
    /// What roughing may ask of the spindle at this speed (kW): [`POWER`] of its rating, less below its rated speed.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub power_budget: Option<f64>,
    /// How far the cutter bends under that force (mm), and the limit it was held to.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub deflection: Option<f64>,
    pub deflection_limit: f64,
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
pub fn rough_data(
    tool: &Tool,
    material: Option<&Material>,
    hardness: Option<f64>,
    pace: f64,
    depth: f64,
    typed: &Typed,
    limits: &MachineLimits,
) -> Result<AutoData> {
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
    let catalogue =
        preset.and_then(|p| p.cutting_speed.or_else(|| by_speed(p.spindle_rpm))).or(tool.cutting_speed).or_else(|| by_speed(tool.spindle_rpm));
    let special = preset.is_some_and(|p| p.trochoidal);
    let speed = match (typed.speed, catalogue) {
        (Some(v), _) => v,
        // The maker's own values for trochoidal milling count as they are.
        (None, Some(v)) if special => v * factor,
        (None, Some(v)) => (v + (fastest.unwrap_or(v).max(v) - v) * pace) * factor,
        (None, None) => {
            let start = start.ok_or_else(|| {
                CamError::Invalid("the tool has no cutting speed: enter one in the tool library, or choose a material in the setup".into())
            })?;
            notes.push(AutoNote::FromMaterial);
            start.speed * factor
        }
    };
    let turning = |n: Option<f64>| n.or_else(|| catalogue.and_then(|v| spindle_speed(v, d)));
    let tooth = |feed: Option<f64>, n: Option<f64>| feed.zip(turning(n)).and_then(|(f, n)| crate::cutting::feed_per_tooth(f, tool.flutes, n));
    let listed = preset
        .and_then(|p| p.feed_per_tooth.or_else(|| tooth(p.feed, p.spindle_rpm)))
        .or(tool.feed_per_tooth)
        .or_else(|| tooth(tool.feed, tool.spindle_rpm));
    let at_half = mean_chip(1.0, FRAC_PI_2);
    let mut feed_per_tooth = match (typed.feed_per_tooth, listed) {
        (Some(v), _) | (None, Some(v)) => v,
        (None, None) => {
            let start = start.ok_or_else(|| {
                CamError::Invalid("the tool has no feed per tooth: enter one in the tool library, or choose a material in the setup".into())
            })?;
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
        angle = angle.min(engagement_for((0.5 * d * (1.0 - angle.det_cos())) * (3.0 * d / depth), 0.5 * d));
    }
    let mut chip = feed_per_tooth * at_half * params.chip();
    let turned = |rpm: f64| std::f64::consts::PI * d * rpm / 1000.0;
    let force_at = |chip: f64, angle: f64| material?.force(chip, angle, tool.flutes, depth);
    let asks = |chip: f64, angle: f64, rpm: f64| {
        let force = force_at(chip, angle)?;
        Some((force, Material::power(force, turned(rpm))))
    };
    // The cutter bends sideways under the cutting force: first a smaller engagement, then a thinner chip.
    let limit = typed.max_deflection.filter(|v| *v > 0.0 && v.is_finite()).unwrap_or(ROUGH_DEFLECTION);
    // The bend counts where the force acts: in the middle of the cut, which is at most as deep as the flutes.
    let (tool_material, length) = (tool.tool_material.unwrap_or_default(), bending_length(tool.free_length(), depth.min(tool.flute_length), d));
    let bends = |chip: f64, angle: f64| force_at(chip, angle).and_then(|f| deflection(tool_material, d, length, f));
    if bends(chip, angle).is_some_and(|b| b > limit) {
        if typed.angle.is_none() {
            // The force grows with the angle: bisect the largest one that holds.
            let (mut lo, mut hi) = (0.0, angle);
            for _ in 0..48 {
                let mid = 0.5 * (lo + hi);
                if bends(chip, mid).is_some_and(|b| b > limit) { hi = mid } else { lo = mid }
            }
            angle = lo.max(LEAST_ANGLE.min(angle));
            notes.push(AutoNote::DeflectionAngle);
        }
        if typed.feed_per_tooth.is_none() && bends(chip, angle).is_some_and(|b| b > limit) {
            // The force grows with the chip: bisect the largest chip that holds, not below the rubbing limit.
            let (mut lo, mut hi) = (0.0, chip);
            for _ in 0..48 {
                let mid = 0.5 * (lo + hi);
                if bends(mid, angle).is_some_and(|b| b > limit) { hi = mid } else { lo = mid }
            }
            let least = LEAST_FEED * d * at_half * params.chip();
            let held = lo.max(least).min(chip);
            feed_per_tooth *= held / chip;
            chip = held;
            notes.push(AutoNote::DeflectionFeed);
        }
        if bends(chip, angle).is_some_and(|b| b > limit * (1.0 + 1e-9)) {
            notes.push(AutoNote::DeflectionExceeded);
        }
    }
    if material.is_some() && asks(chip, angle, rpm).is_none() {
        notes.push(AutoNote::NoForce);
    }
    // Power. The spindle gives what it is rated for at its rated speed and, with constant torque, less below it
    // (the machine data holds no torque curve: this is the safe reading). The cutter works with the feed the machine
    // really runs, which is capped (`max_feed`): a thinner chip than the maker's, with a higher specific force. The
    // speed is not lowered for power: at a capped feed a slower spindle only makes the chip thicker. What power
    // cannot hold is taken off the engagement first, then off the feed per tooth.
    let cap = limits.max_feed.unwrap_or(f64::INFINITY);
    let teeth = f64::from(tool.flutes);
    let chip_at = |fz: f64, angle: f64, rpm: f64| {
        let half = feed_rate(fz, tool.flutes, rpm)?.min(cap);
        let along = (half * params.chip() * feed_factor(angle, params.thickest())).min(cap);
        Some(mean_chip(along / (teeth * rpm), angle))
    };
    let power_at = |fz: f64, angle: f64, rpm: f64| {
        let force = force_at(chip_at(fz, angle, rpm)?, angle)?;
        Some(Material::power(force, turned(rpm)))
    };
    let budget = limits.power.map(|p| POWER * p * limits.max_rpm.map_or(1.0, |most| (rpm / most).min(1.0)));
    if let Some(budget) = budget
        && power_at(feed_per_tooth, angle, rpm).is_some_and(|p| p > budget)
    {
        notes.push(AutoNote::PowerLimited);
        if typed.angle.is_none() {
            let (mut lo, mut hi) = (MIN_ANGLE.min(angle), angle);
            for _ in 0..48 {
                let mid = 0.5 * (lo + hi);
                if power_at(feed_per_tooth, mid, rpm).is_some_and(|p| p > budget) { hi = mid } else { lo = mid }
            }
            angle = lo;
        }
        if typed.feed_per_tooth.is_none() && power_at(feed_per_tooth, angle, rpm).is_some_and(|p| p > budget) {
            let (mut lo, mut hi) = (LEAST_FEED * d, feed_per_tooth);
            for _ in 0..48 {
                let mid = 0.5 * (lo + hi);
                if power_at(mid, angle, rpm).is_some_and(|p| p > budget) { hi = mid } else { lo = mid }
            }
            feed_per_tooth = lo;
        }
    }
    // What the cutter really cuts with at the engagement that stays.
    chip = chip_at(feed_per_tooth, angle, rpm).unwrap_or(chip);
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
    let entry_speed = typed
        .entry_speed
        .or(given(|p| p.entry_speed, tool.entry_speed))
        .unwrap_or_else(|| base * between(if tough { [0.4, 0.5, 0.65] } else { [0.7, 0.85, 1.0] }));
    let entry_feed_per_tooth = typed
        .entry_feed_per_tooth
        .or(given(|p| p.entry_feed_per_tooth, tool.entry_feed_per_tooth))
        .unwrap_or_else(|| (feed_per_tooth * between([0.4, 0.55, 0.8])).max(LEAST_FEED * d));
    let mut entry_rpm = spindle_speed(entry_speed, d).ok_or_else(|| CamError::Invalid("the entry's cutting speed must be above 0".into()))?;
    if let Some(most) = limits.max_rpm {
        entry_rpm = entry_rpm.min(most);
    }
    // The feed per tooth counts at the cutter's edge; its centre runs on a smaller circle (0.8 and
    // 1.8 cutter radii in a bore of 1.8 diameters).
    let entry_feed =
        feed_rate(entry_feed_per_tooth, tool.flutes, entry_rpm).ok_or_else(|| CamError::Invalid("the entry's feed must be above 0".into()))? * 0.8
            / 1.8;
    let found = asks(chip, angle, rpm);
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
        power_budget: budget,
        deflection: bends(chip, angle),
        deflection_limit: limit,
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
    use crate::stiffness::{MAX_DEFLECTION, ToolMaterial};
    use crate::tool::ToolKind;
    use cad_geom::det;

    fn tool() -> Tool {
        let mut tool = Tool::new(1, ToolKind::FlatEndmill, 10.0, 30.0);
        tool.flutes = 4;
        tool.presets = vec![
            CuttingPreset {
                name: "C45".into(),
                material: Some("c45".into()),
                cutting_speed: Some(150.0),
                feed_per_tooth: Some(0.05),
                ..Default::default()
            },
            CuttingPreset {
                name: "V2A".into(),
                material: Some("1.4301".into()),
                cutting_speed: Some(80.0),
                feed_per_tooth: Some(0.04),
                ..Default::default()
            },
            CuttingPreset {
                name: "V2A tro".into(),
                material: Some("1.4301".into()),
                trochoidal: true,
                cutting_speed: Some(140.0),
                feed_per_tooth: Some(0.06),
                ..Default::default()
            },
        ];
        tool
    }

    #[test]
    fn roughing_starts_from_the_makers_speed_and_goes_up_with_the_pace() {
        let library = MaterialLibrary::default();
        let (c45, v2a) = (library.find("C45"), library.find("1.4301"));
        assert!(c45.is_some() && v2a.is_some());
        // The bend limit is its own test below: here the cutter may bend freely.
        let loose = Typed { max_deflection: Some(10.0), ..Default::default() };
        let at = |m, hb, pace, limits: &MachineLimits| rough_data(&tool(), m, hb, pace, 15.0, &loose, limits).unwrap();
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

    /// The cutter bends where the force acts, in the middle of the cut: the bar is `L - ap/2` long there. With
    /// `E·I·3 = 3·600000·64π = 3.619115e8 N·mm²` the force for 0.01 mm is `0.01·3.619115e8 / (L - ap/2)³`:
    /// L=30, ap=5: 27.5 mm, 174.02 N; L=40, ap=15: 32.5 mm, 105.43 N; L=60, ap=2: 59 mm, 17.62 N.
    #[test]
    fn the_cutter_is_held_to_the_allowed_bend() {
        let library = MaterialLibrary::default();
        let c45 = library.find("C45");
        let free = MachineLimits::default();
        let strict = Typed { max_deflection: Some(MAX_DEFLECTION), ..Default::default() };
        let hold = |reach: f64, limit: f64| limit * 3.0 * 600_000.0 * 64.0 * std::f64::consts::PI / det::powi(reach, 3);
        assert!((hold(27.5, 0.01) - 174.02).abs() < 0.01 && (hold(32.5, 0.01) - 105.43).abs() < 0.01 && (hold(59.0, 0.01) - 17.62).abs() < 0.01);
        let run = |tool: &Tool, depth: f64, typed: &Typed| rough_data(tool, c45, None, 1.0, depth, typed, &free).unwrap();
        // Free: the force the pace asks for; the limit is set to half of its bend, so the engagement must shrink.
        let wide = run(&tool(), 5.0, &Typed { max_deflection: Some(1.0), ..Default::default() });
        let half = wide.deflection.unwrap() * 0.5;
        let held = run(&tool(), 5.0, &Typed { max_deflection: Some(half), ..Default::default() });
        assert!(held.notes.contains(&AutoNote::DeflectionAngle) && !held.notes.contains(&AutoNote::DeflectionFeed), "{held:?}");
        assert!((held.force.unwrap() - hold(27.5, half)).abs() < 0.01 * hold(27.5, half) && held.angle < wide.angle, "{held:?} {wide:?}");
        assert!((held.deflection.unwrap() - half).abs() < 1e-6 && (held.deflection_limit - half).abs() < 1e-12);
        // The standard limit 0.01 mm: never more.
        let standard = run(&tool(), 5.0, &strict);
        assert!((standard.deflection_limit - 0.01).abs() < 1e-12 && standard.deflection.unwrap() <= 0.01 + 1e-9, "{standard:?}");
        // Steel is 0.35 as stiff, so it takes 0.35 of the force.
        let mut steel = tool();
        steel.tool_material = Some(ToolMaterial::Hss);
        let soft = run(&steel, 5.0, &Typed { max_deflection: Some(half), ..Default::default() });
        assert!((soft.force.unwrap() - 0.35 * hold(27.5, half)).abs() < 0.01 * hold(27.5, half), "{soft:?}");
        // A reach of 60 mm, 2 mm deep: 17.62 N, which the pace's engagement can be cut back to.
        let mut long = tool();
        long.overhang = Some(60.0);
        let weak = run(&long, 2.0, &strict);
        assert!((weak.force.unwrap() - 17.62).abs() < 0.2 && !weak.notes.contains(&AutoNote::DeflectionExceeded), "{weak:?}");
        // 5 mm deep: even the thinnest chip (0.01 mm, the rubbing limit) at the smallest engagement asks for
        // 29.70 N, which bends it 29.70·57.5³/3.619115e8 = 0.0156 mm over 57.5 mm: it says so.
        let thin = run(&long, 5.0, &strict);
        assert!(
            (thin.deflection.unwrap() - 29.70 * det::powi(57.5, 3) / 3.619115e8).abs() < 1e-4 && thin.notes.contains(&AutoNote::DeflectionExceeded),
            "{thin:?}"
        );
        // A deep pass with a 40 mm reach: 105.43 N; the smallest engagement still asks for more, so the chip gets thinner.
        let mut reach = tool();
        reach.overhang = Some(40.0);
        let deep = run(&reach, 15.0, &strict);
        assert!((deep.angle - LEAST_ANGLE).abs() < 1e-12 && deep.notes.contains(&AutoNote::DeflectionFeed), "{deep:?}");
        assert!((deep.force.unwrap() - hold(32.5, 0.01)).abs() < 0.2 && deep.feed_per_tooth < 0.05, "{deep:?}");
        // A typed angle stays; what cannot be held is said.
        let typed = run(&tool(), 15.0, &Typed { angle: Some(1.5), feed_per_tooth: Some(0.05), ..Default::default() });
        assert!((typed.angle - 1.5).abs() < 1e-12 && typed.notes.contains(&AutoNote::DeflectionExceeded), "{typed:?}");
    }

    /// The machine chosen in the setup reaches the cutting data: the same tool on a 0.3 kW engraver and on a 22.4 kW
    /// machining centre. The engraver's power and feed limit cut the engagement and the feed; the centre's do not.
    #[test]
    fn the_machine_changes_the_cutting_data() {
        let library = MaterialLibrary::default();
        let alu = library.find("Aluminium");
        assert!(alu.is_some());
        let mut tool = Tool::new(5, ToolKind::FlatEndmill, 10.0, 25.0);
        tool.flutes = 3;
        tool.overhang = Some(20.0);
        tool.presets = vec![CuttingPreset {
            name: "Alu".into(),
            material: Some("aluminium".into()),
            cutting_speed: Some(400.0),
            feed_per_tooth: Some(0.12),
            ..Default::default()
        }];
        let mini = MachineLimits { max_rpm: Some(12000.0), max_feed: Some(2000.0), power: Some(0.3) };
        let haas = MachineLimits { max_rpm: Some(12000.0), max_feed: Some(21200.0), power: Some(22.4) };
        let run = |limits: &MachineLimits, depth: f64| rough_data(&tool, alu, None, 0.5, depth, &Typed::default(), limits).unwrap();
        for depth in [5.0, 11.0, 16.0] {
            let (a, b) = (run(&mini, depth), run(&haas, depth));
            println!(
                "ap {depth}: mini angle {:.3} rpm {:.0} feed {:.0} power {:?}/{:?} {:?} | haas angle {:.3} rpm {:.0} feed {:.0} power {:?} {:?}",
                a.angle, a.rpm, a.feed, a.power, a.power_budget, a.notes, b.angle, b.rpm, b.feed, b.power, b.notes
            );
            assert!((a.rpm - 12000.0).abs() < 1e-6, "the speed is not lowered for power: {}", a.rpm);
            assert!(a.feed <= 2000.0 + 1e-9 && b.feed > 2000.0, "{} {}", a.feed, b.feed);
            assert!(a.angle <= b.angle + 1e-12, "the engraver never takes more engagement: {} {}", a.angle, b.angle);
            if let (Some(p), Some(budget)) = (a.power, a.power_budget) {
                assert!(p <= budget * (1.0 + 1e-6), "the engraver is held to its power budget: {p} > {budget}");
            }
        }
        // A shallower pass takes more engagement from the engraver's budget.
        assert!(run(&mini, 5.0).angle > run(&mini, 16.0).angle);
        // Without a machine nothing limits by power: the engagement is the material's or the bend's.
        let free = run(&MachineLimits::default(), 16.0);
        assert!(!free.notes.contains(&AutoNote::PowerLimited) && free.power_budget.is_none() && free.angle >= run(&haas, 16.0).angle - 1e-12);
    }

    /// Roughing leaves stock, so its standard bend is the looser [`ROUGH_DEFLECTION`]: with it the same cutter on a strong
    /// machine gets a wider engagement than with the finishing figure, and the limit is still held.
    #[test]
    fn roughing_lets_the_cutter_bend_more_than_finishing() {
        let library = MaterialLibrary::default();
        let alu = library.find("Aluminium");
        let mut tool = Tool::new(5, ToolKind::FlatEndmill, 10.0, 25.0);
        tool.flutes = 3;
        tool.overhang = Some(35.0);
        tool.presets = vec![CuttingPreset {
            name: "Alu".into(),
            material: Some("aluminium".into()),
            cutting_speed: Some(400.0),
            feed_per_tooth: Some(0.12),
            ..Default::default()
        }];
        let haas = MachineLimits { max_rpm: Some(12000.0), max_feed: Some(21200.0), power: Some(22.4) };
        let fine = Typed { max_deflection: Some(MAX_DEFLECTION), ..Default::default() };
        let a = rough_data(&tool, alu, None, 0.5, 16.0, &fine, &haas).unwrap();
        let b = rough_data(&tool, alu, None, 0.5, 16.0, &Typed::default(), &haas).unwrap();
        assert!((b.deflection_limit - ROUGH_DEFLECTION).abs() < 1e-12 && b.deflection.unwrap() <= ROUGH_DEFLECTION + 1e-9, "{b:?}");
        assert!((a.deflection_limit - MAX_DEFLECTION).abs() < 1e-12 && b.angle > 2.0 * a.angle, "{} {}", a.angle, b.angle);
    }

    /// Test.sc's cutter (D10, 3 flutes, 35 mm out of the holder, 16 mm deep, stock to leave 0): the bend limit of 0.01 mm
    /// holds the engagement down on any machine, so a machine with more power only cuts faster, not wider.
    #[test]
    fn a_long_cutter_is_held_by_its_bend_on_every_machine() {
        let library = MaterialLibrary::default();
        let alu = library.find("Aluminium");
        let mut tool = Tool::new(5, ToolKind::FlatEndmill, 10.0, 25.0);
        tool.flutes = 3;
        tool.overhang = Some(35.0);
        tool.presets = vec![CuttingPreset {
            name: "Alu".into(),
            material: Some("aluminium".into()),
            cutting_speed: Some(400.0),
            feed_per_tooth: Some(0.12),
            ..Default::default()
        }];
        let mini = MachineLimits { max_rpm: Some(12000.0), max_feed: Some(2000.0), power: Some(0.3) };
        let haas = MachineLimits { max_rpm: Some(12000.0), max_feed: Some(21200.0), power: Some(22.4) };
        let strict = Typed { max_deflection: Some(MAX_DEFLECTION), ..Default::default() };
        let a = rough_data(&tool, alu, None, 0.5, 16.0, &strict, &mini).unwrap();
        let b = rough_data(&tool, alu, None, 0.5, 16.0, &strict, &haas).unwrap();
        println!("mini {a:?}\nhaas {b:?}");
        assert!(a.notes.contains(&AutoNote::DeflectionAngle) && b.notes.contains(&AutoNote::DeflectionAngle));
        assert!((a.angle - b.angle).abs() < 0.05, "{} {}", a.angle, b.angle);
        assert!(b.feed > 1.5 * a.feed, "{} {}", b.feed, a.feed);
    }
}
