//! What the workpiece is made of, as far as milling needs to know: how hard it is to cut and where
//! cutting data for loops of small engagement starts.
//!
//! The force follows Kienzle: `kc = kc1 * hm^-mc`. `kc1` and `mc` are the values of the VDI 3323
//! material groups (as ISCAR's "Material groups" lists them); the starting ranges for steels and
//! stainless steels are the recommendations for carbide trochoidal mills at three diameters deep
//! (MAPAL, OptiMill-Tro-PM). How the cutting speed follows the Brinell hardness inside one material group
//! is Sandvik Coromant's table for milling ("Metalcutting Technical Guide", D 22). Hardness says
//! little across groups: austenitic steel is as soft as plain steel and cuts far worse, so the group
//! comes first and the hardness corrects it. All of them are starting points: the tool maker's own data comes first.

use std::f64::consts::PI;

use serde::{Deserialize, Serialize};

use crate::load::{engagement_for, mean_chip};
use crate::{Result, invalid};
use cad_geom::det::DetMath;

/// Starting ranges, from gentle to fast.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct CuttingRange {
    /// Cutting speed (m/min).
    pub speed: (f64, f64),
    /// Feed per tooth and width of cut, as shares of the diameter.
    pub feed_per_tooth: (f64, f64),
    pub width: (f64, f64),
}

/// What kind of material it is: how its cutting speed follows its hardness and how deep cuts slow it.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum MaterialGroup {
    UnalloyedSteel,
    LowAlloySteel,
    StainlessSteel,
    Aluminium,
    #[default]
    Other,
}

impl MaterialGroup {
    pub const ALL: [MaterialGroup; 5] =
        [MaterialGroup::Aluminium, MaterialGroup::UnalloyedSteel, MaterialGroup::LowAlloySteel, MaterialGroup::StainlessSteel, MaterialGroup::Other];

    /// The name files and commands use.
    pub fn id(self) -> &'static str {
        match self {
            MaterialGroup::UnalloyedSteel => "unalloyed_steel",
            MaterialGroup::LowAlloySteel => "low_alloy_steel",
            MaterialGroup::StainlessSteel => "stainless_steel",
            MaterialGroup::Aluminium => "aluminium",
            MaterialGroup::Other => "other",
        }
    }

    /// The usual `kc1` and `mc` of the group, to start a new material from.
    pub fn force(self) -> Option<(f64, f64)> {
        match self {
            MaterialGroup::UnalloyedSteel => Some((1500.0, 0.22)),
            MaterialGroup::LowAlloySteel => Some((1725.0, 0.24)),
            MaterialGroup::StainlessSteel => Some((2150.0, 0.20)),
            MaterialGroup::Aluminium => Some((800.0, 0.25)),
            MaterialGroup::Other => None,
        }
    }

    /// Speed factors by the difference to the hardness the data is for (HB).
    fn speeds(self) -> &'static [(f64, f64)] {
        match self {
            MaterialGroup::UnalloyedSteel => &[(-20.0, 1.07), (0.0, 1.0), (20.0, 0.95), (40.0, 0.90)],
            MaterialGroup::LowAlloySteel => {
                &[(-80.0, 1.26), (-60.0, 1.18), (-40.0, 1.12), (-20.0, 1.05), (0.0, 1.0), (20.0, 0.94), (40.0, 0.91), (60.0, 0.86), (80.0, 0.83)]
            }
            MaterialGroup::StainlessSteel => &[(-40.0, 1.21), (-20.0, 1.10), (0.0, 1.0), (20.0, 0.91), (40.0, 0.85), (60.0, 0.79), (80.0, 0.75)],
            MaterialGroup::Aluminium | MaterialGroup::Other => &[],
        }
    }
}

/// One material of the library. A setup keeps its own copy, so a design is complete without the
/// library it came from.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Material {
    /// A stable key (letters, digits, `.`, `-`, `_`): tools' cutting data refers to it.
    pub id: String,
    pub name: String,
    /// Other names it is found by: the standard's number, the short name, trade names.
    #[serde(skip_serializing_if = "Vec::is_empty")]
    pub aliases: Vec<String>,
    pub group: MaterialGroup,
    /// The Brinell hardness the data is for.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hardness: Option<f64>,
    /// Force for a chip of 1 mm² and 1 mm thickness (N/mm²), and how it grows as chips get thinner.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub kc1: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub mc: Option<f64>,
    /// Starting ranges for loops of small engagement. `None`: the tool's own cutting data counts.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub range: Option<CuttingRange>,
    /// Where the values come from, and remarks.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub notes: String,
}

/// The file format version [`MaterialLibrary`] writes.
pub const MATERIALS_FORMAT: u32 = 1;
/// Most materials one library holds.
pub const MAX_MATERIALS: usize = 1024;

/// The material file's content: a version and the materials, ordered by name.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct MaterialLibrary {
    pub format: u32,
    #[serde(default)]
    pub materials: Vec<Material>,
}

/// Names compare without case and spaces.
fn plain(text: &str) -> String {
    text.chars().filter(|c| !c.is_whitespace()).flat_map(char::to_lowercase).collect()
}

/// The materials a library starts with, before its owner changes it.
impl Default for MaterialLibrary {
    fn default() -> Self {
        use MaterialGroup::{Aluminium, LowAlloySteel, StainlessSteel, UnalloyedSteel};
        let range = |speed, feed_per_tooth, width| Some(CuttingRange { speed, feed_per_tooth, width });
        let stainless = range((140.0, 220.0), (0.006, 0.010), (0.05, 0.10));
        let rows: [(&str, &[&str], MaterialGroup, Option<f64>, f64, f64, Option<CuttingRange>); 8] = [
            ("Aluminium", &["Aluminum", "AlMgSi1", "EN AW-6082", "6082", "6061", "EN AW-7075", "7075"], Aluminium, None, 800.0, 0.25, None),
            (
                "S235",
                &["S235JR", "1.0038", "1.0037", "St37", "St37-2"],
                UnalloyedSteel,
                Some(125.0),
                1350.0,
                0.21,
                range((380.0, 520.0), (0.014, 0.020), (0.14, 0.18)),
            ),
            (
                "C45",
                &["C45E", "1.0503", "1.1191", "Ck45"],
                UnalloyedSteel,
                Some(250.0),
                1675.0,
                0.24,
                range((320.0, 460.0), (0.012, 0.018), (0.12, 0.16)),
            ),
            ("42CrMo4", &["1.7225", "42CrMo4+QT"], LowAlloySteel, Some(300.0), 1725.0, 0.24, range((280.0, 380.0), (0.010, 0.016), (0.08, 0.12))),
            ("1.4301", &["X5CrNi18-10", "304"], StainlessSteel, Some(180.0), 2150.0, 0.20, stainless),
            ("1.4305", &["X8CrNiS18-9", "303"], StainlessSteel, Some(180.0), 2150.0, 0.20, stainless),
            ("1.4404", &["X2CrNiMo17-12-2", "316L"], StainlessSteel, Some(180.0), 2150.0, 0.20, stainless),
            ("1.4571", &["X6CrNiMoTi17-12-2", "316Ti"], StainlessSteel, Some(180.0), 2150.0, 0.20, stainless),
        ];
        let materials = rows
            .into_iter()
            .map(|(name, aliases, group, hardness, kc1, mc, range)| Material {
                id: name.to_lowercase(),
                name: name.to_owned(),
                aliases: aliases.iter().map(|a| (*a).to_owned()).collect(),
                group,
                hardness,
                kc1: Some(kc1),
                mc: Some(mc),
                range,
                notes: "kc1.1, mc: ISCAR, VDI 3323 groups".to_owned()
                    + if range.is_some() { "; trochoidal range: MAPAL OptiMill-Tro-PM, 3×D" } else { "" },
            })
            .collect();
        MaterialLibrary { format: MATERIALS_FORMAT, materials }
    }
}

impl MaterialLibrary {
    /// Check the version and every material, and that no name belongs to two of them.
    pub fn validate(&self) -> Result<()> {
        if self.format == 0 || self.format > MATERIALS_FORMAT {
            return invalid(format!("the material library has format {}; this version reads formats up to {MATERIALS_FORMAT}", self.format));
        }
        if self.materials.len() > MAX_MATERIALS {
            return invalid(format!("a material library has at most {MAX_MATERIALS} materials"));
        }
        let mut owner = std::collections::HashMap::new();
        for m in &self.materials {
            m.validate()?;
            for name in m.all_names() {
                if owner.insert(name.clone(), &m.id).is_some_and(|other| other != &m.id) {
                    return invalid(format!("the name `{name}` belongs to two materials"));
                }
            }
        }
        for (i, m) in self.materials.iter().enumerate() {
            if self.materials[..i].iter().any(|o| o.id == m.id) {
                return invalid(format!("material id `{}` appears twice in the library", m.id));
            }
        }
        Ok(())
    }

    /// The material a text names: by key, name or alias, case and spaces aside. `None` rather than
    /// a guess for anything else.
    pub fn find(&self, text: &str) -> Option<&Material> {
        let wanted = plain(text);
        self.materials.iter().find(|m| m.id == text.trim()).or_else(|| self.materials.iter().find(|m| m.all_names().any(|n| n == wanted)))
    }

    /// Add `material`, or replace the one with its id. The materials stay ordered by name.
    pub fn upsert(&mut self, material: Material) -> Result<()> {
        let mut next = self.clone();
        next.materials.retain(|m| m.id != material.id);
        next.materials.push(material);
        next.materials.sort_by(|a, b| a.name.to_lowercase().cmp(&b.name.to_lowercase()).then_with(|| a.id.cmp(&b.id)));
        next.validate()?;
        *self = next;
        Ok(())
    }

    /// Take the material with `id` out; `false` when there was none.
    pub fn remove(&mut self, id: &str) -> bool {
        let before = self.materials.len();
        self.materials.retain(|m| m.id != id);
        self.materials.len() != before
    }
}

/// Cutting data to start from.
#[derive(Clone, Copy, Debug, PartialEq, Serialize, Deserialize)]
pub struct Start {
    /// Cutting speed (m/min).
    pub speed: f64,
    /// Largest engagement angle (radians).
    pub angle: f64,
    /// Mean chip thickness to hold (mm).
    pub chip: f64,
}

/// The key of a material: letters, digits, `.`, `-` and `_`.
pub fn valid_material_id(text: &str) -> bool {
    !text.is_empty() && text.len() <= 64 && text.chars().all(|c| c.is_ascii_alphanumeric() || matches!(c, '.' | '-' | '_'))
}

impl Material {
    fn all_names(&self) -> impl Iterator<Item = String> + '_ {
        std::iter::once(&self.id).chain([&self.name]).chain(&self.aliases).map(|n| plain(n))
    }

    pub fn validate(&self) -> Result<()> {
        if !valid_material_id(&self.id) {
            return invalid("a material id is 1 to 64 letters, digits, `.`, `-` or `_`");
        }
        if self.name.trim().is_empty() || self.name.chars().count() > 128 {
            return invalid("a material needs a name of at most 128 characters");
        }
        if self.aliases.len() > 64 || self.aliases.iter().any(|a| a.trim().is_empty() || a.chars().count() > 128) || self.notes.chars().count() > 1024
        {
            return invalid("a material has at most 64 other names of 1 to 128 characters, and notes of at most 1024");
        }
        if self.hardness.is_some_and(|h| !(10.0..=1000.0).contains(&h)) {
            return invalid("a material's hardness is 10 to 1000 HB");
        }
        if self.kc1.is_some_and(|k| !(10.0..=20_000.0).contains(&k)) || self.mc.is_some_and(|m| !(0.0..=1.0).contains(&m)) {
            return invalid("a material's cutting force kc1.1 is 10 to 20000 N/mm² and its exponent mc 0 to 1");
        }
        if let Some(r) = &self.range {
            let bad = |(a, b): (f64, f64), most: f64| !(a > 0.0) || !(b >= a) || !(b <= most);
            if bad(r.speed, 10_000.0) || bad(r.feed_per_tooth, 0.2) || bad(r.width, 1.0) {
                return invalid(
                    "a material's trochoidal range runs from a smaller to a larger value above 0: speed to 10000 m/min, feed per tooth to 20 % and width to 100 % of the diameter",
                );
            }
        }
        Ok(())
    }

    /// Cutting data for a cutter of `diameter` at `depth` per pass, from gentle (`pace` 0) to fast (1).
    /// Deeper than three diameters everything gets smaller; shallower cuts are not pushed.
    pub fn start(&self, diameter: f64, depth: f64, pace: f64) -> Option<Start> {
        let r = self.range.as_ref()?;
        if !(diameter > 0.0) || !(depth > 0.0) {
            return None;
        }
        let at = |(a, b): (f64, f64)| a + (b - a) * pace.clamp(0.0, 1.0);
        // For 3, 4 and 5 diameters deep.
        let deep = |v: [f64; 3]| {
            let t = (depth / diameter - 3.0).clamp(0.0, 2.0);
            if t <= 1.0 { v[0] + (v[1] - v[0]) * t } else { v[1] + (v[2] - v[1]) * (t - 1.0) }
        };
        let angle = engagement_for(at(r.width) * diameter * deep([1.0, 0.9, 0.8]), diameter * 0.5);
        let recommended = engagement_for(at(r.width) * diameter, diameter * 0.5);
        Some(Start {
            speed: at(r.speed) * deep(if self.group == MaterialGroup::StainlessSteel { [1.0, 0.92, 0.8] } else { [1.0, 0.85, 0.6] }),
            angle,
            chip: mean_chip(at(r.feed_per_tooth) * diameter, recommended) * deep([1.0, 0.94, 0.87]),
        })
    }

    /// What to multiply the cutting speed by for a workpiece of `hardness` (HB), and whether the table
    /// covers it: beyond its ends the last factor stays, and a much harder piece is another material.
    pub fn speed_factor(&self, hardness: f64) -> Option<(f64, bool)> {
        let table = self.group.speeds();
        let (by, first, last) = (hardness - self.hardness?, table.first()?, table.last()?);
        if !by.is_finite() {
            return None;
        }
        let inside = (first.0..=last.0).contains(&by);
        let by = by.clamp(first.0, last.0);
        let pair = table.windows(2).find(|w| by <= w[1].0)?;
        Some((pair[0].1 + (pair[1].1 - pair[0].1) * (by - pair[0].0) / (pair[1].0 - pair[0].0), inside))
    }

    /// Force per chip section (N/mm²) at mean chip `chip` (mm).
    pub fn specific_force(&self, chip: f64) -> Option<f64> {
        Some(self.kc1? * chip.max(1e-3).det_powf(-self.mc?))
    }

    /// The mean cutting force along the cutter's edge (N), all teeth together: `angle` of the cutter
    /// with `flutes` teeth stands in material `depth` deep.
    pub fn force(&self, chip: f64, angle: f64, flutes: u32, depth: f64) -> Option<f64> {
        Some(self.specific_force(chip)? * chip * depth * f64::from(flutes) * angle / (2.0 * PI))
    }

    /// The power at the cutter (kW) for that force at `speed` (m/min).
    pub fn power(force: f64, speed: f64) -> f64 {
        force * speed / 60_000.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn material(text: &str) -> Material {
        MaterialLibrary::default().find(text).unwrap().clone()
    }

    #[test]
    fn materials_are_found_by_any_name_and_never_guessed() {
        let library = MaterialLibrary::default();
        library.validate().unwrap();
        for (text, id) in [("X5CrNi18-10", "1.4301"), (" 42 crmo4 ", "42crmo4"), ("St37-2", "s235"), ("1.4571", "1.4571"), ("Aluminum", "aluminium")]
        {
            assert_eq!(library.find(text).map(|m| m.id.as_str()), Some(id), "{text}");
        }
        assert!(library.find("Steel").is_none() && library.find("").is_none());
        let again: MaterialLibrary = serde_json::from_str(&serde_json::to_string(&library).unwrap()).unwrap();
        assert_eq!(again, library);
    }

    #[test]
    fn own_materials_are_added_changed_and_checked() {
        let mut library = MaterialLibrary::default();
        let brass = Material { id: "ms58".into(), name: "Ms58".into(), aliases: vec!["CuZn39Pb3".into()], ..Material::default() };
        library.upsert(brass.clone()).unwrap();
        assert_eq!(library.find("cuzn39pb3").map(|m| m.id.as_str()), Some("ms58"));
        assert_eq!((brass.specific_force(0.1), brass.speed_factor(100.0), brass.start(10.0, 10.0, 0.5)), (None, None, None));
        library.upsert(Material { kc1: Some(700.0), ..brass.clone() }).unwrap();
        assert_eq!(library.materials.len(), 9);
        for bad in [
            Material { id: "a b".into(), ..brass.clone() },
            Material { id: "x".into(), aliases: vec!["304".into()], ..brass.clone() },
            Material { hardness: Some(f64::NAN), ..brass.clone() },
            Material { range: Some(CuttingRange { speed: (200.0, 100.0), feed_per_tooth: (0.01, 0.02), width: (0.1, 0.1) }), ..brass },
        ] {
            assert!(library.upsert(bad.clone()).is_err(), "{bad:?}");
        }
        assert_eq!(library.materials.len(), 9, "a refused one changes nothing");
        assert!(library.remove("ms58") && !library.remove("ms58"));
    }

    #[test]
    fn the_power_is_the_removal_rate_times_the_specific_force() {
        // 42CrMo4, 12 mm cutter with 5 teeth, fz 0.144 mm, ae 1.2 mm, ap 32 mm, vc 375 m/min.
        let m = material("42CrMo4");
        let (d, z, fz, ae, ap, vc) = (12.0, 5, 0.144, 1.2, 32.0, 375.0);
        let angle = engagement_for(ae, d / 2.0);
        let chip = mean_chip(fz, angle);
        assert!((chip - 0.0448).abs() < 2e-4, "{chip}");
        let vf = fz * f64::from(z) * vc * 1000.0 / (PI * d);
        let by_volume = ap * ae * vf * m.specific_force(chip).unwrap() / 60.0e6;
        let by_force = Material::power(m.force(chip, angle, z, ap).unwrap(), vc);
        assert!((by_volume - by_force).abs() < 1e-9 * by_volume, "{by_volume} {by_force}");
    }

    #[test]
    fn the_speed_follows_the_hardness_inside_the_table_only() {
        let alloyed = material("42CrMo4");
        assert_eq!(alloyed.speed_factor(300.0), Some((1.0, true)));
        let (f, inside) = alloyed.speed_factor(250.0).unwrap();
        assert!((f - 1.15).abs() < 1e-9 && inside, "{f}");
        assert_eq!(alloyed.speed_factor(450.0), Some((0.83, false)));
        assert_eq!(alloyed.speed_factor(f64::NAN), None);
        assert_eq!(material("1.4301").speed_factor(220.0), Some((0.85, true)));
        assert_eq!(material("Aluminium").speed_factor(100.0), None);
    }

    #[test]
    fn deeper_and_gentler_both_load_less() {
        for m in &MaterialLibrary::default().materials {
            let Some(mid) = m.start(10.0, 20.0, 0.5) else { continue };
            for less in [m.start(10.0, 45.0, 0.5), m.start(10.0, 20.0, 0.0)] {
                let less = less.unwrap();
                assert!(less.speed < mid.speed && less.angle < mid.angle && less.chip < mid.chip, "{}", m.id);
            }
        }
    }
}
