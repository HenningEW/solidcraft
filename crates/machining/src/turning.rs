//! Turning tools: the insert (read from its ISO 1832 code), the holder, where the tool sits in the
//! turret and what a thread or groove tool needs. The data lives in [`crate::Tool::turning`]; no
//! toolpath is worked out here.

use cad_geom::det;
use serde::{Deserialize, Serialize};

use crate::{Result, invalid};

/// The shape letter of an insert (first letter of its ISO code).
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InsertShape {
    /// 85° parallelogram.
    A,
    /// 82° parallelogram.
    B,
    /// 80° rhombic.
    C,
    /// 55° rhombic.
    D,
    /// 75° rhombic.
    E,
    /// 50° rhombic.
    F,
    /// Regular hexagon.
    H,
    /// 55° parallelogram.
    K,
    /// Rectangle.
    L,
    /// 86° rhombic.
    M,
    /// Regular octagon.
    O,
    /// Regular pentagon.
    P,
    /// Round.
    R,
    /// Square.
    S,
    /// Triangle.
    T,
    /// 35° rhombic.
    V,
    /// 80° trigon.
    W,
}

impl InsertShape {
    pub fn from_letter(c: char) -> Option<InsertShape> {
        Some(match c.to_ascii_uppercase() {
            'A' => InsertShape::A,
            'B' => InsertShape::B,
            'C' => InsertShape::C,
            'D' => InsertShape::D,
            'E' => InsertShape::E,
            'F' => InsertShape::F,
            'H' => InsertShape::H,
            'K' => InsertShape::K,
            'L' => InsertShape::L,
            'M' => InsertShape::M,
            'O' => InsertShape::O,
            'P' => InsertShape::P,
            'R' => InsertShape::R,
            'S' => InsertShape::S,
            'T' => InsertShape::T,
            'V' => InsertShape::V,
            'W' => InsertShape::W,
            _ => return None,
        })
    }

    pub fn letter(self) -> char {
        match self {
            InsertShape::A => 'A',
            InsertShape::B => 'B',
            InsertShape::C => 'C',
            InsertShape::D => 'D',
            InsertShape::E => 'E',
            InsertShape::F => 'F',
            InsertShape::H => 'H',
            InsertShape::K => 'K',
            InsertShape::L => 'L',
            InsertShape::M => 'M',
            InsertShape::O => 'O',
            InsertShape::P => 'P',
            InsertShape::R => 'R',
            InsertShape::S => 'S',
            InsertShape::T => 'T',
            InsertShape::V => 'V',
            InsertShape::W => 'W',
        }
    }

    /// The angle at the insert's corner (degrees); `None` for a round insert and for a rectangle,
    /// where it is 90°. Hexagon, octagon and pentagon give their interior angle.
    pub fn point_angle(self) -> Option<f64> {
        Some(match self {
            InsertShape::A => 85.0,
            InsertShape::B => 82.0,
            InsertShape::C | InsertShape::W => 80.0,
            InsertShape::D | InsertShape::K => 55.0,
            InsertShape::E => 75.0,
            InsertShape::F => 50.0,
            InsertShape::H => 120.0,
            InsertShape::L | InsertShape::S => 90.0,
            InsertShape::M => 86.0,
            InsertShape::O => 135.0,
            InsertShape::P => 108.0,
            InsertShape::T => 60.0,
            InsertShape::V => 35.0,
            InsertShape::R => return None,
        })
    }
}

/// What the insert is made of.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum InsertMaterial {
    Carbide,
    Cermet,
    Ceramic,
    /// Cubic boron nitride.
    Cbn,
    /// Polycrystalline diamond.
    Pcd,
    Hss,
}

/// The clearance angle (degrees) the second letter of an ISO code stands for; `O` (a special one)
/// and a letter that is none give `None`.
pub fn clearance_of_letter(c: char) -> Option<f64> {
    Some(match c.to_ascii_uppercase() {
        'A' => 3.0,
        'B' => 5.0,
        'C' => 7.0,
        'D' => 15.0,
        'E' => 20.0,
        'F' => 25.0,
        'G' => 30.0,
        'N' => 0.0,
        'P' => 11.0,
        _ => return None,
    })
}

/// The thickness (mm) the two characters of an ISO code stand for (`04` is 4.76).
pub fn thickness_of_code(code: &str) -> Option<f64> {
    Some(match code {
        "01" => 1.59,
        "T1" => 1.98,
        "02" => 2.38,
        "T2" => 2.78,
        "03" => 3.18,
        "T3" => 3.97,
        "04" => 4.76,
        "05" => 5.56,
        "06" => 6.35,
        "07" => 7.94,
        "09" => 9.52,
        _ => return None,
    })
}

/// What the first nine characters of an ISO 1832 insert code say (`CNMG 12 04 08`).
#[derive(Clone, Debug, PartialEq)]
pub struct InsertCode {
    pub shape: InsertShape,
    /// Clearance angle (degrees); `None` for the special clearance `O`.
    pub clearance: Option<f64>,
    /// The tolerance class letter.
    pub tolerance: char,
    /// The letter for the hole and the chip groove.
    pub kind: char,
    /// The size number: the length of the cutting edge in whole millimetres, for a round insert
    /// its diameter.
    pub edge_length: f64,
    /// Thickness (mm).
    pub thickness: f64,
    /// Corner radius (mm); `None` where the code gives none (`M0`), 0 for a sharp corner (`00`).
    pub corner_radius: Option<f64>,
    /// What follows the nine characters (chip breaker names and the like).
    pub rest: String,
}

/// Read an ISO 1832 insert code: four letters, the size, the thickness, the corner radius, as in
/// `CNMG120408`, `CNMG 12 04 08-PM`, `TNMG160404`. Spaces, `-` and `_` are ignored, case does
/// not matter. `Err` says what is wrong.
pub fn parse_insert_code(code: &str) -> std::result::Result<InsertCode, String> {
    let text: Vec<char> = code.chars().filter(|c| !matches!(c, ' ' | '-' | '_' | '\t')).map(|c| c.to_ascii_uppercase()).collect();
    if text.len() < 9 {
        return Err("an insert code has at least nine characters (for example CNMG120408)".into());
    }
    if !text.iter().all(char::is_ascii_alphanumeric) {
        return Err("an insert code holds letters and digits only".into());
    }
    let shape = InsertShape::from_letter(text[0]).ok_or_else(|| format!("`{}` is no insert shape letter", text[0]))?;
    let clearance = match text[1] {
        'O' => None,
        c => Some(clearance_of_letter(c).ok_or_else(|| format!("`{c}` is no clearance angle letter"))?),
    };
    for c in [text[2], text[3]] {
        if !c.is_ascii_alphabetic() {
            return Err("the third and fourth character of an insert code are letters".into());
        }
    }
    let number = |a: char, b: char| -> Option<f64> { Some(f64::from(a.to_digit(10)? * 10 + b.to_digit(10)?)) };
    let edge_length = number(text[4], text[5]).filter(|n| *n > 0.0).ok_or("the size (fifth and sixth character) is two digits above 0")?;
    let thick: String = text[6..8].iter().collect();
    let thickness = thickness_of_code(&thick).ok_or_else(|| format!("`{thick}` is no thickness code (01 to 09, T1 to T3)"))?;
    let corner_radius = match (text[8], text.get(9).copied()) {
        ('M', Some('0')) => None,
        (a, Some(b)) => Some(number(a, b).ok_or("the corner radius (ninth and tenth character) is two digits, or M0")? / 10.0),
        _ => return Err("the corner radius needs two characters (04 is 0.4 mm, 00 sharp, M0 none)".into()),
    };
    let rest = text.iter().skip(10).collect();
    Ok(InsertCode { shape, clearance, tolerance: text[2], kind: text[3], edge_length, thickness, corner_radius, rest })
}

/// The insert of a turning tool. The numbers can be read from the ISO code ([`Insert::fill_from_code`])
/// and typed over: a value typed is the one that counts.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Insert {
    /// The ISO 1832 code as the maker prints it (`CNMG 12 04 08`); free text for what is no ISO code.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub code: String,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shape: Option<InsertShape>,
    /// Clearance angle (degrees).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub clearance: Option<f64>,
    /// Tolerance class letter.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tolerance: Option<char>,
    /// Length of the cutting edge (mm); for a round insert its diameter.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub edge_length: Option<f64>,
    /// Thickness (mm).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub thickness: Option<f64>,
    /// Radius of the cutting corner (mm).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub corner_radius: Option<f64>,
    /// What the insert is made of; absent: carbide.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub material: Option<InsertMaterial>,
    /// The coating (`TiAlN`, `Al2O3`, ...), free text.
    #[serde(skip_serializing_if = "String::is_empty")]
    pub coating: String,
    /// A wiper insert: smooth at a higher feed.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub wiper: bool,
}

impl Insert {
    /// Fill every number that is still empty from the code. `Err` when the code cannot be read.
    pub fn fill_from_code(&mut self) -> std::result::Result<(), String> {
        let parsed = parse_insert_code(&self.code)?;
        self.shape = self.shape.or(Some(parsed.shape));
        self.clearance = self.clearance.or(parsed.clearance);
        self.tolerance = self.tolerance.or(Some(parsed.tolerance));
        self.edge_length = self.edge_length.or(Some(parsed.edge_length));
        self.thickness = self.thickness.or(Some(parsed.thickness));
        self.corner_radius = self.corner_radius.or(parsed.corner_radius);
        Ok(())
    }

    fn validate(&self) -> Result<()> {
        if self.code.chars().count() > 48 || self.coating.chars().count() > 64 {
            return invalid("an insert's code or coating text is too long");
        }
        if self.edge_length.is_some_and(|v| !(v > 0.0 && v <= 200.0)) || self.thickness.is_some_and(|v| !(v > 0.0 && v <= 50.0)) {
            return invalid("an insert's cutting edge length is above 0 and at most 200 mm, its thickness above 0 and at most 50 mm");
        }
        if self.corner_radius.is_some_and(|v| !(0.0..=20.0).contains(&v)) {
            return invalid("an insert's corner radius is 0 to 20 mm");
        }
        if self.clearance.is_some_and(|v| !(0.0..45.0).contains(&v)) {
            return invalid("an insert's clearance angle is 0 to 45 degrees");
        }
        if self.tolerance.is_some_and(|c| !c.is_ascii_alphabetic()) {
            return invalid("an insert's tolerance class is a letter");
        }
        Ok(())
    }
}

/// How the holder is built.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum HolderStyle {
    /// A straight shank, for outside work.
    Straight,
    /// A shank with an offset head.
    Offset,
    /// A boring bar for inside work.
    BoringBar,
    /// A blade or cartridge held in a block (grooving, parting).
    Blade,
}

/// Which way the tool cuts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum Hand {
    Right,
    Left,
    Neutral,
}

/// The holder of a turning tool.
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct Holder {
    #[serde(skip_serializing_if = "Option::is_none")]
    pub style: Option<HolderStyle>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub hand: Option<Hand>,
    /// The approach angle kappa (degrees): between the cutting edge and the feed direction.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub approach_angle: Option<f64>,
    /// Section of a square or rectangular shank (mm); a round bar uses the tool's `shank_diameter`.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shank_width: Option<f64>,
    #[serde(skip_serializing_if = "Option::is_none")]
    pub shank_height: Option<f64>,
    /// Where the cutting corner sits against the tool centre, 1 to 9 (the tool tip orientation
    /// a control needs for nose radius compensation; 3 is the usual right-hand outside tool).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub tip_orientation: Option<u8>,
    /// The tool can work inside a bore.
    #[serde(skip_serializing_if = "std::ops::Not::not")]
    pub internal: bool,
    /// The smallest bore it fits (mm).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub min_bore: Option<f64>,
}

impl Holder {
    fn validate(&self) -> Result<()> {
        if self.approach_angle.is_some_and(|a| !(a > 0.0 && a < 180.0)) {
            return invalid("a holder's approach angle is between 0 and 180 degrees");
        }
        if [self.shank_width, self.shank_height, self.min_bore].iter().flatten().any(|v| !(*v > 0.0 && *v <= 1000.0)) {
            return invalid("a holder's shank width, shank height and smallest bore are above 0 and at most 1000 mm");
        }
        if self.tip_orientation.is_some_and(|n| !(1..=9).contains(&n)) {
            return invalid("a tool's tip orientation is 1 to 9");
        }
        Ok(())
    }
}

/// The profile a thread tool cuts.
#[derive(Clone, Copy, Debug, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ThreadProfile {
    /// ISO metric, 60°.
    IsoMetric,
    /// Unified (UN), 60°.
    Unified,
    /// Whitworth (BSW, BSP), 55°.
    Whitworth,
    /// Metric trapezoidal (Tr), 30°.
    Trapezoid,
    /// Acme, 29°.
    Acme,
    /// Buttress.
    Buttress,
    /// Another one.
    Other,
}

impl ThreadProfile {
    /// The full flank angle (degrees); `None` for a profile without one angle.
    pub fn angle(self) -> Option<f64> {
        match self {
            ThreadProfile::IsoMetric | ThreadProfile::Unified => Some(60.0),
            ThreadProfile::Whitworth => Some(55.0),
            ThreadProfile::Trapezoid => Some(30.0),
            ThreadProfile::Acme => Some(29.0),
            ThreadProfile::Buttress | ThreadProfile::Other => None,
        }
    }
}

/// The data a turning tool has beyond the common ones of [`crate::Tool`]. The thread pitch is the
/// tool's `pitch`, the reach out of the holder its `overhang`, a round bar's diameter its
/// `shank_diameter`, its place in the turret and its offsets are the tool's `turret`, `station`,
/// `offset_x` and `offset_z` (a drill in the lathe has them too).
#[derive(Clone, Debug, Default, PartialEq, Serialize, Deserialize)]
#[serde(default)]
pub struct TurningData {
    pub insert: Insert,
    pub holder: Holder,
    /// Width of the groove a grooving or parting insert cuts (mm).
    #[serde(skip_serializing_if = "Option::is_none")]
    pub groove_width: Option<f64>,
    /// The profile a thread tool cuts.
    #[serde(skip_serializing_if = "Option::is_none")]
    pub thread_profile: Option<ThreadProfile>,
}

impl TurningData {
    pub fn validate(&self) -> Result<()> {
        self.insert.validate()?;
        self.holder.validate()?;
        if self.groove_width.is_some_and(|w| !(w > 0.0 && w <= 100.0)) {
            return invalid("the width of a grooving insert is above 0 and at most 100 mm");
        }
        Ok(())
    }

    /// The deepest cut one pass may take (mm), estimated from the insert: the effective cutting edge
    /// `ap / sin(kappa)` may use a share of the edge length that depends on the shape (kappa 90°
    /// when the holder gives none): two thirds for the strong shapes (80° and more), a half for the
    /// 55° to 75° ones and the triangle, a third for the slender 35° and 50° ones; a quarter of a
    /// round insert's diameter. Conservative rules of thumb of this program, not a maker's value
    /// (makers publish their own limit for each insert). `None` without the shape and the edge length.
    pub fn max_cut_depth(&self) -> Option<f64> {
        let length = self.insert.edge_length.filter(|l| *l > 0.0)?;
        let shape = self.insert.shape?;
        if shape == InsertShape::R {
            return Some(length * 0.25);
        }
        let share = match shape {
            InsertShape::F | InsertShape::V => 1.0 / 3.0,
            InsertShape::D | InsertShape::E | InsertShape::K | InsertShape::T => 0.5,
            _ => 2.0 / 3.0,
        };
        let kappa = self.holder.approach_angle.filter(|a| *a > 0.0 && *a < 180.0).unwrap_or(90.0);
        Some(length * share * det::sin(kappa.to_radians()))
    }

    /// A size to show where a milling tool has its diameter: the round bar or the larger side of
    /// the shank, else the cutting edge, else 1 mm; and for the flute length the cutting edge
    /// or the groove width.
    pub fn reference_size(&self, shank_diameter: Option<f64>) -> (f64, f64) {
        let shank = shank_diameter.or_else(|| match (self.holder.shank_width, self.holder.shank_height) {
            (Some(w), Some(h)) => Some(w.max(h)),
            (w, h) => w.or(h),
        });
        let edge = self.insert.edge_length.or(self.groove_width);
        (shank.or(edge).unwrap_or(1.0), edge.unwrap_or(1.0))
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn an_iso_code_gives_shape_clearance_size_thickness_and_radius() {
        let c = parse_insert_code("CNMG 12 04 08").unwrap();
        assert_eq!((c.shape, c.clearance, c.tolerance, c.kind), (InsertShape::C, Some(0.0), 'M', 'G'));
        assert_eq!((c.edge_length, c.thickness, c.corner_radius, c.rest.as_str()), (12.0, 4.76, Some(0.8), ""));
        // Case, separators and the maker's chip groove name after the code.
        let t = parse_insert_code("tnmg-160404-pm").unwrap();
        assert_eq!((t.shape, t.edge_length, t.thickness, t.corner_radius, t.rest.as_str()), (InsertShape::T, 16.0, 4.76, Some(0.4), "PM"));
        // A positive insert, a trigon, a round one with a sharp (no) radius.
        let v = parse_insert_code("VCGT160408").unwrap();
        assert_eq!((v.shape, v.clearance, v.edge_length, v.thickness), (InsertShape::V, Some(7.0), 16.0, 4.76));
        assert_eq!(parse_insert_code("DCMT070204").unwrap().thickness, 2.38);
        assert_eq!(parse_insert_code("WNMG080408").unwrap().shape.point_angle(), Some(80.0));
        let r = parse_insert_code("RCMT1204M0").unwrap();
        assert_eq!((r.shape, r.edge_length, r.thickness, r.corner_radius), (InsertShape::R, 12.0, 4.76, None));
        assert_eq!(r.shape.point_angle(), None);
        assert_eq!(parse_insert_code("SNMG120400").unwrap().corner_radius, Some(0.0));
        assert_eq!(parse_insert_code("CCMT09T308").unwrap().thickness, 3.97);
        // The special clearance letter gives none.
        assert_eq!(parse_insert_code("COMT120408").unwrap().clearance, None);
        for (letter, deg) in [('A', 3.0), ('B', 5.0), ('C', 7.0), ('D', 15.0), ('E', 20.0), ('F', 25.0), ('G', 30.0), ('N', 0.0), ('P', 11.0)] {
            assert_eq!(clearance_of_letter(letter), Some(deg));
        }
    }

    #[test]
    fn a_bad_iso_code_says_what_is_wrong_and_never_panics() {
        for bad in [
            "",
            "CNMG",
            "CNMG12040",
            "XNMG120408",
            "CZMG120408",
            "C1MG120408",
            "CNMG1x0408",
            "CNMG120808",
            "CNMG000408",
            "CNMG1204A8",
            "CNMG120408\u{e4}",
            "CNMG12040M",
        ] {
            assert!(parse_insert_code(bad).is_err(), "{bad}");
        }
    }

    #[test]
    fn filling_from_the_code_keeps_what_is_typed() {
        let mut insert = Insert { code: "CNMG120408".into(), edge_length: Some(12.9), ..Insert::default() };
        insert.fill_from_code().unwrap();
        assert_eq!(
            (insert.shape, insert.edge_length, insert.thickness, insert.corner_radius),
            (Some(InsertShape::C), Some(12.9), Some(4.76), Some(0.8))
        );
        assert_eq!(insert.tolerance, Some('M'));
        assert!(Insert { code: "N151.2-300".into(), ..Insert::default() }.fill_from_code().is_err());
    }

    #[test]
    fn the_deepest_cut_comes_from_the_edge_length_the_shape_and_the_approach_angle() {
        let insert = |shape, length| Insert { shape: Some(shape), edge_length: Some(length), ..Insert::default() };
        let mut data = TurningData { insert: insert(InsertShape::C, 12.0), ..TurningData::default() };
        // kappa unknown: 90 degrees, two thirds of 12 mm.
        assert!((data.max_cut_depth().unwrap() - 8.0).abs() < 1e-9);
        data.holder.approach_angle = Some(95.0);
        assert!((data.max_cut_depth().unwrap() - 8.0 * det::sin(95.0_f64.to_radians())).abs() < 1e-9);
        data.holder.approach_angle = Some(45.0);
        assert!((data.max_cut_depth().unwrap() - 8.0 * det::sin(45.0_f64.to_radians())).abs() < 1e-9);
        // The slender shapes take a smaller share of their edge: a V insert of 16 mm edge is far from 2/3.
        data.holder.approach_angle = None;
        for (shape, length, depth) in [
            (InsertShape::W, 8.0, 8.0 * 2.0 / 3.0),
            (InsertShape::S, 12.0, 8.0),
            (InsertShape::D, 15.0, 7.5),
            (InsertShape::T, 16.0, 8.0),
            (InsertShape::V, 16.0, 16.0 / 3.0),
            (InsertShape::R, 12.0, 3.0),
        ] {
            data.insert = insert(shape, length);
            assert!((data.max_cut_depth().unwrap() - depth).abs() < 1e-9, "{shape:?}");
        }
        // Without the shape or the edge nothing is claimed.
        data.insert = Insert { edge_length: Some(12.0), ..Insert::default() };
        assert!(data.max_cut_depth().is_none());
        assert!(TurningData::default().max_cut_depth().is_none());
    }

    #[test]
    fn turning_data_checks_its_numbers_and_round_trips() {
        let data = TurningData {
            insert: Insert {
                code: "CNMG120408".into(),
                shape: Some(InsertShape::C),
                edge_length: Some(12.0),
                material: Some(InsertMaterial::Carbide),
                coating: "TiAlN".into(),
                ..Insert::default()
            },
            holder: Holder {
                style: Some(HolderStyle::Straight),
                hand: Some(Hand::Right),
                approach_angle: Some(95.0),
                shank_width: Some(20.0),
                shank_height: Some(20.0),
                tip_orientation: Some(3),
                ..Holder::default()
            },
            thread_profile: Some(ThreadProfile::IsoMetric),
            ..TurningData::default()
        };
        data.validate().unwrap();
        let text = serde_json::to_string(&data).unwrap();
        assert_eq!(serde_json::from_str::<TurningData>(&text).unwrap(), data);
        assert!(!text.contains("null") && !text.contains("wiper"), "{text}");
        assert_eq!(data.reference_size(None), (20.0, 12.0));
        assert_eq!(data.reference_size(Some(16.0)), (16.0, 12.0));
        assert_eq!(TurningData::default().reference_size(None), (1.0, 1.0));
        let mut bad = data.clone();
        bad.holder.tip_orientation = Some(0);
        assert!(bad.validate().is_err());
        bad.holder.tip_orientation = Some(10);
        assert!(bad.validate().is_err());
        let cases: [(fn(&mut TurningData), &str); 6] = [
            (|d: &mut TurningData| d.holder.approach_angle = Some(180.0), "kappa"),
            (|d: &mut TurningData| d.holder.min_bore = Some(0.0), "bore"),
            (|d: &mut TurningData| d.insert.edge_length = Some(f64::NAN), "edge"),
            (|d: &mut TurningData| d.insert.corner_radius = Some(-1.0), "radius"),
            (|d: &mut TurningData| d.groove_width = Some(0.0), "groove"),
            (|d: &mut TurningData| d.insert.clearance = Some(60.0), "clearance"),
        ];
        for (set, name) in cases {
            let mut x = data.clone();
            set(&mut x);
            assert!(x.validate().is_err(), "{name}");
        }
        // A stored tool of a design that predates it has none of this and reads fine.
        let none: TurningData = serde_json::from_str("{}").unwrap();
        none.validate().unwrap();
    }

    #[test]
    fn any_tool_can_have_a_place_in_the_turret_and_offsets() {
        use crate::{Tool, ToolKind};
        let mut drill = Tool::new(5, ToolKind::Drill, 8.0, 40.0);
        drill.turret = Some(2);
        drill.station = Some(12);
        drill.offset_x = Some(-0.3);
        drill.offset_z = Some(1.25);
        drill.validate().unwrap();
        let text = serde_json::to_string(&drill).unwrap();
        assert_eq!(serde_json::from_str::<Tool>(&text).unwrap(), drill);
        assert!(!serde_json::to_string(&Tool::new(5, ToolKind::Drill, 8.0, 40.0)).unwrap().contains("turret"));
        for set in [
            (|t: &mut Tool| t.turret = Some(0)) as fn(&mut Tool),
            |t| t.station = Some(100),
            |t| t.offset_x = Some(f64::NAN),
            |t| t.offset_z = Some(1.0e5),
        ] {
            let mut t = drill.clone();
            set(&mut t);
            assert!(t.validate().is_err());
        }
    }

    #[test]
    fn thread_profiles_know_their_flank_angle() {
        assert_eq!(ThreadProfile::IsoMetric.angle(), Some(60.0));
        assert_eq!(ThreadProfile::Whitworth.angle(), Some(55.0));
        assert_eq!(ThreadProfile::Trapezoid.angle(), Some(30.0));
        assert_eq!(ThreadProfile::Buttress.angle(), None);
    }
}
