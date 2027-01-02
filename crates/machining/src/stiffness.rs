//! How far a cutter bends sideways. The cutter is a bar clamped at its shank and loaded at its tip, so
//! it bends by `δ = F·L³ / (3·E·I)`. Its bending stiffness comes from the core of the cutter, not its
//! outer diameter: the flutes cut away material, so the stiff cross-section is a circle of 0.8 times the
//! diameter, with `I = π·d⁴ / 64`.

use std::f64::consts::PI;

use cad_geom::det;
use serde::{Deserialize, Serialize};

/// The share of the diameter the stiff core of a fluted cutter has.
pub const CORE: f64 = 0.8;
/// How far the cutter may bend sideways when a pass has to hold a finished size (mm).
pub const MAX_DEFLECTION: f64 = 0.01;
/// How far a roughing pass lets the cutter bend when nobody says (mm). Roughing leaves stock, so the bend is not
/// a size error; 0.01 mm (the finishing figure) held a 10 mm cutter to 1.7 % of its diameter in the cut. The
/// measurement for this choice is in BERICHT.md; the value is open to the user in the step.
pub const ROUGH_DEFLECTION: f64 = 0.05;

/// What the cutter is made of.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(rename_all = "snake_case")]
pub enum ToolMaterial {
    /// Solid carbide.
    #[default]
    Carbide,
    /// High speed steel.
    Hss,
}

impl ToolMaterial {
    /// Young's modulus (N/mm²): carbide about 600 GPa, high speed steel about 210 GPa.
    pub fn modulus(self) -> f64 {
        match self {
            ToolMaterial::Carbide => 600_000.0,
            ToolMaterial::Hss => 210_000.0,
        }
    }
}

/// The length (mm) the cutter bends over at the place where the force acts. The force of a cut `depth` deep
/// acts in the middle of the cut, `depth / 2` above the tip, so it bends over `length - depth / 2`, the
/// depth at most the flutes' length; never less than half the diameter (a stub does not bend like a bar).
pub fn bending_length(length: f64, depth: f64, diameter: f64) -> f64 {
    (length - 0.5 * depth.max(0.0)).max(0.5 * diameter).min(length)
}

/// The second moment of area (mm⁴) of the core of a cutter of `diameter`.
pub fn core_moment(diameter: f64) -> f64 {
    PI * det::powi(CORE * diameter, 4) / 64.0
}

/// (The stiffness is that of a bar loaded at the tip; use [`bending_length`] for a force that acts higher.)
/// The sideways stiffness (N/mm) of a cutter of `diameter` that reaches `length` out of its holder.
/// `None` where a size is not above 0.
pub fn stiffness(material: ToolMaterial, diameter: f64, length: f64) -> Option<f64> {
    if !(diameter > 0.0) || !(length > 0.0) || !diameter.is_finite() || !length.is_finite() {
        return None;
    }
    Some(3.0 * material.modulus() * core_moment(diameter) / det::powi(length, 3))
}

/// How far (mm) the tip bends under the sideways `force` (N).
pub fn deflection(material: ToolMaterial, diameter: f64, length: f64, force: f64) -> Option<f64> {
    stiffness(material, diameter, length).map(|k| force.abs() / k)
}

/// The largest sideways force (N) that bends the tip by at most `limit` (mm).
pub fn force_limit(material: ToolMaterial, diameter: f64, length: f64, limit: f64) -> Option<f64> {
    stiffness(material, diameter, length).map(|k| k * limit)
}

#[cfg(test)]
mod tests {
    use super::*;

    /// Carbide, 10 mm, 30 mm out of the holder: d = 8 mm, I = π·8⁴/64 = 64π = 201.06 mm⁴,
    /// k = 3·600000·201.06 / 30³ = 13404 N/mm, so 134.04 N bend the tip by 0.01 mm.
    #[test]
    fn a_carbide_cutter_of_10_mm_bends_by_a_hundredth_under_134_newton() {
        assert!((core_moment(10.0) - 64.0 * PI).abs() < 1e-9);
        let k = stiffness(ToolMaterial::Carbide, 10.0, 30.0).unwrap();
        assert!((k - 3.0 * 600_000.0 * 64.0 * PI / 27_000.0).abs() < 1e-6 && (k - 13_404.1).abs() < 0.1, "{k}");
        let limit = force_limit(ToolMaterial::Carbide, 10.0, 30.0, 0.01).unwrap();
        assert!((limit - 134.04).abs() < 0.01, "{limit}");
        assert!((deflection(ToolMaterial::Carbide, 10.0, 30.0, limit).unwrap() - 0.01).abs() < 1e-12);
    }

    /// The force of a 15 mm deep cut acts 7.5 mm above the tip: 30 - 7.5 = 22.5 mm, so the cutter is
    /// (30/22.5)³ = 64/27 = 2.37 times as stiff there: k = 13404.1·64/27 = 31772 N/mm, 317.7 N for 0.01 mm.
    /// Never less than half the diameter.
    #[test]
    fn the_force_acts_in_the_middle_of_the_cut() {
        assert!((bending_length(30.0, 15.0, 10.0) - 22.5).abs() < 1e-12);
        let k = stiffness(ToolMaterial::Carbide, 10.0, bending_length(30.0, 15.0, 10.0)).unwrap();
        assert!((k - 31_772.0).abs() < 1.0 && (force_limit(ToolMaterial::Carbide, 10.0, 22.5, 0.01).unwrap() - 317.7).abs() < 0.1, "{k}");
        assert!((bending_length(30.0, 0.0, 10.0) - 30.0).abs() < 1e-12);
        assert!((bending_length(8.0, 30.0, 10.0) - 5.0).abs() < 1e-12, "a short stub: half the diameter");
        assert!((bending_length(3.0, 1.0, 10.0) - 3.0).abs() < 1e-12, "never longer than the reach");
    }

    /// Steel is 210/600 as stiff; the stiffness falls with the cube of the length and rises with the
    /// fourth power of the diameter.
    #[test]
    fn stiffness_scales_with_material_length_and_diameter() {
        let base = stiffness(ToolMaterial::Carbide, 10.0, 30.0).unwrap();
        assert!((stiffness(ToolMaterial::Hss, 10.0, 30.0).unwrap() / base - 0.35).abs() < 1e-12);
        assert!((stiffness(ToolMaterial::Carbide, 10.0, 60.0).unwrap() / base - 0.125).abs() < 1e-12);
        assert!((stiffness(ToolMaterial::Carbide, 20.0, 30.0).unwrap() / base - 16.0).abs() < 1e-9);
        assert!(stiffness(ToolMaterial::Carbide, 0.0, 30.0).is_none() && stiffness(ToolMaterial::Carbide, 10.0, f64::NAN).is_none());
    }
}
