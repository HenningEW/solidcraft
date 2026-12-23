//! How far a cutter bends sideways. The cutter is a bar clamped at its shank and loaded at its tip, so
//! it bends by `δ = F·L³ / (3·E·I)`. Its bending stiffness comes from the core of the cutter, not its
//! outer diameter: the flutes cut away material, so the stiff cross-section is a circle of 0.8 times the
//! diameter, with `I = π·d⁴ / 64`.

use std::f64::consts::PI;

use cad_geom::det;
use serde::{Deserialize, Serialize};

/// The share of the diameter the stiff core of a fluted cutter has.
pub const CORE: f64 = 0.8;
/// How far the cutter may bend sideways when nobody says (mm).
pub const MAX_DEFLECTION: f64 = 0.01;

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

/// The second moment of area (mm⁴) of the core of a cutter of `diameter`.
pub fn core_moment(diameter: f64) -> f64 {
    PI * det::powi(CORE * diameter, 4) / 64.0
}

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
