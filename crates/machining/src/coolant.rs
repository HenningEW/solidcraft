//! The coolants an operation can ask for and the machine can give.

use serde::de::{self, Deserializer, Visitor};
use serde::{Deserialize, Serialize, Serializer};

/// What cools an operation. `Water` is the plain flood (water or emulsion from outside), written
/// to a design as `true` like the on/off switch it replaced; every other kind is written by its key.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Hash)]
pub enum Coolant {
    #[default]
    Off,
    /// Water or emulsion from nozzles outside.
    Water,
    /// Water through the spindle and the tool.
    WaterThrough,
    /// Compressed air from outside.
    Air,
    /// Compressed air through the spindle and the tool.
    AirThrough,
    /// High-pressure water from outside.
    HighPressure,
    /// High-pressure water through the spindle and the tool.
    HighPressureThrough,
}

impl Coolant {
    /// Every kind, `Off` first.
    pub const ALL: [Coolant; 7] =
        [Coolant::Off, Coolant::Water, Coolant::WaterThrough, Coolant::Air, Coolant::AirThrough, Coolant::HighPressure, Coolant::HighPressureThrough];

    /// The key a file and the post scripts use.
    pub fn key(self) -> &'static str {
        match self {
            Coolant::Off => "off",
            Coolant::Water => "water",
            Coolant::WaterThrough => "water_through",
            Coolant::Air => "air",
            Coolant::AirThrough => "air_through",
            Coolant::HighPressure => "high_pressure",
            Coolant::HighPressureThrough => "high_pressure_through",
        }
    }

    /// The order a coolant "on" without a kind (`true`, the plain water) is looked up in on a
    /// machine that lacks the water itself: the first kind the machine has.
    pub const STANDARD_ORDER: [Coolant; 6] =
        [Coolant::Water, Coolant::Air, Coolant::HighPressure, Coolant::WaterThrough, Coolant::AirThrough, Coolant::HighPressureThrough];

    pub fn from_key(key: &str) -> Option<Coolant> {
        Coolant::ALL.into_iter().find(|c| c.key() == key)
    }

    pub fn is_off(&self) -> bool {
        *self == Coolant::Off
    }
}

impl Serialize for Coolant {
    fn serialize<S: Serializer>(&self, s: S) -> Result<S::Ok, S::Error> {
        match self {
            Coolant::Water => s.serialize_bool(true),
            Coolant::Off => s.serialize_bool(false),
            other => s.serialize_str(other.key()),
        }
    }
}

impl<'de> Deserialize<'de> for Coolant {
    fn deserialize<D: Deserializer<'de>>(d: D) -> Result<Coolant, D::Error> {
        struct V;
        impl Visitor<'_> for V {
            type Value = Coolant;
            fn expecting(&self, f: &mut std::fmt::Formatter<'_>) -> std::fmt::Result {
                f.write_str("true, false or a coolant key")
            }
            fn visit_bool<E: de::Error>(self, v: bool) -> Result<Coolant, E> {
                Ok(if v { Coolant::Water } else { Coolant::Off })
            }
            fn visit_str<E: de::Error>(self, v: &str) -> Result<Coolant, E> {
                Coolant::from_key(v).ok_or_else(|| E::custom(format!("unknown coolant `{v}`")))
            }
        }
        d.deserialize_any(V)
    }
}

/// Which coolants a machine has. Machine files from before the six kinds keep `flood` as `water`
/// and `through_tool` as `water_through`; `mist` is gone.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq, Serialize, Deserialize)]
#[serde(default)]
pub struct Coolants {
    #[serde(alias = "flood")]
    pub water: bool,
    #[serde(alias = "through_tool")]
    pub water_through: bool,
    pub air: bool,
    pub air_through: bool,
    pub high_pressure: bool,
    pub high_pressure_through: bool,
}

impl Coolants {
    /// Whether the machine can give `coolant`; "off" always.
    pub fn has(&self, coolant: Coolant) -> bool {
        match coolant {
            Coolant::Off => true,
            Coolant::Water => self.water,
            Coolant::WaterThrough => self.water_through,
            Coolant::Air => self.air,
            Coolant::AirThrough => self.air_through,
            Coolant::HighPressure => self.high_pressure,
            Coolant::HighPressureThrough => self.high_pressure_through,
        }
    }

    /// What an operation of this machine can pick: "off" and the kinds the machine has.
    pub fn offered(&self) -> Vec<Coolant> {
        Coolant::ALL.into_iter().filter(|c| self.has(*c)).collect()
    }

    /// What a program for this machine uses when `wanted` is asked for. A kind the machine has stays.
    /// `Water` is also what a plain "coolant on" means (`true`), so a machine without water gives
    /// the first kind it has (see [`Coolant::STANDARD_ORDER`]); any other kind it lacks, and a
    /// machine without any, give `Off`: the program is milled dry rather than refused.
    pub fn resolve(&self, wanted: Coolant) -> Coolant {
        if self.has(wanted) {
            return wanted;
        }
        if wanted == Coolant::Water {
            return Coolant::STANDARD_ORDER.into_iter().find(|c| self.has(*c)).unwrap_or(Coolant::Off);
        }
        Coolant::Off
    }

    pub fn set(&mut self, coolant: Coolant, on: bool) {
        match coolant {
            Coolant::Off => {}
            Coolant::Water => self.water = on,
            Coolant::WaterThrough => self.water_through = on,
            Coolant::Air => self.air = on,
            Coolant::AirThrough => self.air_through = on,
            Coolant::HighPressure => self.high_pressure = on,
            Coolant::HighPressureThrough => self.high_pressure_through = on,
        }
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn a_missing_coolant_falls_back_to_the_next_kind_or_to_none() {
        let air = Coolants { air: true, ..Coolants::default() };
        assert_eq!(air.resolve(Coolant::Water), Coolant::Air, "plain on: the first kind the machine has");
        assert_eq!(air.resolve(Coolant::Air), Coolant::Air);
        assert_eq!(air.resolve(Coolant::WaterThrough), Coolant::Off, "a named kind is never swapped for another");
        assert_eq!(Coolants::default().resolve(Coolant::Water), Coolant::Off);
        assert_eq!(Coolants::default().resolve(Coolant::Off), Coolant::Off);
        let wet = Coolants { water: true, air: true, ..Coolants::default() };
        assert_eq!(wet.resolve(Coolant::Water), Coolant::Water);
    }

    #[test]
    fn an_old_on_off_switch_reads_as_a_kind_and_off_is_written_as_false() {
        assert_eq!(serde_json::to_string(&Coolant::Off).unwrap(), "false");
        assert_eq!(serde_json::from_str::<Option<Coolant>>("true").unwrap(), Some(Coolant::Water));
        assert_eq!(serde_json::from_str::<Option<Coolant>>("false").unwrap(), Some(Coolant::Off));
        assert_eq!(serde_json::from_str::<Option<Coolant>>("null").unwrap(), None);
    }

    #[test]
    fn a_coolant_reads_bools_and_keys_and_writes_water_as_true() {
        let on: Coolant = serde_json::from_str("true").unwrap();
        let off: Coolant = serde_json::from_str("false").unwrap();
        assert_eq!((on, off), (Coolant::Water, Coolant::Off));
        for c in Coolant::ALL.into_iter().filter(|c| *c != Coolant::Water) {
            let text = serde_json::to_string(&c).unwrap();
            assert_eq!(serde_json::from_str::<Coolant>(&text).unwrap(), c);
        }
        assert_eq!(serde_json::to_string(&Coolant::Water).unwrap(), "true");
        assert!(serde_json::from_str::<Coolant>("\"mist\"").is_err());
        assert!(serde_json::from_str::<Coolant>("3").is_err());
    }

    #[test]
    fn a_machine_offers_off_and_what_it_has_and_reads_the_old_names() {
        let old: Coolants = serde_json::from_str(r#"{"flood":true,"mist":true,"through_tool":true}"#).unwrap();
        assert_eq!(old.offered(), [Coolant::Off, Coolant::Water, Coolant::WaterThrough]);
        assert_eq!(Coolants::default().offered(), [Coolant::Off]);
        assert!(Coolants::default().has(Coolant::Off) && !Coolants::default().has(Coolant::Air));
    }
}
