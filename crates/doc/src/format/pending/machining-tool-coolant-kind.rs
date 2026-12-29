//! The `coolant` of a tool and of its cutting presets saved in a design (the tools it carries) is no
//! longer only `true` or `false`: it can also be one of `"water_through"`, `"air"`, `"air_through"`,
//! `"high_pressure"` or `"high_pressure_through"` (`true` stays the plain water, which a machine
//! without water replaces by the first kind it has; `false` or no entry means off). Older designs
//! need no transformation: they hold `true`, `false` or nothing. The last release refuses a design
//! saved with this (the newer format number).
