//! A `coolant` of a design's machining operations is no longer only `true`: it can also be one of
//! `"water_through"`, `"air"`, `"air_through"`, `"high_pressure"` or `"high_pressure_through"`
//! (`true` stays the plain water from outside, `false` or no entry means off). Older designs need no
//! transformation: they hold `true` or nothing. The last release refuses a design saved with this
//! (the newer format number).
