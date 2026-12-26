//! A tool of the library can be a driven (live) tool: the tool record has `driven: true` (written
//! only when set; a tool without it is not driven). A CAM setup's operations can be `turn_driven`
//! operations (an object with a `type`, a `name`, a `tool`, `params` and the coolant, written only
//! when such an operation exists). Their `params` hold a `kind` (`face_drill`, `face_mill`,
//! `lateral_drill` or `lateral_mill`) and what that kind needs, every number an expression (a length
//! in the design's unit, an angle in degrees, a feed in length per minute, a speed in rev/min):
//! `holes` (`x`, `y`) and `bolt_circle` (`count`, `pcd`, `start_angle`, `center`) on the end face,
//! `places` (`z`, `c`) on the cylinder, a `shape` (`circle`, `rectangle` or `polygon`) for face
//! milling, `depth`, `peck`, `dwell`, `y_offset`, `pocket`, `side`, `stepdown`, `stepover`, `climb`,
//! `allowance`, `lead_in`, `lead_out`, `sections`, `feed`, `plunge_feed`, `speed`, `clearance` and
//! `retract`. A design saved before this has no such tool or operation and needs no transformation.
//! The last release refuses a design saved with this (the newer format number): it warns, opens
//! what it can read and keeps the rest.
