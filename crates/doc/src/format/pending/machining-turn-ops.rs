//! A CAM setup's operations can be the turning operations `turn_face`, `turn_rough` and `turn_finish`
//! (objects with a `type`, a `name`, a `tool` and `params`, written only when such an operation
//! exists). Their `params` hold what is set on the lathe: `side` (`outside` or `inside`),
//! `direction` (`forward` towards the chuck or `backward`), `strategy`, `relief`, `relief_offset`,
//! `depth`, `allowance`, `allowance_axial`, `feed`, `speed`, `clearance`, `retract`, `lead_in`,
//! `lead_out`, `contour`, `sections` and `face_z`; a number left out is worked out by the planner.
//! A design saved before this has no such operation and needs no transformation. The last release
//! refuses a design saved with this (the newer format number): it warns, opens what it can read and
//! keeps the rest.
