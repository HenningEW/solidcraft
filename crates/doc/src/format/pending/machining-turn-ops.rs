//! A CAM setup's operations can be the turning operations `turn_face`, `turn_rough`, `turn_finish`,
//! `turn_groove`, `turn_part`, `turn_drill` and `turn_thread` (objects with a `type`, a `name`, a
//! `tool`, `params` and the coolant, written only when such an operation exists). Their `params`
//! hold what is set on the lathe. Every number in them is an expression (a number or text such as
//! `"depth * 2"`, as in the milling operations), a length in the design's unit, an angle in
//! degrees, a speed or a percentage without a unit; a number left out is worked out by the planner.
//! `turn_face`, `turn_rough` and `turn_finish` have `side` (`outside` or `inside`), `direction`
//! (`forward` towards the chuck or `backward`), `strategy`, `relief`, `relief_offset`, `depth`,
//! `allowance`, `allowance_axial`, `feed`, `speed`, `clearance`, `retract`, `lead_in`, `lead_out`,
//! `contour`, `sections` and `face_z`. The others have the parameters of grooving (`orientation`,
//! `from`, `to`, `bottom`, `finish_allowance`, `overlap`, `peck`), parting (`z`, `chamfer`,
//! `slow_from`, `slow_feed_percent`, `pin`), drilling (`kind`, `depth`, `peck`, `dwell`) and thread
//! turning (`diameter`, `pitch`, `length`, `starts`, `infeed`, `passes`, `spring_passes`).
//! A design saved before this has no such operation and needs no transformation. The last release
//! refuses a design saved with this (the newer format number): it warns, opens what it can read and
//! keeps the rest.
