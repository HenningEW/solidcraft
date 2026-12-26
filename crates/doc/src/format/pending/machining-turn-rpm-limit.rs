//! The turning operations `turn_face`, `turn_rough`, `turn_finish`, `turn_groove` and `turn_part` can have `rpm_limit`
//! in their `params`: an expression (a plain number, rev/min) that limits the spindle speed of that operation
//! (the `G50 S` of constant surface speed), besides the limits of the machine. It is written only when it is set.
//! A design saved before this has none and needs no transformation. The last release refuses a design saved with
//! this (the newer format number): it warns, opens what it can read and keeps the rest.
