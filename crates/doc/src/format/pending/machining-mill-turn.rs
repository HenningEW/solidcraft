//! Milling on a lathe with driven tools, and polar output. A machine (the copy a setup keeps in
//! `machine_data`, and the machine list) can have `lathe.driven_max_rpm` (the highest speed of a
//! driven tool in rev/min, written only when set; a milling operation on a lathe is limited by it
//! and not by the main spindle's `max_spindle_rpm`). The rotary description from the rotary-axes
//! change also has `rotary.polar` (written only when set: the machine can run a path as a radial and
//! a rotary axis; an operation may ask for polar output) and an operation's `orientation` has
//! `output` (`cartesian`, the default, or `polar`; written only when polar). New here: an
//! operation's `orientation` has `approach` (`axial`, the default, or `radial`; written only when
//! radial): with it a milling operation of a setup whose machine has driven tools works on the end
//! face (axial: the tool stands along the turning axis) or on the surface (radial: the tool stands
//! along a radius at the C angle the orientation names). A milling machine ignores it. A design saved
//! before this has none of it and needs no transformation: the operations work as before. The last
//! release refuses a design saved with this (the newer format number): it warns, opens what it can
//! read and keeps the rest.
