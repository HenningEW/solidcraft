//! Rotary axes and tilted work planes (3+2) in CAM. A machine (the copy a setup keeps in
//! `machine_data`, and the machine list) can have `rotary`: `{positioned, fourth, simultaneous, tcp, axes}`
//! (written only when set; a machine without it has no rotary axes), each axis `{name` (one capital
//! letter the machine chooses), `direction` (`x`, `-x`, `y`, `-y`, `z`, `-z` or three numbers: any vector),
//! `kind` (`table` or `head`), `endless`, `min`, `max` (degrees), `offset` (mm: a point on the axis)`}`, as many
//! as the machine has (up to 6), listed from the workpiece to the tool (table axes first). A milling operation's `cut` can have
//! `orientation` (written only when set): `{source` (`angles`, `face` or `untilted`), `angles`
//! (`[{axis, angle}]`, expressions in degrees), `face` (`{body, name, at}`), `solution` (0 or 1), `pivot`
//! (three length expressions)`}`, and a setup can have `default_orientation` of the same shape, which the
//! operations without their own inherit. A design saved before this has none of it and works in the setup's
//! plane. The last release refuses a design saved with this (the newer format number): it warns, opens
//! what it can read and keeps the rest.
