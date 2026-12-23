//! A CAM operation's `cut` can hold `detail` (true: the operation's window shows every field, absent:
//! only the few fields and sliders), and a roughing operation's `params` can hold `max_deflection`
//! (mm, how far the cutter may bend sideways; absent: 0.01). A tool in `machining.tools` can hold
//! `tool_material` (`"carbide"` or `"hss"`; absent: carbide) and `overhang` (mm, how far it reaches out of
//! its holder; absent: its neck length, else its flute length). Older designs need no transformation:
//! every field has a default that keeps their toolpaths as they were. The last release refuses a design
//! saved with this (the newer format number).
