//! A CAM contour operation can hold `lead_in` and `lead_out` (`{kind: none|linear|arc, size,
//! extension}`; no `lead_out` means the same as the lead-in), `overlap`, `compensation` (`tool`:
//! SolidCraft offsets by the tool radius; `control`: the machine does, G41/G42) and `path_side`
//! (`left|right|on`, for chains of picked edges). Contour, pocket and adaptive operations hold
//! `stock_to_leave_axial` (material left on the floor; `stock_to_leave` stays the sideways one).
//! An operation's geometry can be `{"type": "edges", "edges": [...]}`, a chain of picked body
//! edges. Older designs need no transformation: every field has a default that keeps their
//! toolpaths as they were. The last release refuses a design saved with this (the newer format
//! number).
