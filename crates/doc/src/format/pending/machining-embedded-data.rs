//! A CAM setup can hold `machine_data` (a copy of the machine list's entry the setup was worked out
//! with: `id`, `name`, `post`, `rotary_axes`, travel, speeds, `acceleration`, `lookahead`,
//! `block_rate`, changer, coolants, technologies), `machine_source` and `material_source`
//! (`"file"`; absent: `"library"`, where the copy came from). With `material` (already a copy) the
//! design then calculates without the computer's libraries. Written only when set. Older designs
//! need no transformation: without `machine_data` the setup reads its machine from the list. The
//! last release refuses a design saved with this (the newer format number).
