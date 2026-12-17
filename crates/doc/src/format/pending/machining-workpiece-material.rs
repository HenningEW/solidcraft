//! A CAM setup can hold `material` (a copy of one entry of the material library: `id`, `name`,
//! `aliases`, `group`, `hardness`, `kc1`, `mc`, `range`, `notes`; absent: the material the design
//! gives the setup's bodies) and `hardness` (Brinell, HB; absent: the one the material's data is
//! for). Both are written only when set. Older designs need no transformation: without them the
//! setup takes the design's material. The last release refuses a design saved with this (the newer
//! format number).
