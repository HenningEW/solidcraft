//! A CAM setup can orient its work frame by picks (`wcs_picks`: `z` a planar face or a linear edge
//! as `{"kind": "face"|"edge", body, name, at}`, `x` and `y` linear edges as `{body, name, at}`)
//! with the setup's `wcs_orientation` (`z_and_x`, `z_and_y`, `x_and_y`) and the reversals `flip_x`,
//! `flip_y`, `flip_z`. The resolved frame stays in `tool_axis`, `x_axis` and `wcs`. In such a
//! setup `stock` is a box in work coordinates (relative to the zero), not in the model. Older
//! designs need no transformation: they have no picks and keep their model-axis stock. The last
//! release refuses a design saved with this (the newer format number).
