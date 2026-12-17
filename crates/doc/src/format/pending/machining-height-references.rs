//! The `cut` of a CAM operation can hold `from`: what each of its heights (`clearance`, `retract`,
//! `top`, `bottom`) is measured from: `zero`, `stock_top`, `stock_bottom`, `model_top`,
//! `model_bottom`, `geometry`, `top`, `bottom`, `retract` or `{"point": ..}` (a picked face, a point of
//! an edge, or a fixed point). The height itself is then the distance above that. It is written only
//! when a height is not measured from the work zero. Older designs need no transformation: without
//! it every height counts from the work zero, as before. The last release refuses a design saved
//! with this (the newer format number).
