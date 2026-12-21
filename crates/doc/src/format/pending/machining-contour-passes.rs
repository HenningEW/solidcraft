//! A CAM contour operation's `params` can hold `passes` (side passes, the last one on the contour), `pass_step`
//! and `finish_allowance` (lengths), `connect_passes`, `spring_passes` (the last pass run again) and
//! `spring_feed`. Older designs need no transformation: they have none of these and cut the one pass on the
//! contour. The last release refuses a design saved with them (the newer format number).
