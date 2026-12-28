//! A fixed size box stock (`stock_spec` of kind `box`) can hold `offset`, three numbers (mm, work X, Y
//! and Z): where the box lies against the part. `[0, 0, 0]` is what it always was: centred on the part's
//! extent in X and Y, its bottom at the part's lowest point. A design saved before this has no `offset`
//! and reads as `[0, 0, 0]`; one saved with `[0, 0, 0]` is written without it. The last release warns
//! about the newer format number and keeps the stock as a box at the centred place.
