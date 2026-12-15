//! A CAM operation's `cut` can hold the linking options `stay_down` (true: links inside ground
//! already cleared are made at the cutting level), `lift_height` (an expression: the height a link
//! lifts above the cutting level instead of rising to the retract height) and `lift_at_feed` (true:
//! the sideways move of a lifted link is a feed move). A pocket or adaptive operation's `params`
//! can hold `region` (`"outside"`: clear around the picked outlines, inside the setup's stock
//! outline; absent: `"pocket"`), and a drilling operation's `params` can hold `output`
//! (`"expanded"`: write the holes as single blocks, not as canned cycles; absent: `"cycle"`).
//! Older designs need no transformation: every field has a default that keeps their toolpaths as
//! they were. The last release refuses a design saved with this (the newer format number).
