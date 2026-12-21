//! A CAM setup's operations can also be thread milling (`"type": "thread"`: diameter, pitch,
//! length, hand, climb, radial and spring passes, allowance, lead clearance; its geometry picks
//! holes for internal threads or cylindrical faces for external ones). A design's
//! `machining.tools` entries can be `"kind": "thread_mill"` with the optional numbers
//! `thread_teeth`, `neck_diameter` and `neck_length`. Older designs need no transformation: they
//! hold none of these. The last release refuses a design saved with this (the newer format number).
