//! The design's CAM data can list setups and operations hidden in the view (`machining.hidden`:
//! `{"setup": name}` hides a setup's stock, work zero and toolpaths, `{"setup": name, "op": name}`
//! one operation's toolpath). Older designs need no transformation: they hide nothing. The last
//! release refuses a design saved with this (the newer format number).
