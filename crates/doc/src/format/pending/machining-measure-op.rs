//! A setup's `operations` can hold an operation `{"type": "measure", "name", "tool", "params"}`: a measuring
//! operation for a touch probe (a tool of kind `probe`, see `machining-tool-probe`). `params` is
//! `{kind: edge_x|edge_y|edge_z|circle, position: [x, y, z], from_positive, diameter, inside, travel, feed,
//! clearance, tolerance, target}` with `target` `{"what": "report"}`, `{"what": "origin", "offset": 1..6}` or
//! `{"what": "tool_offset", "tool", "value": "length"|"radius", "wear"}`; every length is a plain millimetre
//! number. A design saved before this has no such operation and needs no transformation. The last release
//! refuses a design with it (it does not know the operation type).
