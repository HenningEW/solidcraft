//! A CAM contour operation's `side` can be `auto` (besides outside, inside and on): the tool stands on the
//! side of the picked edges where the part has no material, found from the body when the path is planned.
//! For a chain of picked edges `side` (outside or inside, relative to the geometry, not to the direction
//! the edges were picked in) now decides the tool's side; `path_side` only keeps `on`. Older designs need
//! no transformation: they keep `outside` or `inside` as saved. The last release refuses a design saved
//! with `auto` (the newer format number).
