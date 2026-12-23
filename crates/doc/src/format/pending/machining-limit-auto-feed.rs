//! A CAM operation's `cut` can hold `limit` (`{geometry, tool: inside|center|outside, open: [edges]}`: the
//! area the tool must not leave, `geometry` a sketch, faces or polygons), `auto_feed` (the feed follows
//! the thickest chip `hmax` of the tool) and `wall_rz` (the roughness asked of a contour's wall), each
//! written only when set. Older designs need no transformation: they have none of these and cut as
//! before. The last release refuses a design saved with them (the newer format number).
