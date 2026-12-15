//! A design's `machining.tools` entries can be more kinds of tool and carry more data. `kind`
//! also reads `bull_endmill`, `chamfer_mill`, `face_mill`, `spot_drill` and `tap` (besides
//! `flat_endmill`, `ball_endmill`, `drill`), and a tool can hold the optional numbers
//! `cutting_speed` (m/min), `feed_per_tooth` (mm), `coolant`, `overall_length`, `shank_diameter`,
//! `corner_radius`, `tip_angle`, `tip_diameter` and `pitch`, each written only when set. A design
//! saved before this has none of them and needs no transformation: every one reads as unset. The
//! last release refuses a design saved with this (the newer format number), like one with milling data.
