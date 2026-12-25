//! A design's `machining.tools` entries can be turning tools: `kind` also reads `turning_tool`,
//! `grooving_tool`, `parting_tool` and `thread_turning_tool`, and a tool can hold `turning`, an
//! object (written only for such a tool) with `insert` (`code`, `shape`, `clearance`, `tolerance`,
//! `edge_length`, `thickness`, `corner_radius`, `material`, `coating`, `wiper`), `holder` (`style`,
//! `hand`, `approach_angle`, `shank_width`, `shank_height`, `tip_orientation`, `internal`,
//! `min_bore`), `groove_width` and `thread_profile`, each written only when set. Any tool (also a
//! drill) can hold `turret`, `station`, `offset_x` and `offset_z`, its place on a lathe, written
//! only when set. For a turning tool `diameter` and `flute_length` are the size of its
//! shank and of its cutting edge. A setup's `machine_data` can hold `lathe`, an object (written only
//! when something is set) with `driven_tools`, `c_axis`, `y_axis`, `sub_spindle`, `tailstock`,
//! `constant_surface_speed`, `turrets`, `stations_per_turret`, `sub_spindle_max_rpm` and
//! `css_rpm_limit`. A design saved before this has none of them and needs no transformation: every
//! one reads as unset or off. The last release refuses a design saved with this (the newer format
//! number).
