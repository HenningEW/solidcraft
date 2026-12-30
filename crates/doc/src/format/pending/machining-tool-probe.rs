//! A design's `machining.tools` entry can have `kind` `probe`: a touch probe with a ball stylus. It
//! uses the numbers every tool has: `diameter` is the ball's diameter, `flute_length` the stylus
//! length from the ball's tip, `shank_diameter` the stylus shaft and `overall_length` the length
//! from the holder; `offset_x` and `offset_z` hold its calibration (the ball's radius and the length
//! against the nominal ones). No new field is written. The last release refuses a design with this
//! kind (it does not know `probe`), like one saved with any newer tool kind.
