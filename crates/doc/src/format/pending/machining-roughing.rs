//! A setup can hold an operation of `"type": "rough"`: roughing with `params` `pace` (0 to 1),
//! `climb`, the stocks to leave, `tolerance`, `region`, `rest` (only what the operations before it
//! have left), `step_up`, `entry` (`auto`, `helix`, `ramp`, `open`, `plunge`), `entry_angle`, `taper`
//! and, where typed, `cutting_speed`, `feed_per_tooth`, `entry_speed` and `entry_feed_per_tooth`.
//! Its geometry can be `"model"`: the setup's part. A tool and its presets can hold `entry_speed`,
//! `entry_feed_per_tooth` and `entry_angle`. Older designs need no transformation: they have none of
//! these. The last release refuses a design saved with them (the newer format number).
