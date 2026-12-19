//! A roughing operation's `params` can hold `link_feed` (mm/min: the feed of the ways between two places of
//! work; absent: three times the cutting feed), `stay_down` (0 to 1: 0 lifts the tool for every way longer than
//! `link_distance`, 1 keeps it down in cleared ground whatever the distance; absent: 0.3) and `link_distance`
//! (an expression: ways up to this long stay down; absent: two tool radii). Older designs need no
//! transformation: they have none of these and keep the defaults. The last release refuses a design saved with
//! them (the newer format number).
