//! A roughing operation's `params` can hold `area_by_area: true`: each pocket or separate area is finished through
//! all its depths before the next one is begun, instead of level by level. Older designs need no transformation:
//! they have none and keep the order level by level. The last release refuses a design saved with it (the newer
//! format number).
