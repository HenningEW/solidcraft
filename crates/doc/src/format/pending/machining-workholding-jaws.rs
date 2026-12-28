//! A setup's `workholding` can hold `jaws`, a whole number from 2 to 12: how many jaws a chuck has. One
//! jaw lies on C0, which points along work X+, and the others follow at equal angles. A design saved
//! before this reads as 0, jaws not stated; one saved with 0 is written without it. The last release warns
//! `jaw_width` and `jaw_height` (mm, default 0, not stated) size one jaw as a box: its width across and its
//! height out from the stock's surface; they are written only when set. The last release warns about the newer
//! format number and takes the chuck as a closed ring.
