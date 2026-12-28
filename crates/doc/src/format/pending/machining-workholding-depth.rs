//! A setup's `workholding` can hold `depth` (mm): the second side of a rectangular holder's footprint,
//! a vise, whose `diameter` is then its width across the jaws. A round holder has none (0). A design
//! saved before this reads as 0, a round holder as it was; one saved with 0 is written without it. The
//! last release warns about the newer format number and takes a vise as a round holder of its width.
