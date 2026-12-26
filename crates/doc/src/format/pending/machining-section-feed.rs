//! The `contour` and `chamfer` milling operations of a CAM setup can have `sections` in their
//! `params`: stretches of the contour (by `from` and `to` as lengths along it, by `piece_from` and
//! `piece_to` or by `angle_from` and `angle_to`) that are cut at another `feed` (`mode` `absolute`
//! or `percent` of the operation's feed). They are written only when there are some. A design saved
//! before this has none and needs no transformation. The last release refuses a design saved with
//! this (the newer format number): it warns, opens what it can read and keeps the rest.
