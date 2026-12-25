//! A CAM setup can hold `workholding`, an object (written only when set) that says how the workpiece
//! is held, the same for every technology: `kind` (`chuck`, `collet`, `center`, `vise`, `other`;
//! default `chuck`), `end` (the end of the stock along work Z that is held, `min` or `max`; default
//! `min`), `length` (how far the holder takes hold, mm), `diameter` (the holder's outer diameter, mm)
//! and `body_length` (how far its body reaches behind the stock end, mm; default 0). A design saved
//! before this has none and needs no transformation: the work is not described as held. The last
//! release refuses a design saved with this (the newer format number).
