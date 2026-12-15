//! A CAM setup's operations can also be drilling (`"type": "drill"`: cycle, depth mode, peck,
//! chip-break lift, dwell, order, return to the R plane) and chamfering (`"type": "chamfer"`:
//! width, tip offset, side, climb, tolerance), and an operation's geometry can be
//! `{"type": "holes", ...}`: holes picked by a face of their wall (`seeds`, each with
//! `same_diameter`), the diameter tolerance, the holes taken out again (`excluded`) and the holes
//! as last recognised (`points`). Toolpaths are never saved. Older designs need no
//! transformation: they hold none of these. The last release refuses a design saved with this
//! (the newer format number).
