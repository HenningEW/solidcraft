//! A CAM setup's operations can also be a face milling operation (`"type": "face"`: strategy,
//! stepover, angle, overrun, stock to leave, optional finish stepdown, climb, tolerance), and an
//! operation's geometry can be `{"type": "stock_top"}`, the outline of the setup's stock along
//! the tool axis. Toolpaths are never saved. Older designs need no transformation: they hold
//! neither. The last release refuses a design saved with this (the newer format number).
