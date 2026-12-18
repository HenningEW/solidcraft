//! A tool in `machining.tools`, and each of its `presets`, can hold `hmax`: the thickest chip the edge
//! may cut, in mm, written only when set. Older designs need no transformation: their tools have
//! none, and the feed per tooth counts as `hmax` then. The last release refuses a design saved with
//! this (the newer format number).
