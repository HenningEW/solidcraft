//! A design's `machining.tools` entries can hold `presets`: cutting data for single materials (each
//! with a `name`, optionally `material`, the key in the material library, `trochoidal`, and the
//! cutting data keys a tool has), written only when there are any. Older designs need no
//! transformation: their tools have none. The last release refuses a design saved with this (the
//! newer format number).
