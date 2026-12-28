//! The tool library: the cutting tools one machine or one user owns, kept in a file of their own
//! (shareable between computers) outside every design. An operation picks a tool from it and the
//! design keeps its own copy, so a design stays complete without the library.

use serde::{Deserialize, Serialize};

use crate::tool::{MAX_TOOL_NUMBER, Tool};
use crate::{Result, invalid};

/// The file format version [`ToolLibrary`] writes. A file with a higher one is refused rather than
/// read wrongly.
pub const LIBRARY_FORMAT: u32 = 3;
/// The format of a library with cutting data presets; one with turning tools writes
/// [`LIBRARY_FORMAT`], so a version without turning refuses the file instead of failing on a
/// kind it does not know.
const PRESETS_FORMAT: u32 = 2;
/// Most tools one library holds.
pub const MAX_LIBRARY_TOOLS: usize = 2048;

/// The library file's content: a version and the tools, ordered by tool number.
#[derive(Clone, Debug, PartialEq, Serialize, Deserialize)]
pub struct ToolLibrary {
    #[serde(default = "format")]
    pub format: u32,
    #[serde(default)]
    pub tools: Vec<Tool>,
}

fn format() -> u32 {
    LIBRARY_FORMAT
}

impl Default for ToolLibrary {
    fn default() -> Self {
        ToolLibrary { format: 1, tools: Vec::new() }
    }
}

impl ToolLibrary {
    /// Check the version, every tool, and that no tool number repeats.
    pub fn validate(&self) -> Result<()> {
        if self.format == 0 || self.format > LIBRARY_FORMAT {
            return invalid(format!("the tool library has format {}; this version reads formats up to {LIBRARY_FORMAT}", self.format));
        }
        if self.tools.len() > MAX_LIBRARY_TOOLS {
            return invalid(format!("a tool library has at most {MAX_LIBRARY_TOOLS} tools"));
        }
        for (i, tool) in self.tools.iter().enumerate() {
            tool.validate()?;
            if tool.number == 0 {
                return invalid("a tool number is 1 to 9999");
            }
            if self.tools[..i].iter().any(|t| t.number == tool.number) {
                return invalid(format!("tool number {} appears twice in the library", tool.number));
            }
        }
        Ok(())
    }

    /// The lowest format that holds these tools. Format 1 knows no presets: a version that reads only
    /// that one refuses the file instead of saving it without them. Format 2 knows no turning tools.
    fn set_format(&mut self) {
        self.format = if self.tools.iter().any(|t| t.kind.turns() || t.turning.is_some()) {
            LIBRARY_FORMAT
        } else if self.tools.iter().any(|t| !t.presets.is_empty()) {
            PRESETS_FORMAT
        } else {
            1
        };
    }

    pub fn tool(&self, number: u32) -> Option<&Tool> {
        self.tools.iter().find(|t| t.number == number)
    }

    /// Add `tool`, or replace the one with its number. The tools stay ordered by number.
    pub fn upsert(&mut self, tool: Tool) -> Result<()> {
        tool.validate()?;
        if tool.number == 0 || tool.number > MAX_TOOL_NUMBER {
            return invalid(format!("a tool number is 1 to {MAX_TOOL_NUMBER}"));
        }
        match self.tools.iter_mut().find(|t| t.number == tool.number) {
            Some(slot) => *slot = tool,
            None => {
                if self.tools.len() >= MAX_LIBRARY_TOOLS {
                    return invalid(format!("a tool library has at most {MAX_LIBRARY_TOOLS} tools"));
                }
                self.tools.push(tool);
            }
        }
        self.tools.sort_by_key(|t| t.number);
        self.set_format();
        Ok(())
    }

    /// Take the tool with `number` out; `false` when there was none.
    pub fn remove(&mut self, number: u32) -> bool {
        let before = self.tools.len();
        self.tools.retain(|t| t.number != number);
        self.set_format();
        self.tools.len() != before
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::ToolKind;

    #[test]
    fn upsert_replaces_by_number_and_keeps_order() {
        let mut lib = ToolLibrary::default();
        lib.upsert(Tool::new(5, ToolKind::FlatEndmill, 6.0, 20.0)).unwrap();
        lib.upsert(Tool::new(2, ToolKind::FlatEndmill, 3.0, 10.0)).unwrap();
        lib.upsert(Tool::new(5, ToolKind::FlatEndmill, 8.0, 25.0)).unwrap();
        assert_eq!(lib.tools.iter().map(|t| t.number).collect::<Vec<_>>(), [2, 5]);
        assert_eq!(lib.tool(5).map(|t| t.diameter), Some(8.0));
        assert!(lib.remove(2));
        assert!(!lib.remove(2));
        lib.validate().unwrap();
    }

    #[test]
    fn presets_belong_to_materials_and_raise_the_format() {
        use crate::CuttingPreset;
        let preset = |name: &str, material: &str, vc: f64, trochoidal: bool| CuttingPreset {
            name: name.into(),
            material: Some(material.into()),
            cutting_speed: Some(vc),
            trochoidal,
            ..CuttingPreset::default()
        };
        let mut tool = Tool::new(5, ToolKind::FlatEndmill, 10.0, 22.0);
        let mut lib = ToolLibrary::default();
        lib.upsert(tool.clone()).unwrap();
        assert_eq!(lib.format, 1, "an older version still reads it");
        tool.presets = vec![preset("C45", "c45", 180.0, false), preset("C45 tro", "c45", 320.0, true), preset("Alu", "aluminium", 500.0, false)];
        assert_eq!((tool.preset_for("c45", false), tool.preset_for("c45", true)), (Some(0), Some(1)));
        assert_eq!((tool.preset_for("aluminium", true), tool.preset_for("1.4301", false)), (Some(2), None));
        lib.upsert(tool.clone()).unwrap();
        // Presets alone write the format that introduced them (2); the newest one is for turning tools.
        assert_eq!(lib.format, PRESETS_FORMAT);
        let again: ToolLibrary = serde_json::from_str(&serde_json::to_string(&lib).unwrap()).unwrap();
        assert_eq!(again, lib);
        for bad in [preset("C45", "c45", 1.0, false), preset("", "c45", 1.0, false), preset("x", "a b", 1.0, false), preset("x", "c45", -1.0, false)]
        {
            let mut t = tool.clone();
            t.presets.push(bad);
            assert!(lib.upsert(t).is_err());
        }
        assert!(lib.remove(5));
        assert_eq!(lib.format, 1);
    }

    #[test]
    fn turning_tools_raise_the_format_so_an_older_version_refuses_the_file() {
        let mut lib = ToolLibrary::default();
        lib.upsert(Tool::new(1, ToolKind::FlatEndmill, 6.0, 20.0)).unwrap();
        assert_eq!(lib.format, 1);
        lib.upsert(Tool::new(2, ToolKind::TurningTool, 20.0, 12.0)).unwrap();
        assert_eq!(lib.format, LIBRARY_FORMAT);
        let text = serde_json::to_string(&lib).unwrap();
        assert!(text.contains("\"format\":3") && text.contains("turning_tool"), "{text}");
        let again: ToolLibrary = serde_json::from_str(&text).unwrap();
        assert_eq!(again, lib);
        assert!(lib.remove(2));
        assert_eq!(lib.format, 1);
    }

    #[test]
    fn refuses_repeats_bad_tools_and_newer_formats() {
        let mut lib = ToolLibrary::default();
        assert!(lib.upsert(Tool::new(0, ToolKind::FlatEndmill, 3.0, 10.0)).is_err());
        assert!(lib.upsert(Tool::new(1, ToolKind::FlatEndmill, -3.0, 10.0)).is_err());
        lib.tools = vec![Tool::new(1, ToolKind::FlatEndmill, 3.0, 10.0), Tool::new(1, ToolKind::FlatEndmill, 4.0, 10.0)];
        assert!(lib.validate().is_err());
        lib.tools.clear();
        lib.format = LIBRARY_FORMAT + 1;
        assert!(lib.validate().is_err());
    }
}
