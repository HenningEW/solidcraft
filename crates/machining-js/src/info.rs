//! What a post says about itself: the `post` object of its script.

use serde_json::{Map, Value};
use solidcraft_machining::{CamError, LineNumbers, Units};

/// The delimiters of the post's comments: `(`…`)`, or `; ` and nothing.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CommentDelimiters {
    pub open: String,
    pub close: String,
}

/// The `post` object of a script, checked.
#[derive(Clone, Debug, PartialEq)]
pub struct PostInfo {
    pub name: String,
    pub description: String,
    /// File extension without the dot.
    pub extension: String,
    pub units: Units,
    /// Decimals `fmt` writes by default, and the precision the readback allows for.
    pub decimals: u8,
    pub line_numbers: Option<LineNumbers>,
    /// `None`: the post writes no comments.
    pub comment: Option<CommentDelimiters>,
    /// The default of every option, for the user to override.
    pub properties: Map<String, Value>,
    /// The post writes turning operations (`lathe: true`, or `technologies` with turning in it).
    pub lathe: bool,
    /// The post writes milling operations: true unless it is a lathe post (`lathe: true`) or its `technologies` leave milling out.
    pub mills: bool,
    /// Decimals of a feed per revolution (`feedDecimals`, 1 to 5, default 4), for the read-back of a lathe post.
    pub feed_decimals: u8,
    /// The script defines `onOrientation`: it can set rotary axes for a tilted work plane (3+2).
    pub orientation_event: bool,
    /// The angles appear in the code as axis words (`A90`), so the read-back can check them (`angleWords`, default true).
    pub angle_words: bool,
    /// `readBack.skip`: starts of lines of the post's own language that carry no motion; the read-back leaves them unread.
    pub read_skip: Vec<String>,
    /// `readBack.compOffset`: the offset number the post writes after G41/G42 depends on one of its properties.
    pub read_comp: Option<CompOffsetRule>,
}

/// `readBack.compOffset`: `{ property, values }`. When the property (as the run sets it, else its default) has one of the
/// `values`, the post writes that offset number after G41/G42 whatever the tool; with any other value it writes the tool's number.
#[derive(Clone, Debug, PartialEq, Eq)]
pub struct CompOffsetRule {
    pub property: String,
    pub values: Vec<(String, u32)>,
}

fn bad<T>(why: impl Into<String>) -> Result<T, CamError> {
    Err(CamError::Invalid(format!("post: {}", why.into())))
}

fn text(v: &Value, field: &str, max: usize) -> Result<String, CamError> {
    let Some(s) = v.as_str() else { return bad(format!("`{field}` must be text")) };
    if s.chars().count() > max || s.chars().any(char::is_control) {
        return bad(format!("`{field}` is longer than {max} characters or has control characters"));
    }
    Ok(s.to_string())
}

fn whole(v: &Value, field: &str, lo: u64, hi: u64) -> Result<u64, CamError> {
    match v.as_u64() {
        Some(n) if (lo..=hi).contains(&n) => Ok(n),
        _ => bad(format!("`{field}` must be a whole number from {lo} to {hi}")),
    }
}

impl PostInfo {
    /// From the JSON `host.js` reports.
    pub(crate) fn from_json(json: &str) -> Result<PostInfo, CamError> {
        let Ok(Value::Object(m)) = serde_json::from_str::<Value>(json) else { return bad("the post object could not be read") };
        let get = |k: &str| m.get(k).filter(|v| !v.is_null());
        let name = match get("name") {
            Some(v) => text(v, "name", 64)?,
            None => return bad("`name` is missing"),
        };
        if name.trim().is_empty() {
            return bad("`name` is empty");
        }
        let description = get("description").map(|v| text(v, "description", 500)).transpose()?.unwrap_or_default();
        let extension = match get("extension") {
            Some(v) => text(v, "extension", 8)?,
            None => "nc".into(),
        };
        if extension.is_empty() || !extension.chars().all(|c| c.is_ascii_alphanumeric()) {
            return bad("`extension` must be 1 to 8 letters or digits");
        }
        let units = match get("units").and_then(Value::as_str) {
            Some("mm") => Units::Mm,
            Some("inch") => Units::Inch,
            _ => return bad("`units` must be \"mm\" or \"inch\""),
        };
        let decimals = match get("decimals") {
            Some(v) => whole(v, "decimals", 0, 6)? as u8,
            None => 3,
        };
        let line_numbers = match get("lineNumbers") {
            None => None,
            Some(Value::Object(n)) => Some(LineNumbers {
                start: whole(n.get("start").unwrap_or(&Value::Null), "lineNumbers.start", 0, 999_999)? as u32,
                step: whole(n.get("step").unwrap_or(&Value::Null), "lineNumbers.step", 1, 10_000)? as u32,
            }),
            Some(_) => return bad("`lineNumbers` must be null or { start, step }"),
        };
        let comment = match get("comment") {
            None => None,
            Some(Value::Object(c)) => {
                let open = text(c.get("open").unwrap_or(&Value::Null), "comment.open", 8)?;
                let close = c.get("close").map_or(Ok(String::new()), |v| text(v, "comment.close", 8))?;
                if open.trim().is_empty() {
                    return bad("`comment.open` must not be empty");
                }
                Some(CommentDelimiters { open, close })
            }
            Some(_) => return bad("`comment` must be null or { open, close }"),
        };
        let properties = match get("properties") {
            None => Map::new(),
            Some(Value::Object(p)) => {
                if p.len() > 100 {
                    return bad("a post has at most 100 properties");
                }
                if let Some((k, _)) = p.iter().find(|(_, v)| !(v.is_string() || v.is_number() || v.is_boolean())) {
                    return bad(format!("property `{k}` must be text, a number or true/false"));
                }
                p.clone()
            }
            Some(_) => return bad("`properties` must be an object"),
        };
        let events = m.get("events").and_then(Value::as_object);
        for needed in ["onRapid", "onLinear"] {
            if !events.and_then(|e| e.get(needed)).and_then(Value::as_bool).unwrap_or(false) {
                return bad(format!("the script defines no function `{needed}`"));
            }
        }
        let lathe_flag = match get("lathe") {
            None => None,
            Some(Value::Bool(b)) => Some(*b),
            Some(_) => return bad("`lathe` must be true or false"),
        };
        // What the post writes: `technologies` (a list of "milling" and "turning"), or the older `lathe: true` (turning only); neither: milling only.
        let (mills, lathe) = match get("technologies") {
            None => (lathe_flag != Some(true), lathe_flag == Some(true)),
            Some(Value::Array(list)) => {
                if lathe_flag.is_some() {
                    return bad("a post names what it writes with `technologies` or with `lathe`, not both");
                }
                let (mut mills, mut turns) = (false, false);
                for t in list {
                    match t.as_str() {
                        Some("milling") if !mills => mills = true,
                        Some("turning") if !turns => turns = true,
                        _ => return bad("`technologies` lists \"milling\", \"turning\" or both, each once"),
                    }
                }
                if !mills && !turns {
                    return bad("`technologies` must name at least one of \"milling\" and \"turning\"");
                }
                (mills, turns)
            }
            Some(_) => return bad("`technologies` must be a list of \"milling\" and \"turning\""),
        };
        let feed_decimals = match get("feedDecimals") {
            Some(v) => whole(v, "feedDecimals", 1, 5)? as u8,
            None => 4,
        };
        let orientation_event = events.and_then(|e| e.get("onOrientation")).and_then(Value::as_bool).unwrap_or(false);
        let angle_words = match get("angleWords") {
            None => true,
            Some(Value::Bool(b)) => *b,
            Some(_) => return bad("`angleWords` must be true or false"),
        };
        // How the written program is to be read back: what the post's language writes that is no motion, and which offset number it writes.
        let (mut read_skip, mut read_comp) = (Vec::new(), None);
        match get("readBack") {
            None => {}
            Some(Value::Object(r)) => {
                if let Some(unknown) = r.keys().find(|k| !["skip", "compOffset"].contains(&k.as_str())) {
                    return bad(format!("`readBack` has no `{unknown}` (it has `skip` and `compOffset`)"));
                }
                match r.get("skip") {
                    None | Some(Value::Null) => {}
                    Some(Value::Array(list)) => {
                        if list.len() > 16 {
                            return bad("`readBack.skip` lists at most 16 line starts");
                        }
                        for s in list {
                            read_skip.push(text(s, "readBack.skip", 32)?);
                        }
                        if read_skip.iter().any(|s| s.trim().is_empty() || s.trim() != s) {
                            return bad("`readBack.skip` entries must not be empty or start or end with a space");
                        }
                    }
                    Some(_) => return bad("`readBack.skip` must be a list of text"),
                }
                match r.get("compOffset") {
                    None | Some(Value::Null) => {}
                    Some(Value::Object(c)) => {
                        let property = match c.get("property") {
                            Some(v) => text(v, "readBack.compOffset.property", 64)?,
                            None => return bad("`readBack.compOffset` needs `property`"),
                        };
                        let Some(Value::Object(values)) = c.get("values") else {
                            return bad("`readBack.compOffset` needs `values`, an object of offset numbers");
                        };
                        if values.len() > 16 {
                            return bad("`readBack.compOffset.values` has at most 16 entries");
                        }
                        let mut list = Vec::new();
                        for (k, v) in values {
                            list.push((k.clone(), whole(v, "readBack.compOffset.values", 0, 99)? as u32));
                        }
                        read_comp = Some(CompOffsetRule { property, values: list });
                    }
                    Some(_) => return bad("`readBack.compOffset` must be { property, values }"),
                }
            }
            Some(_) => return bad("`readBack` must be an object"),
        }
        Ok(PostInfo {
            name,
            description,
            extension,
            units,
            decimals,
            line_numbers,
            comment,
            properties,
            lathe,
            mills,
            feed_decimals,
            orientation_event,
            angle_words,
            read_skip,
            read_comp,
        })
    }
}
