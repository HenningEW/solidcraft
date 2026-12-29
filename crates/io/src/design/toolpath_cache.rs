//! The toolpath cache: the toolpaths of each milling operation as the Manufacture view shows
//! them, saved with the design (`cache/toolpaths.json` and `cache/toolpaths.bin`) so opening it
//! need not plan them again. Like the model cache it is only derived data: the design is the
//! same without it, a file that is damaged or from a newer format is read as having none, and it
//! never makes opening or saving fail. Each entry carries the fingerprints its caller worked out
//! (the model, the operation's inputs and the build); this module stores and returns them and
//! never judges them.
use super::*;

const FORMAT: &str = "solidcraft-toolpath-cache/1";
const MANIFEST: &str = "cache/toolpaths.json";
const PAYLOAD: &str = "cache/toolpaths.bin";
/// The most text the manifest may take, saving and reading.
const MAX_MANIFEST: usize = 16 << 20;
/// The most operations a cache holds.
const MAX_ENTRIES: usize = 4096;
/// The point lists of an operation's reply, which are stored as numbers (the rest stays text).
const SERIES: [&str; 4] = ["rapid", "feed", "plunge", "holes"];
/// The bytes of one stored point (three f64).
const POINT: usize = 24;

/// One operation's saved toolpath reply (what `machining.toolpaths` shows of it) and the
/// fingerprints it was made under.
#[derive(Clone, Debug, PartialEq)]
pub struct ToolpathEntry {
    /// The setup's name.
    pub setup: String,
    /// The operation's name.
    pub op: String,
    /// The model the path was planned on.
    pub model: u64,
    /// The operation, its setup, its tool and the operations before it.
    pub inputs: u64,
    /// The build that planned the path.
    pub build: String,
    /// The operation's entry of the `machining.toolpaths` reply, point lists included.
    pub shown: Value,
}

thread_local! {
    static PENDING: std::cell::RefCell<Vec<ToolpathEntry>> = const { std::cell::RefCell::new(Vec::new()) };
}

/// Runs `save` with `entries` as the toolpath cache the design containers written on this thread
/// during it include. What was set before is restored afterwards.
pub fn with_toolpath_cache<R>(entries: Vec<ToolpathEntry>, save: impl FnOnce() -> R) -> R {
    let before = PENDING.with(|p| std::mem::replace(&mut *p.borrow_mut(), entries));
    let result = save();
    PENDING.with(|p| *p.borrow_mut() = before);
    result
}

/// Writes the pending cache beside the design, when there is one and it fits the container.
pub(super) fn write_pending(writer: &mut PackageWriter, budget: usize) -> Result<()> {
    let encoded = PENDING.with(|p| {
        let entries = p.borrow();
        if entries.is_empty() { None } else { encode(&entries) }
    });
    let Some((manifest, data)) = encoded else { return Ok(()) };
    if crate::safe_write::cancelled() {
        return Err(cancelled());
    }
    if writer.room(2, manifest.len().saturating_add(data.len()), budget) {
        writer.part(MANIFEST, &manifest, true)?;
        writer.part(PAYLOAD, &data, true)?;
    }
    Ok(())
}

fn points(value: &Value) -> Option<Vec<[f64; 3]>> {
    value
        .as_array()?
        .iter()
        .map(|p| {
            let p = p.as_array()?;
            if p.len() != 3 {
                return None;
            }
            Some([p.first()?.as_f64()?, p.get(1)?.as_f64()?, p.get(2)?.as_f64()?])
        })
        .collect()
}

/// The lines of a series: `holes` is one list of points, the others a list of polylines.
fn lines(value: &Value, key: &str) -> Option<Vec<Vec<[f64; 3]>>> {
    if key == "holes" { Some(vec![points(value)?]) } else { value.as_array()?.iter().map(points).collect() }
}

fn encode_entry(entry: &ToolpathEntry, data: &mut Vec<u8>) -> Option<Value> {
    let object = entry.shown.as_object()?;
    let mut rest = Map::new();
    let mut series = Map::new();
    for (key, value) in object {
        if !SERIES.contains(&key.as_str()) {
            rest.insert(key.clone(), value.clone());
            continue;
        }
        let list = lines(value, key)?;
        let at = data.len() / POINT;
        for line in &list {
            for point in line {
                for number in point {
                    data.extend_from_slice(&number.to_le_bytes());
                }
            }
        }
        series.insert(key.clone(), json!({"at": at, "lines": list.iter().map(Vec::len).collect::<Vec<_>>()}));
    }
    Some(json!({
        "setup": entry.setup, "op": entry.op,
        "model": format!("{:016x}", entry.model), "inputs": format!("{:016x}", entry.inputs), "build": entry.build,
        "reply": rest, "series": series,
    }))
}

/// The manifest and the numbers of `entries`. An entry that cannot be stored exactly (a point
/// that is no finite number) is left out, and so are the entries after the room runs out.
pub(super) fn encode(entries: &[ToolpathEntry]) -> Option<(Vec<u8>, Vec<u8>)> {
    let limit = max_design();
    let mut data: Vec<u8> = Vec::new();
    let mut records = Vec::new();
    for entry in entries.iter().take(MAX_ENTRIES) {
        let start = data.len();
        match encode_entry(entry, &mut data) {
            Some(record) if data.len() <= limit => records.push(record),
            _ => data.truncate(start),
        }
    }
    if records.is_empty() {
        return None;
    }
    let manifest = serde_json::to_vec(&json!({"format": FORMAT, "payload": digest(&data), "entries": records})).ok()?;
    (manifest.len() <= MAX_MANIFEST).then_some((manifest, data))
}

fn hex_u64(value: &Value) -> Option<u64> {
    u64::from_str_radix(value.as_str()?, 16).ok()
}

fn decode_entry(record: &Value, data: &[u8]) -> Option<ToolpathEntry> {
    let mut shown = record.get("reply")?.as_object()?.clone();
    for (key, place) in record.get("series")?.as_object()? {
        if !SERIES.contains(&key.as_str()) {
            return None;
        }
        let mut next = usize::try_from(place.get("at")?.as_u64()?).ok()?.checked_mul(POINT)?;
        let mut list: Vec<Vec<[f64; 3]>> = Vec::new();
        for count in place.get("lines")?.as_array()? {
            let count = usize::try_from(count.as_u64()?).ok()?;
            let end = next.checked_add(count.checked_mul(POINT)?)?;
            let bytes = data.get(next..end)?;
            let line = bytes
                .chunks_exact(POINT)
                .map(|point| {
                    let mut at = point.chunks_exact(8).map(|n| f64::from_le_bytes(n.try_into().unwrap_or([0; 8])));
                    [at.next().unwrap_or(0.0), at.next().unwrap_or(0.0), at.next().unwrap_or(0.0)]
                })
                .collect();
            list.push(line);
            next = end;
        }
        let value = if key == "holes" { json!(list.into_iter().next().unwrap_or_default()) } else { json!(list) };
        shown.insert(key.clone(), value);
    }
    Some(ToolpathEntry {
        setup: record.get("setup")?.as_str()?.to_owned(),
        op: record.get("op")?.as_str()?.to_owned(),
        model: hex_u64(record.get("model")?)?,
        inputs: hex_u64(record.get("inputs")?)?,
        build: record.get("build")?.as_str()?.to_owned(),
        shown: Value::Object(shown),
    })
}

/// The saved toolpaths of a container: none when it has no cache, or one that is damaged, not
/// its own format or does not fit the limits; an entry that does not read is left out.
pub(super) fn read<R: Read + Seek>(reader: &mut PackageReader<R>) -> Vec<ToolpathEntry> {
    read_inner(reader).unwrap_or_default()
}

fn read_inner<R: Read + Seek>(reader: &mut PackageReader<R>) -> Option<Vec<ToolpathEntry>> {
    if !reader.has_part(MANIFEST) || !reader.has_part(PAYLOAD) {
        return None;
    }
    let manifest: Value = serde_json::from_slice(&reader.limited_part(MANIFEST, MAX_MANIFEST).ok()?).ok()?;
    if manifest.get("format")?.as_str()? != FORMAT {
        return None;
    }
    let data = reader.limited_part(PAYLOAD, max_design()).ok()?;
    if manifest.get("payload")?.as_str()? != digest(&data) {
        return None;
    }
    let records = manifest.get("entries")?.as_array()?;
    if records.len() > MAX_ENTRIES {
        return None;
    }
    Some(records.iter().filter_map(|record| decode_entry(record, &data)).collect())
}

/// The toolpaths a design container holds ([`ToolpathEntry`]); none when it has no cache or the
/// cache cannot be used.
pub fn read_design_toolpaths(bytes: &[u8]) -> Vec<ToolpathEntry> {
    if bytes.len() > max_design() || !is_design_container(bytes) {
        return Vec::new();
    }
    match DesignContainerReader::new(Cursor::new(bytes)) {
        Ok(mut reader) => read(&mut reader.reader),
        Err(_) => Vec::new(),
    }
}

/// [`read_design_toolpaths`] of the design file at `path`, read as opening it reads it.
pub fn read_design_toolpaths_file(path: &str) -> Vec<ToolpathEntry> {
    let Ok(mut source) = open_regular_file(path) else { return Vec::new() };
    if !is_container_source(&mut source).unwrap_or(false) {
        return Vec::new();
    }
    match DesignContainerReader::new(source) {
        Ok(mut reader) => read(&mut reader.reader),
        Err(_) => Vec::new(),
    }
}
