//! The four cutting-data rows of a tool (cutting speed vc, feed per tooth fz, spindle speed n,
//! feed rate vf) as the Manufacture windows show them. What the user typed last is the master:
//! of the pair (vc, n) and of the pair (fz, vf) only the row typed most recently stays a master,
//! the other follows (the maths is `solidcraft_machining::solve`). Computed rows are worked out
//! again whenever an input changes. Typing into a computed row makes it a master; clearing a row
//! makes it computed again, left empty until something else changes so it does not refill under
//! the cursor while the user retypes it.

use cad_geom::det::DetMath;
use solidcraft_machining::{Cutting, solve};

/// One row: the text the window edits, and what is known of where it came from.
#[derive(Clone, Debug, Default)]
pub(crate) struct Cell {
    pub text: String,
    /// When the user gave the value (higher is later); 0 for a computed row.
    master: u64,
    /// The text as this module last wrote it: a different text is an edit.
    shown: String,
    /// Typed over and cleared: left empty until something else changes.
    hold: bool,
}

impl Cell {
    fn given(value: Option<f64>, decimals: i32, stamp: u64) -> Cell {
        let text = value.map(|v| round(v, decimals)).unwrap_or_default();
        Cell { master: if value.is_some() { stamp } else { 0 }, shown: text.clone(), text, hold: false }
    }

    /// The row shows a value worked out from the others.
    pub fn computed(&self) -> bool {
        self.master == 0 && !self.text.trim().is_empty()
    }

    fn typed_value(&self) -> Option<f64> {
        if self.master > 0 { crate::dialogs_manufacture::number(&self.text) } else { None }
    }
}

fn round(value: f64, decimals: i32) -> String {
    let scale = 10f64.det_powi(decimals);
    ((value * scale).round() / scale).to_string()
}

/// Decimals each row is shown with when it is computed: vc, fz, n, vf.
const DECIMALS: [i32; 4] = [1, 4, 0, 1];

#[derive(Clone, Debug, Default)]
pub(crate) struct CuttingFields {
    pub vc: Cell,
    pub fz: Cell,
    pub n: Cell,
    pub vf: Cell,
    /// The last time stamp handed out.
    clock: u64,
    /// Stored values that are not masters yet: the first update decides, once the diameter and
    /// flutes are known, which of a pair that disagrees was meant.
    loaded: Option<Cutting>,
}

impl CuttingFields {
    /// Rows holding what a tool stores. The spindle speed and feed rate count as given (they are
    /// what a program runs with); the cutting speed and feed per tooth only when those are
    /// missing, or, at the first update, when the stored pair disagrees.
    pub fn of(known: Cutting) -> CuttingFields {
        let mut f = CuttingFields { clock: 1, ..CuttingFields::default() };
        f.n = Cell::given(known.n, DECIMALS[2], 1);
        f.vf = Cell::given(known.vf, DECIMALS[3], 1);
        f.vc = Cell::given(known.vc, DECIMALS[0], if known.n.is_some() { 0 } else { 1 });
        f.fz = Cell::given(known.fz, DECIMALS[1], if known.vf.is_some() { 0 } else { 1 });
        f.loaded = Some(known);
        f
    }

    fn cells(&mut self) -> [&mut Cell; 4] {
        [&mut self.vc, &mut self.fz, &mut self.n, &mut self.vf]
    }

    fn known(&self) -> Cutting {
        Cutting { vc: self.vc.typed_value(), fz: self.fz.typed_value(), n: self.n.typed_value(), vf: self.vf.typed_value() }
    }

    /// Settle a stored pair that disagrees in favour of the cutting speed / feed per tooth.
    fn settle_loaded(&mut self, diameter: Option<f64>, flutes: Option<u32>) {
        let (Some(stored), Some(d), Some(z)) = (self.loaded, diameter, flutes) else { return };
        if !(d > 0.0) || z == 0 {
            return;
        }
        self.loaded = None;
        let far = |a: f64, b: f64| (a - b).abs() > 0.02 * a.abs().max(b.abs());
        if let (Some(vc), Some(n)) = (stored.vc, stored.n)
            && solve(d, z, Cutting { vc: Some(vc), ..Cutting::default() }).n.is_some_and(|expected| far(expected, n))
        {
            self.vc.master = 2;
            self.n.master = 0;
        }
        let n = if self.n.master > 0 { stored.n } else { stored.vc.and_then(|vc| solve(d, z, Cutting { vc: Some(vc), ..Cutting::default() }).n) };
        if let (Some(fz), Some(vf), Some(n)) = (stored.fz, stored.vf, n)
            && solve(d, z, Cutting { fz: Some(fz), n: Some(n), ..Cutting::default() }).vf.is_some_and(|expected| far(expected, vf))
        {
            self.fz.master = 2;
            self.vf.master = 0;
        }
    }

    /// Take the edits made since the last call and work out the rows nobody typed.
    pub fn update(&mut self, diameter: Option<f64>, flutes: Option<u32>) {
        self.settle_loaded(diameter, flutes);
        let mut cleared = [false; 4];
        let mut clock = self.clock;
        let mut edited = [false; 4];
        for (i, cell) in self.cells().into_iter().enumerate() {
            if cell.text != cell.shown {
                edited[i] = true;
                if cell.text.trim().is_empty() {
                    cell.master = 0;
                    cleared[i] = true;
                } else {
                    clock += 1;
                    cell.master = clock;
                }
                cell.shown = cell.text.clone();
            }
        }
        self.clock = clock;
        // A cleared row gives the lead back to the value its partner shows.
        for (i, &was_cleared) in cleared.iter().enumerate() {
            if was_cleared {
                let partner = self.cells().into_iter().nth((i + 2) % 4);
                if let Some(p) = partner
                    && p.master == 0
                    && crate::dialogs_manufacture::number(&p.text).is_some()
                {
                    p.master = 1;
                }
            }
        }
        // Of each pair only the latest master stays one.
        for (a, b) in [(0usize, 2usize), (1, 3)] {
            let cells = self.cells();
            let (ma, mb) = (cells[a].master, cells[b].master);
            if ma > 0 && mb > 0 {
                if ma > mb { cells[b].master = 0 } else { cells[a].master = 0 }
            }
        }
        for (i, cell) in self.cells().into_iter().enumerate() {
            // A cleared row stays empty until another row changes (or it is edited again).
            if edited.iter().any(|e| *e) {
                cell.hold = cleared[i];
            }
        }
        let solved = self.worked_out(diameter, flutes);
        for (i, (cell, value)) in self.cells().into_iter().zip(solved).enumerate() {
            if cell.master == 0 {
                cell.text = if cell.hold { String::new() } else { value.map(|v| round(v, DECIMALS[i])).unwrap_or_default() };
                cell.shown = cell.text.clone();
            }
        }
    }

    fn worked_out(&self, diameter: Option<f64>, flutes: Option<u32>) -> [Option<f64>; 4] {
        let s = solve(diameter.unwrap_or(0.0), flutes.unwrap_or(0), self.known());
        [s.vc, s.fz, s.n, s.vf]
    }

    /// The four values as they are saved: typed ones as typed, the others worked out (also a
    /// row that is empty because it was just cleared).
    pub fn values(&self, diameter: Option<f64>, flutes: Option<u32>) -> Cutting {
        let known = self.known();
        let [vc, fz, n, vf] = self.worked_out(diameter, flutes);
        let rounded = |worked: Option<f64>, given: Option<f64>, i: usize| given.or(worked.and_then(|v| round(v, DECIMALS[i]).parse().ok()));
        Cutting { vc: rounded(vc, known.vc, 0), fz: rounded(fz, known.fz, 1), n: rounded(n, known.n, 2), vf: rounded(vf, known.vf, 3) }
    }

    /// The spindle speed in use, typed or computed.
    pub fn spindle(&self, diameter: Option<f64>, flutes: Option<u32>) -> Option<f64> {
        self.values(diameter, flutes).n
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    fn typed(cell: &mut Cell, text: &str) {
        cell.text = text.into();
    }

    #[test]
    fn manufacture_cutting_fields_fill_empty_rows_and_keep_typed_ones() {
        let mut f = CuttingFields::default();
        typed(&mut f.vc, "150");
        typed(&mut f.fz, "0.05");
        f.update(Some(6.0), Some(2));
        assert_eq!(f.n.text, "7958");
        assert!(f.n.computed() && f.vf.computed() && !f.vc.computed());
        assert_eq!(f.vf.text, "795.8");
        // A typed spindle speed is kept, and the feed follows it.
        typed(&mut f.n, "8000");
        f.update(Some(6.0), Some(2));
        assert_eq!((f.n.text.as_str(), f.n.computed(), f.vf.text.as_str()), ("8000", false, "800"));
        // The diameter changes what is computed, not what was typed: n is the master now, vc follows.
        f.update(Some(8.0), Some(2));
        assert_eq!((f.n.text.as_str(), f.vc.text.as_str()), ("8000", "201.1"));
    }

    #[test]
    fn manufacture_cutting_fields_clear_makes_a_row_computed_again() {
        let mut f = CuttingFields::of(Cutting { vc: Some(120.0), n: Some(6366.0), ..Cutting::default() });
        f.update(Some(6.0), Some(2));
        assert!(!f.n.computed());
        typed(&mut f.n, "");
        f.update(Some(6.0), Some(2));
        // Held empty while it is being retyped, but saved as the computed value.
        assert_eq!(f.n.text, "");
        assert_eq!(f.values(Some(6.0), Some(2)).n, Some(6366.0));
        // Another change releases it.
        typed(&mut f.fz, "0.04");
        f.update(Some(6.0), Some(2));
        assert_eq!(f.n.text, "6366");
        assert!(f.n.computed());
    }

    #[test]
    fn manufacture_cutting_fields_follow_the_last_typed_inputs() {
        let mut f = CuttingFields::default();
        typed(&mut f.vc, "50");
        f.update(Some(3.0), Some(2));
        assert_eq!(f.n.text, "5305");
        // Changing vc again changes n.
        typed(&mut f.vc, "100");
        f.update(Some(3.0), Some(2));
        assert_eq!(f.n.text, "10610");
        assert!(f.n.computed());
        // Typing n makes it the master and vc is recomputed.
        typed(&mut f.n, "8000");
        f.update(Some(3.0), Some(2));
        assert_eq!((f.n.computed(), f.vc.computed(), f.vc.text.as_str()), (false, true, "75.4"));
        // A new diameter recomputes the follower.
        f.update(Some(6.0), Some(2));
        assert_eq!(f.vc.text, "150.8");
        // Typing vc takes the master role back.
        typed(&mut f.vc, "60");
        f.update(Some(6.0), Some(2));
        assert_eq!((f.n.text.as_str(), f.n.computed()), ("3183", true));
    }

    #[test]
    fn manufacture_cutting_fields_feed_follows_fz_and_flutes() {
        let mut f = CuttingFields::default();
        typed(&mut f.n, "5000");
        typed(&mut f.fz, "0.1");
        f.update(Some(3.0), Some(2));
        assert_eq!(f.vf.text, "1000");
        typed(&mut f.fz, "0.2");
        f.update(Some(3.0), Some(2));
        assert_eq!(f.vf.text, "2000");
        // More flutes, more feed.
        f.update(Some(3.0), Some(3));
        assert_eq!(f.vf.text, "3000");
        // Typing the feed makes fz follow; typing fz again takes it back.
        typed(&mut f.vf, "1500");
        f.update(Some(3.0), Some(3));
        assert_eq!((f.fz.text.as_str(), f.fz.computed()), ("0.1", true));
        typed(&mut f.fz, "0.05");
        f.update(Some(3.0), Some(3));
        assert_eq!((f.vf.text.as_str(), f.vf.computed()), ("750", true));
    }

    #[test]
    fn manufacture_cutting_fields_stored_inconsistent_pair_prefers_vc() {
        // The case of a library tool saved with stale computed values.
        let mut f = CuttingFields::of(Cutting { vc: Some(50.0), fz: Some(0.2), n: Some(10000.0), vf: Some(8000.0) });
        f.update(Some(3.0), Some(2));
        assert_eq!(f.n.text, "5305");
        assert_eq!(f.vf.text, "2122.1");
        typed(&mut f.vc, "60");
        f.update(Some(3.0), Some(2));
        assert_eq!(f.n.text, "6366");
        // A consistent stored pair keeps the exact spindle speed.
        let mut g = CuttingFields::of(Cutting { vc: Some(94.2), n: Some(5000.0), ..Cutting::default() });
        g.update(Some(6.0), Some(2));
        assert_eq!((g.n.text.as_str(), g.n.computed()), ("5000", false));
    }
}
