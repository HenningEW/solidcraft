//! Safety rules every toolpath must keep, checked before a path leaves an operation.

use cad_values::{Vec2, Vec3};
use solidcraft_geom::prelude::*;

use crate::params::Heights;
use crate::path::{CompMode, MAX_MOVES, Move, Toolpath};
use crate::{CamError, Result};

const TOL: f64 = 1e-6;

fn fail<T>(i: usize, why: impl std::fmt::Display) -> Result<T> {
    Err(CamError::Unsafe(format!("move {i}: {why}")))
}

fn xy(p: Vec3) -> Vec2 {
    Vec2::new(p.x, p.y)
}

/// Checks the rules:
/// - every coordinate is finite and every feed is above zero;
/// - the path starts with a rapid to the clearance height or above;
/// - a rapid that moves in XY stays at the retract height or above (a level one may be lower when links are lifted);
/// - a rapid below the retract height is vertical and stops above the deepest point already
///   cut at that position (a drill returning into its hole);
/// - no move goes below the bottom height;
/// - an arc starts and ends at the same distance from its centre.
pub fn verify(path: &Toolpath, h: &Heights) -> Result<()> {
    verify_linked(path, h, false)
}

/// [`verify`] for a path with lifted links: with `lifted`, a level rapid below the retract height
/// (a link lifted a little above the cut) is allowed too. The link pass only writes one where it
/// proved the move clear of the part and of uncut material.
pub fn verify_linked(path: &Toolpath, h: &Heights, lifted: bool) -> Result<()> {
    verify_proven(path, h, lifted, &[])
}

/// [`verify_linked`] where the planner has proved some ways down clear: each `(x, y, z)` says that at that place nothing
/// stands under the cutter above `z` at the time the way down is made (the planner runs the path through the material and
/// found it clear). A rapid straight down there to `z` or above is allowed; anywhere else the rule stays as it was.
pub fn verify_proven(path: &Toolpath, h: &Heights, lifted: bool, proven: &[(f64, f64, f64)]) -> Result<()> {
    if path.moves.len() > MAX_MOVES {
        return Err(CamError::TooLarge(format!("the toolpath has more than {MAX_MOVES} moves")));
    }
    let mut pos: Option<Vec3> = None;
    // Deepest Z cut at the current XY position since the tool arrived there.
    let mut cut_here: Option<f64> = None;
    for (i, m) in path.moves.iter().enumerate() {
        if let Some(to) = m.target() {
            if !to.is_finite() {
                return fail(i, "a coordinate is not a finite number");
            }
            if to.z < h.bottom - TOL {
                return fail(i, format!("Z {} is below the bottom height {}", to.z, h.bottom));
            }
        }
        match *m {
            Move::Rapid { to } => {
                let Some(from) = pos else {
                    if to.z < h.clearance - TOL {
                        return fail(i, "the first move must go to the clearance height");
                    }
                    pos = Some(to);
                    continue;
                };
                if xy(from).dist(xy(to)) > 1e-9 {
                    let level = lifted && (from.z - to.z).abs() <= 1e-9;
                    if (from.z < h.retract - TOL || to.z < h.retract - TOL) && !level {
                        return fail(i, "a rapid moves sideways below the retract height");
                    }
                    cut_here = None;
                } else if to.z < h.retract - TOL
                    // Up is never into material.
                    && to.z < from.z - 1e-9
                    && !cut_here.is_some_and(|z| to.z > z + 1e-9)
                    && !proven.iter().any(|p| (p.0 - to.x).abs() < 1e-9 && (p.1 - to.y).abs() < 1e-9 && to.z >= p.2 - 1e-9)
                {
                    return fail(
                        i,
                        &format!(
                            "a rapid goes down into material that has not been cut (x {:.3} y {:.3} z {:.3} to {:.3})",
                            to.x, to.y, from.z, to.z
                        ),
                    );
                }
            }
            Move::ArcXz { .. } | Move::Thread { .. } => return fail(i, "a turning path is not a milling path: it is checked by its own planner"),
            Move::Feed { to, feed } => {
                if pos.is_none() {
                    return fail(i, "the path must start with a rapid");
                }
                if !(feed > 0.0) || !feed.is_finite() {
                    return fail(i, "the feed must be above 0");
                }
                let moved = pos.is_some_and(|from| xy(from).dist(xy(to)) > 1e-9);
                cut_here = Some(if moved { to.z } else { cut_here.map_or(to.z, |z| z.min(to.z)) });
            }
            Move::Arc { to, center, feed, .. } => {
                let Some(from) = pos else { return fail(i, "the path must start with a rapid") };
                if !(feed > 0.0) || !feed.is_finite() {
                    return fail(i, "the feed must be above 0");
                }
                let (r0, r1) = (xy(from).dist(center), xy(to).dist(center));
                if !center.is_finite() || !(r0 > 0.0) || (r0 - r1).abs() > 1e-3 {
                    return fail(i, "an arc does not start and end at the same distance from its centre");
                }
                cut_here = Some(to.z);
            }
            Move::Dwell { seconds } => {
                if !(seconds >= 0.0) || !seconds.is_finite() {
                    return fail(i, "a dwell must be 0 seconds or longer");
                }
            }
            Move::Spindle { rpm } => {
                if !(rpm > 0.0) || !(rpm <= 1.0e6) {
                    return fail(i, "the spindle speed must be above 0");
                }
            }
            Move::Compensate { mode, d } => {
                if mode != CompMode::Off && d == 0 {
                    return fail(i, "cutter compensation needs the tool's offset number");
                }
            }
        }
        if let Some(to) = m.target() {
            pos = Some(to);
        }
    }
    Ok(())
}

#[cfg(test)]
mod tests {
    use super::*;

    fn heights() -> Heights {
        Heights { clearance: 26.0, retract: 18.0, top: 16.0, bottom: 0.0 }
    }

    fn down(to_z: f64) -> Toolpath {
        let v = |x: f64, y: f64, z: f64| Vec3::new(x, y, z);
        Toolpath {
            moves: vec![
                Move::Rapid { to: v(5.0, 5.0, 26.0) },
                Move::Rapid { to: v(5.0, 5.0, 18.0) },
                Move::Rapid { to: v(5.0, 5.0, to_z) },
                Move::Feed { to: v(5.0, 5.0, 3.0), feed: 100.0 },
            ],
        }
    }

    #[test]
    fn a_rapid_down_into_unproved_ground_is_refused() {
        assert!(verify_linked(&down(6.0), &heights(), true).is_err());
        // A proof for another place or a lower height does not help.
        assert!(verify_proven(&down(6.0), &heights(), true, &[(9.0, 5.0, 6.0)]).is_err());
        assert!(verify_proven(&down(6.0), &heights(), true, &[(5.0, 5.0, 7.0)]).is_err());
    }

    #[test]
    fn a_rapid_down_where_the_planner_proved_the_ground_clear_is_allowed() {
        assert!(verify_proven(&down(6.0), &heights(), true, &[(5.0, 5.0, 6.0)]).is_ok());
        assert!(verify_proven(&down(8.0), &heights(), true, &[(5.0, 5.0, 6.0)]).is_ok());
        // Not below the bottom height, proved or not.
        assert!(verify_proven(&down(-1.0), &heights(), true, &[(5.0, 5.0, -1.0)]).is_err());
    }
}
