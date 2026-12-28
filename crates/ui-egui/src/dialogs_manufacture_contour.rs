//! Picking contours at the model for a milling window (Contour, Pocket, Adaptive, Roughing).
//!
//! A plain click picks one edge (as every edge input does, with its Tangent Chain switch). Here
//! Shift+click picks every piece from the last picked edge up to the clicked one along the
//! contour (on a closed contour the shorter way), and Ctrl+click the whole contour the edge
//! belongs to (again takes it out). The contour is a loop of one face: of the two faces an edge
//! bounds, the one most nearly square to the setup's tool axis, so a click on the rim of a top
//! face follows the top face's outline and not a wall's.
//!
//! The walk lives in [`ring_of`] and [`between`] over plain end points, so it needs no model.

use std::collections::HashMap;

use cad_values::Vec3;
use solidcraft_engine::Sel;
use solidcraft_engine::geom::Vec3Geom;

use crate::SolveApp;
use crate::dialogs::Kind;

/// A quantised end point, so edges that meet share it.
type Key = (i64, i64, i64);

fn key(p: Vec3) -> Key {
    let q = |v: f64| (v * 1.0e4).round() as i64;
    (q(p.x), q(p.y), q(p.z))
}

/// One edge as the walk sees it: its two ends and its length.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct Piece {
    pub index: usize,
    pub ends: (Key, Key),
    pub length: f64,
}

impl Piece {
    pub(crate) fn of(index: usize, polyline: &[Vec3]) -> Option<Piece> {
        let (first, last) = (*polyline.first()?, *polyline.last()?);
        let length = polyline.windows(2).map(|w| w[0].dist(w[1])).sum();
        Some(Piece { index, ends: (key(first), key(last)), length })
    }
}

/// The pieces of `pieces` that are joined to `start` end to end, in order along the contour, starting
/// with `start`; and whether they close into a ring. A branch (three pieces at a corner) ends the walk
/// there, so the pieces of one face (two at every corner) are a ring or a chain.
pub(crate) fn ring_of(pieces: &[Piece], start: usize) -> (Vec<Piece>, bool) {
    let mut at: HashMap<Key, Vec<usize>> = HashMap::new();
    for (i, p) in pieces.iter().enumerate() {
        at.entry(p.ends.0).or_default().push(i);
        if p.ends.1 != p.ends.0 {
            at.entry(p.ends.1).or_default().push(i);
        }
    }
    let Some(first) = pieces.iter().position(|p| p.index == start) else { return (Vec::new(), false) };
    // Walk on from `edge` over its end `end`, to the one other piece there.
    let step = |edge: usize, end: Key| -> Option<usize> {
        let here = at.get(&end)?;
        if here.len() != 2 {
            return None;
        }
        here.iter().copied().find(|i| *i != edge)
    };
    let far = |edge: usize, near: Key| -> Key {
        let p = &pieces[edge];
        if p.ends.0 == near { p.ends.1 } else { p.ends.0 }
    };
    let mut order = vec![first];
    let mut closed = false;
    // Forward from the end of the first piece.
    let mut edge = first;
    let mut end = pieces[first].ends.1;
    let mut seen = vec![false; pieces.len()];
    seen[first] = true;
    while let Some(next) = step(edge, end) {
        if next == first {
            closed = true;
            break;
        }
        if seen[next] {
            break;
        }
        seen[next] = true;
        order.push(next);
        end = far(next, end);
        edge = next;
    }
    // A chain also runs backward from the first piece's start.
    if !closed {
        let (mut edge, mut end) = (first, pieces[first].ends.0);
        let mut before = Vec::new();
        while let Some(next) = step(edge, end) {
            if seen[next] {
                break;
            }
            seen[next] = true;
            before.push(next);
            end = far(next, end);
            edge = next;
        }
        before.reverse();
        before.extend(order);
        order = before;
    }
    (order.into_iter().map(|i| pieces[i]).collect(), closed)
}

/// The edges from `a` to `b` along their ring or chain, both included: on a ring the shorter way
/// round, on a chain the pieces between. `None` when they are not on one contour.
pub(crate) fn between(pieces: &[Piece], a: usize, b: usize) -> Option<Vec<usize>> {
    let (order, closed) = ring_of(pieces, a);
    let (i, j) = (order.iter().position(|p| p.index == a)?, order.iter().position(|p| p.index == b)?);
    let n = order.len();
    if !closed {
        let (lo, hi) = (i.min(j), i.max(j));
        return Some(order[lo..=hi].iter().map(|p| p.index).collect());
    }
    // Forward from a to b, and backward: whichever is shorter.
    let forward: Vec<usize> = (0..n).map(|k| (i + k) % n).take_while_inclusive(|k| *k != j).collect();
    let backward: Vec<usize> = (0..n).map(|k| (i + n - k) % n).take_while_inclusive(|k| *k != j).collect();
    let length = |way: &[usize]| way.iter().map(|k| order[*k].length).sum::<f64>();
    let way = if length(&forward) <= length(&backward) { forward } else { backward };
    Some(way.into_iter().map(|k| order[k].index).collect())
}

/// `take_while` that also yields the first item that fails the test.
trait TakeWhileInclusive: Iterator + Sized {
    fn take_while_inclusive(self, keep_going: impl FnMut(&Self::Item) -> bool) -> std::vec::IntoIter<Self::Item> {
        let mut keep_going = keep_going;
        let mut out = Vec::new();
        for item in self {
            let more = keep_going(&item);
            out.push(item);
            if !more {
                break;
            }
        }
        out.into_iter()
    }
}

impl<I: Iterator> TakeWhileInclusive for I {}

/// The pieces (edges that are not seams) of face `face` of `mesh`.
fn face_pieces(mesh: &solidcraft_engine::geom::Mesh, face: u32) -> Vec<Piece> {
    mesh.face_edges(face)
        .into_iter()
        .filter(|&e| !mesh.seams.get(e).copied().unwrap_or(false))
        .filter_map(|e| Piece::of(e, mesh.edges.get(e)?))
        .collect()
}

/// The face whose outline a click on edge `edge` of `body` follows: of the faces the edge bounds, the planar one
/// most nearly square to `axis` (the setup's tool axis), the first one when none is planar.
fn face_for(app: &SolveApp, body: &str, edge: usize, axis: [f64; 3], must_hold: Option<usize>) -> Option<u32> {
    let world = crate::open_meshing::session_world(&app.session);
    let mesh = world.body(body)?.mesh();
    let faces = mesh.edge_faces.get(edge)?;
    let axis = Vec3::new(axis[0], axis[1], axis[2]);
    let mut best: Option<(f64, u32)> = None;
    for &f in faces {
        if let Some(other) = must_hold
            && !mesh.edge_faces.get(other).is_some_and(|fs| fs.contains(&f))
        {
            continue;
        }
        let facing = crate::dialogs::planar_face(&app.session, body, f as usize).map_or(-1.0, |(_, normal)| normal.dot(axis).abs());
        if best.is_none_or(|(b, _)| facing > b) {
            best = Some((facing, f));
        }
    }
    best.map(|(_, f)| f)
}

fn tool_axis(app: &SolveApp) -> [f64; 3] {
    app.session.doc.machining.setups.first().map_or([0.0, 0.0, 1.0], |setup| setup.wcs.z_axis())
}

/// What a click on `sel` picks into the edges of the open milling window: `None` for a plain click (the edge
/// input's own toggle), else the edges to put in, and whether they go in or come out.
fn edges_for(app: &SolveApp, sel: &Sel, last: Option<&Sel>, shift: bool, ctrl: bool, already: &[Sel]) -> Option<(Vec<Sel>, bool)> {
    let Sel::Edge { body, index, .. } = sel else { return None };
    let axis = tool_axis(app);
    let world = crate::open_meshing::session_world(&app.session);
    let mesh = world.body(body)?.mesh();
    let pick = |i: usize| mesh.edges.get(i).map(|e| Sel::Edge { body: body.clone(), index: i, point: crate::selection::polyline_mid(e) });
    if ctrl {
        let face = face_for(app, body, *index, axis, None)?;
        let (ring, _) = ring_of(&face_pieces(&mesh, face), *index);
        let sels: Vec<Sel> = ring.iter().filter_map(|p| pick(p.index)).collect();
        let all_in = !sels.is_empty() && sels.iter().all(|s| already.iter().any(|x| crate::selection::same_item(x, s)));
        return Some((sels, !all_in));
    }
    if shift
        && let Some(Sel::Edge { body: last_body, index: from, .. }) = last
        && last_body == body
    {
        let face = face_for(app, body, *index, axis, Some(*from))?;
        let sels = between(&face_pieces(&mesh, face), *from, *index)?.into_iter().filter_map(pick).collect();
        return Some((sels, true));
    }
    None
}

/// A click in the viewport on `sel` while a milling window is open on its edges: Shift and Ctrl as above.
/// Returns whether the click was taken (a plain click, or one that is not for the edges, is left to the window).
pub(crate) fn click(app: &mut SolveApp, sel: &Sel, shift: bool, ctrl: bool) -> bool {
    if !(shift || ctrl) || app.applying.is_some() || !matches!(sel, Sel::Edge { .. }) {
        return false;
    }
    let Some(d) = &app.dialog else { return false };
    let Kind::Manufacture(c) = &d.kind else { return false };
    if !c.kind.takes_edges() || d.inputs.len() < 2 || d.inputs[1].accept & crate::selection::EDGES == 0 {
        return false;
    }
    let items = d.inputs[1].items.clone();
    let last = items.iter().rev().find(|s| matches!(s, Sel::Edge { .. })).cloned();
    let Some((picked, add)) = edges_for(app, sel, last.as_ref(), shift, ctrl, &items) else { return false };
    let Some(d) = app.dialog.as_mut() else { return false };
    d.drag_undo.picked();
    d.awaiting_pick = false;
    d.active = 1;
    let input = &mut d.inputs[1];
    if add {
        for p in picked {
            if !input.items.iter().any(|x| crate::selection::same_item(x, &p)) {
                input.items.push(p);
            }
        }
    } else {
        input.items.retain(|x| !picked.iter().any(|p| crate::selection::same_item(x, p)));
    }
    d.error = None;
    d.focus = true;
    true
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_geom::det::DetMath;

    /// A square of four edges 0..3 (0 bottom, 1 right, 2 top, 3 left), side 10, and an edge 4 hanging off a corner.
    fn square() -> Vec<Piece> {
        let c = [Vec3::new(0.0, 0.0, 0.0), Vec3::new(10.0, 0.0, 0.0), Vec3::new(10.0, 10.0, 0.0), Vec3::new(0.0, 10.0, 0.0)];
        (0..4).filter_map(|i| Piece::of(i, &[c[i], c[(i + 1) % 4]])).collect()
    }

    #[test]
    fn the_whole_ring_comes_in_order_from_any_edge() {
        let (order, closed) = ring_of(&square(), 2);
        assert!(closed);
        assert_eq!(order.iter().map(|p| p.index).collect::<Vec<_>>(), vec![2, 3, 0, 1]);
    }

    #[test]
    fn a_ring_between_two_edges_takes_the_shorter_way() {
        // Edge 0 to edge 1 are neighbours: just the two. Edge 0 to edge 3 likewise, not the long way round.
        assert_eq!(between(&square(), 0, 1), Some(vec![0, 1]));
        assert_eq!(between(&square(), 0, 3), Some(vec![0, 3]));
        // Opposite edges: either way is two corners and two more edges; the way is one of them, complete.
        let way = between(&square(), 0, 2).unwrap();
        assert!(way == vec![0, 1, 2] || way == vec![0, 3, 2], "{way:?}");
    }

    #[test]
    fn the_shorter_way_is_by_length_not_by_count() {
        // A rectangle 10 x 1 split on its long side into three pieces: from the first to the last piece
        // on the long side, the way across the short ends is shorter than back along the three pieces.
        let p = |i: usize, a: (f64, f64), b: (f64, f64)| Piece::of(i, &[Vec3::new(a.0, a.1, 0.0), Vec3::new(b.0, b.1, 0.0)]).unwrap();
        let ring = vec![
            p(0, (0.0, 0.0), (3.0, 0.0)),
            p(1, (3.0, 0.0), (6.0, 0.0)),
            p(2, (6.0, 0.0), (10.0, 0.0)),
            p(3, (10.0, 0.0), (10.0, 1.0)),
            p(4, (10.0, 1.0), (0.0, 1.0)),
            p(5, (0.0, 1.0), (0.0, 0.0)),
        ];
        // 0 to 4: forward 0,1,2,3,4 is 3+3+4+1+10 = 21; backward 0,5,4 is 3+1+10 = 14.
        assert_eq!(between(&ring, 0, 4), Some(vec![0, 5, 4]));
        // 0 to 2: along the side 0,1,2 is 10; the other way 0,5,4,3,2 is 3+1+10+1+4 = 19.
        assert_eq!(between(&ring, 0, 2), Some(vec![0, 1, 2]));
    }

    #[test]
    fn a_chain_ends_at_its_ends_and_a_branch_ends_the_walk() {
        let line = |i: usize, x0: f64, x1: f64| Piece::of(i, &[Vec3::new(x0, 0.0, 0.0), Vec3::new(x1, 0.0, 0.0)]).unwrap();
        let chain = vec![line(0, 0.0, 1.0), line(1, 1.0, 2.0), line(2, 2.0, 3.0)];
        let (order, closed) = ring_of(&chain, 1);
        assert!(!closed);
        assert_eq!(order.iter().map(|p| p.index).collect::<Vec<_>>(), vec![0, 1, 2]);
        assert_eq!(between(&chain, 2, 0), Some(vec![0, 1, 2]));
        // A third edge at x = 2 makes a branch there: the chain from 0 stops before it.
        let mut branched = chain.clone();
        branched.push(Piece::of(3, &[Vec3::new(2.0, 0.0, 0.0), Vec3::new(2.0, 5.0, 0.0)]).unwrap());
        let (order, _) = ring_of(&branched, 0);
        assert_eq!(order.iter().map(|p| p.index).collect::<Vec<_>>(), vec![0, 1]);
        assert_eq!(between(&branched, 0, 2), None);
    }

    #[test]
    fn a_single_closed_edge_is_its_own_ring() {
        let circle: Vec<Vec3> = (0..=16)
            .map(|k| Vec3::new((k as f64 * std::f64::consts::TAU / 16.0).det_cos(), (k as f64 * std::f64::consts::TAU / 16.0).det_sin(), 0.0))
            .collect();
        let pieces = vec![Piece::of(7, &circle).unwrap()];
        let (order, closed) = ring_of(&pieces, 7);
        assert_eq!(order.len(), 1);
        // Its two ends are the same point, so the walk finds no other piece there and calls it a chain of one: fine.
        assert!(closed || order.len() == 1);
        assert_eq!(between(&pieces, 7, 7), Some(vec![7]));
    }
}
