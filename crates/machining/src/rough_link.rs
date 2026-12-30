//! Roughing, layer 1: ways through ground that is already cleared.
//!
//! The state is the material left as cells (`Stock`). A way between two places at depth is searched in that state and is
//! safe by construction: every sample of it has the whole cutter, plus a margin, clear of material and inside the area the
//! cutter may go in. Nothing is repaired afterwards. The search is a plain grid search (A*) over the cleared ground; the
//! result is straightened by going to the farthest place that is in sight from the last one.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use cad_values::Vec2;
use solidcraft_geom::prelude::*;

use crate::load::Stock;

/// Margin between the cutter and the material on every sample of a way (mm).
pub(crate) const MARGIN: f64 = 0.1;
/// Most grid cells the search looks at: a place not reached within this is not reached (the caller lifts instead).
const MOST_CELLS: usize = 20_000;

/// Whether the straight way from `a` to `b` is clear: the cutter of radius `r` is free of material and inside `free` on every sample.
pub(crate) fn in_sight(seen: &Stock, free: &dyn Fn(Vec2) -> bool, a: Vec2, b: Vec2, r: f64) -> bool {
    let steps = (a.dist(b) / (0.1 * r)).ceil().clamp(1.0, 8000.0) as usize;
    (0..=steps).all(|k| {
        let q = a.lerp(b, k as f64 / steps as f64);
        // Where the cutter stands it may touch material (it has just cut there), and the end is where it will cut.
        free(q) && (k == 0 || !seen.touches(q, if k == steps { 0.995 * r } else { r + MARGIN }))
    })
}

fn total(a: Vec2, way: &[Vec2]) -> f64 {
    std::iter::once(a).chain(way.iter().copied()).zip(way.iter().copied()).map(|(p, q)| p.dist(q)).sum()
}

/// The shortest safe way from `a` to `b` through cleared ground, as the corners to go through (`b` last, `a` left out), or `None`
/// when there is none no longer than `longest`.
pub(crate) fn find(seen: &Stock, free: &dyn Fn(Vec2) -> bool, a: Vec2, b: Vec2, r: f64, longest: f64) -> Option<Vec<Vec2>> {
    if a.dist(b) > longest {
        return None;
    }
    if in_sight(seen, free, a, b, r) {
        return Some(vec![b]);
    }
    let h = 0.5 * r;
    // A little more room on the grid than on a way, so that the step from one node to the next is in sight as well.
    let open = |p: Vec2| free(p) && !seen.touches(p, r + MARGIN + 0.25 * h);
    // The grid hangs on `a`: node (i, j) is a + (i, j) * h; the node nearest to `b` stands for `b`.
    let node = |c: (i64, i64)| a + Vec2::new(c.0 as f64 * h, c.1 as f64 * h);
    let goal = (((b.x - a.x) / h).round() as i64, ((b.y - a.y) / h).round() as i64);
    let mut best: HashMap<(i64, i64), f64> = HashMap::new();
    let mut from: HashMap<(i64, i64), (i64, i64)> = HashMap::new();
    let mut queue = BinaryHeap::new();
    // Ordered by estimated length (A*), ties by the node: the same search every time.
    let key = |cost: f64| Reverse((cost * 1.0e6) as i64);
    best.insert((0, 0), 0.0);
    queue.push((key(a.dist(b)), Reverse((0i64, 0i64))));
    let mut looked = 0usize;
    while let Some((_, Reverse(cur))) = queue.pop() {
        if cur == goal {
            break;
        }
        looked += 1;
        if looked > MOST_CELLS {
            return None;
        }
        let cost = best.get(&cur).copied().unwrap_or(f64::INFINITY);
        for (di, dj) in [(1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)] {
            let next = (cur.0 + di, cur.1 + dj);
            let p = node(next);
            if p.dist(a) > longest || p.dist(b) > longest {
                continue;
            }
            let step = cost + h * if di != 0 && dj != 0 { std::f64::consts::SQRT_2 } else { 1.0 };
            if step >= best.get(&next).copied().unwrap_or(f64::INFINITY) {
                continue;
            }
            if next != goal && !open(p) {
                continue;
            }
            best.insert(next, step);
            from.insert(next, cur);
            queue.push((key(step + p.dist(b)), Reverse(next)));
        }
    }
    if !from.contains_key(&goal) {
        return None;
    }
    let mut cells = vec![goal];
    while let Some(&p) = cells.last().and_then(|c| from.get(c)) {
        cells.push(p);
    }
    cells.reverse();
    let mut points: Vec<Vec2> = cells.iter().map(|c| node(*c)).collect();
    if let Some(last) = points.last_mut() {
        *last = b;
    }
    // Straightened: from each place to the farthest one in sight.
    let mut way = Vec::new();
    let mut at = 0;
    while at + 1 < points.len() {
        let next = (at + 1..points.len()).rev().find(|&k| in_sight(seen, free, points[at], points[k], r))?;
        way.push(points[next]);
        at = next;
    }
    (total(a, &way) <= longest).then_some(way)
}

#[cfg(test)]
mod tests {
    use super::*;
    use crate::offset::Shape;
    use cad_values::{Loop2, Region2};

    fn stock(x1: f64, y1: f64, r: f64) -> Stock {
        let outer = Loop2::polygon(&[Vec2::new(0.0, 0.0), Vec2::new(x1, 0.0), Vec2::new(x1, y1), Vec2::new(0.0, y1)]);
        let shape = Shape::from_regions(&[Region2 { outer, holes: Vec::new() }], 0.01).unwrap();
        Stock::new(&shape, r).unwrap()
    }

    #[test]
    fn clear_ground_is_one_straight_way() {
        let mut seen = stock(10.0, 10.0, 2.0);
        seen.keep(|_| false);
        let way = find(&seen, &|_| true, Vec2::new(1.0, 1.0), Vec2::new(9.0, 9.0), 2.0, 20.0).unwrap();
        assert_eq!(way, vec![Vec2::new(9.0, 9.0)]);
    }

    #[test]
    fn a_bar_of_material_is_gone_round_and_every_sample_is_clear() {
        // A bar across x = 5 from y = 0 to 12 stays: the way goes round its end.
        let mut seen = stock(20.0, 20.0, 1.0);
        seen.keep(|p| (p.x - 5.0).abs() < 1.0 && p.y < 12.0);
        let (a, b) = (Vec2::new(2.0, 3.0), Vec2::new(8.0, 3.0));
        let way = find(&seen, &|_| true, a, b, 1.0, 40.0).expect("a way round");
        assert!(way.len() >= 2 && way.last() == Some(&b));
        let mut at = a;
        for p in &way {
            assert!(in_sight(&seen, &|_| true, at, *p, 1.0), "{at:?} -> {p:?} meets material");
            at = *p;
        }
        assert!(total(a, &way) > 8.0, "longer than the straight way");
    }

    #[test]
    fn no_way_inside_the_area_or_inside_the_limit_is_none() {
        let mut seen = stock(20.0, 20.0, 1.0);
        seen.keep(|p| (p.x - 5.0).abs() < 1.0);
        let inside = |p: Vec2| p.x >= 0.0 && p.x <= 20.0 && p.y >= 0.0 && p.y <= 20.0;
        assert!(find(&seen, &inside, Vec2::new(2.0, 10.0), Vec2::new(8.0, 10.0), 1.0, 40.0).is_none());
        let mut half = stock(20.0, 20.0, 1.0);
        half.keep(|p| (p.x - 5.0).abs() < 1.0 && p.y < 12.0);
        assert!(find(&half, &|_| true, Vec2::new(2.0, 3.0), Vec2::new(8.0, 3.0), 1.0, 8.0).is_none());
    }
}
