//! The centre line (medial axis) of a pocket: the points with the most room around them. It comes
//! from the Voronoi diagram of points sampled along the boundary, keeping only the edges between
//! boundary points that see the centre under a wide angle, so samples next to each other on a smooth
//! wall make no branch. How much room a point has is measured on the exact boundary.

use std::cmp::Reverse;
use std::collections::{BinaryHeap, HashMap};

use cad_values::Vec2;
use solidcraft_geom::prelude::*;
use spade::{DelaunayTriangulation, Point2, Triangulation};

use crate::offset::Shape;
use crate::{CamError, Result};
use cad_geom::det::DetMath;

/// Most boundary samples of one pocket.
const MAX_SAMPLES: usize = 40_000;
/// Two wall points closer than this angle, seen from the centre, make no branch (radians).
const MIN_ANGLE: f64 = 0.6;
/// Centre points closer than this are one (mm).
const MERGE: f64 = 1e-4;

#[derive(Clone, Copy, Debug)]
pub(crate) struct Node {
    pub p: Vec2,
    /// Distance to the nearest wall (mm).
    pub room: f64,
    /// The next node towards the root; a root is its own parent.
    pub parent: usize,
}

/// One connected part of the centre line: the runs to cut, each from a node already reached to a
/// dead end, the first starting at the root (the point with the most room).
#[derive(Clone, Debug)]
pub(crate) struct Part {
    pub root: usize,
    pub runs: Vec<Vec<usize>>,
}

#[derive(Clone, Debug)]
pub(crate) struct Skeleton {
    pub nodes: Vec<Node>,
    pub parts: Vec<Part>,
}

impl Skeleton {
    /// The centre line of `shape` where the room is at least `min_room`; samples `spacing` apart.
    pub fn new(shape: &Shape, min_room: f64, spacing: f64) -> Result<Skeleton> {
        let samples = shape.samples(spacing);
        if samples.len() > MAX_SAMPLES {
            return Err(CamError::TooLarge(format!("the pocket's outline is too long for this tool ({} samples)", samples.len())));
        }
        let points: Vec<Point2<f64>> = samples.iter().filter(|p| p.is_finite()).map(|p| Point2::new(p.x, p.y)).collect();
        let failed = |e: spade::InsertionError| CamError::Invalid(format!("the pocket's centre line could not be found: {e}"));
        let mesh: DelaunayTriangulation<Point2<f64>> = DelaunayTriangulation::bulk_load(points).map_err(failed)?;

        let mut nodes: Vec<Node> = Vec::new();
        let mut at: HashMap<(i64, i64), usize> = HashMap::new();
        let mut of_face: HashMap<usize, Option<usize>> = HashMap::new();
        let mut widest: Option<usize> = None;
        for face in mesh.inner_faces() {
            let c = face.circumcenter();
            let p = Vec2::new(c.x, c.y);
            let room = if p.is_finite() { shape.dist(p) } else { 0.0 };
            if !(room >= min_room) || !shape.inside(p, room) {
                of_face.insert(face.fix().index(), None);
                continue;
            }
            let key = ((p.x / MERGE).round() as i64, (p.y / MERGE).round() as i64);
            let i = *at.entry(key).or_insert_with(|| {
                nodes.push(Node { p, room, parent: nodes.len() });
                nodes.len() - 1
            });
            of_face.insert(face.fix().index(), Some(i));
            if widest.is_none_or(|w| nodes[i].room > nodes[w].room) {
                widest = Some(i);
            }
        }
        let Some(widest) = widest else { return Ok(Skeleton { nodes, parts: Vec::new() }) };

        let mut next: Vec<Vec<usize>> = vec![Vec::new(); nodes.len()];
        for edge in mesh.undirected_edges() {
            let e = edge.as_directed();
            let face = |f: Option<usize>| f.and_then(|f| of_face.get(&f).copied().flatten());
            let (Some(i), Some(j)) = (face(e.face().as_inner().map(|f| f.fix().index())), face(e.rev().face().as_inner().map(|f| f.fix().index())))
            else {
                continue;
            };
            let [a, b] = edge.vertices().map(|v| Vec2::new(v.position().x, v.position().y));
            let apart = a.dist(b);
            let seen = 2.0 * (apart / (2.0 * nodes[i].room.min(nodes[j].room))).clamp(0.0, 1.0).det_asin();
            if i != j && apart > 2.2 * spacing && seen > MIN_ANGLE {
                next[i].push(j);
                next[j].push(i);
            }
        }

        let mut parts = Vec::new();
        let mut done = vec![false; nodes.len()];
        let mut order: Vec<usize> = (0..nodes.len()).filter(|i| !next[*i].is_empty() || *i == widest).collect();
        order.sort_by(|a, b| nodes[*b].room.total_cmp(&nodes[*a].room).then(a.cmp(b)));
        for root in order {
            if !done[root] {
                parts.push(part(root, &mut nodes, &next, &mut done));
            }
        }
        Ok(Skeleton { nodes, parts })
    }

    /// The nodes from `from` to `to` along the tree (both included); empty when they are not connected.
    pub fn route(&self, from: usize, to: usize) -> Vec<usize> {
        let up = |mut i: usize| {
            let mut out = vec![i];
            while self.nodes[i].parent != i && out.len() <= self.nodes.len() {
                i = self.nodes[i].parent;
                out.push(i);
            }
            out
        };
        let (mut a, mut b) = (up(from), up(to));
        if a.last() != b.last() {
            return Vec::new();
        }
        let mut meet = None;
        while let (Some(x), Some(y)) = (a.last().copied(), b.last().copied()) {
            if x != y {
                break;
            }
            meet = Some(x);
            a.pop();
            b.pop();
        }
        a.extend(meet);
        a.extend(b.into_iter().rev());
        a
    }
}

/// The part around `root`: the shortest way from the root to every node gives the tree; at a fork the
/// short branches are cut first and the longest one last, so the tool travels back as little as it can.
fn part(root: usize, nodes: &mut [Node], next: &[Vec<usize>], done: &mut [bool]) -> Part {
    let mut far: HashMap<usize, f64> = HashMap::from([(root, 0.0)]);
    let mut heap = BinaryHeap::from([(Reverse(0_u64), root)]);
    let mut reached = Vec::new();
    while let Some((_, i)) = heap.pop() {
        if std::mem::replace(&mut done[i], true) {
            continue;
        }
        reached.push(i);
        let d = far.get(&i).copied().unwrap_or(0.0);
        for &j in &next[i] {
            let dj = d + nodes[i].p.dist(nodes[j].p);
            if !done[j] && far.get(&j).is_none_or(|old| dj < *old) {
                far.insert(j, dj);
                nodes[j].parent = i;
                heap.push((Reverse((dj * 1e6) as u64), j));
            }
        }
    }
    // How far each node's longest way down goes.
    let mut deep: HashMap<usize, f64> = HashMap::new();
    let mut children: HashMap<usize, Vec<usize>> = HashMap::new();
    for &i in reached.iter().rev() {
        let own = deep.get(&i).copied().unwrap_or(0.0);
        let parent = nodes[i].parent;
        if parent != i {
            let d = own + nodes[i].p.dist(nodes[parent].p);
            let e = deep.entry(parent).or_insert(0.0);
            *e = e.max(d);
            children.entry(parent).or_default().push(i);
        }
    }
    let length = |i: usize| deep.get(&i).copied().unwrap_or(0.0);
    let mut runs = Vec::new();
    let mut stack = vec![vec![root]];
    while let Some(mut run) = stack.pop() {
        while let Some(mut kids) = run.last().and_then(|i| children.get(i)).cloned() {
            kids.sort_by(|a, b| length(*a).total_cmp(&length(*b)).then(a.cmp(b)));
            let (Some(&short), Some(&fork)) = (kids.first(), run.last()) else { break };
            // The stack gives the last one first: longest pushed first.
            stack.extend(kids[1..].iter().rev().map(|k| vec![fork, *k]));
            run.push(short);
        }
        runs.push(run);
    }
    Part { root, runs }
}
