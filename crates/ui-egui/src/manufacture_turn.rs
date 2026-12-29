//! The turned part in the material view: the rotation body that `machining.turn.simulate` leaves after each
//! operation, drawn as quads (the profile turned about the work Z axis), the collisions as markers, the
//! deviation from the finished contour as colours on the last picture. The pictures are made once, with the
//! simulation, so playing the program only picks the one after the operation that has been reached.

use std::f64::consts::TAU;

use serde_json::Value;

use crate::manufacture_material::{Class, Frame, Hit, MOST_MARKERS, MOST_QUADS, Material, MaterialMesh, Quad, Totals};

/// A stretch of the stock: Z range and the `(r_in, r_out)` rings of material.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct TurnRun {
    pub z0: f64,
    pub z1: f64,
    pub rings: Vec<(f64, f64)>,
}

/// A stretch of Z where the material deviates from the contour.
#[derive(Clone, Copy, Debug, PartialEq)]
pub(crate) struct TurnRegion {
    pub z0: f64,
    pub z1: f64,
    pub rest: bool,
    pub max: f64,
}

fn runs_of(v: &Value) -> Vec<TurnRun> {
    v.as_array()
        .into_iter()
        .flatten()
        .filter_map(|r| {
            let rings = r["rings"].as_array()?.iter().filter_map(|x| Some((x[0].as_f64()?, x[1].as_f64()?))).collect();
            Some(TurnRun { z0: r["z_from"].as_f64()?, z1: r["z_to"].as_f64()?, rings })
        })
        .collect()
}

/// What of `a` (rings) is not covered by `b`.
fn minus(a: &[(f64, f64)], b: &[(f64, f64)]) -> Vec<(f64, f64)> {
    let mut out = Vec::new();
    for &(lo, hi) in a {
        let mut pieces = vec![(lo, hi)];
        for &(c, d) in b {
            let mut next = Vec::new();
            for (p, q) in pieces {
                if d <= p || c >= q {
                    next.push((p, q));
                    continue;
                }
                if c > p {
                    next.push((p, c));
                }
                if d < q {
                    next.push((d, q));
                }
            }
            pieces = next;
        }
        out.extend(pieces);
    }
    out
}

/// The faces of the stock `runs` turned about the work Z axis, in model coordinates. `class` gives the colour class of
/// a face of the outside or the bore between `z0` and `z1`.
pub(crate) fn revolve(runs: &[TurnRun], frame: &Frame, class: &dyn Fn(f64, f64) -> Class) -> MaterialMesh {
    let surfaces: usize = runs.iter().map(|r| r.rings.iter().map(|x| if x.0 > 1e-9 { 2 } else { 1 }).sum::<usize>() + 2).sum();
    let n = (MOST_QUADS / surfaces.max(1)).clamp(8, 48);
    let angles: Vec<f64> = (0..=n).map(|i| TAU * i as f64 / n as f64).collect();
    let (cos, sin): (Vec<f64>, Vec<f64>) = angles.iter().map(|a| (cad_geom::det::cos(*a), cad_geom::det::sin(*a))).unzip();
    let point = |r: f64, i: usize, z: f64| -> [f32; 3] {
        let m = frame.to_model([r * cos[i], r * sin[i], z]);
        [m[0] as f32, m[1] as f32, m[2] as f32]
    };
    let normal = |nx: f64, ny: f64, nz: f64| frame.dir_to_model([nx as f32, ny as f32, nz as f32]);
    let mut quads: Vec<Quad> = Vec::new();
    let mut truncated = false;
    let mut push = |quads: &mut Vec<Quad>, p: [[f32; 3]; 4], nrm: [f32; 3], class: Class| {
        if quads.len() >= MOST_QUADS {
            truncated = true;
        } else {
            quads.push(Quad { p, n: nrm, ns: [nrm; 4], class });
        }
    };
    for (k, run) in runs.iter().enumerate() {
        let class_here = class(run.z0, run.z1);
        for &(ri, ro) in &run.rings {
            for i in 0..n {
                let nout = normal(0.5 * (cos[i] + cos[i + 1]), 0.5 * (sin[i] + sin[i + 1]), 0.0);
                push(&mut quads, [point(ro, i, run.z0), point(ro, i + 1, run.z0), point(ro, i + 1, run.z1), point(ro, i, run.z1)], nout, class_here);
                if ri > 1e-9 {
                    let nin = normal(-0.5 * (cos[i] + cos[i + 1]), -0.5 * (sin[i] + sin[i + 1]), 0.0);
                    push(
                        &mut quads,
                        [point(ri, i, run.z0), point(ri, i, run.z1), point(ri, i + 1, run.z1), point(ri, i + 1, run.z0)],
                        nin,
                        class_here,
                    );
                }
            }
        }
        // The end faces that no neighbour covers.
        let before: &[(f64, f64)] = if k == 0 { &[] } else { &runs[k - 1].rings };
        let after: &[(f64, f64)] = runs.get(k + 1).map_or(&[], |r| r.rings.as_slice());
        for (rings, z, up) in [(minus(&run.rings, before), run.z0, false), (minus(&run.rings, after), run.z1, true)] {
            for (a, b) in rings {
                let nz = normal(0.0, 0.0, if up { 1.0 } else { -1.0 });
                for i in 0..n {
                    let q = if up {
                        [point(a, i, z), point(b, i, z), point(b, i + 1, z), point(a, i + 1, z)]
                    } else {
                        [point(a, i, z), point(a, i + 1, z), point(b, i + 1, z), point(b, i, z)]
                    };
                    push(&mut quads, q, nz, Class::Stock);
                }
            }
        }
    }
    MaterialMesh { at: 0, part: 0, quads, truncated }
}

/// The nearest of `points` (work coordinates `[x, y, z, feed]`) to the collision at `[r, z]`.
fn nearest(points: &[[f64; 4]], at: [f64; 2]) -> usize {
    let d = |p: &[f64; 4]| (p[0] - at[0]) * (p[0] - at[0]) + (p[2] - at[1]) * (p[2] - at[1]);
    points.iter().enumerate().min_by(|a, b| d(a.1).total_cmp(&d(b.1))).map_or(0, |(i, _)| i)
}

/// The material of a lathe setup from a `machining.turn.simulate` reply (run with `steps`). `ops` are the operations of
/// the simulation's plan in order, each with its name and its points in work coordinates; `times[k][i]` is when point
/// `i` of operation `k` is reached. `None` when the reply holds no stock.
pub(crate) fn material(reply: &Value, frame: Frame, ops: &[(String, Vec<[f64; 4]>)], times: Vec<Vec<f64>>, incomplete: bool) -> Option<Material> {
    let stock = runs_of(&serde_json::json!([reply["stock"]]));
    if stock.is_empty() {
        return None;
    }
    let by_name =
        |name: &str| reply["operations"].as_array().into_iter().flatten().find(|o| o["name"] == name && o["simulated"].as_bool() == Some(true));
    let regions: Vec<TurnRegion> = reply["deviation"]["regions"]
        .as_array()
        .into_iter()
        .flatten()
        .filter_map(|r| Some(TurnRegion { z0: r["z_from"].as_f64()?, z1: r["z_to"].as_f64()?, rest: r["kind"] == "rest", max: r["max"].as_f64()? }))
        .collect();
    let compared = reply["deviation"]["compared_z"].as_array().and_then(|a| Some((a.first()?.as_f64()?, a.get(1)?.as_f64()?)));
    let mut states: Vec<Vec<TurnRun>> = vec![stock];
    let mut incomplete = incomplete;
    for (name, _) in ops {
        let next = by_name(name).map(|o| runs_of(&o["runs"])).filter(|r| !r.is_empty());
        incomplete |= next.is_none();
        let keep = states.last().cloned().unwrap_or_default();
        states.push(next.unwrap_or(keep));
    }
    let last = states.len() - 1;
    let meshes: Vec<MaterialMesh> = states
        .iter()
        .enumerate()
        .map(|(k, runs)| {
            if k != last || compared.is_none() {
                return revolve(runs, &frame, &|_, _| Class::Stock);
            }
            revolve(runs, &frame, &|z0, z1| {
                let mid = 0.5 * (z0 + z1);
                if let Some(r) = regions.iter().find(|r| mid >= r.z0 - 1e-9 && mid <= r.z1 + 1e-9) {
                    return if r.rest { Class::rest(r.max) } else { Class::Gouge };
                }
                match compared {
                    Some((a, b)) if mid >= a && mid <= b => Class::OnSize,
                    _ => Class::Stock,
                }
            })
        })
        .collect();
    let mut totals = Totals { removed_volume: reply["removed_volume"].as_f64().unwrap_or(0.0), ..Totals::default() };
    for c in reply["collisions"].as_array().into_iter().flatten() {
        let Some(k) = ops.iter().position(|(n, _)| c["operation"] == n.as_str()) else { continue };
        let at = [c["at"][0].as_f64().unwrap_or(0.0), c["at"][1].as_f64().unwrap_or(0.0)];
        let hit = Hit { op: k, point: nearest(&ops[k].1, at), at: [at[0], 0.0, at[1]] };
        let (lines, marks) = if c["kind"] == "rapid_in_material" {
            (&mut totals.rapid_lines, &mut totals.rapid_marks)
        } else {
            (&mut totals.shank_lines, &mut totals.shank_marks)
        };
        *lines += 1;
        if marks.len() < MOST_MARKERS {
            marks.push(hit);
        }
    }
    totals.approximate = reply["collisions_truncated"].as_bool().unwrap_or(false);
    let counts: Vec<usize> = ops.iter().map(|o| o.1.len()).collect();
    let cell = reply["cell"].as_f64().unwrap_or(0.1);
    Some(Material::fixed(frame, cell, &counts, times, meshes, totals, incomplete))
}

#[cfg(test)]
mod tests {
    use super::*;
    use cad_geom::det::DetMath;

    fn frame() -> Frame {
        Frame { o: [0.0; 3], x: [1.0, 0.0, 0.0], y: [0.0, 1.0, 0.0], z: [0.0, 0.0, 1.0] }
    }

    #[test]
    fn a_stepped_shaft_is_drawn_as_rings_of_quads_with_the_steps_as_end_faces() {
        let runs = vec![TurnRun { z0: -50.0, z1: -20.0, rings: vec![(0.0, 20.0)] }, TurnRun { z0: -20.0, z1: 0.0, rings: vec![(0.0, 12.5)] }];
        let mesh = revolve(&runs, &frame(), &|_, _| Class::Stock);
        // 2 outer cylinders, the two ends of the shaft and the step's ring face (20 / 12.5): 5 rings of n quads, n = 48.
        assert_eq!(mesh.quads.len(), 5 * 48, "{}", mesh.quads.len());
        // Every point lies on a cylinder of one of the radii or on a face at a step.
        for q in &mesh.quads {
            for p in q.p {
                let r = f64::from(p[0]).det_hypot(f64::from(p[1]));
                assert!([20.0, 12.5].iter().any(|v| (r - v).abs() < 1e-3) || (-1e-4..=20.0).contains(&r), "{r}");
            }
        }
        // The outside normals point away from the axis.
        let q = &mesh.quads[0];
        let c = [q.p.iter().map(|p| p[0]).sum::<f32>() / 4.0, q.p.iter().map(|p| p[1]).sum::<f32>() / 4.0];
        assert!(q.n[0] * c[0] + q.n[1] * c[1] > 0.0);
    }

    #[test]
    fn a_bore_has_its_own_faces_turned_inward() {
        let runs = vec![TurnRun { z0: 0.0, z1: 10.0, rings: vec![(8.0, 20.0)] }];
        let mesh = revolve(&runs, &frame(), &|_, _| Class::Stock);
        // Outside, bore and two ring faces.
        assert_eq!(mesh.quads.len(), 4 * 48);
        let inward =
            mesh.quads.iter().filter(|q| q.p.iter().all(|p| (f64::from(p[0]).det_hypot(f64::from(p[1])) - 8.0).abs() < 1e-3)).collect::<Vec<_>>();
        assert_eq!(inward.len(), 48);
        for q in inward {
            let c = [q.p.iter().map(|p| p[0]).sum::<f32>() / 4.0, q.p.iter().map(|p| p[1]).sum::<f32>() / 4.0];
            assert!(q.n[0] * c[0] + q.n[1] * c[1] < 0.0);
        }
    }

    #[test]
    fn the_quads_stay_within_the_limit_and_say_so() {
        // 20 000 runs of at least 8 outer quads each are over the limit of 100 000 whatever the angular steps.
        let runs: Vec<TurnRun> =
            (0..20000).map(|i| TurnRun { z0: f64::from(i), z1: f64::from(i) + 1.0, rings: vec![(0.0, 10.0 + f64::from(i % 2))] }).collect();
        let mesh = revolve(&runs, &frame(), &|_, _| Class::Stock);
        assert!(mesh.quads.len() <= MOST_QUADS);
        assert!(mesh.truncated);
    }
}
