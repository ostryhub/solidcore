//! Wall attribution for a profile translated along a multi-curve path: which profile curve and
//! which path curve sweep each side face, decided by where the placed profile copies lie.

use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::topology::{edge, face, vertex, Brep, EdgeId, FaceId, VertexId};
use solidcore::Result;

use super::Curve;

/// Points closer than this are the same station or rim end.
const COINCIDENT: f64 = 1e-6;

/// A side face swept by one profile curve along one path curve.
pub(super) struct WallSource {
    pub(super) wall: FaceId,
    pub(super) profile: usize,
    pub(super) rail: usize,
}

/// The profile curve and path curve of every side face, proved by geometry: a wall is swept by
/// profile curve `p` along path curve `r` exactly when the copies of `p` placed at both stations
/// of `r` are both boundary edges of the wall. Needs a path of two or more curves; `None` when
/// any wall matches no pair or more than one, or a pair is claimed by two walls.
pub(super) fn wall_sources(
    profile: &[Curve],
    path: &[Curve],
    first_placement: Axis2Placement,
    result: &Brep,
    sides: &[FaceId],
) -> Result<Option<Vec<WallSource>>> {
    if path.len() < 2 || profile.is_empty() {
        return Ok(None);
    }
    let Some(stations) = stations(path) else {
        return Ok(None);
    };
    let Some(profile_ends) = profile.iter().map(ends).collect::<Option<Vec<_>>>() else {
        return Ok(None);
    };
    let placed_at = |station: usize, curve: usize| {
        let shift = stations[station] - stations[0];
        profile_ends[curve].map(|end| first_placement.transform_point(end) + shift)
    };
    let mut claimed = Vec::new();
    for &wall in sides {
        let mut rims = Vec::new();
        for boundary in face::p4::edges(result, wall, None, false, None)? {
            let [Some(left), Some(right)] = edge::vertices(result, boundary, None)?[..] else {
                continue;
            };
            let tolerance = COINCIDENT + vertex::tolerance(result, left)? + vertex::tolerance(result, right)?;
            rims.push((vertex::point(result, left)?, vertex::point(result, right)?, tolerance));
        }
        let lies_on_wall = |[a, b]: [Point3; 2]| {
            rims.iter().any(|&(left, right, tolerance)| {
                let straight = a.distance(left) <= tolerance && b.distance(right) <= tolerance;
                let reversed = a.distance(right) <= tolerance && b.distance(left) <= tolerance;
                straight || reversed
            })
        };
        let mut matches = Vec::new();
        for curve in 0..profile.len() {
            for rail in 0..path.len() {
                let at_start = lies_on_wall(placed_at(rail, curve));
                let at_end = lies_on_wall(placed_at(rail + 1, curve));
                if at_start && at_end {
                    matches.push((curve, rail));
                }
            }
        }
        let [(curve, rail)] = matches[..] else {
            return Ok(None);
        };
        if claimed.iter().any(|source: &WallSource| source.profile == curve && source.rail == rail) {
            return Ok(None);
        }
        claimed.push(WallSource { wall, profile: curve, rail });
    }
    Ok(Some(claimed))
}

/// An open end rim of a translational sweep: the wall edge lying on the placed profile curve at
/// the first or last station, with its end vertices in the profile curve's end order.
pub(super) struct OpenRim {
    pub(super) edge: EdgeId,
    pub(super) vertices: [VertexId; 2],
    pub(super) profile: usize,
    pub(super) rail: usize,
    pub(super) at_end: bool,
}

/// The open rims of already-matched walls: a wall on the first path curve has its profile curve's
/// placed copy at the first station as a boundary edge, a wall on the last path curve at the last
/// station. A rim not found exactly once is left out.
pub(super) fn open_rims(
    profile: &[Curve],
    path: &[Curve],
    first_placement: Axis2Placement,
    result: &Brep,
    walls: &[WallSource],
) -> Result<Vec<OpenRim>> {
    let (Some(stations), Some(profile_ends)) = (
        stations(path),
        profile.iter().map(ends).collect::<Option<Vec<_>>>(),
    ) else {
        return Ok(Vec::new());
    };
    let mut rims = Vec::new();
    for wall in walls {
        for (at_end, rail) in [(false, 0), (true, path.len() - 1)] {
            if wall.rail != rail {
                continue;
            }
            let station = if at_end { path.len() } else { 0 };
            let shift = stations[station] - stations[0];
            let placed = profile_ends[wall.profile].map(|end| first_placement.transform_point(end) + shift);
            let mut found = Vec::new();
            for boundary in face::p4::edges(result, wall.wall, None, false, None)? {
                let [Some(left), Some(right)] = edge::vertices(result, boundary, None)?[..] else {
                    continue;
                };
                let tolerance = COINCIDENT + vertex::tolerance(result, left)? + vertex::tolerance(result, right)?;
                let (a, b) = (vertex::point(result, left)?, vertex::point(result, right)?);
                if placed[0].distance(a) <= tolerance && placed[1].distance(b) <= tolerance {
                    found.push((boundary, [left, right]));
                } else if placed[0].distance(b) <= tolerance && placed[1].distance(a) <= tolerance {
                    found.push((boundary, [right, left]));
                }
            }
            if let [(edge, vertices)] = found[..] {
                rims.push(OpenRim { edge, vertices, profile: wall.profile, rail: wall.rail, at_end });
            }
        }
    }
    Ok(rims)
}

/// The two ends of a line or arc; other curves and closed ones have no certain ends here.
fn ends(curve: &Curve) -> Option<[Point3; 2]> {
    let point = |p: [f64; 3]| Point3::new(p[0], p[1], p[2]);
    let ends = match *curve {
        Curve::Line { start, end } => [point(start), point(end)],
        Curve::Arc { center, axis, reference, radius, start, end } => {
            let (center, axis, reference) = (point(center), point(axis), point(reference));
            let across = axis.cross(reference);
            let at = |angle: f64| center + (reference * angle.cos() + across * angle.sin()) * radius;
            [at(start), at(end)]
        }
        _ => return None,
    };
    (ends[0].distance(ends[1]) > COINCIDENT).then_some(ends)
}

/// The points along the path where its curves meet, from its start to its end: one more than
/// there are curves. The start is the end of the first curve that does not meet the second.
fn stations(path: &[Curve]) -> Option<Vec<Vec3>> {
    let all = path.iter().map(ends).collect::<Option<Vec<_>>>()?;
    let [first, second] = [all[0], all[1]];
    let meets_second = |p: Point3| second.iter().any(|&q| p.distance(q) <= COINCIDENT);
    let start = match first.map(meets_second) {
        [true, false] => first[1],
        [false, true] => first[0],
        _ => return None,
    };
    let mut stations = vec![start];
    for curve in &all {
        let from = *stations.last()?;
        let next = if from.distance(curve[0]) <= COINCIDENT {
            curve[1]
        } else if from.distance(curve[1]) <= COINCIDENT {
            curve[0]
        } else {
            return None;
        };
        stations.push(next);
    }
    Some(stations)
}

#[cfg(test)]
mod tests {
    use std::f64::consts::FRAC_PI_2;

    use solidcore::topology::{edge, face, vertex, EdgeId, FaceId, VertexId};
    use solidcore::sweep::api_brep::LinearSweepCurveSource;

    use crate::provenance::{
        Entity, GenerationRole, HistoryLink, HistoryOperand, HistoryRelation, HistoryRow, OperationHistory,
    };
    use crate::sweep::{sweep_placed_with_history, Curve, SweepFrame, SweepHistorySources};
    use crate::Body;

    fn line(a: [f64; 3], b: [f64; 3]) -> Curve {
        Curve::Line { start: a, end: b }
    }

    fn near(a: [f64; 3], b: [f64; 3]) -> bool {
        a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-6)
    }

    pub(super) struct Case {
        pub profile: Vec<Curve>,
        pub path: Vec<Curve>,
        pub cap: bool,
        pub rail_history: bool,
    }

    fn rectangle() -> Vec<Curve> {
        let p = [[0.0, 0.0, 0.0], [1.0, 0.0, 0.0], [1.0, 2.0, 0.0], [0.0, 2.0, 0.0]];
        (0..4).map(|i| line(p[i], p[(i + 1) % 4])).collect()
    }

    /// Where the corner and arc rails' curves meet, relative to the profile.
    const STATIONS: [[f64; 3]; 3] = [[0.0, 0.0, 0.0], [0.0, 0.0, 3.0], [3.0, 0.0, 6.0]];

    fn corner_rail() -> Vec<Curve> {
        vec![line([0.0, 0.0, 0.0], [0.0, 0.0, 3.0]), line([0.0, 0.0, 3.0], [3.0, 0.0, 6.0])]
    }

    fn arc_rail() -> Vec<Curve> {
        vec![
            line([0.0, 0.0, 0.0], [0.0, 0.0, 3.0]),
            Curve::Arc {
                center: [3.0, 0.0, 3.0],
                axis: [0.0, 1.0, 0.0],
                reference: [-1.0, 0.0, 0.0],
                radius: 3.0,
                start: 0.0,
                end: FRAC_PI_2,
            },
        ]
    }

    fn run(case: &Case) -> Option<(Body, OperationHistory, Vec<usize>)> {
        let (profile_body, profile_order) = {
            let b = Body::seeded_box([0.0, 0.0, 0.0], [1.0, 2.0, 1.0]).unwrap();
            let o = b.inspection_order().unwrap().unwrap();
            b.seed_operation_history(&o, 17).unwrap();
            (b, o)
        };
        let rail_body = Body::seeded_box([10.0, 10.0, 10.0], [1.0, 1.0, 1.0]).unwrap();
        let rail_order = rail_body.inspection_order().unwrap().unwrap();
        if case.rail_history {
            rail_body.seed_operation_history(&rail_order, 18).unwrap();
        }
        let (face_id, edges): (FaceId, Vec<LinearSweepCurveSource>) = {
            let brep = profile_body.lock();
            let point = |v: VertexId| {
                let p = vertex::point(&brep, v).unwrap();
                [p.x, p.y, p.z]
            };
            let face_id = profile_order
                .faces
                .iter()
                .copied()
                .find(|&f| {
                    face::p4::edges(&brep, f, None, false, None).unwrap().iter().all(|&e| {
                        edge::vertices(&brep, e, None).unwrap().iter().flatten().all(|&v| point(v)[2].abs() < 1e-9)
                    })
                })
                .unwrap();
            let boundary = face::p4::edges(&brep, face_id, None, false, None).unwrap();
            let mut used = Vec::new();
            let edges = case
                .profile
                .iter()
                .map(|curve| {
                    let found = boundary.iter().find_map(|&e| {
                        let [Some(a), Some(b)] = edge::vertices(&brep, e, None).unwrap()[..] else { return None };
                        match *curve {
                            Curve::Line { start, end } if near(point(a), start) && near(point(b), end) => {
                                Some(LinearSweepCurveSource { edge: e, vertices: [Some(a), Some(b)] })
                            }
                            Curve::Line { start, end } if near(point(b), start) && near(point(a), end) => {
                                Some(LinearSweepCurveSource { edge: e, vertices: [Some(b), Some(a)] })
                            }
                            // The D profile's arc has no box edge of its own: any unused one stands in.
                            Curve::Arc { .. } if !used.contains(&e) => {
                                Some(LinearSweepCurveSource { edge: e, vertices: [Some(a), Some(b)] })
                            }
                            _ => None,
                        }
                    });
                    let found = found.unwrap();
                    used.push(found.edge);
                    found
                })
                .collect::<Vec<_>>();
            (face_id, edges)
        };
        let rail_edges: Vec<Option<EdgeId>> = rail_order.edges.iter().take(case.path.len()).map(|&e| Some(e)).collect();
        let sources = SweepHistorySources {
            profile: (&profile_body, Some(face_id)),
            profile_edges: &edges,
            rail: (&rail_body, &rail_edges),
        };
        let (body, _, _) =
            match sweep_placed_with_history(&case.profile, &case.path, SweepFrame::Translate, case.cap, Some(sources)) {
                Ok(r) => r,
                Err(e) => {
                    println!("refused: {e:?}");
                    return None;
                }
            };
        let order = body.inspection_order().unwrap().unwrap();
        let history = body
            .read_operation_history(&order, &[HistoryOperand::direct(17), HistoryOperand::direct(18)])
            .unwrap();
        let profile_orders: Vec<usize> = edges
            .iter()
            .map(|source| profile_order.edges.iter().position(|&e| e == source.edge).unwrap())
            .collect();
        Some((body, history, profile_orders))
    }

    fn links(row: &HistoryRow) -> Option<&[HistoryLink]> {
        match row {
            HistoryRow::Known(links) | HistoryRow::Partial(links) => Some(links),
            _ => None,
        }
    }

    fn unknown(rows: &[HistoryRow]) -> usize {
        rows.iter().filter(|row| matches!(row, HistoryRow::Unknown)).count()
    }

    /// Every side face links exactly one profile edge and one rail edge, no two the same pair,
    /// every profile edge sweeps one wall per rail edge and every rail edge one per profile edge.
    fn assert_walls_attributed(
        body: &Body,
        history: &OperationHistory,
        walls: usize,
        profile_orders: &[usize],
        stations: &[[f64; 3]],
    ) {
        let order = body.inspection_order().unwrap().unwrap();
        let mut pairs = Vec::new();
        for (face_index, row) in history.faces.iter().enumerate() {
            let Some(links) = links(row) else { continue };
            if links.iter().any(|link| link.kind == Entity::Face) {
                continue;
            }
            let profile: Vec<_> = links.iter().filter(|link| link.operand == 0).collect();
            let rail: Vec<_> = links.iter().filter(|link| link.operand == 1).collect();
            let [profile] = profile[..] else { panic!("wall without one profile edge: {links:?}") };
            let [rail] = rail[..] else { panic!("wall without one rail edge: {links:?}") };
            assert_eq!(links.len(), 2, "{links:?}");
            assert_eq!(profile.relation, HistoryRelation::Generated(GenerationRole::Side));
            assert_eq!(rail.relation, HistoryRelation::Generated(GenerationRole::Side));
            assert_eq!((profile.kind, rail.kind), (Entity::Edge, Entity::Edge));
            pairs.push((profile.index, rail.index));
            // The link is tied to geometry: the wall has the linked profile curve's placed copy
            // at both stations of the linked rail edge.
            let curve = profile_orders.iter().position(|&o| o == profile.index).unwrap();
            let Curve::Line { start, end } = rectangle()[curve] else { unreachable!() };
            let brep = body.lock();
            let corners: Vec<[f64; 3]> = face::p4::edges(&brep, order.faces[face_index], None, false, None)
                .unwrap()
                .iter()
                .flat_map(|&e| edge::vertices(&brep, e, None).unwrap().into_iter().flatten().collect::<Vec<_>>())
                .map(|v| {
                    let p = vertex::point(&brep, v).unwrap();
                    [p.x, p.y, p.z]
                })
                .collect();
            for station in [stations[rail.index], stations[rail.index + 1]] {
                for end in [start, end] {
                    let placed = [end[0] + station[0], end[1] + station[1], end[2] + station[2]];
                    assert!(corners.iter().any(|&c| near(c, placed)), "wall {face_index} lacks {placed:?}: {corners:?}");
                }
            }
        }
        assert_eq!(pairs.len(), walls);
        let mut distinct = pairs.clone();
        distinct.sort_unstable();
        distinct.dedup();
        assert_eq!(distinct.len(), walls, "walls share a link set: {pairs:?}");
        for index in distinct.iter().map(|pair| pair.0).collect::<std::collections::BTreeSet<_>>() {
            assert_eq!(pairs.iter().filter(|pair| pair.0 == index).count(), 2);
        }
        for index in distinct.iter().map(|pair| pair.1).collect::<std::collections::BTreeSet<_>>() {
            assert_eq!(pairs.iter().filter(|pair| pair.1 == index).count(), 4);
        }
    }

    #[test]
    fn a_capped_corner_rail_attributes_every_wall_and_names_every_junction() {
        let case = Case { profile: rectangle(), path: corner_rail(), cap: true, rail_history: true };
        let (body, history, profile_orders) = run(&case).expect("the kernel accepts the capped corner sweep");
        assert_eq!(body.counts().unwrap(), [10, 20, 12]);
        assert!((body.volume(1e-8).unwrap() - 12.0).abs() < 1e-6);
        assert_walls_attributed(&body, &history, 8, &profile_orders, &STATIONS);
        assert_eq!(unknown(&history.edges), 0);
        assert_eq!(unknown(&history.vertices), 0);
    }

    #[test]
    fn an_open_line_and_arc_rail_attributes_every_wall_and_leaves_only_open_rims_unnamed() {
        let case = Case { profile: rectangle(), path: arc_rail(), cap: false, rail_history: true };
        let (body, history, profile_orders) = run(&case).expect("the kernel accepts the open arc sweep");
        assert_eq!(body.counts().unwrap(), [8, 20, 12]);
        assert_walls_attributed(&body, &history, 8, &profile_orders, &STATIONS);
        // Each open end rim is named from its profile edge at its station, its corners from the
        // profile vertex.
        assert_eq!(unknown(&history.edges), 0);
        assert_eq!(unknown(&history.vertices), 0);
        let order = body.inspection_order().unwrap().unwrap();
        let brep = body.lock();
        let (mut firsts, mut lasts) = (0, 0);
        for (index, row) in history.edges.iter().enumerate() {
            let Some(links) = links(row) else { continue };
            let role = |wanted| links.iter().any(|l| l.relation == HistoryRelation::Generated(wanted));
            let (first, last) = (role(GenerationRole::FirstCap), role(GenerationRole::LastCap));
            if !first && !last {
                continue;
            }
            let (station, tag) = if first { (STATIONS[0], &mut firsts) } else { (STATIONS[2], &mut lasts) };
            *tag += 1;
            let profile: Vec<_> = links.iter().filter(|l| l.operand == 0).collect();
            let [profile] = profile[..] else { panic!("rim without one profile edge: {links:?}") };
            let curve = profile_orders.iter().position(|&o| o == profile.index).unwrap();
            let Curve::Line { start, end } = rectangle()[curve] else { unreachable!() };
            // The rim is the profile curve's placed copy at its station.
            let [Some(a), Some(b)] = edge::vertices(&brep, order.edges[index], None).unwrap()[..] else { panic!() };
            let point = |v: VertexId| {
                let p = vertex::point(&brep, v).unwrap();
                [p.x, p.y, p.z]
            };
            let placed = |p: [f64; 3]| [p[0] + station[0], p[1] + station[1], p[2] + station[2]];
            let matches = (near(point(a), placed(start)) && near(point(b), placed(end)))
                || (near(point(a), placed(end)) && near(point(b), placed(start)));
            assert!(matches, "rim {index} is not the placed profile curve {curve}");
        }
        assert_eq!((firsts, lasts), (4, 4));
        // Every rim corner is linked to a profile vertex under the rim's role.
        let corners = history
            .vertices
            .iter()
            .filter_map(links)
            .filter(|links| {
                links.iter().any(|l| {
                    l.relation == HistoryRelation::Generated(GenerationRole::FirstCap)
                        || l.relation == HistoryRelation::Generated(GenerationRole::LastCap)
                })
            })
            .inspect(|links| assert!(links.iter().any(|l| l.operand == 0 && l.kind == Entity::Vertex), "{links:?}"))
            .count();
        assert_eq!(corners, 8);
    }

    #[test]
    fn a_rail_away_from_the_profile_attributes_the_same_walls() {
        let shift = |curve: Curve| match curve {
            Curve::Line { start, end } => line(start.map(|v| v + 5.0), end.map(|v| v + 5.0)),
            Curve::Arc { center, axis, reference, radius, start, end } => {
                Curve::Arc { center: center.map(|v| v + 5.0), axis, reference, radius, start, end }
            }
            other => other,
        };
        let case = Case { profile: rectangle(), path: arc_rail().into_iter().map(shift).collect(), cap: false, rail_history: true };
        let (body, history, profile_orders) = run(&case).expect("the kernel accepts the open arc sweep");
        assert_walls_attributed(&body, &history, 8, &profile_orders, &STATIONS);
    }

    fn d_profile() -> Vec<Curve> {
        vec![
            line([0.0, 0.0, 0.0], [1.0, 0.0, 0.0]),
            Curve::Arc {
                center: [0.5, 0.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                reference: [1.0, 0.0, 0.0],
                radius: 0.5,
                start: 0.0,
                end: std::f64::consts::PI,
            },
        ]
    }

    fn assert_no_wall_links_or_junctions(history: &OperationHistory) {
        for row in &history.faces {
            let Some(links) = links(row) else { continue };
            assert!(links.iter().all(|link| link.kind == Entity::Face), "a wall was linked: {links:?}");
        }
        assert_eq!(unknown(&history.edges), history.edges.len());
        assert_eq!(unknown(&history.vertices), history.vertices.len());
    }

    #[test]
    fn a_d_profile_whose_curves_share_both_ends_attributes_no_wall() {
        let case = Case { profile: d_profile(), path: corner_rail(), cap: false, rail_history: true };
        let (_, history, _) = run(&case).expect("the kernel accepts the D profile sweep");
        assert_no_wall_links_or_junctions(&history);
    }

    #[test]
    fn a_rail_without_history_attributes_no_wall() {
        let case = Case { profile: rectangle(), path: corner_rail(), cap: false, rail_history: false };
        let (_, history, _) = run(&case).expect("the kernel accepts the corner sweep");
        assert_no_wall_links_or_junctions(&history);
    }
}
