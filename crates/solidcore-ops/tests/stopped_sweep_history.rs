//! A stopped extrusion records its terminal cap, cut edges and junctions from its limits.
//!
//! The helper follows the shipped native bridge: extrude the profile far, take each limit's
//! trimmed (or grown) sheet, split the stock by it, and keep the part attached to the profile.
#![allow(clippy::unwrap_used)]

use solidcore::FaceId;
use solidcore_ops::{
    boolean::{boolean_pair, BooleanOp},
    provenance::{Entity, GenerationRole, HistoryOperand, HistoryRelation, HistoryRow},
    split::{grow_planar_limit, split_body_by_sheet, stitch_limit_sheets},
    Body,
};

const FAR: f64 = 40.0;

struct Counts {
    unknown: [usize; 3],
    total: [usize; 3],
    roles: Vec<(char, GenerationRole, usize)>,
}

fn face_where(body: &Body, test: impl Fn([f64; 3], [f64; 3]) -> bool) -> (FaceId, usize) {
    let order = body.inspection_order().unwrap().unwrap();
    let index = (0..order.faces.len())
        .find(|i| {
            let (lo, hi) = body.bounds_for_order(&order, &[*i], &[], &[]).unwrap().unwrap();
            test(lo, hi)
        })
        .unwrap();
    (order.faces[index], index)
}

fn flat_at(axis: usize, at: f64) -> impl Fn([f64; 3], [f64; 3]) -> bool {
    move |lo, hi| (lo[axis] - at).abs() < 1e-8 && (hi[axis] - at).abs() < 1e-8
}

fn seeded(origin: [f64; 3], size: [f64; 3], identity: u64) -> Body {
    let body = Body::seeded_box(origin, size).unwrap();
    let order = body.inspection_order().unwrap().unwrap();
    body.seed_operation_history(&order, identity).unwrap();
    body
}

enum Limit {
    Trimmed,
    Grown(f64),
}

fn sheet(body: &Body, face: FaceId, how: &Limit) -> Body {
    match how {
        Limit::Trimmed => body.trimmed_limit_sheet(face).unwrap(),
        Limit::Grown(margin) => grow_planar_limit(body, face, *margin).unwrap(),
    }
}

fn leading_part(stock: &Body, sheet: &Body, start: f64) -> Option<Body> {
    let order = sheet.inspection_order().unwrap().unwrap();
    let (left, right) = split_body_by_sheet(stock, sheet, &order, 0).ok()??;
    let mut leading = None;
    for side in [left, right] {
        for part in side.separate_material_components(true).unwrap() {
            let order = part.inspection_order().unwrap().unwrap();
            let (lo, hi) = part
                .bounds_for_order(
                    &order,
                    &(0..order.faces.len()).collect::<Vec<_>>(),
                    &[],
                    &[],
                )
                .unwrap()
                .unwrap();
            if (lo[2] - start).abs() > 1e-6 {
                continue;
            }
            if hi[2] >= FAR + start - 1e-6 || leading.is_some() {
                return None;
            }
            leading = Some(part);
        }
    }
    leading
}

fn stop(profile: &Body, profile_face: FaceId, start: f64, sheets: &[Body]) -> Body {
    let stock = profile
        .extruded_face(profile_face, Some([0.0, 0.0, 1.0]), 0.0, FAR)
        .unwrap();
    if let [_, _, ..] = sheets {
        let refs: Vec<_> = sheets.iter().collect();
        if let Ok(joined) = stitch_limit_sheets(&refs) {
            if let Some(region) = leading_part(&stock, &joined, start) {
                return region;
            }
        }
    }
    let mut leading = leading_part(&stock, &sheets[0], start).unwrap();
    for sheet in &sheets[1..] {
        let other = leading_part(&stock, sheet, start).unwrap();
        leading = boolean_pair(&leading, &other, BooleanOp::Intersect, false).unwrap();
    }
    leading
}

fn measure(result: &Body, operands: usize) -> Counts {
    let order = result.inspection_order().unwrap().unwrap();
    let operands: Vec<_> = (1..=operands as u64).map(HistoryOperand::direct).collect();
    let history = result.read_operation_history(&order, &operands).unwrap();
    let mut counts = Counts { unknown: [0; 3], total: [0; 3], roles: Vec::new() };
    for (slot, (kind, rows)) in [('F', &history.faces), ('E', &history.edges), ('V', &history.vertices)]
        .into_iter()
        .enumerate()
    {
        counts.total[slot] = rows.len();
        for row in rows {
            let links = match row {
                HistoryRow::Created { links, .. } | HistoryRow::Known(links) | HistoryRow::Partial(links) => links,
                HistoryRow::Unknown | HistoryRow::Ambiguous => {
                    counts.unknown[slot] += 1;
                    continue;
                }
            };
            for link in links {
                if let HistoryRelation::Generated(role) = link.relation {
                    match counts.roles.iter_mut().find(|r| r.0 == kind && r.1 == role) {
                        Some(entry) => entry.2 += 1,
                        None => counts.roles.push((kind, role, 1)),
                    }
                }
            }
        }
    }
    counts
}

fn report(label: &str, result: &Body, operands: usize) -> Counts {
    let counts = measure(result, operands);
    eprintln!(
        "STOPPED {label}: unknown F/E/V {:?} of {:?}; roles {:?}",
        counts.unknown, counts.total, counts.roles
    );
    counts
}

fn profile() -> (Body, FaceId) {
    let body = seeded([0.0; 3], [2.0, 2.0, 2.0], 1);
    let (face, _) = face_where(&body, flat_at(2, 2.0));
    (body, face)
}

#[test]
fn probe_single_planar_limit_trimmed_and_grown() {
    for (label, how) in [("single-trimmed", Limit::Trimmed), ("single-grown", Limit::Grown(1.0))] {
        let (source, face) = profile();
        let limit = seeded([-2.0, -2.0, 3.0], [6.0, 6.0, 2.0], 2);
        let (limit_face, _) = face_where(&limit, flat_at(2, 5.0));
        let result = stop(&source, face, 2.0, &[sheet(&limit, limit_face, &how)]);
        let counts = report(label, &result, 2);
        assert_eq!(counts.unknown, [0, 0, 0]);
    }
}

fn turned_about_y(body: &Body, degrees: f64, pivot: [f64; 3]) {
    let (sin, cos) = degrees.to_radians().sin_cos();
    let tx = pivot[0] - (cos * pivot[0] + sin * pivot[2]);
    let tz = pivot[2] - (-sin * pivot[0] + cos * pivot[2]);
    body.transform(&[
        [cos, 0.0, -sin, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [sin, 0.0, cos, 0.0],
        [tx, 0.0, tz, 1.0],
    ])
    .unwrap();
}

fn upward_face_leaning(body: &Body, lean: f64) -> FaceId {
    let order = body.inspection_order().unwrap().unwrap();
    let index = (0..order.faces.len())
        .find(|i| {
            body.face_plane_normal(&order, *i).unwrap().is_some_and(|n| {
                n.value[2] > 0.8 && (n.value[0] - lean).abs() < 1e-6
            })
        })
        .unwrap();
    order.faces[index]
}

fn tilted_limit(degrees: f64, identity: u64) -> (Body, FaceId) {
    let body = seeded([-2.0, -2.0, 3.0], [6.0, 6.0, 2.0], identity);
    turned_about_y(&body, degrees, [1.0, 1.0, 4.0]);
    let face = upward_face_leaning(&body, degrees.to_radians().sin());
    (body, face)
}

#[test]
fn probe_oblique_limits() {
    let (source, face) = profile();
    let (limit, limit_face) = tilted_limit(30.0, 2);
    let trimmed = stop(&source, face, 2.0, &[sheet(&limit, limit_face, &Limit::Trimmed)]);
    report("oblique-trimmed", &trimmed, 2);
    let (source, face) = profile();
    let (limit, limit_face) = tilted_limit(30.0, 2);
    let grown = stop(&source, face, 2.0, &[sheet(&limit, limit_face, &Limit::Grown(1.0))]);
    report("oblique-grown", &grown, 2);
    let (source, face) = profile();
    let (first, first_face) = tilted_limit(30.0, 2);
    let (second, second_face) = tilted_limit(-30.0, 3);
    let both = stop(
        &source,
        face,
        2.0,
        &[
            sheet(&first, first_face, &Limit::Trimmed),
            sheet(&second, second_face, &Limit::Trimmed),
        ],
    );
    let counts = report("two-oblique", &both, 3);
    assert_eq!(counts.unknown, [0, 0, 0], "crease corners were unknown before edge crossings were certified");
    let terminals = counts.roles.iter().find(|r| r.0 == 'F' && r.1 == GenerationRole::TerminatingLimit);
    assert_eq!(terminals.map(|r| r.2), Some(2), "one terminating face per tilted limit");
    assert!(counts.roles.iter().any(|r| r.0 == 'V' && r.1 == GenerationRole::IntersectionVertex));
}

#[test]
fn probe_stitched_neighbours() {
    let (source, face) = profile();
    let left = seeded([-1.0, -1.0, 3.0], [2.0, 4.0, 2.0], 2);
    let right = seeded([1.0, -1.0, 3.0], [2.0, 4.0, 2.0], 3);
    let (left_face, _) = face_where(&left, flat_at(2, 5.0));
    let (right_face, _) = face_where(&right, flat_at(2, 5.0));
    let joined = stop(
        &source,
        face,
        2.0,
        &[
            sheet(&left, left_face, &Limit::Trimmed),
            sheet(&right, right_face, &Limit::Trimmed),
        ],
    );
    report("stitched-neighbours", &joined, 3);
}

#[test]
fn probe_cylindrical_limit() {
    let source = seeded([-1.0, -1.0, -5.0], [2.0, 2.0, 1.0], 1);
    let (face, _) = face_where(&source, flat_at(2, -4.0));
    let placement = [
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [1.0, 0.0, 0.0, 0.0],
        [-3.0, 0.0, 0.0, 1.0],
    ];
    let cylinder = Body::placed_cylinder(2.0, 6.0, &placement).unwrap();
    let order = cylinder.inspection_order().unwrap().unwrap();
    cylinder.seed_operation_history(&order, 2).unwrap();
    let (curved, curved_index) = face_where(&cylinder, |lo, hi| hi[0] - lo[0] > 5.0);
    let result = stop(&source, face, -4.0, &[cylinder.trimmed_limit_sheet(curved).unwrap()]);
    // Each straight edge crosses the cylinder twice; a corner is recorded only where the
    // vertex sits on one proven crossing of its edge and the cylinder.
    let counts = report("cylinder", &result, 2);
    assert_eq!(counts.unknown, [0, 0, 0]);
    let order = result.inspection_order().unwrap().unwrap();
    let operands: Vec<_> = (1..=2u64).map(HistoryOperand::direct).collect();
    let history = result.read_operation_history(&order, &operands).unwrap();
    let mut corners = 0;
    for row in &history.vertices {
        let (HistoryRow::Created { links, .. } | HistoryRow::Known(links) | HistoryRow::Partial(links)) = row else {
            continue;
        };
        let made_by_imprint = links
            .iter()
            .any(|link| link.relation == HistoryRelation::Generated(GenerationRole::IntersectionVertex));
        if !made_by_imprint {
            continue;
        }
        corners += 1;
        let from_profile = links.iter().any(|link| link.operand == 0 && link.kind == Entity::Vertex);
        let from_limit_face = links
            .iter()
            .any(|link| link.operand == 1 && link.kind == Entity::Face && link.index == curved_index);
        assert!(from_profile && from_limit_face, "corner links {links:?}");
    }
    assert_eq!(corners, 4);
}
