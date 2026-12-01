//! Surface operations record their history on curved configurations.
#![allow(clippy::unwrap_used)]

use solidcore_ops::{
    offset::offset_body_with_history,
    provenance::{GenerationRole, HistoryOperand, HistoryRelation, HistoryRow},
    Body,
};

struct Counts {
    unknown: [usize; 3],
    total: [usize; 3],
    roles: Vec<(char, GenerationRole, usize)>,
}

fn measure(result: &Body) -> Counts {
    let order = result.inspection_order().unwrap().unwrap();
    let history = result.read_operation_history(&order, &[HistoryOperand::direct(1)]).unwrap();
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

fn seed(body: Body) -> Body {
    let order = body.inspection_order().unwrap().unwrap();
    body.seed_operation_history(&order, 1).unwrap();
    body
}

fn identity() -> [[f64; 4]; 4] {
    [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]]
}

fn cylinder() -> Body {
    seed(Body::placed_cylinder(2.0, 4.0, &identity()).unwrap())
}

/// A cylinder offset outward with arc joins keeps every face, edge and vertex recorded,
/// including the seam of each rounded rim, which is the profile arc at the rim's one vertex.
#[test]
fn arc_offset_of_cylinder_records_rounded_rim_seams() {
    let result = offset_body_with_history(&cylinder(), 0.3, false).unwrap().body;
    let order = result.inspection_order().unwrap().unwrap();
    let history = result.read_operation_history(&order, &[HistoryOperand::direct(1)]).unwrap();
    assert_eq!([history.faces.len(), history.edges.len(), history.vertices.len()], [5, 7, 4]);
    let counts = measure(&result);
    assert_eq!(counts.unknown, [0, 0, 0]);

    let mut seams = 0;
    for (index, row) in history.edges.iter().enumerate() {
        let (lo, hi) = result.bounds_for_order(&order, &[], &[index], &[]).unwrap().unwrap();
        let quarter_arc = (hi[0] - lo[0] - 0.3).abs() < 1e-6 && (hi[2] - lo[2] - 0.3).abs() < 1e-6;
        if !quarter_arc {
            continue;
        }
        seams += 1;
        let HistoryRow::Known(links) = row else { panic!("seam must be known: {row:?}") };
        let rim = links
            .iter()
            .find(|link| link.kind == solidcore_ops::provenance::Entity::Edge
                && link.relation == HistoryRelation::Generated(GenerationRole::Offset))
            .expect("seam is generated from the rounded rim edge");
        // the top rim is the source's edge 2 and the bottom rim is edge 1, by the probed ledger
        assert!(rim.index == 1 || rim.index == 2);
    }
    assert_eq!(seams, 2);
}
