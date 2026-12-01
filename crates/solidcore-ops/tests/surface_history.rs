//! Surface operations record their history on curved configurations.
#![allow(clippy::unwrap_used)]

use solidcore_ops::{
    offset::offset_body_with_history,
    provenance::{Entity, GenerationRole, HistoryOperand, HistoryRelation, HistoryRow},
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

/// The side face of the cylinder as a sheet, thickened outward by 1.
fn thickened_cylinder_side() -> (Body, solidcore_ops::Order) {
    let source = cylinder();
    let order = source.inspection_order().unwrap().unwrap();
    let side = (0..order.faces.len())
        .find(|&index| {
            let (lo, hi) = source.bounds_for_order(&order, &[index], &[], &[]).unwrap().unwrap();
            hi[2] - lo[2] > 3.0
        })
        .unwrap();
    let sheet = source.trimmed_limit_sheet(order.faces[side]).unwrap();
    sheet.seed_operation_history(&sheet.inspection_order().unwrap().unwrap(), 1).unwrap();
    solidcore_ops::offset::thicken(&sheet, 1.0, false).unwrap();
    let order = sheet.inspection_order().unwrap().unwrap();
    (sheet, order)
}

/// A cylinder's side face thickened outward is a closed wall of the same cylinder, an offset
/// cylinder, and two annular caps. Every row is recorded: the retained face, rims and seam
/// continue the source's, the offset face, rims and seam are generated as an offset, and the
/// caps and their radial edges are generated from the rims and their vertices.
#[test]
fn thicken_of_a_cylinder_side_records_continuations_and_offsets() {
    let (result, order) = thickened_cylinder_side();
    assert_eq!(result.counts().unwrap(), [4, 8, 4]);
    let volume = result.volume(1e-6).unwrap();
    assert!((volume - 20.0 * std::f64::consts::PI).abs() < 1e-3, "volume {volume}");
    let history = result.read_operation_history(&order, &[HistoryOperand::direct(1)]).unwrap();
    let (faces, edges, vertices) = (&history.faces, &history.edges, &history.vertices);

    let links_of = |row: &HistoryRow| match row {
        HistoryRow::Known(links) => links.clone(),
        other => panic!("every row is known and complete: {other:?}"),
    };
    let relation_of = |row: &HistoryRow| {
        let links = links_of(row);
        assert!(links.iter().all(|link| link.relation == links[0].relation), "{links:?}");
        (links[0].kind, links[0].index, links[0].relation)
    };
    let (face, edge, vertex) = (Entity::Face, Entity::Edge, Entity::Vertex);
    let offset = HistoryRelation::Generated(GenerationRole::Offset);
    let side = HistoryRelation::Generated(GenerationRole::Side);

    assert_eq!(relation_of(&faces[0]), (face, 0, HistoryRelation::Modified));
    assert_eq!(relation_of(&faces[1]), (face, 0, offset));
    assert_eq!(relation_of(&faces[2]).2, side);
    assert_eq!(relation_of(&faces[3]).2, side);

    let seams = [1, 3];
    for rim in [0, 2] {
        let (_, source, relation) = relation_of(&edges[rim]);
        assert_eq!(relation, HistoryRelation::Modified, "retained rim {rim}");
        assert!([1, 2].contains(&source));
    }
    for rim in [4, 5] {
        let (_, source, relation) = relation_of(&edges[rim]);
        assert_eq!(relation, offset, "offset rim {rim}");
        assert!([1, 2].contains(&source));
    }
    assert_eq!(relation_of(&edges[seams[0]]), (edge, 0, HistoryRelation::Modified), "retained seam");
    assert_eq!(relation_of(&edges[seams[1]]), (edge, 0, offset), "offset seam");
    for radial in [6, 7] {
        assert_eq!(relation_of(&edges[radial]).2, side, "radial edge {radial}");
    }
    for (index, row) in vertices.iter().enumerate() {
        let expected = if index < 2 { HistoryRelation::Modified } else { offset };
        assert_eq!(relation_of(row).2, expected, "vertex {index}");
        assert_eq!(relation_of(row).0, vertex);
    }
}
