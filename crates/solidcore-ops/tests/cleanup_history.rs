//! Refinement after an unmerged Boolean leaves every face, edge and vertex row certified.
//!
//! Probe of the cleanup paths (`refined_topology`: coplanar face merge, redundant edge and
//! vertex removal, loop vertex removal): none left an Unknown, Partial or Ambiguous row that
//! the raw Boolean had not already produced.
#![allow(clippy::unwrap_used)]

use solidcore_ops::{
    boolean::{boolean_pair, BooleanOp},
    provenance::{HistoryOperand, HistoryRelation, HistoryRow},
    Body,
};

fn seed(body: Body, id: u64) -> Body {
    let order = body.inspection_order().unwrap().unwrap();
    body.seed_operation_history(&order, id).unwrap();
    body
}

/// Counts of faces, edges and vertices, with every row required to be certified.
fn certified_counts(body: &Body) -> [usize; 3] {
    let order = body.inspection_order().unwrap().unwrap();
    let operands = [HistoryOperand::direct(1), HistoryOperand::direct(2)];
    let history = body.read_operation_history(&order, &operands).unwrap();
    let mut counts = [0; 3];
    for (slot, rows) in [&history.faces, &history.edges, &history.vertices].into_iter().enumerate() {
        for row in rows.iter() {
            assert!(matches!(row, HistoryRow::Known(_)), "slot {slot}: {row:?}");
        }
        counts[slot] = rows.len();
    }
    counts
}

#[test]
fn refining_joined_boxes_merges_faces_and_keeps_both_parents() {
    let a = seed(Body::seeded_box([-1.0; 3], [2.0; 3]).unwrap(), 1);
    let b = seed(Body::seeded_box([1.0, -1.0, -1.0], [2.0; 3]).unwrap(), 2);
    let joined = boolean_pair(&a, &b, BooleanOp::Union, false).unwrap();
    assert_eq!(certified_counts(&joined), [10, 20, 12]);
    let refined = joined.refined_topology(true, true).unwrap();
    assert_eq!(certified_counts(&refined), [6, 12, 8]);

    let order = refined.inspection_order().unwrap().unwrap();
    let operands = [HistoryOperand::direct(1), HistoryOperand::direct(2)];
    let faces = refined.read_operation_history(&order, &operands).unwrap().faces;
    let merged_from_both = faces.iter().filter(|row| {
        let HistoryRow::Known(links) = row else { return false };
        let parents: std::collections::BTreeSet<_> = links.iter()
            .filter(|link| link.relation == HistoryRelation::Modified)
            .map(|link| link.operand)
            .collect();
        parents.len() == 2
    }).count();
    assert_eq!(merged_from_both, 4);
}

#[test]
fn refining_stacked_cylinders_removes_the_seam_and_loop_vertices_without_unknown_rows() {
    let id = [[1.0, 0.0, 0.0, 0.0], [0.0, 1.0, 0.0, 0.0], [0.0, 0.0, 1.0, 0.0], [0.0, 0.0, 0.0, 1.0]];
    let mut up = id;
    up[3][2] = 2.0;
    let lower = seed(Body::placed_cylinder(1.0, 2.0, &id).unwrap(), 1);
    let upper = seed(Body::placed_cylinder(1.0, 2.0, &up).unwrap(), 2);
    let joined = boolean_pair(&lower, &upper, BooleanOp::Union, false).unwrap();
    assert_eq!(certified_counts(&joined), [4, 5, 3]);
    assert_eq!(certified_counts(&joined.refined_topology(true, true).unwrap()), [3, 3, 2]);
    assert_eq!(certified_counts(&joined.refined_topology(false, true).unwrap()), [3, 4, 3]);
}

// A flush notch splits two of the cube's edges twice. The resident record of each edge is
// the parent's own earlier record, so neither piece is ambiguous.
#[test]
fn a_flush_notch_leaves_no_partial_edge_rows() {
    let a = seed(Body::seeded_box([-1.0; 3], [2.0; 3]).unwrap(), 1);
    let t = seed(Body::seeded_box([0.0, 0.0, 1.0], [1.0, 2.0, 1.0]).unwrap(), 2);
    let d = boolean_pair(&a, &t, BooleanOp::Subtract, false).unwrap();
    let order = d.inspection_order().unwrap().unwrap();
    let ops = [HistoryOperand::direct(1), HistoryOperand::direct(2)];
    let edges = d.read_operation_history(&order, &ops).unwrap().edges;
    assert_eq!(edges.len(), 16);
    // The two footprint edges imprinted on the cube's top face lie along the tool's own
    // bottom edges, which are their one witness.
    assert!(edges.iter().all(|row| matches!(row, HistoryRow::Known(_))), "{edges:?}");
    let along_tool = edges.iter().filter(|row| matches!(row, HistoryRow::Known(links)
        if links.iter().all(|link| link.operand == 1))).count();
    assert_eq!(along_tool, 2);
    let split_pieces = edges.iter().filter(|row| matches!(row, HistoryRow::Known(links)
        if links.len() == 1 && !links[0].split.is_empty())).count();
    assert_eq!(split_pieces, 4);
}
