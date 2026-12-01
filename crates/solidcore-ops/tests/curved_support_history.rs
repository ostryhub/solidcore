//! A round or chamfer trims the faces beside its edge without a kernel event: a curved support
//! face on the same surface is a `Modified` continuation of its source face.
#![allow(clippy::unwrap_used)]

mod common;

use common::*;
use solidcore_ops::{
    blend,
    provenance::{Entity, HistoryOperand, HistoryRelation, HistoryRow},
    Blend, Body, Corners,
};

/// (faces continuing a source face as `Modified`, face rows left with ancestry only, Unknown face rows).
fn face_evidence(body: &Body) -> (usize, usize, usize, usize) {
    let order = body.inspection_order().unwrap().unwrap();
    let history = body.read_operation_history(&order, &[HistoryOperand::direct(1)]).unwrap();
    let (mut modified, mut ancestry_only, mut unknown) = (0, 0, 0);
    for row in &history.faces {
        match row {
            HistoryRow::Known(links) | HistoryRow::Partial(links) | HistoryRow::Created { links, .. } => {
                let face_links = || links.iter().filter(|l| l.kind == Entity::Face);
                if face_links().any(|l| l.relation == HistoryRelation::Modified) {
                    modified += 1;
                } else if face_links().all(|l| l.relation == HistoryRelation::Ancestry) && face_links().count() > 0 {
                    ancestry_only += 1;
                }
            }
            HistoryRow::Unknown | HistoryRow::Ambiguous => unknown += 1,
        }
    }
    (modified, ancestry_only, unknown, history.faces.len())
}

fn seeded(body: Body) -> Body {
    let order = body.inspection_order().unwrap().unwrap();
    body.seed_operation_history(&order, 1).unwrap();
    body
}

#[test]
fn a_rounded_cylinder_rim_keeps_its_wall_as_a_modified_continuation() {
    all_fixes();
    let cylinder = seeded(solidcore_ops::make_cylinder([0.0; 3], 5.0, 10.0).unwrap());
    let before = volume(&cylinder);
    let (modified_before, _, _, faces_before) = face_evidence(&cylinder);
    let rim = edge_at(&cylinder, [0.0, 5.0, 10.0]);
    blend(&cylinder, Blend::Round, &[rim], &[1.0], &[], Corners::Filled).unwrap();
    let (modified, ancestry_only, unknown, faces) = face_evidence(&cylinder);
    // wall, top cap and bottom cap each continue their source; the round is the one new face
    assert_eq!((modified_before, faces), (0, faces_before + 1));
    assert_eq!(modified, faces_before, "wall, top cap and bottom cap are all Modified");
    let order = cylinder.inspection_order().unwrap().unwrap();
    let history = cylinder.read_operation_history(&order, &[HistoryOperand::direct(1)]).unwrap();
    let unknown_rows = history.edges.iter().chain(&history.vertices).filter(|row| matches!(row, HistoryRow::Unknown)).count();
    assert_eq!(unknown_rows, 0, "the round's seam and its end vertices are named");
    assert_eq!(ancestry_only, 0, "the trimmed wall must not stay ancestry-only");
    assert_eq!(unknown, 0);
    assert!(volume(&cylinder) < before);
}

#[test]
fn a_chamfered_box_edge_keeps_its_planar_supports_modified() {
    all_fixes();
    let block = seeded(block());
    let before = volume(&block);
    let (_, _, _, faces_before) = face_evidence(&block);
    let edge = edge_at(&block, [15.0, 0.0, 10.0]);
    blend(&block, Blend::Chamfer, &[edge], &[2.0], &[], Corners::Filled).unwrap();
    let (modified, ancestry_only, unknown, faces) = face_evidence(&block);
    assert_eq!((modified, ancestry_only, unknown), (faces_before, 0, 0));
    assert_eq!(faces, faces_before + 1);
    assert!((before - volume(&block) - 2.0 * 30.0).abs() < 1e-6);
}
