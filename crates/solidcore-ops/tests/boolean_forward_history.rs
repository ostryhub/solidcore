//! A Boolean records the vertices where one operand's seam arc crosses the other's plane.
//!
//! Probe (history on; Unknown rows F/E/V) before the fix: box-box corner, coplanar,
//! box-cylinder through/blind, crossing cylinders and box-corner sphere had no Unknown face
//! or edge rows; only box-sphere with the plane cutting the sphere off its centre had
//! Unknown vertices (3 for a one-face cut, 4 for a three-face cut). One per cut circle is
//! by design (the closed circle's start vertex has the same face on both sides); the rest
//! were the seam arc crossings, whose parents (seam edge, cutting face) are unique.
#![allow(clippy::unwrap_used)]

use solidcore_ops::{
    boolean::{boolean_pair, BooleanOp},
    provenance::{
        Entity, GenerationRole, HistoryOperand, HistoryRelation, HistoryRow,
    },
    Body,
};

fn seed(body: Body, id: u64) -> Body {
    let order = body.inspection_order().unwrap().unwrap();
    body.seed_operation_history(&order, id).unwrap();
    body
}

fn cut_sphere(op: BooleanOp) -> (Body, Vec<HistoryRow>) {
    cut_sphere_at([1.8, 1.0, 1.0], op)
}

fn cut_sphere_at(center: [f64; 3], op: BooleanOp) -> (Body, Vec<HistoryRow>) {
    let cube = seed(Body::seeded_box([0.0; 3], [2.0; 3]).unwrap(), 1);
    let sphere = seed(Body::seeded_sphere(center, 0.6).unwrap(), 2);
    let result = boolean_pair(&cube, &sphere, op, true).unwrap();
    let order = result.inspection_order().unwrap().unwrap();
    let operands = [HistoryOperand::direct(1), HistoryOperand::direct(2)];
    let vertices = result.read_operation_history(&order, &operands).unwrap().vertices;
    (result, vertices)
}

fn seam_crossings(rows: &[HistoryRow]) -> usize {
    rows.iter()
        .filter(|row| {
            let (HistoryRow::Known(links) | HistoryRow::Partial(links)) = row else {
                return false;
            };
            let from = |operand: usize, kind: Entity| {
                links.iter().any(|link| {
                    link.operand == operand
                        && link.kind == kind
                        && link.relation == HistoryRelation::Generated(GenerationRole::IntersectionVertex)
                })
            };
            from(0, Entity::Face) && from(1, Entity::Edge)
        })
        .count()
}

#[test]
fn sphere_seam_crossings_of_a_cutting_plane_are_recorded() {
    for op in [BooleanOp::Intersect, BooleanOp::Union, BooleanOp::Subtract] {
        let (result, vertices) = cut_sphere(op);
        let unknown = vertices.iter().filter(|row| matches!(row, HistoryRow::Unknown)).count();
        // Only the cut circle's own start vertex stays unknown.
        assert_eq!(unknown, 1, "{op:?}");
        assert_eq!(seam_crossings(&vertices), 2, "{op:?}");
        assert!(!vertices.iter().any(|row| matches!(row, HistoryRow::Ambiguous)), "{op:?}");
        let volume = result.volume(1e-6).unwrap();
        let expected = match op {
            BooleanOp::Intersect => 0.670_21,
            BooleanOp::Union => 8.0 + 0.234_58,
            BooleanOp::Subtract => 8.0 - 0.670_21,
        };
        assert!((volume - expected).abs() < 2e-3, "{op:?} {volume}");
    }
}

#[test]
fn sphere_crossings_of_box_edges_are_recorded() {
    // Corner-centred: the box edges pierce the sphere and its seam arc. Three-face cut: the
    // three box edges at the corner pierce the sphere. None leaves an Unknown vertex.
    let eighth = 4.0 / 3.0 * std::f64::consts::PI * 0.216 / 8.0;
    let ball = 4.0 / 3.0 * std::f64::consts::PI * 0.216;
    for op in [BooleanOp::Intersect, BooleanOp::Union, BooleanOp::Subtract] {
        let (result, vertices) = cut_sphere_at([0.0; 3], op);
        let unknown = vertices.iter().filter(|row| matches!(row, HistoryRow::Unknown)).count();
        assert_eq!(unknown, 0, "corner {op:?}");
        let expected = match op {
            BooleanOp::Intersect => eighth,
            BooleanOp::Union => 8.0 + ball - eighth,
            BooleanOp::Subtract => 8.0 - eighth,
        };
        assert!((result.volume(1e-6).unwrap() - expected).abs() < 2e-3, "corner {op:?}");

        let (_, vertices) = cut_sphere_at([1.8, 1.8, 1.8], op);
        let unknown = vertices.iter().filter(|row| matches!(row, HistoryRow::Unknown)).count();
        assert_eq!(unknown, 0, "three faces {op:?}");
    }
}

#[test]
fn cone_crossings_of_box_edges_are_recorded() {
    // A cone wider than the box at its base: each vertical box edge pierces the cone's
    // lateral face once, a pair the closed-form crossing gates never covered.
    let placement = [
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [1.0, 1.0, 0.0, 1.0],
    ];
    for op in [BooleanOp::Intersect, BooleanOp::Union, BooleanOp::Subtract] {
        let cube = seed(Body::seeded_box([0.0; 3], [2.0; 3]).unwrap(), 1);
        let cone = seed(Body::placed_cone(1.6, 0.6, 3.0, None, &placement).unwrap(), 2);
        let result = boolean_pair(&cube, &cone, op, true).unwrap();
        let order = result.inspection_order().unwrap().unwrap();
        let operands = [HistoryOperand::direct(1), HistoryOperand::direct(2)];
        let vertices = result.read_operation_history(&order, &operands).unwrap().vertices;
        let unknown = vertices.iter().filter(|row| matches!(row, HistoryRow::Unknown)).count();
        assert_eq!(unknown, 0, "{op:?}");
        assert!(result.volume(1e-6).unwrap() > 0.0, "{op:?}");
    }
}
