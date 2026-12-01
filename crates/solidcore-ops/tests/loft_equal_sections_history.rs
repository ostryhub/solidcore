//! Equal ordered sections collapse the skin into merged walls; history stays certified.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use solidcore::EdgeId;
use solidcore_ops::{
    provenance::{Entity, GenerationRole, HistoryOperand, HistoryRelation, HistoryRow},
    sweep::{loft_with_ordered_source_history, Curve},
    Body,
};

fn identity() -> [[f64; 4]; 4] {
    let mut m = [[0.0; 4]; 4];
    for i in 0..4 {
        m[i][i] = 1.0;
    }
    m
}

fn edge_where(body: &Body, lo: [f64; 3], hi: [f64; 3]) -> (EdgeId, usize) {
    let order = body.inspection_order().unwrap().unwrap();
    let close = |a: [f64; 3], b: [f64; 3]| a.iter().zip(b).all(|(x, y)| (x - y).abs() < 1e-7);
    let index = (0..order.edges.len())
        .find(|&i| {
            let Some((l, h)) = body.bounds_for_order(&order, &[], &[i], &[]).unwrap() else { return false };
            close(l, lo) && close(h, hi)
        })
        .unwrap();
    (order.edges[index], index)
}

fn circle(radius: f64, z: f64) -> Curve {
    Curve::Arc {
        center: [0.0, 0.0, z],
        axis: [0.0, 0.0, 1.0],
        reference: [1.0, 0.0, 0.0],
        radius,
        start: 0.0,
        end: 2.0 * PI,
    }
}

/// A seeded cylinder whose bottom circle sits at `z`; returns it with that edge.
fn ring_source(radius: f64, z: f64, id: u64) -> (Body, EdgeId) {
    let mut m = identity();
    m[3][2] = z;
    let body = Body::placed_cylinder(radius, 1.0, &m).unwrap();
    let order = body.inspection_order().unwrap().unwrap();
    body.seed_operation_history(&order, id).unwrap();
    let (edge, _) = edge_where(&body, [-radius, -radius, z], [radius, radius, z]);
    (body, edge)
}

fn square_source(half: f64, z: f64, side: usize, id: u64) -> (Body, EdgeId) {
    let body = Body::seeded_box([-half, -half, z - 1.0], [2.0 * half, 2.0 * half, 1.0]).unwrap();
    let order = body.inspection_order().unwrap().unwrap();
    body.seed_operation_history(&order, id).unwrap();
    let c = [[-half, -half], [half, -half], [half, half], [-half, half]];
    let (a, b) = (c[side], c[(side + 1) % 4]);
    let lo = [a[0].min(b[0]), a[1].min(b[1]), z];
    let hi = [a[0].max(b[0]), a[1].max(b[1]), z];
    let edge = edge_where(&body, lo, hi).0;
    (body, edge)
}

fn square(half: f64, z: f64) -> Vec<Curve> {
    let c = [[-half, -half, z], [half, -half, z], [half, half, z], [-half, half, z]];
    (0..4).map(|i| Curve::Line { start: c[i], end: c[(i + 1) % 4] }).collect()
}

struct Probe {
    faces: usize,
    edges: usize,
    vertices: usize,
    unknown: [usize; 3],
    volume: f64,
    rows: [Vec<HistoryRow>; 3],
}

fn probe(result: &Body, operands: usize) -> Probe {
    let order = result.inspection_order().unwrap().unwrap();
    let ops: Vec<_> = (1..=operands as u64).map(HistoryOperand::direct).collect();
    let h = result.read_operation_history(&order, &ops).unwrap();
    let unknown = |rows: &[HistoryRow]| {
        rows.iter().filter(|r| matches!(r, HistoryRow::Unknown | HistoryRow::Ambiguous)).count()
    };
    Probe {
        faces: order.faces.len(),
        edges: order.edges.len(),
        vertices: order.vertices.len(),
        unknown: [unknown(&h.faces), unknown(&h.edges), unknown(&h.vertices)],
        volume: result.volume(1e-6).unwrap(),
        rows: [h.faces, h.edges, h.vertices],
    }
}

fn links(row: &HistoryRow) -> &[solidcore_ops::provenance::HistoryLink] {
    match row {
        HistoryRow::Created { links, .. } | HistoryRow::Known(links) | HistoryRow::Partial(links) => links,
        _ => &[],
    }
}

fn run_rings(radii: [[f64; 2]; 3], degree: u32) -> Probe {
    let zs = [0.0, 2.0, 4.0];
    let mut sources = Vec::new();
    let mut sections = Vec::new();
    for (k, z) in zs.iter().enumerate() {
        sections.push(radii[k].iter().map(|&r| circle(r, *z)).collect::<Vec<_>>());
        for (j, &r) in radii[k].iter().enumerate() {
            sources.push(ring_source(r, *z, (k * 2 + j + 1) as u64));
        }
    }
    let edges: Vec<_> = sources.iter().map(|(b, e)| Some((b, *e))).collect();
    let result = loft_with_ordered_source_history(&sections, degree, true, None, [None, None], &edges).unwrap();
    probe(&result, 6)
}

fn run_squares(degree: u32) -> Probe {
    let zs = [0.0, 2.0, 4.0];
    let mut sources = Vec::new();
    let mut sections = Vec::new();
    for (k, z) in zs.iter().enumerate() {
        sections.push(square(1.0, *z));
        for side in 0..4 {
            sources.push(square_source(1.0, *z, side, (k * 4 + side + 1) as u64));
        }
    }
    let edges: Vec<_> = sources.iter().map(|(b, e)| Some((b, *e))).collect();
    let result = loft_with_ordered_source_history(&sections, degree, true, None, [None, None], &edges).unwrap();
    probe(&result, 12)
}

/// Operand numbers (1-based ids) of every link in the row with the given role.
fn operands_with(row: &HistoryRow, kind: Entity, role: GenerationRole) -> Vec<usize> {
    let mut found: Vec<_> = links(row)
        .iter()
        .filter(|l| l.kind == kind && l.relation == HistoryRelation::Generated(role))
        .map(|l| l.operand + 1)
        .collect();
    found.sort_unstable();
    found.dedup();
    found
}

fn known_with(rows: &[HistoryRow], kind: Entity, role: GenerationRole, expected: &[usize]) -> usize {
    rows.iter()
        .filter(|row| matches!(row, HistoryRow::Known(_)) && operands_with(row, kind, role) == expected)
        .count()
}

#[test]
fn equal_ring_sections_keep_one_wall_per_loop_with_every_section_parent() {
    for degree in [1, 3] {
        let p = run_rings([[3.0, 1.0]; 3], degree);
        assert_eq!([p.faces, p.edges, p.vertices], [4, 6, 4]);
        assert!((p.volume - 32.0 * PI).abs() < 1e-5);
        let [faces, edges, _] = &p.rows;
        assert_eq!(known_with(faces, Entity::Edge, GenerationRole::Side, &[1, 3, 5]), 1);
        assert_eq!(known_with(faces, Entity::Edge, GenerationRole::Side, &[2, 4, 6]), 1);
        assert_eq!(known_with(edges, Entity::Edge, GenerationRole::FirstCap, &[1]), 1);
        assert_eq!(known_with(edges, Entity::Edge, GenerationRole::FirstCap, &[2]), 1);
        assert_eq!(known_with(edges, Entity::Edge, GenerationRole::LastCap, &[5]), 1);
        assert_eq!(known_with(edges, Entity::Edge, GenerationRole::LastCap, &[6]), 1);
        // Seams and the interior section's vanished edges stay unknown.
        assert_eq!(p.unknown, [2, 2, 4]);
    }
}

#[test]
fn equal_square_sections_keep_planar_walls_with_every_section_parent() {
    let reference = run_squares(3);
    let p = run_squares(1);
    assert_eq!([p.faces, p.edges, p.vertices], [6, 12, 8]);
    assert!((p.volume - 16.0).abs() < 1e-6);
    let [faces, edges, _] = &p.rows;
    for side in 1..=4 {
        let parents = [side, side + 4, side + 8];
        assert_eq!(known_with(faces, Entity::Edge, GenerationRole::Side, &parents), 1);
        assert_eq!(known_with(edges, Entity::Edge, GenerationRole::FirstCap, &[side]), 1);
        assert_eq!(known_with(edges, Entity::Edge, GenerationRole::LastCap, &[side + 8]), 1);
    }
    assert_eq!(p.unknown, [2, 0, 0]);
    assert_eq!(p.unknown, reference.unknown);
}
