//! Exact import and inspection of native wire and standalone vertex shells.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use solidcore_ops::Body;
use solidcore_record::brep::{Brep, Curve, Edge, Frame, Region, Shell, Vertex, VERSION};

#[test]
fn a_connected_line_wire_conic_and_standalone_vertex_keep_exact_occurrences() {
    let origin = [0.0, 0.0, 0.0];
    let corner = [4.0, 0.0, 0.0];
    let tip = [4.0, 3.0, 0.0];
    let edges = [
        (
            Curve::Line {
                start: origin,
                end: corner,
            },
            [0.0, 1.0],
            [0, 1],
        ),
        (
            Curve::Line {
                start: corner,
                end: tip,
            },
            [0.0, 1.0],
            [1, 2],
        ),
        (
            Curve::Circle {
                frame: Frame {
                    origin: [10.0, 0.0, 0.0],
                    x_axis: [1.0, 0.0, 0.0],
                    y_axis: [0.0, 1.0, 0.0],
                },
                radius: 2.0,
            },
            [0.0, 2.0 * PI],
            [3, 3],
        ),
    ]
    .into_iter()
    .map(|(curve, interval, vertices)| Edge {
        curve,
        interval,
        vertices,
        nurbs: None,
        tolerance: 1e-7,
        uses: Vec::new(),
    })
    .collect();
    let mut record = Brep {
        version: VERSION,
        tolerance: 1e-7,
        regions: vec![Region {
            shells: vec![0, 1, 2],
            void: false,
        }],
        shells: vec![
            Shell::Wire { edges: vec![2, 1] },
            Shell::Wire { edges: vec![0] },
            Shell::Vertex { vertex: 4 },
        ],
        faces: Vec::new(),
        edges,
        vertices: [origin, corner, tip, [12.0, 0.0, 0.0], [10.0, 4.0, 2.0]]
            .into_iter()
            .map(|point| Vertex {
                point,
                tolerance: 1e-7,
            })
            .collect(),
    };
    record.edges.swap(0, 2);

    let (body, _, origins) = Body::from_wire_record_seeded_with_origins(&mut record).unwrap();
    assert_eq!(origins.edges, [2, 1, 0]);
    assert_eq!(origins.vertices, [0, 1, 2, 3, 4]);
    assert!(!body.is_empty().unwrap());
    assert_eq!(body.counts().unwrap(), [0, 3, 5]);
    let (inspected, order) = body.inspection_record().unwrap().unwrap();
    assert_eq!(order, body.inspection_order().unwrap().unwrap());
    assert_eq!(inspected.shells, record.shells);
    assert_eq!(inspected.edges[0].vertices, [0, 1]);
    assert_eq!(inspected.edges[1].vertices, [1, 2]);
    assert_eq!(inspected.edges[2].vertices, [3, 3]);
    assert_eq!(inspected.vertices[4].point, [10.0, 4.0, 2.0]);
    assert!((body.edge_length(&order, 2, 1e-8).unwrap() - 4.0 * PI).abs() < 1e-7);
}
