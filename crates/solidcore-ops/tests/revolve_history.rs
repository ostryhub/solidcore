//! The topology sweep records its original face and edges while building the result.
#![allow(clippy::unwrap_used)]

use std::f64::consts::PI;

use solidcore_ops::{
    provenance::{Entity, GenerationRole, HistoryOperand, HistoryRelation, HistoryRow},
    Body,
};

#[test]
fn loft_preserves_closed_nested_section_boundaries() {
    use solidcore_ops::sweep::{loft, loft_with_section_options, Curve, LoftWall};

    let ring = |height| {
        [3.0, 1.0]
            .into_iter()
            .map(|radius| Curve::Arc {
                center: [0.0, 0.0, height],
                axis: [0.0, 0.0, 1.0],
                reference: [1.0, 0.0, 0.0],
                radius,
                start: 0.0,
                end: 2.0 * PI,
            })
            .collect::<Vec<_>>()
    };
    let sections = [ring(0.0), ring(4.0)];
    let result = loft(&sections, 1, true).unwrap();
    assert!((result.volume(1e-6).unwrap() - 32.0 * PI).abs() < 1e-5);

    let outer_profiles = sections.map(|mut section| {
        section.truncate(1);
        section
    });
    for (offset, expected) in [(-1.0, 20.0 * PI), (1.0, 28.0 * PI)] {
        let pipe = loft_with_section_options(
            &outer_profiles,
            1,
            true,
            Some(LoftWall {
                offset,
                rounded: true,
            }),
            [None, None],
        )
        .unwrap();
        assert!((pipe.volume(1e-6).unwrap() - expected).abs() < 1e-5);
    }
}

#[test]
fn exact_profile_curves_keep_spline_and_ellipse_trims() {
    use solidcore_ops::sweep::Curve;
    use solidcore_record::brep::{Curve as Record, Frame};

    let spline = Record::Spline {
        knots: vec![0.0, 0.0, 0.0, 1.0, 1.0, 1.0],
        points: vec![[0.0, 0.0, 0.0], [2.0, 0.0, 0.0], [2.0, 2.0, 0.0]],
    };
    let ellipse = Record::Ellipse {
        frame: Frame {
            origin: [0.0, 0.0, 0.0],
            x_axis: [1.0, 0.0, 0.0],
            y_axis: [0.0, 1.0, 0.0],
        },
        radii: [3.0, 2.0],
    };

    for (record, interval, begin, end) in [
        (
            spline,
            [0.25, 0.75],
            [0.875, 0.125, 0.0],
            [1.875, 1.125, 0.0],
        ),
        (ellipse, [0.0, PI / 2.0], [3.0, 0.0, 0.0], [0.0, 2.0, 0.0]),
    ] {
        let Curve::Nurbs { points, .. } =
            Curve::from_bounded_parameters(&record, interval, false).unwrap()
        else {
            panic!("expected a bounded rational or polynomial spline");
        };
        for (actual, expected) in [
            (points.first().unwrap(), end),
            (points.last().unwrap(), begin),
        ] {
            assert!(actual
                .iter()
                .zip(expected)
                .all(|(left, right)| (left - right).abs() < 1e-9));
        }
    }
}

#[test]
fn a_radial_face_produces_certified_rotation_caps_and_sides() {
    let source = Body::seeded_box([2.0, 0.0, 0.0], [1.0, 1.0, 1.0]).unwrap();
    let order = source.inspection_order().unwrap().unwrap();
    let index = (0..order.faces.len())
        .find(|index| {
            let (lo, hi) = source
                .bounds_for_order(&order, &[*index], &[], &[])
                .unwrap()
                .unwrap();
            lo[1].abs() < 1e-8 && hi[1].abs() < 1e-8
        })
        .unwrap();
    source.seed_operation_history(&order, 1).unwrap();
    let profile = order.faces[index];
    let turn = source
        .revolved_face(profile, [0.0; 3], [0.0, 0.0, 1.0], 90.0, true)
        .unwrap();
    let result_order = turn.inspection_order().unwrap().unwrap();
    let mapping = turn
        .read_operation_history(&result_order, &[HistoryOperand::direct(1)])
        .unwrap();
    let positive = mapping
        .faces
        .iter()
        .flat_map(|row| match row {
            HistoryRow::Created { links, .. } | HistoryRow::Known(links) => links.as_slice(),
            _ => &[],
        })
        .collect::<Vec<_>>();
    for cap in [GenerationRole::FirstCap, GenerationRole::LastCap] {
        assert!(positive.iter().any(|item| item.index == index
            && item.kind == Entity::Face
            && item.relation == HistoryRelation::Generated(cap)));
    }
    assert_eq!(
        positive
            .iter()
            .filter(|item| item.kind == Entity::Edge
                && item.relation == HistoryRelation::Generated(GenerationRole::Side))
            .count(),
        4
    );
    assert!((turn.volume(1e-6).unwrap() - 5.0 * PI / 4.0).abs() < 1e-6);
    assert!((source.volume(1e-6).unwrap() - 1.0).abs() < 1e-8);
    let limit = Body::seeded_box([0.0, 2.0, 0.0], [1.0; 3]).unwrap();
    let limit_order = limit.inspection_order().unwrap().unwrap();
    let limit_index = (0..limit_order.faces.len())
        .find(|i| {
            let (low, high) = limit
                .bounds_for_order(&limit_order, &[*i], &[], &[])
                .unwrap()
                .unwrap();
            low[0].abs() < 1e-8 && high[0].abs() < 1e-8
        })
        .unwrap();
    limit.seed_operation_history(&limit_order, 2).unwrap();
    turn.register_sweep_limit(&limit, limit_index).unwrap();
    let stopped_history = turn
        .read_operation_history(
            &result_order,
            &[HistoryOperand::direct(1), HistoryOperand::direct(2)],
        )
        .unwrap();
    assert!(stopped_history.faces.iter().any(|row| matches!(row, HistoryRow::Known(links)
        if links.iter().any(|link| link.operand == 0 && link.relation == HistoryRelation::Generated(GenerationRole::LastCap))
        && links.iter().any(|link| link.operand == 1 && link.index == limit_index
            && link.relation == HistoryRelation::Generated(GenerationRole::TerminatingLimit)))));

    let full = source
        .revolved_face(profile, [0.0; 3], [0.0, 0.0, 1.0], 360.0, true)
        .unwrap();
    let full_order = full.inspection_order().unwrap().unwrap();
    assert_eq!(full_order.faces.len(), 4);
    let full_history = full
        .read_operation_history(&full_order, &[HistoryOperand::direct(1)])
        .unwrap();
    assert!(full_history
        .faces
        .iter()
        .all(|row| matches!(row, HistoryRow::Known(links)
        if links.iter().any(|item| item.kind == Entity::Edge
            && item.relation == HistoryRelation::Generated(GenerationRole::Side)))));
    assert!((full.volume(1e-6).unwrap() - 5.0 * PI).abs() < 1e-6);
}

#[test]
fn native_loft_caps_keep_both_section_producers() {
    use solidcore_ops::sweep::{loft_with_cap_sources, Curve};

    fn square(z: f64, half: f64) -> Vec<Curve> {
        let corners = [
            [-half, -half, z],
            [half, -half, z],
            [half, half, z],
            [-half, half, z],
        ];
        (0..4)
            .map(|i| Curve::Line {
                start: corners[i],
                end: corners[(i + 1) % 4],
            })
            .collect()
    }
    fn top(source: &Body, serial: u64, z: f64) -> solidcore::FaceId {
        let order = source.inspection_order().unwrap().unwrap();
        source.seed_operation_history(&order, serial).unwrap();
        let index = (0..order.faces.len())
            .find(|i| {
                let (lo, hi) = source
                    .bounds_for_order(&order, &[*i], &[], &[])
                    .unwrap()
                    .unwrap();
                (lo[2] - z).abs() < 1e-8 && (hi[2] - z).abs() < 1e-8
            })
            .unwrap();
        order.faces[index]
    }

    let a = Body::seeded_box([-1.0, -1.0, 0.0], [2.0, 2.0, 1.0]).unwrap();
    let b = Body::seeded_box([-2.0, -2.0, 3.0], [4.0, 4.0, 1.0]).unwrap();
    let result = loft_with_cap_sources(
        &[square(1.0, 1.0), square(4.0, 2.0)],
        1,
        true,
        [Some((&a, top(&a, 2, 1.0))), Some((&b, top(&b, 3, 4.0)))],
    )
    .unwrap();
    let order = result.inspection_order().unwrap().unwrap();
    let history = result
        .read_operation_history(
            &order,
            &[HistoryOperand::direct(2), HistoryOperand::direct(3)],
        )
        .unwrap();
    for (operand, role) in [GenerationRole::FirstCap, GenerationRole::LastCap]
        .into_iter()
        .enumerate()
    {
        assert!(history.faces.iter().any(|row| matches!(row, HistoryRow::Known(links)
            if links.iter().any(|link| link.operand == operand && link.relation == HistoryRelation::Generated(role)))));
    }
    assert!((result.volume(1e-6).unwrap() - 28.0).abs() < 1e-6);
}
