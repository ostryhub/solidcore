use std::collections::BTreeMap;

use solidcore::geom::a_object::{notify, notify_constructed};
use solidcore::geom::object::NotifyOperation;
use solidcore::topology::brep::p2::{copy_source_ref, CopyNotifyState};
use solidcore::topology::loopuse::notify_ref;
use solidcore::EntityRef;

use super::{
    Body, ConstructionHistory, ConstructionStage, Entity, GenerationRole, HistoryLink, HistoryOperand,
    HistoryRelation, HistoryRow, SplitBranch,
};
use crate::boolean::{boolean_pair, BooleanOp};

#[test]
fn generated_edge_role_survives_copy_and_both_children_of_a_face_split() {
    let source = cube();
    let order = source.inspection_order().unwrap().unwrap();
    source.seed_operation_history(&order, 17).unwrap();
    let source_edge = EntityRef::Edge(order.edges[0]);
    let target = cube();
    let face = first_face(&target);
    let generated = notify_between(source, source_edge, target, face, |env, source, target| {
        notify_constructed(
            env,
            source,
            target,
            ConstructionHistory::Generated(GenerationRole::Side),
        )
    });

    let copied = translated(&generated, 0.0);
    let links = face_links(&copied);
    assert_eq!(links.len(), 1);
    assert_generated(&links[0]);
    assert!(links[0].split.is_empty());

    let cut = boolean_pair(&copied, &slab(), BooleanOp::Subtract, false).unwrap();
    let links = face_links(&cut);
    assert_eq!(links.len(), 2, "{links:?}");
    for link in &links {
        assert_generated(link);
        assert!(!link.split.is_empty(), "{link:?}");
    }
    let (first, second) = links[0]
        .split
        .iter()
        .zip(&links[1].split)
        .find(|(first, second)| first != second)
        .expect("the surviving pieces have distinct witnessed branches");
    assert_eq!(first.event, second.event);
    assert_ne!(first.branch, second.branch);

    let duplicate = translated(&cut, 20.0);
    let combined = boolean_pair(&cut, &duplicate, BooleanOp::Union, false).unwrap();
    let mut counts = BTreeMap::<Vec<SplitBranch>, usize>::new();
    for link in face_links(&combined) {
        assert_generated(&link);
        *counts.entry(link.split).or_default() += 1;
    }
    assert_eq!(counts.len(), 2);
    assert!(counts.values().all(|&count| count == 2));
}

// A later generation must preserve the earlier construction after its temporary body is gone.
#[test]
fn a_generated_edge_keeps_the_edited_wall_as_its_construction_input() {
    let source = cube();
    let order = source.inspection_order().unwrap().unwrap();
    source.seed_operation_history(&order, 17).unwrap();
    let stock = cube();
    let wall = first_face(&stock);
    let stock = notify_between(source, EntityRef::Edge(order.edges[0]), stock, wall, |env, from, to| {
        notify_constructed(env, from, to, ConstructionHistory::Generated(GenerationRole::Side))
    });
    let trimmed = cube();
    let face = first_face(&trimmed);
    let trimmed = notify_between(stock, wall, trimmed, face, |env, from, to| {
        notify_constructed(env, from, to, ConstructionHistory::Modified)
    });
    let result = cube();
    let order = result.inspection_order().unwrap().unwrap();
    let occurrence = EntityRef::Edge(order.edges[0]);
    let result = notify_between(trimmed, face, result, occurrence, |env, from, to| {
        notify_constructed(env, from, to, ConstructionHistory::Generated(GenerationRole::LastCap))
    });
    let history = result.read_operation_history(&order, &[HistoryOperand::direct(17)]).unwrap();
    let HistoryRow::Known(links) = &history.edges[0] else {
        panic!("expected a witnessed construction, got {:?}", history.edges[0]);
    };
    let [link] = links.as_slice() else {
        panic!("expected one originating operand edge");
    };
    assert_eq!((link.operand, link.kind, link.index), (0, Entity::Edge, 0));
    let rim = link.expression.as_deref().unwrap();
    let edit = rim.input().unwrap();
    let wall = edit.input().unwrap();
    assert_eq!(rim.stage(), ConstructionStage::Generated(GenerationRole::LastCap));
    assert_eq!(edit.stage(), ConstructionStage::Modified);
    assert_eq!(wall.stage(), ConstructionStage::Generated(GenerationRole::Side));
    assert!(wall.input().is_none());
}

#[test]
fn coincident_ancestry_does_not_become_a_certified_split() {
    let source = cube();
    let order = source.inspection_order().unwrap().unwrap();
    source.seed_operation_history(&order, 17).unwrap();
    let source_face = EntityRef::Face(order.faces[0]);
    let target = cube();
    let face = first_face(&target);
    let coincident = notify_between(source, source_face, target, face, |env, source, target| {
        notify(
            env,
            None,
            NotifyOperation::Coincident,
            target,
            Some(target),
            Some(source),
            None,
        )
    });
    let cut = boolean_pair(&coincident, &slab(), BooleanOp::Subtract, false).unwrap();
    let links = face_links(&cut);
    assert_eq!(links.len(), 2, "{links:?}");
    assert!(links
        .iter()
        .all(|link| { link.relation == HistoryRelation::Ancestry && link.split.is_empty() }));
}

#[test]
fn vertex_seeding_distinguishes_exact_copies_and_aliases() {
    let source = cube();
    let order = source.inspection_order().unwrap().unwrap();
    source.seed_operation_history(&order, 17).unwrap();
    let moved = translated(&source, 10.0);
    let order = moved.inspection_order().unwrap().unwrap();
    let mut mapped = std::collections::BTreeSet::new();
    for row in moved.read_operation_history(&order, &[HistoryOperand::exact_copy(17)]).unwrap().vertices {
        let HistoryRow::Known(links) = row else { panic!("expected exact vertex, got {row:?}") };
        assert_eq!(links.len(), 1);
        assert_eq!(links[0].kind, Entity::Vertex);
        assert_eq!(links[0].relation, HistoryRelation::Identity);
        assert!(mapped.insert(links[0].index));
    }
    assert_eq!(mapped, (0..8).collect());

    let mut aliased = source.inspection_order().unwrap().unwrap();
    aliased.vertices.push(aliased.vertices[0]);
    source.seed_operation_history(&aliased, 17).unwrap();
    let rows = source.read_operation_history(&aliased, &[HistoryOperand::exact_copy(17)]).unwrap().vertices;
    assert!(matches!(rows[0], HistoryRow::Ambiguous));
    assert!(matches!(rows[8], HistoryRow::Ambiguous));
}

#[test]
fn a_disjoint_union_keeps_face_and_vertex_payloads_in_their_operand_namespaces() {
    let left = cube();
    let right = translated(&left, 8.0);
    for (body, identity) in [(&left, 17), (&right, 18)] {
        let order = body.inspection_order().unwrap().unwrap();
        body.seed_operation_history(&order, identity).unwrap();
    }
    let union = boolean_pair(&left, &right, BooleanOp::Union, false).unwrap();
    let order = union.inspection_order().unwrap().unwrap();
    let history = union.read_operation_history(&order, &[HistoryOperand::direct(17), HistoryOperand::direct(18)]).unwrap();
    for (kind, rows, count) in [(Entity::Face, history.faces, 6), (Entity::Vertex, history.vertices, 8)] {
        let mut mapped = std::collections::BTreeSet::new();
        for row in rows {
            let HistoryRow::Known(links) = row else { panic!("expected typed occurrence, got {row:?}") };
            assert_eq!(links.len(), 1, "{links:?}");
            assert_eq!(links[0].kind, kind);
            assert!(mapped.insert((links[0].operand, links[0].index)));
        }
        let expected = (0..2).flat_map(|operand| (0..count).map(move |index| (operand, index))).collect();
        assert_eq!(mapped, expected);
    }
}

// A final merged face keeps certified parent paths even when another input was uninstrumented.
#[test]
fn a_coplanar_merge_preserves_proven_parents_with_partial_coverage() {
    let target = cube();
    let tool = translated(&target, 2.0);
    let target_order = target.inspection_order().unwrap().unwrap();
    target.seed_operation_history(&target_order, 17).unwrap();
    let read_faces = |result: Body| {
        let order = result.inspection_order().unwrap().unwrap();
        result.read_operation_history(&order, &[HistoryOperand::direct(17), HistoryOperand::direct(18)])
            .unwrap().faces
    };

    let joined = boolean_pair(&target, &tool, BooleanOp::Union, false).unwrap();
    let partial_faces = read_faces(joined.refined_topology(true, true).unwrap());
    assert!(partial_faces.iter().any(|row| matches!(row, HistoryRow::Partial(links)
        if links.iter().any(|link| link.operand == 0 && link.relation == HistoryRelation::Modified))));

    let tool_order = tool.inspection_order().unwrap().unwrap();
    tool.seed_operation_history(&tool_order, 18).unwrap();
    let joined = boolean_pair(&target, &tool, BooleanOp::Union, false).unwrap();
    let known_faces = read_faces(joined.refined_topology(true, true).unwrap());
    assert!(known_faces.iter().any(|row| {
        let HistoryRow::Known(links) = row else {
            return false;
        };
        let parents = links.iter()
            .filter(|link| link.relation == HistoryRelation::Modified)
            .map(|link| link.operand)
            .collect::<std::collections::BTreeSet<_>>();
        parents == [0, 1].into_iter().collect()
    }));
}

fn cube() -> Body {
    Body::seeded_box([-1.0; 3], [2.0; 3]).unwrap()
}

fn slab() -> Body {
    Body::seeded_box([-2.5, -2.5, -0.25], [5.0, 5.0, 0.5]).unwrap()
}

fn first_face(body: &Body) -> EntityRef {
    EntityRef::Face(body.inspection_order().unwrap().unwrap().faces[0])
}

fn notify_between(
    source: Body,
    from: EntityRef,
    target: Body,
    to: EntityRef,
    dispatch: impl FnOnce(
        &mut solidcore::geom::attribute::AttributeStore,
        solidcore::geom::object::ObjectRef,
        solidcore::geom::object::ObjectRef,
    ) -> solidcore::Result<()>,
) -> Body {
    let mut source = source.into_inner();
    let mut target = target.into_inner();
    let mut state = CopyNotifyState::with_attributes_of(&mut source, &mut target).unwrap();
    dispatch(
        state.env(None).attributes,
        copy_source_ref(from),
        notify_ref(to),
    )
    .unwrap();
    state.restore_attributes(&mut source, &mut target).unwrap();
    Body::new(target)
}

fn translated(body: &Body, x: f64) -> Body {
    body.transformed_rigid(&[
        [1.0, 0.0, 0.0, 0.0],
        [0.0, 1.0, 0.0, 0.0],
        [0.0, 0.0, 1.0, 0.0],
        [x, 0.0, 0.0, 1.0],
    ])
    .unwrap()
}

fn face_links(body: &Body) -> Vec<HistoryLink> {
    let order = body.inspection_order().unwrap().unwrap();
    body.read_operation_history(&order, &[HistoryOperand::direct(17)])
        .unwrap()
        .faces
        .into_iter()
        .flat_map(|row| match row {
            HistoryRow::Known(links) | HistoryRow::Partial(links) => links,
            _ => Vec::new(),
        })
        .collect()
}

fn assert_generated(link: &HistoryLink) {
    assert_eq!((link.operand, link.kind, link.index), (0, Entity::Edge, 0));
    assert_eq!(
        link.relation,
        HistoryRelation::Generated(GenerationRole::Side)
    );
}
