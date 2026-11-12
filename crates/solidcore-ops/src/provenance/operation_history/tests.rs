use std::collections::BTreeMap;

use solidcore::geom::a_object::{notify, notify_constructed};
use solidcore::geom::object::NotifyOperation;
use solidcore::topology::brep::p2::{copy_source_ref, CopyNotifyState};
use solidcore::topology::loopuse::notify_ref;
use solidcore::EntityRef;

use super::{
    Body, ConstructionHistory, Entity, GenerationRole, HistoryLink, HistoryOperand,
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
