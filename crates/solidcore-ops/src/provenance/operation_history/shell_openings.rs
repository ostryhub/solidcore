//! Boundaries where an actual shell opening meets retained and displaced planar faces.

use std::collections::{BTreeMap, BTreeSet};

use solidcore::geom::object::GenerationRole;
use solidcore::topology::{Brep, EdgeId, FaceId, VertexId, brep::p1, edge};
use solidcore::{EntityRef, Result};

use super::surface_edit_topology::{
    continue_occurrence, face_origin, face_pair_edges, generate_offset, unique_origin,
    unique_owners,
};
use super::{Entity, HistoryRelation};

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum Layer {
    Retained,
    Displaced,
}

#[derive(Clone, Copy)]
struct ShellFace {
    source: FaceId,
    layer: Layer,
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
struct Opening {
    face: FaceId,
    layer: Layer,
}

pub(crate) fn record_opening_boundaries(
    source: &Brep,
    result: &mut Brep,
    selected_faces: &[FaceId],
) -> Result<()> {
    let selected: BTreeSet<_> = selected_faces.iter().copied().collect();
    let source_faces = unique_owners(
        p1::faces(source, None)?
            .into_iter()
            .filter_map(|face| face_origin(source, face, false).map(|origin| (origin, face))),
    );
    let Some(source_edges) = face_pair_edges(source, Some)? else {
        return Ok(());
    };
    let mut supports = BTreeMap::new();
    for face in p1::faces(result, None)? {
        let retained = face_origin(result, face, true)
            .and_then(|origin| source_faces.get(&origin).copied().flatten());
        let displaced = unique_origin(
            result,
            EntityRef::Face(face),
            Entity::Face,
            Some(HistoryRelation::Generated(GenerationRole::Offset)),
        )
        .and_then(|origin| source_faces.get(&origin).copied().flatten());
        let owner = match (retained, displaced) {
            (Some(source), None) => Some(ShellFace {
                source,
                layer: Layer::Retained,
            }),
            (None, Some(source)) => Some(ShellFace {
                source,
                layer: Layer::Displaced,
            }),
            _ => None,
        };
        if let Some(owner) = owner {
            supports.insert(face, owner);
        }
    }
    let mut rims = Vec::new();
    for occurrence in p1::edges(result, None)? {
        let adjacent = edge::faces(result, occurrence, None)?;
        let [left, right] = adjacent.as_slice() else {
            continue;
        };
        let (Some(&left), Some(&right)) = (supports.get(left), supports.get(right)) else {
            continue;
        };
        let opens =
            |face: ShellFace| face.layer == Layer::Retained && selected.contains(&face.source);
        let (opening, support) = match (opens(left), opens(right)) {
            (true, false) => (left, right),
            (false, true) => (right, left),
            _ => continue,
        };
        let pair = [left.source.min(right.source), left.source.max(right.source)];
        let Some(&original) = source_edges.get(&pair) else {
            continue;
        };
        let opening = Opening {
            face: opening.source,
            layer: support.layer,
        };
        rims.push(((opening, original), occurrence));
    }

    let mut junctions = BTreeMap::<(Opening, VertexId), BTreeSet<EdgeId>>::new();
    for ((opening, original), occurrence) in unique_owners(rims) {
        let Some(occurrence) = occurrence else {
            continue;
        };
        record_boundary(
            source,
            result,
            opening,
            EntityRef::Edge(original),
            EntityRef::Edge(occurrence),
        )?;
        for vertex in edge::vertices(result, occurrence, None)?
            .into_iter()
            .flatten()
        {
            junctions
                .entry((opening, vertex))
                .or_default()
                .insert(original);
        }
    }
    let mut corners = Vec::new();
    for ((opening, vertex), edges) in junctions {
        let mut edges = edges.into_iter();
        let (Some(first), Some(last), None) = (edges.next(), edges.next(), edges.next()) else {
            continue;
        };
        let last = edge::vertices(source, last, None)?;
        let mut shared = edge::vertices(source, first, None)?
            .into_iter()
            .flatten()
            .filter(|vertex| last.contains(&Some(*vertex)));
        if let (Some(original), None) = (shared.next(), shared.next()) {
            corners.push(((opening, original), vertex));
        }
    }
    for ((opening, original), vertex) in unique_owners(corners) {
        if let Some(vertex) = vertex {
            record_boundary(
                source,
                result,
                opening,
                EntityRef::Vertex(original),
                EntityRef::Vertex(vertex),
            )?;
        }
    }
    Ok(())
}

fn record_boundary(
    source: &Brep,
    result: &mut Brep,
    opening: Opening,
    original: EntityRef,
    target: EntityRef,
) -> Result<()> {
    match opening.layer {
        Layer::Retained => continue_occurrence(source, original, result, target),
        Layer::Displaced => generate_offset(
            source,
            [original, EntityRef::Face(opening.face)],
            result,
            target,
        ),
    }
}
