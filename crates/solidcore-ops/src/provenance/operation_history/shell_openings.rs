//! Boundaries witnessed by the retained and displaced face owners of an open shell.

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
enum Boundary {
    Retained,
    DisplacedOpening(FaceId),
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
        let boundary = match (left.layer, right.layer) {
            (Layer::Retained, Layer::Retained) => Boundary::Retained,
            (Layer::Retained, Layer::Displaced) if selected.contains(&left.source) => {
                Boundary::DisplacedOpening(left.source)
            }
            (Layer::Displaced, Layer::Retained) if selected.contains(&right.source) => {
                Boundary::DisplacedOpening(right.source)
            }
            _ => continue,
        };
        let pair = [left.source.min(right.source), left.source.max(right.source)];
        let Some(&original) = source_edges.get(&pair) else {
            continue;
        };
        rims.push(((boundary, original), occurrence));
    }

    let mut junctions = BTreeMap::<(Boundary, VertexId), BTreeSet<EdgeId>>::new();
    for ((boundary, original), occurrence) in unique_owners(rims) {
        let Some(occurrence) = occurrence else {
            continue;
        };
        record_boundary(
            source,
            result,
            boundary,
            EntityRef::Edge(original),
            EntityRef::Edge(occurrence),
        )?;
        for vertex in edge::vertices(result, occurrence, None)?
            .into_iter()
            .flatten()
        {
            junctions
                .entry((boundary, vertex))
                .or_default()
                .insert(original);
        }
    }
    let mut corners = Vec::new();
    for ((boundary, vertex), edges) in junctions {
        // All incident edges in this layer must meet at the same original vertex.
        // A displaced opening needs both of its original perimeter edges.
        if edges.len() < 2
            || (matches!(boundary, Boundary::DisplacedOpening(_)) && edges.len() != 2)
        {
            continue;
        }
        let mut shared: Option<BTreeSet<_>> = None;
        for occurrence in edges {
            let ends = edge::vertices(source, occurrence, None)?;
            match &mut shared {
                Some(vertices) => vertices.retain(|vertex| ends.contains(&Some(*vertex))),
                None => shared = Some(ends.into_iter().flatten().collect()),
            }
        }
        if let Some(shared) = shared {
            let mut originals = shared.into_iter();
            if let (Some(original), None) = (originals.next(), originals.next()) {
                corners.push(((boundary, original), vertex));
            }
        }
    }
    for ((boundary, original), vertex) in unique_owners(corners) {
        if let Some(vertex) = vertex {
            record_boundary(
                source,
                result,
                boundary,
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
    boundary: Boundary,
    original: EntityRef,
    target: EntityRef,
) -> Result<()> {
    match boundary {
        Boundary::Retained => continue_occurrence(source, original, result, target),
        Boundary::DisplacedOpening(face) => {
            generate_offset(source, [original, EntityRef::Face(face)], result, target)
        }
    }
}
