//! Topology proof from displaced planar and generated surface owners.

use std::collections::{BTreeMap, BTreeSet};

use solidcore::geom::object::{ConstructionHistory, GenerationRole};
use solidcore::surface::surface::SurfaceKind;
use solidcore::topology::{Brep, EdgeId, FaceId, VertexId, brep::p1, edge, vertex};
use solidcore::{EntityRef, Result, SolidError};

use super::{Entity, HistoryRelation, HistoryTag};
use crate::provenance::{attach, read};

type Origin = (u64, usize);

pub(crate) fn record_offset_topology(
    source: &Brep,
    result: &mut Brep,
    sharp: bool,
) -> Result<bool> {
    if sharp {
        record_planar_topology_bijection(source, result)
    } else {
        record_rounded_offset_topology(source, result)?;
        Ok(false)
    }
}

pub(super) fn record_planar_topology_bijection(source: &Brep, result: &mut Brep) -> Result<bool> {
    let Some(faces) = matching_faces(source, result)? else {
        return Ok(false);
    };
    let Some(original_edges) = face_pair_edges(source, |face| Some(face))? else {
        return Ok(false);
    };
    let Some(result_edges) = face_pair_edges(result, |face| faces.get(&face).copied())? else {
        return Ok(false);
    };
    if original_edges.len() != result_edges.len() {
        return Ok(false);
    }
    let Some(edges) = result_edges
        .iter()
        .map(|(pair, &edge)| original_edges.get(pair).map(|&original| (edge, original)))
        .collect::<Option<BTreeMap<_, _>>>()
    else {
        return Ok(false);
    };
    let Some(original_vertices) = vertex_incidence(source, |edge| Some(edge))? else {
        return Ok(false);
    };
    let Some(result_vertices) = vertex_incidence(result, |edge| edges.get(&edge).copied())? else {
        return Ok(false);
    };
    if original_vertices.len() != result_vertices.len() {
        return Ok(false);
    }
    let Some(vertices) = result_vertices
        .iter()
        .map(|(incidence, &vertex)| {
            original_vertices
                .get(incidence)
                .map(|&original| (vertex, original))
        })
        .collect::<Option<Vec<_>>>()
    else {
        return Ok(false);
    };
    for (target, original) in edges {
        continue_occurrence(
            source,
            EntityRef::Edge(original),
            result,
            EntityRef::Edge(target),
        )?;
    }
    for (target, original) in vertices {
        continue_occurrence(
            source,
            EntityRef::Vertex(original),
            result,
            EntityRef::Vertex(target),
        )?;
    }
    Ok(true)
}

fn matching_faces(source: &Brep, result: &Brep) -> Result<Option<BTreeMap<FaceId, FaceId>>> {
    let original_faces = p1::faces(source, None)?;
    let original: Option<BTreeMap<_, _>> = original_faces
        .iter()
        .copied()
        .map(|face| face_origin(source, face, false).map(|origin| (origin, face)))
        .collect();
    let Some(original) = original else {
        return Ok(None);
    };
    let result_faces = p1::faces(result, None)?;
    if original.is_empty()
        || original.len() != original_faces.len()
        || original.len() != result_faces.len()
    {
        return Ok(None);
    }
    let mut seen = BTreeSet::new();
    let faces = result_faces
        .into_iter()
        .map(|face| {
            let origin = face_origin(result, face, true)?;
            let original = *original.get(&origin)?;
            seen.insert(original).then_some((face, original))
        })
        .collect();
    Ok(faces)
}

pub(super) fn face_origin(body: &Brep, face: FaceId, moved: bool) -> Option<Origin> {
    let surface = body.faces().get(face)?.surface.as_ref()?;
    if !matches!(surface.kind(), SurfaceKind::Plane(_)) {
        return None;
    }
    modified_face_origin(body, face, moved)
}

/// The unique original face a surface of any kind continues, without a planar-bijection claim.
fn modified_face_origin(body: &Brep, face: FaceId, moved: bool) -> Option<Origin> {
    unique_origin(
        body,
        EntityRef::Face(face),
        Entity::Face,
        moved.then_some(HistoryRelation::Modified),
    )
}

pub(super) fn unique_origin(
    body: &Brep,
    occurrence: EntityRef,
    kind: Entity,
    relation: Option<HistoryRelation>,
) -> Option<Origin> {
    let tag = read::<HistoryTag>(body, occurrence)?;
    if tag.incomplete || tag.ambiguous {
        return None;
    }
    let mut roots = tag
        .links
        .iter()
        .filter(|link| {
            link.continues
                && link.kind == kind
                && relation.is_none_or(|expected| link.relation == expected)
        })
        .map(|link| (link.body_identity, link.index));
    let root = roots.next()?;
    roots.all(|candidate| candidate == root).then_some(root)
}

pub(super) fn face_pair_edges(
    body: &Brep,
    face: impl Fn(FaceId) -> Option<FaceId>,
) -> Result<Option<BTreeMap<[FaceId; 2], EdgeId>>> {
    let mut edges = BTreeMap::new();
    for occurrence in p1::edges(body, None)? {
        let faces = edge::faces(body, occurrence, None)?;
        let [left, right] = faces.as_slice() else {
            return Ok(None);
        };
        let (Some(left), Some(right)) = (face(*left), face(*right)) else {
            return Ok(None);
        };
        let pair = [left.min(right), left.max(right)];
        if left == right || edges.insert(pair, occurrence).is_some() {
            return Ok(None);
        }
    }
    Ok(Some(edges))
}

fn vertex_incidence(
    body: &Brep,
    edge: impl Fn(EdgeId) -> Option<EdgeId>,
) -> Result<Option<BTreeMap<Vec<EdgeId>, VertexId>>> {
    let mut vertices = BTreeMap::new();
    for occurrence in p1::vertices(body, None)? {
        let edges = vertex::edges(body, occurrence, None)?;
        let Some(mut incident) = edges.into_iter().map(&edge).collect::<Option<Vec<_>>>() else {
            return Ok(None);
        };
        incident.sort_unstable();
        incident.dedup();
        if incident.len() < 3 || vertices.insert(incident, occurrence).is_some() {
            return Ok(None);
        }
    }
    Ok(Some(vertices))
}

pub(super) fn continue_occurrence(
    source: &Brep,
    original: EntityRef,
    result: &mut Brep,
    target: EntityRef,
) -> Result<()> {
    let Some(source) = read::<HistoryTag>(source, original) else {
        return Ok(());
    };
    if source.incomplete || source.ambiguous {
        return Ok(());
    }
    let proof = source.modified();
    let mut tag = read::<HistoryTag>(result, target).unwrap_or_default();
    tag.links.retain(|resident| {
        resident.relation != HistoryRelation::Ancestry
            || !proof.links.iter().any(|observed| {
                observed.continues
                    && observed.body_identity == resident.body_identity
                    && observed.kind == resident.kind
                    && observed.index == resident.index
            })
    });
    tag.append(&proof);
    attach(result, target, tag).map_err(|_| {
        SolidError::invalid_input("same-kind topology history", "invalid result occurrence")
    })
}

#[derive(Clone, Copy)]
enum RoundedFace {
    Support(FaceId),
    Round(EdgeId),
    Corner(VertexId),
}

#[derive(Clone, Copy, PartialEq, Eq, PartialOrd, Ord)]
enum RoundedEdge {
    Rail(EdgeId, FaceId),
    End(EdgeId, VertexId),
}

fn record_rounded_offset_topology(source: &Brep, result: &mut Brep) -> Result<()> {
    let faces = unique_owners(
        p1::faces(source, None)?
            .into_iter()
            .filter_map(|face| modified_face_origin(source, face, false).map(|origin| (origin, face))),
    );
    let edges = unique_owners(p1::edges(source, None)?.into_iter().filter_map(|edge| {
        unique_origin(source, EntityRef::Edge(edge), Entity::Edge, None)
            .map(|origin| (origin, edge))
    }));
    let vertices = unique_owners(
        p1::vertices(source, None)?
            .into_iter()
            .filter_map(|vertex| {
                unique_origin(source, EntityRef::Vertex(vertex), Entity::Vertex, None)
                    .map(|origin| (origin, vertex))
            }),
    );
    let mut origins = BTreeMap::new();
    for face in p1::faces(result, None)? {
        let occurrence = EntityRef::Face(face);
        let support = modified_face_origin(result, face, true)
            .and_then(|origin| faces.get(&origin).copied().flatten())
            .map(RoundedFace::Support);
        let round = unique_origin(
            result,
            occurrence,
            Entity::Edge,
            Some(HistoryRelation::Generated(GenerationRole::Side)),
        )
        .and_then(|origin| edges.get(&origin).copied().flatten())
        .map(RoundedFace::Round);
        let corner = unique_origin(
            result,
            occurrence,
            Entity::Vertex,
            Some(HistoryRelation::Generated(GenerationRole::Corner)),
        )
        .and_then(|origin| vertices.get(&origin).copied().flatten())
        .map(RoundedFace::Corner);
        match [support, round, corner] {
            [Some(owner), None, None] | [None, Some(owner), None] | [None, None, Some(owner)] => {
                origins.insert(face, owner);
            }
            _ => {}
        }
    }

    let mut boundaries = Vec::new();
    for occurrence in p1::edges(result, None)? {
        let adjacent = edge::faces(result, occurrence, None)?;
        if let [only] = adjacent.as_slice() {
            // a round's own seam is the profile arc at the one vertex of the closed edge it rounds
            if let Some(RoundedFace::Round(original)) = origins.get(only) {
                if let [Some(vertex)] = edge::vertices(source, *original, None)?.as_slice() {
                    boundaries.push((RoundedEdge::End(*original, *vertex), occurrence));
                }
            }
            continue;
        }
        let [left, right] = adjacent.as_slice() else {
            continue;
        };
        let participants = (origins.get(left), origins.get(right));
        let parents = match participants {
            (Some(RoundedFace::Support(face)), Some(RoundedFace::Round(original)))
            | (Some(RoundedFace::Round(original)), Some(RoundedFace::Support(face))) => {
                edge::faces(source, *original, None)?
                    .contains(face)
                    .then_some(RoundedEdge::Rail(*original, *face))
            }
            (Some(RoundedFace::Corner(vertex)), Some(RoundedFace::Round(original)))
            | (Some(RoundedFace::Round(original)), Some(RoundedFace::Corner(vertex))) => {
                edge::vertices(source, *original, None)?
                    .contains(&Some(*vertex))
                    .then_some(RoundedEdge::End(*original, *vertex))
            }
            _ => None,
        };
        if let Some(parents) = parents {
            boundaries.push((parents, occurrence));
        }
    }
    let boundaries = unique_owners(boundaries);
    for (parents, occurrence) in boundaries {
        let Some(occurrence) = occurrence else {
            continue;
        };
        let parents = match parents {
            RoundedEdge::Rail(original, face) => [EntityRef::Edge(original), EntityRef::Face(face)],
            RoundedEdge::End(original, vertex) => {
                [EntityRef::Edge(original), EntityRef::Vertex(vertex)]
            }
        };
        generate_offset(source, parents, result, EntityRef::Edge(occurrence))?;
    }

    let mut corners = Vec::new();
    for occurrence in p1::vertices(result, None)? {
        let mut support = BTreeSet::new();
        let mut original_vertices = BTreeSet::new();
        let mut rails = BTreeSet::new();
        for face in vertex::faces(result, occurrence)? {
            match origins.get(&face) {
                Some(RoundedFace::Support(face)) => {
                    support.insert(*face);
                }
                Some(RoundedFace::Corner(vertex)) => {
                    original_vertices.insert(*vertex);
                }
                Some(RoundedFace::Round(edge)) => {
                    rails.insert(*edge);
                }
                None => {}
            }
        }
        let (Some(&face), Some(&vertex)) = (support.first(), original_vertices.first()) else {
            continue;
        };
        if support.len() != 1 || original_vertices.len() != 1 || rails.len() != 2 {
            continue;
        }
        let mut confirmed = true;
        for edge in rails {
            confirmed &= edge::faces(source, edge, None)?.contains(&face);
            confirmed &= edge::vertices(source, edge, None)?.contains(&Some(vertex));
        }
        if confirmed {
            corners.push(((face, vertex), occurrence));
        }
    }
    for ((face, vertex), occurrence) in unique_owners(corners) {
        if let Some(occurrence) = occurrence {
            generate_offset(
                source,
                [EntityRef::Vertex(vertex), EntityRef::Face(face)],
                result,
                EntityRef::Vertex(occurrence),
            )?;
        }
    }
    Ok(())
}

pub(super) fn unique_owners<K: Ord, V>(
    items: impl IntoIterator<Item = (K, V)>,
) -> BTreeMap<K, Option<V>> {
    let mut result = BTreeMap::new();
    for (key, value) in items {
        result
            .entry(key)
            .and_modify(|slot| *slot = None)
            .or_insert(Some(value));
    }
    result
}

pub(super) fn generate_offset(
    source: &Brep,
    parents: [EntityRef; 2],
    result: &mut Brep,
    target: EntityRef,
) -> Result<()> {
    let [Some(first), Some(last)] = parents.map(|parent| read::<HistoryTag>(source, parent)) else {
        return Ok(());
    };
    if first.incomplete || first.ambiguous || last.incomplete || last.ambiguous {
        return Ok(());
    }
    let mut proof = first;
    proof.append(&last);
    proof.apply(ConstructionHistory::Generated(GenerationRole::Offset));
    let mut existing = read::<HistoryTag>(result, target).unwrap_or_default();
    existing.append(&proof);
    attach(result, target, existing).map_err(|_| {
        SolidError::invalid_input("offset topology history", "invalid result occurrence")
    })
}
