//! Face-incidence certificate for blend junctions: mitre seams between neighbouring blend
//! patches, vertex-blend boundary arcs and the vertices joining them.

use std::collections::BTreeMap;

use solidcore::topology::{Brep, FaceId, brep::p1, edge, vertex};
use solidcore::{EntityRef, Result, SolidError};

use super::surface_edit_topology::{unique_origin, unique_owners};
use super::{CarriedLink, Entity, GenerationRole, HistoryRelation, HistoryTag};
use crate::provenance::{attach, read};

/// What a result face proves about where it came from.
enum FaceSource {
    /// A blend or corner patch, with the operand edges and vertices that generated it.
    Generated(Vec<CarriedLink>),
    /// A stock face with one certified origin.
    Retained,
}

pub(crate) fn record_blend_junctions(kernel: &solidcore::Kernel, result: &mut Brep) -> Result<()> {
    let mut sources = BTreeMap::new();
    for face in p1::faces(result, None)? {
        kernel.check_cancelled("blend_junction_history")?;
        if let Some(source) = face_source(result, face) {
            sources.insert(face, source);
        }
    }
    let mut attachments = Vec::new();

    let mut edge_faces = Vec::new();
    for current in p1::edges(result, None)? {
        edge_faces.push((current, face_pair(&edge::faces(result, current, None)?)));
    }
    let owners = unique_owners(
        edge_faces
            .iter()
            .filter_map(|(current, pair)| pair.map(|pair| (pair, *current))),
    );
    for (current, pair) in edge_faces {
        kernel.check_cancelled("blend_junction_history")?;
        let Some(pair) = pair else { continue };
        let is_unique_owner = owners.get(&pair).is_some_and(|owner| *owner == Some(current));
        if !is_unique_owner || has_evidence(result, EntityRef::Edge(current)) {
            continue;
        }
        if let Some(tag) = junction_tag(&sources, &pair) {
            attachments.push((EntityRef::Edge(current), tag));
        }
    }

    let mut vertex_faces = Vec::new();
    for current in p1::vertices(result, None)? {
        let mut faces = vertex::faces(result, current)?;
        faces.sort_unstable();
        faces.dedup();
        vertex_faces.push((current, faces));
    }
    let owners = unique_owners(
        vertex_faces
            .iter()
            .map(|(current, faces)| (faces.clone(), *current)),
    );
    for (current, faces) in vertex_faces {
        kernel.check_cancelled("blend_junction_history")?;
        let is_unique_owner = owners.get(&faces).is_some_and(|owner| *owner == Some(current));
        if faces.len() < 3 || !is_unique_owner || has_evidence(result, EntityRef::Vertex(current)) {
            continue;
        }
        if let Some(tag) = junction_tag(&sources, &faces) {
            attachments.push((EntityRef::Vertex(current), tag));
        }
    }

    for (target, tag) in attachments {
        attach(result, target, tag).map_err(|_| {
            SolidError::invalid_input("construction history", "invalid result occurrence")
        })?;
    }
    Ok(())
}

fn face_pair(faces: &[FaceId]) -> Option<[FaceId; 2]> {
    let [left, right] = faces else { return None };
    (left != right).then_some([*left.min(right), *left.max(right)])
}

fn has_evidence(body: &Brep, occurrence: EntityRef) -> bool {
    read::<HistoryTag>(body, occurrence).is_some_and(|tag| !tag.links.is_empty())
}

fn face_source(body: &Brep, face: FaceId) -> Option<FaceSource> {
    let tag = read::<HistoryTag>(body, EntityRef::Face(face))?;
    if tag.incomplete || tag.ambiguous || tag.links.is_empty() {
        return None;
    }
    let generated = tag.links.iter().all(|link| {
        matches!(
            link.relation,
            HistoryRelation::Generated(GenerationRole::Blend | GenerationRole::Corner)
        )
    });
    if generated {
        return Some(FaceSource::Generated(tag.links));
    }
    unique_origin(body, EntityRef::Face(face), Entity::Face, None).map(|_| FaceSource::Retained)
}

/// The union of the generated sources of `faces`, when every face has a source and at least one
/// is generated. An edge needs both its patches to be generated sources or stock faces alike.
fn junction_tag(
    sources: &BTreeMap<FaceId, FaceSource>,
    faces: &[FaceId],
) -> Option<HistoryTag> {
    let mut tag = HistoryTag::default();
    let mut any_generated = false;
    for face in faces {
        match sources.get(face)? {
            FaceSource::Generated(links) => {
                any_generated = true;
                tag.links.extend(links.iter().cloned());
            }
            FaceSource::Retained => {}
        }
    }
    if !any_generated {
        return None;
    }
    tag.links.sort_unstable();
    tag.links.dedup();
    Some(tag)
}
