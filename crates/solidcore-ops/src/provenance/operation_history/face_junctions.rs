//! Face-incidence certificate for junctions between generated patches: blend mitre seams and
//! vertex-blend boundary arcs, or the seams between the walls and corner caps of a rounded Shell,
//! and the vertices joining them.

use std::collections::BTreeMap;

use solidcore::topology::{Brep, FaceId, brep::p1, edge, vertex};
use solidcore::{EntityRef, Result, SolidError};

use super::surface_edit_topology::{unique_origin, unique_owners};
use super::{CarriedLink, ConstructionHistory, Entity, GenerationRole, HistoryRelation, HistoryTag};
use crate::provenance::{attach, read};

/// Which `Generated` roles make a result face a generated patch, and the roles a junction takes.
#[derive(Clone, Copy)]
pub(crate) struct FaceJunctionPolicy {
    generated: &'static [GenerationRole],
    corner: GenerationRole,
    patch: GenerationRole,
    stage: &'static str,
    /// A closed generated patch's own seam and its end vertices take the patch's parents.
    names_own_seam: bool,
}

/// Blend patches and the corner patches of a vertex blend.
pub(crate) const BLEND_JUNCTIONS: FaceJunctionPolicy = FaceJunctionPolicy {
    generated: &[GenerationRole::Blend, GenerationRole::Corner],
    corner: GenerationRole::Corner,
    patch: GenerationRole::Blend,
    stage: "blend_junction_history",
    names_own_seam: true,
};

/// The walls and corner caps a rounded Shell constructs.
pub(crate) const SHELL_JUNCTIONS: FaceJunctionPolicy = FaceJunctionPolicy {
    generated: &[GenerationRole::Side, GenerationRole::Corner],
    corner: GenerationRole::Corner,
    patch: GenerationRole::Side,
    stage: "shell_junction_history",
    names_own_seam: false,
};

/// The wall patches a Loft skins between its sections, and its caps.
pub(crate) const LOFT_JUNCTIONS: FaceJunctionPolicy = FaceJunctionPolicy {
    generated: &[GenerationRole::Side, GenerationRole::Corner, GenerationRole::FirstCap, GenerationRole::LastCap],
    corner: GenerationRole::Corner,
    patch: GenerationRole::Side,
    stage: "loft_junction_history",
    names_own_seam: false,
};

/// What a result face proves about where it came from.
enum FaceSource {
    /// A blend or corner patch, with the operand edges and vertices that generated it.
    Generated(Vec<CarriedLink>),
    /// A stock face with one certified origin link, kept as read from its tag.
    Retained(HistoryTag),
}

pub(crate) fn record_face_junctions(
    kernel: &solidcore::Kernel,
    result: &mut Brep,
    policy: FaceJunctionPolicy,
) -> Result<()> {
    let mut sources = BTreeMap::new();
    for face in p1::faces(result, None)? {
        kernel.check_cancelled(policy.stage)?;
        if let Some(source) = face_source(result, face, policy) {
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
    let mut seam_ends = Vec::new();
    for (current, pair) in edge_faces {
        kernel.check_cancelled(policy.stage)?;
        if let Some(tag) = own_seam_tag(result, current, &sources, policy)? {
            for end in edge::vertices(result, current, None)?.into_iter().flatten() {
                seam_ends.push(end);
            }
            if !has_evidence(result, EntityRef::Edge(current)) {
                attachments.push((EntityRef::Edge(current), tag));
            }
            continue;
        }
        let Some(pair) = pair else { continue };
        let is_unique_owner = owners.get(&pair).is_some_and(|owner| *owner == Some(current));
        if !is_unique_owner || has_evidence(result, EntityRef::Edge(current)) {
            continue;
        }
        if let Some(tag) = junction_tag(&sources, &pair, policy) {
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
        kernel.check_cancelled(policy.stage)?;
        let is_unique_owner = owners.get(&faces).is_some_and(|owner| *owner == Some(current));
        let ends_own_seam = seam_ends.contains(&current) && faces.len() >= 2;
        if !(faces.len() >= 3 || ends_own_seam) || !is_unique_owner || has_evidence(result, EntityRef::Vertex(current)) {
            continue;
        }
        if let Some(tag) = junction_tag(&sources, &faces, policy) {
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

/// The edge a closed generated patch meets itself along (used twice by that one face): its parents
/// are the patch's own, the edge it was generated from. Nothing else touches such an edge.
fn own_seam_tag(
    body: &Brep,
    current: solidcore::topology::EdgeId,
    sources: &BTreeMap<FaceId, FaceSource>,
    policy: FaceJunctionPolicy,
) -> Result<Option<HistoryTag>> {
    if !policy.names_own_seam {
        return Ok(None);
    }
    let [only] = edge::faces(body, current, None)?[..] else {
        return Ok(None);
    };
    let Some(FaceSource::Generated(links)) = sources.get(&only) else {
        return Ok(None);
    };
    if edge::number_face_occurances(body, current, Some(only))? != 2 {
        return Ok(None);
    }
    let mut tag = HistoryTag::default();
    tag.links.extend(links.iter().cloned());
    tag.links.sort_unstable();
    tag.links.dedup();
    Ok(Some(tag))
}

fn face_pair(faces: &[FaceId]) -> Option<[FaceId; 2]> {
    let [left, right] = faces else { return None };
    (left != right).then_some([*left.min(right), *left.max(right)])
}

fn has_evidence(body: &Brep, occurrence: EntityRef) -> bool {
    read::<HistoryTag>(body, occurrence).is_some_and(|tag| !tag.links.is_empty())
}

fn face_source(body: &Brep, face: FaceId, policy: FaceJunctionPolicy) -> Option<FaceSource> {
    let tag = read::<HistoryTag>(body, EntityRef::Face(face))?;
    if tag.incomplete || tag.ambiguous || tag.links.is_empty() {
        return None;
    }
    let generated = tag.links.iter().all(|link| {
        matches!(link.relation, HistoryRelation::Generated(role) if policy.generated.contains(&role))
    });
    if generated {
        return Some(FaceSource::Generated(tag.links));
    }
    let has_single_link = tag.links.len() == 1;
    let has_certified_origin =
        unique_origin(body, EntityRef::Face(face), Entity::Face, None).is_some();
    (has_single_link && has_certified_origin).then_some(FaceSource::Retained(tag))
}

/// The union of the generated sources of `faces`, when every face has a source and at least one
/// is generated. An edge needs both its patches to be generated sources or stock faces alike.
fn junction_tag(
    sources: &BTreeMap<FaceId, FaceSource>,
    faces: &[FaceId],
    policy: FaceJunctionPolicy,
) -> Option<HistoryTag> {
    let mut tag = HistoryTag::default();
    let mut any_generated = false;
    let mut has_corner = false;
    for face in faces {
        if let FaceSource::Generated(links) = sources.get(face)? {
            any_generated = true;
            has_corner |= links
                .iter()
                .any(|link| link.relation == HistoryRelation::Generated(policy.corner));
            tag.links.extend(links.iter().cloned());
        }
    }
    if !any_generated {
        return None;
    }
    // The stock support joins as a contributor with the same role, as the rail proof records it.
    let role = if has_corner { policy.corner } else { policy.patch };
    for face in faces {
        if let FaceSource::Retained(support) = sources.get(face)? {
            let mut support = support.clone();
            support.apply(ConstructionHistory::Generated(role));
            tag.append(&support);
        }
    }
    tag.links.sort_unstable();
    tag.links.dedup();
    Some(tag)
}
