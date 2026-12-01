//! A blend trims the faces beside its picked edges without a kernel event: the support face keeps
//! its surface and its boundary changes. Such a face is a `Modified` continuation of its source
//! face only where the surface is proven to be the same one.

use std::collections::BTreeMap;

use solidcore::geom::object::ConstructionHistory;
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::surface::surface::SurfaceKind;
use solidcore::topology::{Brep, FaceId, brep::p1};
use solidcore::{EntityRef, Result, SolidError};

use super::surface_edit_topology::{face_origin, unique_owners};
use super::{Entity, HistoryRelation, HistoryTag};
use crate::provenance::{attach, read};

type Origin = (u64, usize);

/// Largest deviation between the unit normals, and the distance of one origin to the other plane.
const NORMAL_TOLERANCE: f64 = 1e-9;
const OFFSET_TOLERANCE: f64 = 1e-7;

/// The planes of the faces of a body before an operation trims them, by certified origin.
pub(crate) struct SourcePlanes(BTreeMap<Origin, Option<(Point3, Vec3)>>);

impl SourcePlanes {
    pub(crate) fn capture(source: &Brep) -> Result<Self> {
        let planes = p1::faces(source, None)?.into_iter().filter_map(|face| {
            let origin = face_origin(source, face, false)?;
            Some((origin, plane_of(source, face)))
        });
        Ok(Self(unique_owners(planes).into_iter().map(|(origin, plane)| (origin, plane.flatten())).collect()))
    }
}

fn plane_of(body: &Brep, face: FaceId) -> Option<(Point3, Vec3)> {
    let surface = body.faces().get(face)?.surface.as_ref()?;
    let SurfaceKind::Plane(plane) = surface.kind() else {
        return None;
    };
    let (point, normal, _) = plane.is_planar();
    Some((point, normal))
}

/// Marks as `Modified` each result face that carries only ancestry from one source face when it
/// lies on that source face's plane with the same normal and no other result face claims that
/// source face. Any other face is left as the kernel recorded it.
pub(crate) fn record_trimmed_planar_supports(source: &SourcePlanes, result: &mut Brep) -> Result<()> {
    let faces = p1::faces(result, None)?;
    let origins: Vec<_> = faces
        .iter()
        .filter_map(|&face| sole_ancestry(result, face).map(|origin| (face, origin)))
        .collect();
    let claims = unique_owners(
        faces
            .iter()
            .flat_map(|&face| face_origins(result, face).into_iter().map(move |origin| (origin, face))),
    );
    let mut proven = Vec::new();
    for (face, origin) in origins {
        let is_sole_claimant = claims.get(&origin) == Some(&Some(face));
        let Some(Some((point, normal))) = source.0.get(&origin) else {
            continue;
        };
        let Some((moved_point, moved_normal)) = plane_of(result, face) else {
            continue;
        };
        let is_same_plane = (moved_normal - *normal).length() <= NORMAL_TOLERANCE
            && normal.dot(moved_point - *point).abs() <= OFFSET_TOLERANCE;
        if is_sole_claimant && is_same_plane {
            proven.push(face);
        }
    }
    for face in proven {
        let Some(mut tag) = read::<HistoryTag>(result, EntityRef::Face(face)) else {
            continue;
        };
        tag.apply(ConstructionHistory::Modified);
        attach(result, EntityRef::Face(face), tag).map_err(|_| {
            SolidError::invalid_input("support face history", "invalid result occurrence")
        })?;
    }
    Ok(())
}

/// The source face of a result face whose whole evidence is one carried ancestry link.
fn sole_ancestry(body: &Brep, face: FaceId) -> Option<Origin> {
    let tag = read::<HistoryTag>(body, EntityRef::Face(face))?;
    let [link] = tag.links.as_slice() else {
        return None;
    };
    let is_plain_ancestry = link.kind == Entity::Face
        && link.relation == HistoryRelation::Ancestry
        && link.expression.is_none()
        && link.continues;
    let is_complete = !tag.incomplete && !tag.ambiguous;
    (is_plain_ancestry && is_complete).then_some((link.body_identity, link.index))
}

/// Every source face a result face continues, whatever the relation: each is a claim on it.
fn face_origins(body: &Brep, face: FaceId) -> Vec<Origin> {
    let Some(tag) = read::<HistoryTag>(body, EntityRef::Face(face)) else {
        return Vec::new();
    };
    tag.links
        .iter()
        .filter(|link| link.kind == Entity::Face && link.continues)
        .map(|link| (link.body_identity, link.index))
        .collect()
}

/// The planes of `body`'s faces when it records operation history, else nothing to prove.
pub(crate) fn capture_source_planes(body: &Brep) -> Result<Option<SourcePlanes>> {
    if !body.attribute_store().has_operation_history() {
        return Ok(None);
    }
    SourcePlanes::capture(body).map(Some)
}
