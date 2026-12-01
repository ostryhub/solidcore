//! A thickened cylindrical sheet keeps its face and seam and offsets them to a second face with
//! its own seam, without a kernel event. The retained face is a `Modified` continuation of its
//! source face where the cylinder is proven to be the same one, and the seams follow it.

use std::collections::BTreeMap;

use solidcore::geom::object::{ConstructionHistory, GenerationRole};
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::surface::surface::SurfaceKind;
use solidcore::topology::{Brep, EdgeId, FaceId, brep::p1, edge, vertex};
use solidcore::{EntityRef, Result, SolidError};

use super::surface_edit_topology::{unique_origin, unique_owners};
use super::{Entity, HistoryRelation, HistoryTag};
use crate::provenance::{attach, read};

type Origin = (u64, usize);

const DIRECTION_TOLERANCE: f64 = 1e-9;
const LENGTH_TOLERANCE: f64 = 1e-7;

#[derive(Clone, Copy)]
struct Cylinder {
    point: Point3,
    axis: Vec3,
    radius: f64,
}

impl Cylinder {
    fn of(body: &Brep, face: FaceId) -> Option<Self> {
        let surface = body.faces().get(face)?.surface.as_ref()?;
        let SurfaceKind::Cone(cone) = surface.kind() else {
            return None;
        };
        if !cone.is_cylinder() {
            return None;
        }
        let placement = cone.canonical().origin;
        Some(Self { point: placement.origin(), axis: placement.z_axis(), radius: cone.base_radius() })
    }

    fn is_same_surface(&self, other: &Self) -> bool {
        let same_radius = (self.radius - other.radius).abs() <= LENGTH_TOLERANCE * (1.0 + self.radius);
        let parallel = self.axis.cross(other.axis).length() <= DIRECTION_TOLERANCE;
        let on_axis = self.axis.cross(other.point - self.point).length() <= LENGTH_TOLERANCE * (1.0 + self.radius);
        same_radius && parallel && on_axis
    }
}

struct SourceCylinder {
    cylinder: Cylinder,
    seam: Option<SourceSeam>,
}

struct SourceSeam {
    origin: Origin,
    ends: [Point3; 2],
    tag: HistoryTag,
}

/// The cylindrical faces of a sheet before it is thickened, by certified origin, each with the
/// one seam it has when that seam has a certified origin too.
pub(crate) struct SourceCylinders(BTreeMap<Origin, Option<SourceCylinder>>);

impl SourceCylinders {
    pub(crate) fn capture(source: &Brep) -> Result<Self> {
        let mut owners = Vec::new();
        for face in p1::faces(source, None)? {
            let Some(origin) = unique_origin(source, EntityRef::Face(face), Entity::Face, None) else {
                continue;
            };
            let Some(cylinder) = Cylinder::of(source, face) else {
                continue;
            };
            let seam = match seams_of(source, face)?.as_slice() {
                [seam] => {
                    let origin = unique_origin(source, EntityRef::Edge(*seam), Entity::Edge, None);
                    let tag = read::<HistoryTag>(source, EntityRef::Edge(*seam));
                    match (origin, ends_of(source, *seam)?, tag) {
                        (Some(origin), Some(ends), Some(tag)) => Some(SourceSeam { origin, ends, tag }),
                        _ => None,
                    }
                }
                _ => None,
            };
            owners.push((origin, SourceCylinder { cylinder, seam }));
        }
        Ok(Self(unique_owners(owners)))
    }
}

/// The edges a face meets itself along: each used twice by that face alone.
fn seams_of(body: &Brep, face: FaceId) -> Result<Vec<EdgeId>> {
    let mut seams = Vec::new();
    for edge_id in p1::edges(body, None)? {
        let belongs_to_face = edge::faces(body, edge_id, None)?.contains(&face);
        if belongs_to_face && edge::number_face_occurances(body, edge_id, Some(face))? == 2 {
            seams.push(edge_id);
        }
    }
    Ok(seams)
}

fn ends_of(body: &Brep, edge_id: EdgeId) -> Result<Option<[Point3; 2]>> {
    let [Some(first), Some(last)] = edge::vertices(body, edge_id, None)?[..] else {
        return Ok(None);
    };
    Ok(Some([vertex::point(body, first)?, vertex::point(body, last)?]))
}

fn same_ends(a: [Point3; 2], b: [Point3; 2]) -> bool {
    let near = |p: Point3, q: Point3| p.distance(q) <= LENGTH_TOLERANCE;
    (near(a[0], b[0]) && near(a[1], b[1])) || (near(a[0], b[1]) && near(a[1], b[0]))
}

/// The cylindrical faces of `body` when it records operation history, else nothing to prove.
pub(crate) fn capture_source_cylinders(body: &Brep) -> Result<Option<SourceCylinders>> {
    if !body.attribute_store().has_operation_history() {
        return Ok(None);
    }
    SourceCylinders::capture(body).map(Some)
}

/// Records, for each source cylindrical face with one seam:
/// - the unique result face that only carries its ancestry and lies on the same cylinder is its
///   `Modified` continuation, and the seam of that face lying on the source seam continues it;
/// - the unique result face generated from it as an offset with one seam has that seam generated
///   as an offset of the source seam.
///
/// Anything ambiguous is left as the kernel recorded it.
pub(crate) fn record_cylinder_continuations(source: &SourceCylinders, result: &mut Brep) -> Result<()> {
    let faces = p1::faces(result, None)?;
    let mut proven = false;
    for (origin, owned) in &source.0 {
        let Some(owned) = owned else {
            continue;
        };
        let retained = unique_face(result, &faces, |tag| is_only_ancestry_of(tag, *origin))?;
        let retained = retained.filter(|&face| {
            Cylinder::of(result, face).is_some_and(|cylinder| cylinder.is_same_surface(&owned.cylinder))
        });
        let displaced = unique_face(result, &faces, |tag| is_only_offset_of(tag, *origin))?;
        if let Some(face) = retained {
            apply(result, EntityRef::Face(face), ConstructionHistory::Modified)?;
            proven = true;
        }
        let Some(source_seam) = &owned.seam else {
            continue;
        };
        let (seam_origin, ends) = (source_seam.origin, source_seam.ends);
        if let Some(face) = retained {
            if let [seam] = seams_of(result, face)?.as_slice() {
                let lies_on_source = ends_of(result, *seam)?.is_some_and(|moved| same_ends(moved, ends));
                if lies_on_source && is_ancestry_edge(result, *seam, seam_origin) {
                    apply(result, EntityRef::Edge(*seam), ConstructionHistory::Modified)?;
                }
            }
        }
        if let Some(face) = displaced {
            if let [seam] = seams_of(result, face)?.as_slice() {
                if is_ancestry_edge(result, *seam, seam_origin) {
                    generate_offset(&source_seam.tag, result, EntityRef::Edge(*seam))?;
                }
            }
        }
    }
    if proven {
        let edges = p1::edges(result, None)?.into_iter().map(EntityRef::Edge);
        let vertices = p1::vertices(result, None)?.into_iter().map(EntityRef::Vertex);
        for target in edges.chain(vertices) {
            drop_subsumed_ancestry(result, target)?;
        }
    }
    Ok(())
}

/// A carried ancestry link adds nothing, and leaves the row partial, beside a proven relation
/// to the same source occurrence.
fn drop_subsumed_ancestry(body: &mut Brep, target: EntityRef) -> Result<()> {
    let Some(mut tag) = read::<HistoryTag>(body, target) else {
        return Ok(());
    };
    let before = tag.links.len();
    let proven: Vec<_> = tag
        .links
        .iter()
        .filter(|link| link.relation != HistoryRelation::Ancestry)
        .map(|link| (link.body_identity, link.kind, link.index))
        .collect();
    tag.links.retain(|link| {
        link.relation != HistoryRelation::Ancestry
            || !proven.contains(&(link.body_identity, link.kind, link.index))
    });
    if tag.links.len() == before {
        return Ok(());
    }
    // What is left names one source occurrence by one relation, and every contributor behind
    // `ambiguous` is in `links`, so dropping the ancestry resolves it. `incomplete` stands for an
    // untagged contribution that is not in `links`, so it is left as recorded.
    let names_one_source = tag.links.first().is_some_and(|first| {
        tag.links.iter().all(|link| {
            (link.body_identity, link.kind, link.index, link.relation)
                == (first.body_identity, first.kind, first.index, first.relation)
        })
    });
    if names_one_source {
        tag.ambiguous = false;
    }
    attach(body, target, tag)
        .map_err(|_| SolidError::invalid_input("cylinder continuation history", "invalid result occurrence"))
}

/// The one face whose tag satisfies `test`.
fn unique_face(body: &Brep, faces: &[FaceId], test: impl Fn(&HistoryTag) -> bool) -> Result<Option<FaceId>> {
    let mut found = None;
    for &face in faces {
        let Some(tag) = read::<HistoryTag>(body, EntityRef::Face(face)) else {
            continue;
        };
        if test(&tag) && found.replace(face).is_some() {
            return Ok(None);
        }
    }
    Ok(found)
}

fn is_complete(tag: &HistoryTag) -> bool {
    !tag.incomplete && !tag.ambiguous
}

fn is_only_ancestry_of(tag: &HistoryTag, origin: Origin) -> bool {
    let [link] = tag.links.as_slice() else {
        return false;
    };
    let is_plain = link.kind == Entity::Face
        && link.relation == HistoryRelation::Ancestry
        && link.expression.is_none()
        && link.continues;
    is_complete(tag) && is_plain && (link.body_identity, link.index) == origin
}

fn is_only_offset_of(tag: &HistoryTag, origin: Origin) -> bool {
    let [link] = tag.links.as_slice() else {
        return false;
    };
    let is_offset = link.kind == Entity::Face
        && link.relation == HistoryRelation::Generated(GenerationRole::Offset)
        && link.continues;
    is_complete(tag) && is_offset && (link.body_identity, link.index) == origin
}

fn is_ancestry_edge(body: &Brep, edge_id: EdgeId, origin: Origin) -> bool {
    let Some(tag) = read::<HistoryTag>(body, EntityRef::Edge(edge_id)) else {
        return false;
    };
    let [link] = tag.links.as_slice() else {
        return false;
    };
    let is_plain = link.kind == Entity::Edge
        && link.relation == HistoryRelation::Ancestry
        && link.expression.is_none();
    is_complete(&tag) && is_plain && (link.body_identity, link.index) == origin
}

/// The carried ancestry of `target` replaced by the offset generation of the source seam it names.
fn generate_offset(source: &HistoryTag, body: &mut Brep, target: EntityRef) -> Result<()> {
    let Some(mut tag) = read::<HistoryTag>(body, target) else {
        return Ok(());
    };
    let mut proof = source.clone();
    proof.apply(ConstructionHistory::Generated(GenerationRole::Offset));
    tag.links.retain(|link| link.relation != HistoryRelation::Ancestry);
    tag.append(&proof);
    attach(body, target, tag)
        .map_err(|_| SolidError::invalid_input("cylinder continuation history", "invalid result occurrence"))
}

fn apply(body: &mut Brep, target: EntityRef, history: ConstructionHistory) -> Result<()> {
    let Some(mut tag) = read::<HistoryTag>(body, target) else {
        return Ok(());
    };
    tag.apply(history);
    attach(body, target, tag)
        .map_err(|_| SolidError::invalid_input("cylinder continuation history", "invalid result occurrence"))
}

