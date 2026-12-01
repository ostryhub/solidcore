//! Provenance of a wall built between a lamina edge and its actual offset edge use.

use crate::curve::curve::CurveKind;
use crate::geom::vector3d::{Point3, Vec3};
use crate::error::{EntityRef, Result};
use crate::kernel::Kernel;
use crate::geom::a_object::notify_constructed;
use crate::geom::object::{ConstructionHistory, GenerationRole, ObjectRef};
use crate::topology::brep::p8::FaceInRegion;
use crate::topology::edge::NotifyEnv;
use crate::topology::{edge, vertex, Brep, EdgeId, VertexId};

pub(super) fn record(
    kernel: &Kernel,
    original: &Brep,
    source_edge: EdgeId,
    result: &Brep,
    offset_edge: EdgeId,
    wall: FaceInRegion,
    original_key: &dyn Fn(EntityRef) -> ObjectRef,
    env: &mut NotifyEnv<'_>,
) -> Result<()> {
    let mut notify = |source, target, relation| {
        notify_constructed(
            env.attributes,
            original_key(source),
            (env.key_of)(target),
            relation,
        )
    };
    let generated = ConstructionHistory::Generated;
    let source = EntityRef::Edge(source_edge);
    notify(
        source,
        EntityRef::Face(wall.face),
        generated(GenerationRole::Side),
    )?;

    // The constructor names these two rails. Restrict the endpoint proof to distinct
    // linear rails with exactly one matching actual natural boundary on the wall.
    if closed_rail(original, source_edge)?.is_some() {
        return record_closed(
            kernel,
            (original, source_edge),
            (result, offset_edge),
            wall,
            &mut notify,
        );
    }
    let [Some(first), Some(second), Some(third), Some(fourth)] = wall.natural_edges else {
        return Ok(());
    };
    let boundaries = [first, second, third, fourth];
    if boundaries
        .iter()
        .enumerate()
        .any(|(index, boundary)| boundaries[..index].contains(boundary))
    {
        return Ok(());
    }
    let source_curve = edge::curve(original, source_edge)?;
    let offset_curve = edge::curve(result, offset_edge)?;
    let linear = |curve: Option<&crate::curve::curve::Curve>| {
        curve.is_some_and(|curve| matches!(curve.kind(), CurveKind::Line(_)))
    };
    if !linear(source_curve) || !linear(offset_curve) {
        return Ok(());
    }
    let Some(original_vertices) = endpoints(original, source_edge)? else {
        return Ok(());
    };
    let Some(offset_vertices) = endpoints(result, offset_edge)? else {
        return Ok(());
    };
    let Some((first_rim, first_vertices)) =
        unique_rim(original, original_vertices, result, &boundaries)?
    else {
        return Ok(());
    };
    let Some((last_rim, last_vertices)) = unique_rim(result, offset_vertices, result, &boundaries)?
    else {
        return Ok(());
    };
    if first_rim == last_rim {
        return Ok(());
    }
    notify(
        source,
        EntityRef::Edge(first_rim),
        ConstructionHistory::Modified,
    )?;
    for displaced in [last_rim, offset_edge] {
        notify(
            source,
            EntityRef::Edge(displaced),
            generated(GenerationRole::Offset),
        )?;
    }
    for (original_vertex, retained) in original_vertices.into_iter().zip(first_vertices) {
        let source_vertex = EntityRef::Vertex(original_vertex);
        notify(
            source_vertex,
            EntityRef::Vertex(retained),
            ConstructionHistory::Modified,
        )?;
        let mut matching = None;
        for rib in boundaries {
            if rib == first_rim || rib == last_rim {
                continue;
            }
            let Some([a, b]) = endpoints(result, rib)? else {
                continue;
            };
            let opposite = match (a == retained, b == retained) {
                (true, false) => b,
                (false, true) => a,
                _ => continue,
            };
            if last_vertices.contains(&opposite) && matching.replace((rib, opposite)).is_some() {
                matching = None;
                break;
            }
        }
        if let Some((rib, displaced)) = matching {
            notify(
                source_vertex,
                EntityRef::Edge(rib),
                generated(GenerationRole::Side),
            )?;
            if let Some(index) = last_vertices.iter().position(|vertex| *vertex == displaced) {
                for target in [displaced, offset_vertices[index]] {
                    notify(
                        source_vertex,
                        EntityRef::Vertex(target),
                        generated(GenerationRole::Offset),
                    )?;
                }
            }
        }
    }
    Ok(())
}

fn endpoints(body: &Brep, edge: EdgeId) -> Result<Option<[VertexId; 2]>> {
    let [Some(first), Some(last)] = edge::vertices(body, edge, None)?[..] else {
        return Ok(None);
    };
    Ok((first != last).then_some([first, last]))
}

fn unique_rim(
    source: &Brep,
    [first, last]: [VertexId; 2],
    result: &Brep,
    boundaries: &[EdgeId; 4],
) -> Result<Option<(EdgeId, [VertexId; 2])>> {
    let coincides = |a, b| -> Result<bool> {
        let a_point = vertex::point(source, a)?;
        let b_point = vertex::point(result, b)?;
        let tolerance = vertex::tolerance(source, a)? + vertex::tolerance(result, b)?;
        Ok(a_point.distance(b_point) <= tolerance)
    };
    let mut matched = None;
    for &rim in boundaries {
        let Some([a, b]) = endpoints(result, rim)? else {
            continue;
        };
        let winding = match (
            coincides(first, a)?,
            coincides(first, b)?,
            coincides(last, a)?,
            coincides(last, b)?,
        ) {
            (true, false, false, true) => [a, b],
            (false, true, true, false) => [b, a],
            _ => continue,
        };
        if matched.replace((rim, winding)).is_some() {
            return Ok(None);
        }
    }
    Ok(matched)
}

/// A closed rail whose geometry is one circle: its centre, unit normal, radius and one vertex.
struct ClosedCircle {
    vertex: VertexId,
    centre: Point3,
    normal: Vec3,
    radius: f64,
}

fn closed_rail(body: &Brep, edge: EdgeId) -> Result<Option<ClosedCircle>> {
    let (first, last) = match edge::vertices(body, edge, None)?[..] {
        [Some(only)] => (only, only),
        [Some(first), Some(last)] => (first, last),
        _ => return Ok(None),
    };
    let Some(curve) = edge::curve(body, edge)? else {
        return Ok(None);
    };
    let CurveKind::Ellipse(ellipse) = curve.kind() else {
        return Ok(None);
    };
    let is_closed_circle = first == last && ellipse.is_circle();
    if !is_closed_circle {
        return Ok(None);
    }
    let placement = ellipse.position();
    Ok(Some(ClosedCircle {
        vertex: first,
        centre: placement.origin(),
        normal: placement.z_axis(),
        radius: ellipse.x_radius(),
    }))
}

impl ClosedCircle {
    /// Every sampled point of the closed edge `rim` lies on this circle: at its radius from its
    /// centre and in its plane.
    fn holds(&self, kernel: &Kernel, body: &Brep, rim: EdgeId) -> Result<bool> {
        const SAMPLES: usize = 8;
        let (Some(curve), interval) = (edge::curve(body, rim)?, edge::interval(body, rim)?) else {
            return Ok(false);
        };
        let tolerance = 1e-6 * (1.0 + self.radius.abs());
        for step in 0..SAMPLES {
            let fraction = (step as f64 + 0.5) / SAMPLES as f64;
            let at = interval.min() + fraction * (interval.max() - interval.min());
            let offset = curve.evaluate_point(kernel, at)? - self.centre;
            let on_radius = (offset.length() - self.radius).abs() <= tolerance;
            let in_plane = offset.dot(self.normal).abs() <= tolerance;
            if !on_radius || !in_plane {
                return Ok(false);
            }
        }
        Ok(true)
    }
}

/// A closed circular rail is recorded only when the wall has exactly two distinct closed
/// boundaries, one geometrically the source circle and the other the offset circle.
fn record_closed(
    kernel: &Kernel,
    (original, source_edge): (&Brep, EdgeId),
    (result, offset_edge): (&Brep, EdgeId),
    wall: FaceInRegion,
    notify: &mut impl FnMut(EntityRef, EntityRef, ConstructionHistory) -> Result<()>,
) -> Result<()> {
    let (Some(source), Some(offset)) = (
        closed_rail(original, source_edge)?,
        closed_rail(result, offset_edge)?,
    ) else {
        return Ok(());
    };
    let mut boundaries: Vec<EdgeId> = Vec::new();
    for boundary in wall.natural_edges.into_iter().flatten() {
        if !boundaries.contains(&boundary) {
            boundaries.push(boundary);
        }
    }
    let mut rims = Vec::new();
    let mut ribs = Vec::new();
    for boundary in boundaries {
        match closed_vertex(result, boundary)? {
            Some(vertex) => rims.push((boundary, vertex)),
            None => ribs.push(boundary),
        }
    }
    let [(first_rim, first_vertex), (last_rim, last_vertex)] = rims.as_slice() else {
        return Ok(());
    };
    let same_vertex = |a: VertexId, b: VertexId, a_body: &Brep| -> Result<bool> {
        let tolerance = vertex::tolerance(a_body, a)? + vertex::tolerance(result, b)?;
        Ok(vertex::point(a_body, a)?.distance(vertex::point(result, b)?) <= tolerance)
    };
    let is_retained = |rim: EdgeId, vertex: VertexId| -> Result<bool> {
        Ok(source.holds(kernel, result, rim)? && same_vertex(source.vertex, vertex, original)?)
    };
    let is_displaced = |rim: EdgeId, vertex: VertexId| -> Result<bool> {
        Ok(offset.holds(kernel, result, rim)? && same_vertex(offset.vertex, vertex, result)?)
    };
    let (retained, displaced) = match (
        is_retained(*first_rim, *first_vertex)?,
        is_displaced(*first_rim, *first_vertex)?,
        is_retained(*last_rim, *last_vertex)?,
        is_displaced(*last_rim, *last_vertex)?,
    ) {
        (true, false, false, true) => ((*first_rim, *first_vertex), (*last_rim, *last_vertex)),
        (false, true, true, false) => ((*last_rim, *last_vertex), (*first_rim, *first_vertex)),
        _ => return Ok(()),
    };
    let source_edge_ref = EntityRef::Edge(source_edge);
    notify(
        source_edge_ref,
        EntityRef::Edge(retained.0),
        ConstructionHistory::Modified,
    )?;
    let generated = ConstructionHistory::Generated(GenerationRole::Offset);
    notify(source_edge_ref, EntityRef::Edge(displaced.0), generated)?;
    if offset_edge != displaced.0 {
        notify(source_edge_ref, EntityRef::Edge(offset_edge), generated)?;
    }
    let source_vertex = EntityRef::Vertex(source.vertex);
    notify(
        source_vertex,
        EntityRef::Vertex(retained.1),
        ConstructionHistory::Modified,
    )?;
    notify(source_vertex, EntityRef::Vertex(displaced.1), generated)?;
    if offset.vertex != displaced.1 {
        notify(source_vertex, EntityRef::Vertex(offset.vertex), generated)?;
    }
    let mut rib = None;
    for candidate in ribs {
        let Some([a, b]) = endpoints(result, candidate)? else {
            continue;
        };
        let joins_the_rims = [a, b].contains(&retained.1) && [a, b].contains(&displaced.1);
        if joins_the_rims && rib.replace(candidate).is_some() {
            return Ok(());
        }
    }
    if let Some(rib) = rib {
        notify(
            source_vertex,
            EntityRef::Edge(rib),
            ConstructionHistory::Generated(GenerationRole::Side),
        )?;
    }
    Ok(())
}

/// The one vertex of a closed edge.
fn closed_vertex(body: &Brep, edge: EdgeId) -> Result<Option<VertexId>> {
    Ok(match edge::vertices(body, edge, None)?[..] {
        [Some(only)] => Some(only),
        [Some(first), Some(last)] if first == last => Some(first),
        _ => None,
    })
}
