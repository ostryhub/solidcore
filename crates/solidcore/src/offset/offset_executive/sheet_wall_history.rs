//! Provenance of a wall built between a lamina edge and its actual offset edge use.

use crate::curve::curve::CurveKind;
use crate::error::{EntityRef, Result};
use crate::geom::a_object::notify_constructed;
use crate::geom::object::{ConstructionHistory, GenerationRole, ObjectRef};
use crate::topology::brep::p8::FaceInRegion;
use crate::topology::edge::NotifyEnv;
use crate::topology::{edge, vertex, Brep, EdgeId, VertexId};

pub(super) fn record(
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
