//! Bounded evidence for an open straight profile translated along one path edge.

use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::object::GenerationRole;
use solidcore::geom::vector3d::Point3;
use solidcore::topology::{edge, face, vertex, Brep, EdgeId, FaceId, VertexId};
use solidcore::{EntityRef, Result};

use super::SweepHistorySources;
use crate::provenance::record_generated_contribution;

#[derive(Clone, Copy)]
struct Endpoint {
    point: Point3,
    tolerance: f64,
}

pub(super) fn record(
    result: &mut Brep,
    sides: &[FaceId],
    placements: [Axis2Placement; 3],
    sources: &SweepHistorySources<'_>,
) -> Result<()> {
    let ([face], [profile], (rail_owner, [Some(rail)])) =
        (sides, sources.profile_edges, sources.rail)
    else {
        return Ok(());
    };
    if result.faces().get(*face).is_none() {
        return Ok(());
    }
    let [Some(source_first), Some(source_last)] = profile.vertices else {
        return Ok(());
    };
    let profile_owner = sources.profile.0;
    let original = profile_owner.lock();
    let source = [source_first, source_last];
    let [first, last] = source.map(|vertex| point(&original, vertex));
    let points = [first?, last?];

    // The actual constructed wall must retain both full terminal sections. Restrict
    // endpoint pairing to the four current boundaries of this specific swept face.
    let boundaries = face::p4::edges(result, *face, None, false, None)?;
    if boundaries.len() != 4 {
        return Ok(());
    }
    let terminals = [
        (placements[0], GenerationRole::FirstCap),
        (placements[2], GenerationRole::LastCap),
    ];
    let mut matched = Vec::new();
    for (placement, role) in terminals {
        let endpoints = points.map(|source| Endpoint {
            point: placement.transform_point(source.point),
            tolerance: source.tolerance,
        });
        let Some((rim, ends)) = unique_rim(result, &boundaries, endpoints)? else {
            return Ok(());
        };
        matched.push((rim, ends, role));
    }
    let [(first, first_vertices, _), (last, last_vertices, _)] = matched.as_slice() else {
        return Ok(());
    };
    if first == last {
        return Ok(());
    }
    let rail_guard = (!core::ptr::eq(profile_owner, rail_owner)).then(|| rail_owner.lock());
    let rail_owner = rail_guard.as_deref().unwrap_or(&original);
    for ((from, first_vertex), last_vertex) in
        source.into_iter().zip(*first_vertices).zip(*last_vertices)
    {
        let mut candidate = None;
        for &boundary in &boundaries {
            if boundary == *first || boundary == *last {
                continue;
            }
            let ends = edge::vertices(result, boundary, None)?;
            let carries_corner = ends == [Some(first_vertex), Some(last_vertex)]
                || ends == [Some(last_vertex), Some(first_vertex)];
            if carries_corner && candidate.replace(boundary).is_some() {
                candidate = None;
                break;
            }
        }
        if let Some(boundary) = candidate {
            let target = EntityRef::Edge(boundary);
            record_generated_contribution(
                result,
                &original,
                EntityRef::Vertex(from),
                target,
                GenerationRole::Side,
            )?;
            record_generated_contribution(
                result,
                rail_owner,
                EntityRef::Edge(*rail),
                target,
                GenerationRole::Side,
            )?;
        }
    }
    for (rim, ends, role) in matched {
        let target = EntityRef::Edge(rim);
        record_generated_contribution(
            result,
            &original,
            EntityRef::Edge(profile.edge),
            target,
            role,
        )?;
        record_generated_contribution(result, rail_owner, EntityRef::Edge(*rail), target, role)?;
        for (from, to) in source.into_iter().zip(ends) {
            let target = EntityRef::Vertex(to);
            record_generated_contribution(
                result,
                &original,
                EntityRef::Vertex(from),
                target,
                role,
            )?;
            record_generated_contribution(
                result,
                rail_owner,
                EntityRef::Edge(*rail),
                target,
                role,
            )?;
        }
    }
    Ok(())
}

fn point(body: &Brep, occurrence: VertexId) -> Result<Endpoint> {
    Ok(Endpoint {
        point: vertex::point(body, occurrence)?,
        tolerance: vertex::tolerance(body, occurrence)?,
    })
}

fn unique_rim(
    result: &Brep,
    edges: &[EdgeId],
    [first, last]: [Endpoint; 2],
) -> Result<Option<(EdgeId, [VertexId; 2])>> {
    let coincides = |source: Endpoint, target: Endpoint| {
        source.point.distance(target.point) <= source.tolerance + target.tolerance
    };
    let mut matched = None;
    for &edge in edges {
        let [Some(left), Some(right)] = edge::vertices(result, edge, None)?[..] else {
            continue;
        };
        if left == right {
            continue;
        }
        let (left_point, right_point) = (point(result, left)?, point(result, right)?);
        let aligned = [
            coincides(first, left_point),
            coincides(first, right_point),
            coincides(last, left_point),
            coincides(last, right_point),
        ];
        let direction = match aligned {
            [true, false, false, true] => [left, right],
            [false, true, true, false] => [right, left],
            _ => continue,
        };
        if matched.replace((edge, direction)).is_some() {
            return Ok(None);
        }
    }
    Ok(matched)
}
