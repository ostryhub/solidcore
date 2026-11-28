//! Same-use boundary receipts for the ordinary raw Union result.

use solidcore::curve::curve::CurveKind;
use solidcore::topology::{Brep, EdgeId, brep::p1, edge, vertex};
use solidcore::{EntityRef, Result};

use super::surface_edit_topology::{
    continue_occurrence, face_origin, unique_origin, unique_owners,
};
use super::{Entity, HistoryRelation, HistoryTag};
use crate::provenance::read;

type Origin = (u64, usize);

pub(crate) fn record_retained_union_edges(
    kernel: &solidcore::Kernel,
    source: &Brep,
    result: &mut Brep,
) -> Result<()> {
    let originals = unique_owners(p1::edges(source, None)?.into_iter().filter_map(|edge| {
        unique_origin(source, EntityRef::Edge(edge), Entity::Edge, None)
            .map(|origin| (origin, edge))
    }));
    let mut claims = Vec::new();
    for current in p1::edges(result, None)? {
        kernel.check_cancelled("union_edge_history")?;
        let Some(origin) = carried_edge_origin(result, current) else {
            continue;
        };
        let Some(&Some(previous)) = originals.get(&origin) else {
            continue;
        };
        let Some(source_supports) = planar_support_pair(source, previous, false)? else {
            continue;
        };
        let Some(current_supports) = planar_support_pair(result, current, true)? else {
            continue;
        };
        if source_supports == current_supports
            && same_bounded_line(source, previous, result, current)?
        {
            claims.push((previous, current));
        }
    }
    for (previous, current) in unique_owners(claims) {
        if let Some(current) = current {
            continue_occurrence(
                source,
                EntityRef::Edge(previous),
                result,
                EntityRef::Edge(current),
            )?;
        }
    }
    Ok(())
}

fn carried_edge_origin(body: &Brep, edge: EdgeId) -> Option<Origin> {
    let tag = read::<HistoryTag>(body, EntityRef::Edge(edge))?;
    if tag.incomplete || tag.ambiguous {
        return None;
    }
    let [link] = tag.links.as_slice() else {
        return None;
    };
    (link.kind == Entity::Edge && link.relation == HistoryRelation::Ancestry)
        .then_some((link.body_identity, link.index))
}

fn planar_support_pair(body: &Brep, boundary: EdgeId, edited: bool) -> Result<Option<[Origin; 2]>> {
    let faces = edge::faces(body, boundary, None)?;
    let [left, right] = faces.as_slice() else {
        return Ok(None);
    };
    let [Some(left), Some(right)] = [*left, *right].map(|face| face_origin(body, face, edited))
    else {
        return Ok(None);
    };
    if left == right {
        return Ok(None);
    }
    Ok(Some([left.min(right), left.max(right)]))
}

fn same_bounded_line(
    source: &Brep,
    previous: EdgeId,
    result: &Brep,
    current: EdgeId,
) -> Result<bool> {
    if ![
        edge::curve(source, previous)?,
        edge::curve(result, current)?,
    ]
    .into_iter()
    .all(|curve| curve.is_some_and(|curve| matches!(curve.kind(), CurveKind::Line(_))))
    {
        return Ok(false);
    }
    let original = edge::vertices(source, previous, None)?;
    let output = edge::vertices(result, current, None)?;
    let ([Some(a), Some(b)], [Some(c), Some(d)]) = (original.as_slice(), output.as_slice()) else {
        return Ok(false);
    };
    let [a, b] = [vertex::point(source, *a)?, vertex::point(source, *b)?];
    let [c, d] = [vertex::point(result, *c)?, vertex::point(result, *d)?];
    let tolerance = source.tolerance().max(result.tolerance());
    Ok((a.distance(c) <= tolerance && b.distance(d) <= tolerance)
        || (a.distance(d) <= tolerance && b.distance(c) <= tolerance))
}
