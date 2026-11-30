//! Source paths for loft sections built by the native planar ring operation.

use solidcore::curve::curve::{Curve as KCurve, CurveKind};
use solidcore::topology::Brep;

use crate::Body;

#[derive(Clone, Copy)]
pub(super) struct LoftSectionEdge<'a> {
    pub(super) body: &'a Body,
    pub(super) edge: solidcore::EdgeId,
    pub(super) displaced: bool,
    /// The profile vertex whose rounded corner this arc span sweeps, when sourced from a vertex.
    pub(super) corner: Option<solidcore::VertexId>,
}

impl LoftSectionEdge<'_> {
    /// The source occurrence that carries this span's history.
    pub(super) fn occurrence(self) -> solidcore::EntityRef {
        use solidcore::EntityRef;
        self.corner.map_or(EntityRef::Edge(self.edge), EntityRef::Vertex)
    }

    pub(super) fn contribute(
        self,
        result: &mut Brep,
        target: solidcore::EntityRef,
        role: solidcore::geom::object::GenerationRole,
    ) -> solidcore::Result<()> {
        use solidcore::{EntityRef, geom::object::GenerationRole};
        if self.corner.is_some() {
            return crate::provenance::record_generated_path(
                result,
                &self.body.lock(),
                self.occurrence(),
                target,
                [GenerationRole::Corner],
            );
        }
        let stages = [self.displaced.then_some(GenerationRole::Offset), Some(role)];
        crate::provenance::record_generated_path(
            result,
            &self.body.lock(),
            EntityRef::Edge(self.edge),
            target,
            stages.into_iter().flatten(),
        )
    }
}

pub(super) fn circular_loft_sources<'a>(
    profile: &KCurve,
    ring: &[KCurve],
    source: Option<(&'a Body, solidcore::EdgeId)>,
) -> Option<[Option<LoftSectionEdge<'a>>; 2]> {
    let (body, edge) = source?;
    let [outer, inner] = ring else {
        return None;
    };
    let CurveKind::Ellipse(original) = profile.kind() else {
        return None;
    };
    let original_parameters = original.canonical();
    if !original.is_circle() || original_parameters.domain.length() != 360.0 {
        return None;
    }
    // This ring is the native difference of one circle and its offset, with
    // exactly two boundary loops. Identify its copied analytic circle before
    // assigning the remaining constructed boundary to the offset stage.
    let preserved = |curve: &KCurve| {
        let CurveKind::Ellipse(circle) = curve.kind() else {
            return false;
        };
        let current = circle.canonical();
        circle.is_circle()
            && current.domain.length() == 360.0
            && current.radius_x == original_parameters.radius_x
            && current.position.origin() == original_parameters.position.origin()
    };
    let copied = [preserved(outer), preserved(inner)];
    if copied[0] == copied[1] {
        return None;
    }
    Some(copied.map(|preserved| {
        Some(LoftSectionEdge {
            body,
            edge,
            displaced: !preserved,
            corner: None,
        })
    }))
}

/// Identifies the two actual line boundaries of each straight native offset.
pub(super) fn planar_loft_sources<'a>(
    kernel: &solidcore::Kernel,
    profile: &[KCurve],
    ring: &[KCurve],
    source: &[Option<(&'a Body, solidcore::EdgeId)>],
    offset: f64,
) -> solidcore::Result<Option<Vec<Option<LoftSectionEdge<'a>>>>> {
    const TOLERANCE: f64 = 1e-7;
    if profile.len() < 3
        || !(ring.len() == 2 * profile.len() || (offset > 0.0 && ring.len() == 3 * profile.len()))
        || source.len() != profile.len()
        || offset.abs() <= 4.0 * TOLERANCE
        || !profile
            .iter()
            .all(|curve| matches!(curve.kind(), CurveKind::Line(_)))
    {
        return Ok(None);
    }
    let original = profile
        .iter()
        .map(|curve| curve.ends(kernel))
        .collect::<solidcore::Result<Vec<_>>>()?;
    if !original.iter().enumerate().all(|(index, edge)| {
        edge.end
            .distance(original[(index + 1) % original.len()].start)
            <= TOLERANCE
    }) {
        return Ok(None);
    }
    let first = original[0].end - original[0].start;
    let second = original[1].end - original[1].start;
    let normal = first.cross(second);
    let length = normal.length();
    if length <= TOLERANCE {
        return Ok(None);
    }
    let normal = normal / length;
    for edge in &original {
        kernel.check_cancelled("loft_planar_offset_history")?;
        let delta = edge.end - edge.start;
        let length = delta.length();
        if length <= TOLERANCE {
            return Ok(None);
        }
        let outward = (delta / length).cross(normal);
        if original.iter().any(|candidate| {
            let relative = candidate.start - edge.start;
            relative.dot(normal).abs() > TOLERANCE || relative.dot(outward) > TOLERANCE
        }) {
            return Ok(None);
        }
    }
    let mut sources = Vec::with_capacity(ring.len());
    let mut found = vec![[false; 2]; profile.len()];
    let mut found_corner = vec![false; profile.len()];
    for curve in ring {
        kernel.check_cancelled("loft_planar_offset_history")?;
        if !is_straight_loft_boundary(kernel, curve, TOLERANCE)? {
            // Only an outward rounded ring has arcs, one swept by each profile vertex.
            if ring.len() != 3 * profile.len() {
                return Ok(None);
            }
            let Some((index, vertex, body)) =
                rounded_corner_source(kernel, curve, &original, normal, offset, source, TOLERANCE)?
            else {
                return Ok(None);
            };
            if std::mem::replace(&mut found_corner[index], true) {
                return Ok(None);
            }
            let Some((_, edge)) = source[index] else {
                return Ok(None);
            };
            sources.push(Some(LoftSectionEdge {
                body,
                edge,
                displaced: true,
                corner: Some(vertex),
            }));
            continue;
        }
        let boundary = curve.ends(kernel)?;
        let mut claim = None;
        for (index, edge) in original.iter().enumerate() {
            let delta = edge.end - edge.start;
            let length = delta.length();
            let direction = delta / length;
            let expected_offset = direction.cross(normal) * offset;
            let a = boundary.start - edge.start;
            let b = boundary.end - edge.start;
            let a_along = a.dot(direction);
            let b_along = b.dot(direction);
            let a_across = a - direction * a_along;
            let b_across = b - direction * b_along;
            let copied = (boundary.start.distance(edge.start) <= TOLERANCE
                && boundary.end.distance(edge.end) <= TOLERANCE)
                || (boundary.start.distance(edge.end) <= TOLERANCE
                    && boundary.end.distance(edge.start) <= TOLERANCE);
            let overlap = length.min(a_along.max(b_along)) - 0.0f64.max(a_along.min(b_along));
            let displaced = (a_across - expected_offset).length() <= TOLERANCE
                && (b_across - expected_offset).length() <= TOLERANCE
                && overlap > TOLERANCE;
            if copied || displaced {
                if claim.replace((index, displaced)).is_some() {
                    return Ok(None);
                }
            }
        }
        let Some((index, displaced)) = claim else {
            return Ok(None);
        };
        let seen = &mut found[index][usize::from(displaced)];
        if std::mem::replace(seen, true) {
            return Ok(None);
        }
        let Some((body, edge)) = source[index] else {
            return Ok(None);
        };
        sources.push(Some(LoftSectionEdge {
            body,
            edge,
            displaced,
            corner: None,
        }));
    }
    let corners_are_complete = found_corner.iter().all(|corner| *corner) || ring.len() == 2 * profile.len();
    if corners_are_complete && found.iter().all(|kinds| *kinds == [true; 2]) {
        Ok(Some(sources))
    } else {
        Ok(None)
    }
}

// The offset fitter emits a B-spline even for a straight source. Positive
// weights and the ordered collinear control polygon certify the entire span.
fn is_straight_loft_boundary(
    kernel: &solidcore::Kernel,
    curve: &KCurve,
    tolerance: f64,
) -> solidcore::Result<bool> {
    let spline = match curve.kind() {
        CurveKind::Line(_) => return Ok(true),
        CurveKind::BSpline(spline) => spline,
        _ => return Ok(false),
    };
    let bounds = curve.ends(kernel)?;
    let delta = bounds.end - bounds.start;
    let length = delta.length();
    if length <= tolerance {
        return Ok(false);
    }
    let direction = delta / length;
    let (points, weights) = spline.control_polygon()?;
    if points.len() < 2
        || !weights
            .iter()
            .all(|weight| weight.is_finite() && *weight > 0.0)
    {
        return Ok(false);
    }
    let mut prior = -tolerance;
    Ok(points.into_iter().all(|point| {
        let delta = point - bounds.start;
        let position = delta.dot(direction);
        let is_bounded = position >= prior - tolerance && position <= length + tolerance;
        let is_collinear = (delta - direction * position).length() <= tolerance;
        prior = position;
        is_bounded && is_collinear
    }))
}

/// Matches one arc of an outward rounded ring to the profile vertex it is swept around: the arc
/// joins the two displaced ends at that vertex and stays a radius `offset` from it.
fn rounded_corner_source<'a>(
    kernel: &solidcore::Kernel,
    curve: &KCurve,
    original: &[solidcore::nurbs::b_spline_curve::Ends],
    normal: solidcore::geom::vector3d::Vec3,
    offset: f64,
    source: &[Option<(&'a Body, solidcore::EdgeId)>],
    tolerance: f64,
) -> solidcore::Result<Option<(usize, solidcore::VertexId, &'a Body)>> {
    use solidcore::topology::{edge, vertex};
    let bounds = curve.ends(kernel)?;
    let interval = curve.natural_interval();
    let samples = (1..8)
        .map(|step| curve.evaluate_point(kernel, interval.min() + interval.length() * f64::from(step) / 8.0))
        .collect::<solidcore::Result<Vec<_>>>()?;
    let outward = |edge: &solidcore::nurbs::b_spline_curve::Ends| {
        let delta = edge.end - edge.start;
        delta.cross(normal) / delta.length() * offset
    };
    for index in 0..original.len() {
        let next = (index + 1) % original.len();
        let center = original[index].end;
        let first = center + outward(&original[index]);
        let last = center + outward(&original[next]);
        let spans_corner = (bounds.start.distance(first) <= tolerance && bounds.end.distance(last) <= tolerance)
            || (bounds.start.distance(last) <= tolerance && bounds.end.distance(first) <= tolerance);
        let stays_on_arc = samples.iter().all(|point| {
            (point.distance(center) - offset).abs() <= tolerance && (*point - center).dot(normal).abs() <= tolerance
        });
        if !spans_corner || !stays_on_arc {
            continue;
        }
        let (Some((body, edge_a)), Some((other, edge_b))) = (source[index], source[next]) else {
            return Ok(None);
        };
        if !std::ptr::eq(body, other) {
            return Ok(None);
        }
        let brep = body.lock();
        let ends_of = |edge_id| -> solidcore::Result<Vec<solidcore::VertexId>> {
            Ok(edge::vertices(&brep, edge_id, None)?.into_iter().flatten().collect())
        };
        let (first_ends, last_ends) = (ends_of(edge_a)?, ends_of(edge_b)?);
        let mut shared = Vec::new();
        for candidate in first_ends {
            if last_ends.contains(&candidate) && vertex::point(&brep, candidate)?.distance(center) <= tolerance {
                shared.push(candidate);
            }
        }
        return Ok(match shared.as_slice() {
            [only] => Some((index, *only, body)),
            _ => None,
        });
    }
    Ok(None)
}
