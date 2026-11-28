//! Source paths for loft sections built by the native planar ring operation.

use solidcore::curve::curve::{Curve as KCurve, CurveKind};
use solidcore::topology::Brep;

use crate::Body;

#[derive(Clone, Copy)]
pub(super) struct LoftSectionEdge<'a> {
    pub(super) body: &'a Body,
    pub(super) edge: solidcore::EdgeId,
    pub(super) displaced: bool,
}

impl LoftSectionEdge<'_> {
    pub(super) fn contribute(
        self,
        result: &mut Brep,
        target: solidcore::EntityRef,
        role: solidcore::geom::object::GenerationRole,
    ) -> solidcore::Result<()> {
        use solidcore::{geom::object::GenerationRole, EntityRef};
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
        })
    }))
}
