//! Native parameter intervals that prove exact side patches of a loft.

use std::collections::BTreeMap;

use crate::curve::composite_curve::CompositeCurve;
use crate::curve::curve::CurveKind;
use crate::error::Result;
use crate::geom::object::GenerationRole;
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, SurfParamType};
use crate::nurbs::crv_tool::p2::EntryKnots;
use crate::topology::{Brep, EdgeId, FaceId, brep::p8::FaceInRegion};

/// Receipt from the generated face domain to the actual ordered input curves.
pub struct SkinPatchSource {
    /// The constructed side face to which the witness belongs.
    pub face: FaceId,
    /// Flat positions in the primitive's ordered input profile curves.
    pub curves: Vec<usize>,
    /// Actual natural edges at the two bounding sections of the patch.
    pub rims: [Option<SkinRimSource>; 2],
}

/// A generated section boundary of a witnessed side patch.
pub struct SkinRimSource {
    /// The actual trimmed side edge later stitched onto the planar cap.
    pub edge: EdgeId,
    /// The edge actually constructed from the side's extracted cap curve.
    pub cap_edge: Option<EdgeId>,
    /// Position of its source profile curve in the primitive's input list.
    pub curve: usize,
    /// The section role supplied by that input.
    pub role: GenerationRole,
}

/// Records the constructed patches in the result B-rep before stitching.
pub type SkinHistorySink<'a> = dyn FnMut(&mut Brep, &[SkinPatchSource]) -> Result<()> + 'a;

#[derive(Default)]
pub(crate) struct SkinHistory {
    pub(crate) source_curves: BTreeMap<EdgeId, Option<usize>>,
    pub(crate) patches: Vec<SkinPatchSource>,
}

impl SkinHistory {
    pub(crate) fn pair_cap_rims(
        &mut self,
        terminal: usize,
        sides: Vec<FaceId>,
        owners: Vec<Option<EdgeId>>,
    ) {
        use std::collections::BTreeSet;

        let mut seen = BTreeSet::new();
        let mut ambiguous = BTreeSet::new();
        for &owner in owners.iter().flatten() {
            if !seen.insert(owner) {
                ambiguous.insert(owner);
            }
        }
        let by_side: BTreeMap<_, _> = sides
            .into_iter()
            .zip(owners)
            .filter_map(|(face, edge)| {
                edge.filter(|edge| !ambiguous.contains(edge))
                    .map(|edge| (face, edge))
            })
            .collect();
        for patch in &mut self.patches {
            if let Some(rim) = patch.rims.get_mut(terminal).and_then(Option::as_mut) {
                if rim.role != GenerationRole::CrossSection {
                    rim.cap_edge = by_side.get(&patch.face).copied();
                }
            }
        }
    }
}

pub(super) struct SkinPatchProjection<'a> {
    stations: Vec<f64>,
    sections: Vec<SectionPartition<'a>>,
    ruled: bool,
}

struct SectionPartition<'a> {
    breaks: Vec<f64>,
    curves: &'a [usize],
}

/// The join keeps a distinct native knot at every boundary between component spans.
pub(super) fn has_single_span_segments(composite: &CompositeCurve, owners: usize) -> bool {
    let segments = composite.segments();
    segments.len() == owners
        && (owners == 1
            || segments.iter().all(|segment| {
                let knots = match segment.curve.kind() {
                    CurveKind::Line(line) => {
                        line.base_with_nurb().and_then(|curve| curve.knots(None))
                    }
                    CurveKind::BSpline(curve) => curve.knots(None),
                    _ => return false,
                };
                knots.is_ok_and(|(positions, _)| positions.len() == 2)
            }))
}

impl<'a> SkinPatchProjection<'a> {
    // Each witnessed input contributes one native span. Use the original
    // knot arrays actually edited by compatibility before it inserts extra knots.
    pub(super) fn from_sections(
        surface: &BSplineSurface,
        section_curves: Vec<&'a [usize]>,
        compatibility: &[EntryKnots],
    ) -> Option<Self> {
        if compatibility.len() != section_curves.len() {
            return None;
        }
        let (surface_knots, _) = surface.knots(SurfParamType::V, None).ok()?;
        let whole = [*surface_knots.first()?, *surface_knots.last()?];
        let sections = section_curves
            .into_iter()
            .zip(compatibility)
            .map(|(sources, entry)| {
                if sources.len() == 1 {
                    return Some(SectionPartition {
                        breaks: whole.to_vec(),
                        curves: sources,
                    });
                }
                let mut breaks = entry.knots.clone();
                breaks.dedup();
                let preserves_spans = breaks.len() == sources.len() + 1;
                let spans_are_in_surface = breaks.iter().all(|knot| {
                    surface_knots
                        .binary_search_by(|current| current.total_cmp(knot))
                        .is_ok()
                });
                (preserves_spans && spans_are_in_surface).then_some(SectionPartition {
                    breaks,
                    curves: sources,
                })
            })
            .collect::<Option<Vec<_>>>()?;
        let (stations, _) = surface.knots(SurfParamType::U, None).ok()?;
        let ruled = surface.degree(SurfParamType::U) == 1;
        if ruled && stations.len() != sections.len() {
            return None;
        }
        Some(Self {
            stations,
            sections,
            ruled,
        })
    }

    pub(super) fn patch(
        &self,
        model: &Brep,
        trim: FaceInRegion,
    ) -> Result<Option<SkinPatchSource>> {
        let face = trim.face;
        let Some(surface) = crate::topology::face::p2::surface(model, face)? else {
            return Ok(None);
        };
        let bounds = surface.natural_uv_domain_if_built();
        let transverse = [bounds.min().y, bounds.max().y];
        let lengthwise = [bounds.min().x, bounds.max().x];
        let contributing_sections = if self.ruled {
            let Some(range) = station_range(&self.stations, lengthwise) else {
                return Ok(None);
            };
            self.sections.get(range)
        } else if self.stations.first() == lengthwise.first()
            && self.stations.last() == lengthwise.last()
        {
            Some(self.sections.as_slice())
        } else {
            None
        };
        let Some(contributing_sections) = contributing_sections else {
            return Ok(None);
        };
        let Some(curves) = contributing_sections
            .iter()
            .map(|section| {
                let span = section.breaks.windows(2).position(|ends| {
                    ends[0] <= transverse[0]
                        && transverse[1] <= ends[1]
                        && transverse[0] < transverse[1]
                })?;
                section.curves.get(span).copied()
            })
            .collect::<Option<Vec<_>>>()
        else {
            return Ok(None);
        };
        let [first, _, last, _] = trim.natural_edges;
        let rim = |native, source, role| -> Option<SkinRimSource> {
            Some(SkinRimSource {
                edge: native?,
                cap_edge: None,
                curve: source?,
                role,
            })
        };
        let first_role = if self.stations.first() == lengthwise.first() {
            GenerationRole::FirstCap
        } else {
            GenerationRole::CrossSection
        };
        let last_role = if self.stations.last() == lengthwise.last() {
            GenerationRole::LastCap
        } else {
            GenerationRole::CrossSection
        };
        let rims = [
            rim(first, curves.first().copied(), first_role),
            rim(last, curves.last().copied(), last_role),
        ];
        Ok(Some(SkinPatchSource { face, curves, rims }))
    }
}

/// The sections a ruled wall spans: both of its ends are stations. A wall that stays one
/// face across interior stations (collinear sections) spans each of those sections too.
fn station_range(knots: &[f64], span: [f64; 2]) -> Option<std::ops::Range<usize>> {
    let first = knots.binary_search_by(|knot| knot.total_cmp(&span[0])).ok()?;
    let last = knots.binary_search_by(|knot| knot.total_cmp(&span[1])).ok()?;
    (first < last).then_some(first..last + 1)
}
