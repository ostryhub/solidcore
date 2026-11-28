//! Native parameter intervals that prove exact side patches of a loft.

use std::collections::BTreeMap;

use crate::error::Result;
use crate::geom::object::GenerationRole;
use crate::nurbs::b_spline_curve::p1::BSplineCurve;
use crate::nurbs::b_spline_surface::p1::{BSplineSurface, SurfParamType};
use crate::topology::{brep::p8::FaceInRegion, Brep, EdgeId, FaceId};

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
    section_breaks: Vec<f64>,
    section_curves: Vec<&'a [usize]>,
    ruled: bool,
}

impl<'a> SkinPatchProjection<'a> {
    // In this bounded case each input curve contributes one linear knot span.
    // Identical breaks cannot be shifted or interleaved by section compatibility.
    // Check the generated surface kept those breaks before using its patch domains.
    pub(super) fn from_linear_sections(
        surface: &BSplineSurface,
        curves: &[BSplineCurve],
        section_curves: Vec<&'a [usize]>,
    ) -> Option<Self> {
        if curves.len() != section_curves.len() || surface.degree(SurfParamType::V) != 1 {
            return None;
        }
        let (section_breaks, _) = surface.knots(SurfParamType::V, None).ok()?;
        let stays_aligned = curves.iter().zip(&section_curves).all(|(curve, sources)| {
            let Ok(1) = curve.degree() else {
                return false;
            };
            let Ok((knots, _)) = curve.knots(None) else {
                return false;
            };
            knots.len() == sources.len() + 1 && knots == section_breaks
        });
        if !stays_aligned {
            return None;
        }
        let (stations, _) = surface.knots(SurfParamType::U, None).ok()?;
        let ruled = surface.degree(SurfParamType::U) == 1;
        if ruled && stations.len() != section_curves.len() {
            return None;
        }
        Some(Self {
            stations,
            section_breaks,
            section_curves,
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
        let Some(side) = span_index(&self.section_breaks, transverse) else {
            return Ok(None);
        };
        let lengthwise = [bounds.min().x, bounds.max().x];
        let contributing_sections = if self.ruled {
            let Some(first) = span_index(&self.stations, lengthwise) else {
                return Ok(None);
            };
            self.section_curves.get(first..first + 2)
        } else if self.stations.first() == lengthwise.first()
            && self.stations.last() == lengthwise.last()
        {
            Some(self.section_curves.as_slice())
        } else {
            None
        };
        let Some(contributing_sections) = contributing_sections else {
            return Ok(None);
        };
        let Some(curves) = contributing_sections
            .iter()
            .map(|section| section.get(side).copied())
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

fn span_index(knots: &[f64], span: [f64; 2]) -> Option<usize> {
    let index = knots
        .binary_search_by(|knot| knot.total_cmp(&span[0]))
        .ok()?;
    (knots.get(index + 1).copied()? == span[1]).then_some(index)
}
