//! Seeded modelling commands and cache-only inspection for a caller that owns validation policy.

use solidcore::geom::extent3d::Extent3d;
use solidcore::mass::integrator::properties::{brep_volume_default, no_unsure_region};
use solidcore::nurbs::b_spline_curve::BoundingBoxRequest;
use solidcore::primitive::api_primitives::{self, PrimitiveFaceRoles};
use solidcore::query::api_queries::brep_bounding_box;
use solidcore::query::{edge, face};
use solidcore::topology::brep::{mirror::transform_matrix, p1, p5};
use solidcore::topology::vertex;
use solidcore::{Brep, Vec3};

use crate::body::Body;
use crate::session::{
    copy_operand, read_body, require_finished, run, run_on, seed_command, with_cached_body, Answer,
};
use crate::{Error, Order, Result};

type Bounds = ([f64; 3], [f64; 3]);

impl Answer for (Brep, PrimitiveFaceRoles) {}

impl Body {
    /// Makes a seeded axis-aligned box from validated dimensions.
    pub fn seeded_box(origin: [f64; 3], size: [f64; 3]) -> Result<Self> {
        Self::seeded_box_with_face_roles(origin, size).map(|(body, _)| body)
    }

    /// The seeded box and its semantic construction faces.
    pub fn seeded_box_with_face_roles(
        origin: [f64; 3],
        size: [f64; 3],
    ) -> Result<(Self, PrimitiveFaceRoles)> {
        run("create_box", |kernel| {
            seed_command(kernel);
            api_primitives::create_box_with_face_roles(
                kernel,
                vec(origin),
                size[0],
                size[1],
                size[2],
            )
        })
        .map(|(body, roles)| (Self::new(body), roles))
    }

    /// Makes a seeded sphere from a validated center and radius.
    pub fn seeded_sphere(center: [f64; 3], radius: f64) -> Result<Self> {
        Self::seeded_sphere_with_face_roles(center, radius).map(|(body, _)| body)
    }

    /// The seeded sphere and its analytic surface face.
    pub fn seeded_sphere_with_face_roles(
        center: [f64; 3],
        radius: f64,
    ) -> Result<(Self, PrimitiveFaceRoles)> {
        run("create_sphere", |kernel| {
            seed_command(kernel);
            api_primitives::create_sphere_with_face_roles(kernel, vec(center), radius)
        })
        .map(|(body, roles)| (Self::new(body), roles))
    }

    /// Makes and rigidly places a cylinder within one seeded command.
    pub fn placed_cylinder(radius: f64, height: f64, placement: &[[f64; 4]; 4]) -> Result<Self> {
        Self::placed_cylinder_with_face_roles(radius, height, placement).map(|(body, _)| body)
    }

    /// The placed cylinder and its semantic side and cap faces.
    pub fn placed_cylinder_with_face_roles(
        radius: f64,
        height: f64,
        placement: &[[f64; 4]; 4],
    ) -> Result<(Self, PrimitiveFaceRoles)> {
        run("create_cylinder", |kernel| {
            seed_command(kernel);
            let (mut body, roles) = api_primitives::create_cylinder_with_face_roles(
                kernel,
                vec([0.0; 3]),
                radius,
                height,
            )?;
            transform_matrix(kernel, &mut body, placement, false)?;
            Ok((body, roles))
        })
        .map(|(body, roles)| (Self::new(body), roles))
    }

    /// Makes and rigidly places a cone. The optional first map reverses a cone whose
    /// requested base is its apex. Both maps run under the creation command's seed.
    pub fn placed_cone(
        base_radius: f64,
        top_radius: f64,
        height: f64,
        reverse: Option<&[[f64; 4]; 4]>,
        placement: &[[f64; 4]; 4],
    ) -> Result<Self> {
        Self::placed_cone_with_face_roles(base_radius, top_radius, height, reverse, placement, false)
            .map(|(body, _)| body)
    }

    /// The placed cone with cap roles in the caller's requested base-to-top direction.
    pub fn placed_cone_with_face_roles(
        base_radius: f64,
        top_radius: f64,
        height: f64,
        reverse: Option<&[[f64; 4]; 4]>,
        placement: &[[f64; 4]; 4],
        record_apex: bool,
    ) -> Result<(Self, PrimitiveFaceRoles)> {
        run("create_cone", |kernel| {
            seed_command(kernel);
            let (mut body, mut roles) = api_primitives::create_cone_with_face_roles(
                kernel,
                vec([0.0; 3]),
                base_radius,
                top_radius,
                height,
                record_apex,
            )?;
            if let Some(reverse) = reverse {
                transform_matrix(kernel, &mut body, reverse, false)?;
                if let PrimitiveFaceRoles::Conic {
                    base,
                    top,
                    base_apex,
                    top_apex,
                    ..
                } = &mut roles
                {
                    std::mem::swap(base, top);
                    std::mem::swap(base_apex, top_apex);
                }
            }
            transform_matrix(kernel, &mut body, placement, false)?;
            Ok((body, roles))
        })
        .map(|(body, roles)| (Self::new(body), roles))
    }

    /// Rigidly transforms a copy of this body using a validated placement matrix.
    pub fn transformed_rigid(&self, matrix: &[[f64; 4]; 4]) -> Result<Self> {
        let call = "transform_rigid";
        run_on(call, &[("brep", self)], |kernel| {
            if let Err(error) = require_finished(self, call) {
                return Ok(Err(error));
            }
            seed_command(kernel);
            let mut body = copy_operand(kernel, self)?;
            if !is_empty(&body) {
                transform_matrix(kernel, &mut body, matrix, false)?;
            }
            Ok(Ok(Self::new(body)))
        })?
    }

    /// Copies only the selected face and its trims into a sheet and rigidly moves it.
    /// The source geometry and topology are left intact.
    pub fn transformed_face(
        &self,
        source_face: solidcore::FaceId,
        matrix: &[[f64; 4]; 4],
    ) -> Result<Self> {
        let sheet = with_cached_body("transform_face", self, |kernel, source| {
            seed_command(kernel);
            let (mut sheet, _) = copy_profile_face(kernel, source, source_face)?;
            transform_matrix(kernel, &mut sheet, matrix, false)?;
            Ok(sheet)
        })?;
        Ok(Self::new(sheet))
    }

    /// Copies the exact trimmed limiting sheet with its chosen source face.
    pub fn trimmed_limit_sheet(&self, source_face: solidcore::FaceId) -> Result<Self> {
        use solidcore::geom::object::{ConstructionHistory, GenerationRole};
        let sheet = with_cached_body("trimmed_limit_sheet", self, |kernel, source| {
            seed_command(kernel);
            let (mut sheet, face) = copy_profile_face(kernel, source, source_face)?;
            if sheet.attribute_store().has_operation_history() {
                sheet.mark_operation_history(
                    solidcore::EntityRef::Face(face),
                    ConstructionHistory::Generated(GenerationRole::TerminatingLimit),
                )?;
            }
            Ok(sheet)
        })?;
        Ok(Self::new(sheet))
    }

    /// Separates bounded material components through the canonical record's part maps.
    pub fn separate_material_components(self, preserve_history: bool) -> Result<Vec<Self>> {
        let Some((record, source_order)) = self.inspection_record()? else {
            return Ok(Vec::new());
        };
        let regions = record.material_regions();
        if regions.len() == 1 {
            return Ok(vec![self]);
        }
        regions
            .into_iter()
            .map(|region| {
                let part = record.part(&[region]).map_err(|_| Error::Argument)?;
                part.brep.validate().map_err(|_| Error::Argument)?;
                let (body, order) = Self::from_record_seeded(&part.brep, true)?;
                if preserve_history {
                    self.copy_part_history(&source_order, &body, &order, &part)?;
                }
                Ok(body)
            })
            .collect()
    }

    /// Sweeps a trimmed face between two signed levels along a unit direction.
    /// When no direction is supplied, use the face's outward normal.
    pub fn extruded_face(
        &self,
        source_face: solidcore::FaceId,
        direction: Option<[f64; 3]>,
        start: f64,
        end: f64,
    ) -> Result<Self> {
        use solidcore::geom::axis2_placement::Axis2Placement;
        use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
        use solidcore::query::api_queries::face_normal_at_edge;
        use solidcore::sweep::api_brep::{create_linear_sweep_with_history, LinearSweepCurveSource, LinearSweepHistory};
        use solidcore::topology::face::{p2 as profile_face, p4};
        use solidcore::SolidError;

        let span = end - start;
        if !start.is_finite() || !span.is_finite() || span <= 0.0 {
            return Err(Error::Argument);
        }

        let result = with_cached_body("extrude_face", self, |kernel, source| {
            seed_command(kernel);
            let surface = profile_face::surface(source, source_face)?
                .ok_or_else(|| SolidError::null_pointer("extrude_face"))?;
            let planar = surface
                .is_planar(kernel, profile_face::tolerance(source, source_face)?)?
                .is_planar;
            if !planar {
                return sweep_curved_face(kernel, source, source_face, direction, start, end);
            }
            let axis = match direction {
                Some(direction) => vec(direction).unitize()?,
                None => {
                    let edge = *p4::edges(source, source_face, None, false, None)?
                        .first()
                        .ok_or_else(|| SolidError::null_pointer("extrude_face"))?;
                    let faceuse =
                        crate::measure::outer_faceuse(source, source_face)?.map_err(|_| {
                            SolidError::invalid_input("extrude_face", "face has no outward side")
                        })?;
                    face_normal_at_edge(kernel, source, edge, source_face, faceuse)?
                        .normal
                        .value
                        .unitize()?
                }
            };
            let records_history = source.attribute_store().has_operation_history();
            let mut edge_owners = Vec::new();
            let mut curves = profile_face::create_curves_from_face_with_owners(
                kernel,
                source,
                source_face,
                OrientType::Same,
                true,
                false,
                records_history.then_some(&mut edge_owners),
            )?
            .curves_3d
            .ok_or_else(|| SolidError::null_pointer("extrude_face"))?;
            if start != 0.0 {
                let placement = Axis2Placement::new(axis * start, Vec3::X, Vec3::Y);
                for curve in &mut curves {
                    curve.transform(kernel, &placement, None)?;
                }
            }
            let curves: Vec<_> = curves.iter().map(Some).collect();
            let history = records_history.then_some(LinearSweepHistory {
                source,
                face: Some(source_face),
                edges: edge_owners.into_iter().map(LinearSweepCurveSource::unoriented).collect(),
                rim_roles: [solidcore::geom::object::GenerationRole::FirstCap, solidcore::geom::object::GenerationRole::LastCap],
            });
            create_linear_sweep_with_history(kernel, &curves, axis, span, true, history)
        })?;
        Ok(Self::new(result))
    }

    /// Unifies the requested topology on a seeded copy. A face-only refinement
    /// keeps the copied vertices, and an edge-only refinement skips loop vertices.
    pub fn refined_topology(&self, unify_edges: bool, unify_faces: bool) -> Result<Self> {
        let call = "refine_topology";
        run_on(call, &[("brep", self)], |kernel| {
            if let Err(error) = require_finished(self, call) {
                return Ok(Err(error));
            }
            seed_command(kernel);
            let mut body = copy_operand(kernel, self)?;
            if is_empty(&body) {
                return Ok(Ok(Self::new(body)));
            }
            if unify_faces {
                let vertices = p1::vertices(&body, None)?;
                let keep = (!unify_edges).then_some(vertices.as_slice());
                p5::remove_topological_edges_and_vertices(kernel, &mut body, None, keep)?;
            } else if unify_edges {
                for vertex in p1::vertices(&body, None)? {
                    if vertex::is_loop_vertex(&body, vertex)? {
                        continue;
                    }
                    if vertex::is_topological_vertex(kernel, &mut body, vertex)? {
                        p5::delete_topological_vertex(kernel, &mut body, true, Some(vertex), None)?;
                    }
                }
            }
            body.refresh_cached_topology();
            Ok(Ok(Self::new(body)))
        })?
    }

    /// Revolves a copied trimmed profile in place through the native topology sweep.
    /// The selected face and its boundary edges remain the construction sources.
    pub fn revolved_face(
        &self,
        source_face: solidcore::FaceId,
        origin: [f64; 3],
        axis: [f64; 3],
        angle_degrees: f64,
        cap: bool,
    ) -> Result<Self> {
        use crate::body::{finish, Expect};
        use solidcore::geom::object::{ConstructionHistory, GenerationRole};
        use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
        use solidcore::sweep::api_brep::{
            create_full_rotational_sweep_with_history, non_manifold_rotational_sweep,
            LinearSweepCurveSource, LinearSweepHistory, SweepSelection,
        };
        use solidcore::topology::face::p2 as profile_face;

        if !angle_degrees.is_finite() || !(0.0 < angle_degrees && angle_degrees <= 360.0) {
            return Err(Error::Argument);
        }
        let is_full_turn = angle_degrees >= 359.99999;
        if !cap && !is_full_turn {
            return Err(Error::Argument);
        }
        let swept = with_cached_body("revolve_face", self, |kernel, source| {
            seed_command(kernel);
            if is_full_turn {
                let records_history = source.attribute_store().has_operation_history();
                let mut edge_owners = Vec::new();
                let curves = profile_face::create_curves_from_face_with_owners(
                    kernel,
                    source,
                    source_face,
                    OrientType::Same,
                    true,
                    false,
                    records_history.then_some(&mut edge_owners),
                )?
                .curves_3d
                .ok_or_else(|| solidcore::SolidError::null_pointer("revolve_face"))?;
                let history = records_history.then_some(LinearSweepHistory {
                    source,
                    face: Some(source_face),
                    edges: edge_owners.into_iter().map(LinearSweepCurveSource::unoriented).collect(),
                    rim_roles: [solidcore::geom::object::GenerationRole::FirstCap, solidcore::geom::object::GenerationRole::LastCap],
                });
                let curves: Vec<_> = curves.iter().map(Some).collect();
                let result = create_full_rotational_sweep_with_history(
                    kernel,
                    &curves,
                    vec(origin),
                    vec(axis).unitize()?,
                    history,
                )?;
                return finish(
                    kernel,
                    result,
                    if cap { Expect::SOLID } else { Expect::FACES },
                );
            }
            let (mut sheet, face) = copy_profile_face(kernel, source, source_face)?;
            if sheet.attribute_store().has_operation_history() {
                sheet.mark_operation_history(
                    solidcore::EntityRef::Face(face),
                    ConstructionHistory::Generated(GenerationRole::FirstCap),
                )?;
            }
            non_manifold_rotational_sweep(
                kernel,
                &mut sheet,
                None,
                vec(origin),
                vec(axis).unitize()?,
                angle_degrees,
                true,
                false,
                SweepSelection {
                    faces: Some(&[Some(face)]),
                    ..SweepSelection::default()
                },
            )?;
            finish(kernel, sheet, Expect::SOLID)
        })??;
        Ok(Self::new(swept))
    }

    /// Reads the volume with the kernel's default integration attributes.
    /// Successful empty bodies have zero volume; unsure material regions are refused.
    pub fn volume_without_attributes(&self, relative_accuracy: f64) -> Result<f64> {
        with_cached_body("volume_without_attributes", self, |kernel, body| {
            seed_command(kernel);
            if is_empty(body) {
                return Ok(0.0);
            }
            no_unsure_region(body)?;
            brep_volume_default(kernel, body, relative_accuracy)
        })
    }

    /// Reads the native tight box or no bounds for an empty body.
    pub fn tight_bounds(&self) -> Result<Option<Bounds>> {
        let bounds = read_body("tight_bounds", self, |kernel, body| {
            if is_empty(body) {
                return Ok(None);
            }
            brep_bounding_box(kernel, body, true).map(|bounds| Some(corners(&bounds)))
        })?;
        if bounds.is_some() {
            return Ok(bounds);
        }
        let Some(order) = self.inspection_order()? else {
            return Ok(None);
        };
        let edges = (0..order.edges.len()).collect::<Vec<_>>();
        let vertices = (0..order.vertices.len()).collect::<Vec<_>>();
        self.bounds_for_order(&order, &[], &edges, &vertices)
    }

    /// Reads the native bounds of selected faces, edges and vertices in this body's order.
    pub fn bounds_for_order(
        &self,
        order: &Order,
        faces: &[usize],
        edges: &[usize],
        vertices: &[usize],
    ) -> Result<Option<Bounds>> {
        with_cached_body("bounds_for_order", self, |kernel, body| {
            seed_command(kernel);
            let mut bounds = Extent3d::new();
            let mut has_geometry = false;
            for &index in faces {
                let Some(&id) = order.faces.get(index) else {
                    return Ok(Err(Error::Argument));
                };
                let extent = face::p1::calculate_bounding_box(kernel, &mut *body, id, true)?;
                add_extent(&mut bounds, &extent);
                has_geometry = true;
            }
            let request = BoundingBoxRequest {
                normal: true,
                pseudo: false,
                polar: false,
            };
            for &index in edges {
                let Some(&id) = order.edges.get(index) else {
                    return Ok(Err(Error::Argument));
                };
                let extent = edge::calculate_bounding_box(kernel, body, id, request, true)?;
                if let Some(extent) = extent.normal {
                    add_extent(&mut bounds, &extent);
                    has_geometry = true;
                }
            }
            for &index in vertices {
                let Some(&id) = order.vertices.get(index) else {
                    return Ok(Err(Error::Argument));
                };
                bounds.add_point(vertex::point(body, id)?);
                has_geometry = true;
            }
            Ok(Ok(has_geometry.then(|| corners(&bounds))))
        })?
    }
}

fn is_empty(body: &Brep) -> bool {
    body.faces().is_empty()
}

fn copy_profile_face(
    kernel: &mut solidcore::Kernel,
    source: &mut Brep,
    source_face: solidcore::FaceId,
) -> solidcore::Result<(Brep, solidcore::FaceId)> {
    use solidcore::geom::tol::USE_DEFAULT;
    use solidcore::topology::brep::p2::{copy_source_ref, CopyNotifyState};
    use solidcore::topology::brep::{p3::new_brep, p7::copy_faces_between_stores};
    use solidcore::topology::loopuse::notify_ref;
    use solidcore::EntityRef;

    let mut sheet = new_brep(kernel, USE_DEFAULT, USE_DEFAULT)?;
    sheet.set_tolerance(source.tolerance());
    let mut state = CopyNotifyState::with_attributes_of(source, &mut sheet)?;
    let copied = copy_faces_between_stores(
        kernel,
        source,
        &[source_face],
        &mut sheet,
        true,
        &copy_source_ref,
        &|face| notify_ref(EntityRef::Face(face)),
        &mut state.env(None),
    );
    state.restore_attributes(source, &mut sheet)?;
    let (faces, _) = copied?;
    let [face] = faces.as_slice() else {
        return Err(solidcore::SolidError::null_pointer("copy_profile_face"));
    };
    sheet.refresh_cached_topology();
    Ok((sheet, *face))
}

fn sweep_curved_face(
    kernel: &mut solidcore::Kernel,
    source: &mut Brep,
    source_face: solidcore::FaceId,
    direction: Option<[f64; 3]>,
    start: f64,
    end: f64,
) -> solidcore::Result<Brep> {
    use solidcore::curve::{curve::Curve, line::Line};
    use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
    use solidcore::query::brep::{evaluate_surface_normal, evaluate_surface_point};
    use solidcore::sweep::api_brep::{non_manifold_sweep, SweepSelection};
    use solidcore::topology::{edgeuse::p1::faceuse_orientation, face::p2};
    use solidcore::SolidError;

    let surface = p2::surface(source, source_face)?;
    let uv = p2::uv_domain(source, source_face)?.mid();
    let anchor = evaluate_surface_point(kernel, surface, uv)?;
    let axis = match direction {
        Some(axis) => vec(axis).unitize()?,
        None => {
            let normal = evaluate_surface_normal(kernel, surface, uv)?.unitize()?;
            let outer = crate::measure::outer_faceuse(source, source_face)?.map_err(|_| {
                SolidError::invalid_input("extrude_face", "face has no outward side")
            })?;
            match faceuse_orientation(source, outer)? {
                OrientType::Same => normal,
                OrientType::Opposite => -normal,
                OrientType::Unknown => {
                    return Err(SolidError::invalid_input(
                        "extrude_face",
                        "face orientation is unknown",
                    ));
                }
            }
        }
    };
    let path = Curve::from(Line::create_line_segment(
        3,
        anchor + axis * start,
        anchor + axis * end,
        None,
    )?);
    let ends = path.ends(kernel)?;
    let vector = ends.end - ends.start;
    let displacement = ends.start - anchor;
    let (mut sheet, face) = copy_profile_face(kernel, source, source_face)?;
    if start != 0.0 {
        let matrix = [
            [1.0, 0.0, 0.0, 0.0],
            [0.0, 1.0, 0.0, 0.0],
            [0.0, 0.0, 1.0, 0.0],
            [displacement.x, displacement.y, displacement.z, 1.0],
        ];
        transform_matrix(kernel, &mut sheet, &matrix, false)?;
    }
    if sheet.attribute_store().has_operation_history() {
        use solidcore::geom::object::{ConstructionHistory, GenerationRole};
        sheet.mark_operation_history(
            solidcore::EntityRef::Face(face),
            ConstructionHistory::Generated(GenerationRole::FirstCap),
        )?;
    }
    non_manifold_sweep(
        kernel,
        &mut sheet,
        None,
        vector,
        vector.length(),
        true,
        false,
        SweepSelection {
            faces: Some(&[Some(face)]),
            ..SweepSelection::default()
        },
    )?;
    Ok(sheet)
}

fn vec([x, y, z]: [f64; 3]) -> Vec3 {
    Vec3::new(x, y, z)
}

fn corners(extent: &Extent3d) -> Bounds {
    (
        std::array::from_fn(|i| extent.min_at(i)),
        std::array::from_fn(|i| extent.max_at(i)),
    )
}

fn add_extent(target: &mut Extent3d, value: &Extent3d) {
    let (min, max) = corners(value);
    target.add_point(vec(min));
    target.add_point(vec(max));
}
