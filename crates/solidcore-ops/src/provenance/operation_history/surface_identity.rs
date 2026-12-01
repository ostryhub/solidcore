//! The one rule that says two faces lie on the same curved surface: cylinder and cone (same axis
//! line and direction, radius, semi-angle and apex), sphere (same centre and radius) and torus
//! (same centre, axis and both radii), each with the same orientation flag.

use solidcore::geom::axis2_placement::Axis2Placement;
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::surface::surface::SurfaceKind;
use solidcore::topology::{Brep, FaceId};

const DIRECTION_TOLERANCE: f64 = 1e-9;
const LENGTH_TOLERANCE: f64 = 1e-7;

#[derive(Clone, Copy, Debug)]
enum Shape {
    /// A cone, or a cylinder as the cone with semi-angle zero: radius `radius` at `point`.
    Cone { axis: Vec3, radius: f64, tan_semi_angle: f64 },
    Sphere { radius: f64 },
    Torus { axis: Vec3, major: f64, minor: f64 },
}

#[derive(Clone, Copy, Debug)]
pub(crate) struct CurvedSurface {
    point: Point3,
    inside_out: bool,
    shape: Shape,
}

impl CurvedSurface {
    /// The curved analytic surface of `face`, when it has one.
    pub(crate) fn of(body: &Brep, face: FaceId) -> Option<Self> {
        let surface = body.faces().get(face)?.surface.as_ref()?;
        match surface.kind() {
            SurfaceKind::Cone(cone) => {
                let canonical = cone.canonical();
                let tan_semi_angle = if cone.is_cylinder() { 0.0 } else { cone.semi_angle_deg().to_radians().tan() };
                Some(Self {
                    point: canonical.origin.origin(),
                    inside_out: canonical.inside_out,
                    shape: Shape::Cone { axis: canonical.origin.z_axis(), radius: cone.base_radius(), tan_semi_angle },
                })
            }
            SurfaceKind::Sphere(sphere) => Some(Self {
                point: sphere.base().position().origin(),
                inside_out: sphere.inside_out(),
                shape: Shape::Sphere { radius: sphere.radius() },
            }),
            SurfaceKind::Torus(torus) => {
                let placement: &Axis2Placement = torus.base().position();
                Some(Self {
                    point: placement.origin(),
                    inside_out: torus.inside_out(),
                    shape: Shape::Torus {
                        axis: placement.z_axis(),
                        major: torus.major_radius(),
                        minor: torus.minor_radius(),
                    },
                })
            }
            _ => None,
        }
    }

    /// The cylindrical surface of `face`, when it has one.
    pub(crate) fn cylinder_of(body: &Brep, face: FaceId) -> Option<Self> {
        Self::of(body, face).filter(|surface| matches!(surface.shape, Shape::Cone { tan_semi_angle, .. } if tan_semi_angle == 0.0))
    }

    pub(crate) fn is_same_surface(&self, other: &Self) -> bool {
        if self.inside_out != other.inside_out {
            return false;
        }
        let near = |a: f64, b: f64| (a - b).abs() <= LENGTH_TOLERANCE * (1.0 + a.abs());
        let same_direction = |a: Vec3, b: Vec3| a.cross(b).length() <= DIRECTION_TOLERANCE && a.dot(b) > 0.0;
        let offset = other.point - self.point;
        match (self.shape, other.shape) {
            (
                Shape::Cone { axis, radius, tan_semi_angle },
                Shape::Cone { axis: other_axis, radius: other_radius, tan_semi_angle: other_tan },
            ) => {
                let on_axis = axis.cross(offset).length() <= LENGTH_TOLERANCE * (1.0 + radius);
                let radius_at_other = radius + tan_semi_angle * axis.dot(offset);
                same_direction(axis, other_axis)
                    && on_axis
                    && near(tan_semi_angle, other_tan)
                    && near(radius_at_other, other_radius)
            }
            (Shape::Sphere { radius }, Shape::Sphere { radius: other_radius }) => {
                offset.length() <= LENGTH_TOLERANCE * (1.0 + radius) && near(radius, other_radius)
            }
            (
                Shape::Torus { axis, major, minor },
                Shape::Torus { axis: other_axis, major: other_major, minor: other_minor },
            ) => {
                offset.length() <= LENGTH_TOLERANCE * (1.0 + major)
                    && same_direction(axis, other_axis)
                    && near(major, other_major)
                    && near(minor, other_minor)
            }
            _ => false,
        }
    }
}
