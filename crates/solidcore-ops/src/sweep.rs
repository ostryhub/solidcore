//! Sweeps: planar faces, extrusion (straight or drafted), revolution, sweep along a path, loft
//! through sections or to a point, the sweep of a profile placed at stations, the screw sweep
//! of a thread or coil, and curves projected onto or sectioning a face (named by its record
//! index through the body's [`Order`]). Profiles, paths and sections are lists of [`Curve`]s;
//! each sweep returns a new body.
//!
//! Each call makes its curves from the list (the kernel's constructors), checks its numbers
//! before the kernel sees them, runs the kernel's sweep and hands the result over only when it
//! is what was asked for ([`finish`]): a closed manifold solid when the ends are capped, never a
//! body without faces. What a path is (one line, arcs about one axis, lines and arcs turning
//! with it) is the kernel's certified query; a path it leaves undecided is refused, naming the
//! piece and the comparison, never fitted instead ([`sweep_placed`]).
//!
//! The arcs of a profile on one circle: whether to make them one wall is the application's
//! rule; [`arcs_on_one_circle`], [`curves_meet`] and [`join_arcs`] answer and build for it.

// The range tests refuse NaN by negation (`!(x > y)`), kept as written.
#![allow(clippy::neg_cmp_op_on_partial_ord, clippy::nonminimal_bool)]

mod loft_history;
mod open_curve_history;
mod translate_history;

use self::loft_history::{circular_loft_sources, planar_loft_sources, LoftSectionEdge};

use std::f64::consts::PI;

use solidcore::curve::arc::{self, ArcDefinition};
use solidcore::curve::curve::{Curve as KCurve, CurveKind};
use solidcore::curve::line::Line;
use solidcore::curve::path::{self, PathDoubt, PathPiece, PathShape, PathTolerances};
use solidcore::geom::tol::{context_zone_tol_3d, SmallTopoType, USE_DEFAULT};
use solidcore::geom::vector3d::{Point3, Vec3};
use solidcore::heal::stitch::p1::api_stitch_into_solid;
use solidcore::kernel::Kernel;
use solidcore::math::Transform;
use solidcore::nurbs::b_spline_curve::{BSplineCurve, BSplineCurveForm, CanonicalData, KnotType};
use solidcore::primitive::primitive_creation::SweepOptions;
use solidcore::prism::profile as kp;
use solidcore::sweep::api_brep::{
    create_curve_sweep_with_placements, create_linear_sweep, create_linear_sweep_with_history,
    create_rotational_sweep, create_rotational_sweep_with_history, CornerRefusal as KRefusal, LinearSweepCurveSource,
    LinearSweepHistory, OffsetCornerType, TaperExtrude,
};
use solidcore::sweep::api_surfaces::{create_skin_primitive, create_skin_primitive_with_history, SkinPatchSource};
use solidcore::sweep::directed;
use solidcore::sweep::extrude::{self as kextrude, Draft, ExtrudeTolerances};
use solidcore::sweep::screw;
use solidcore::sweep::segments::{
    build_faces, line_placements, sweep_along_segments_with_history, turn_placements, SegmentFeature,
};
use solidcore::topology::brep::p1::ParallelProjectionOptions;
use solidcore::topology::brep::p3::new_brep;
use solidcore::topology::brep::p4::stitch_faces;
use solidcore::topology::brep::p5::{stitch_and_orient, StitchAndOrientOptions};
use solidcore::topology::brep::p8::{
    create_planar_face_with_3d_curves, create_planar_faces_with_3d_curves, FaceBuildEnv,
};
use solidcore::topology::brep::planar_section::{PlanarSectionOptions, SectionOutputs};
use solidcore::topology::{Brep, FaceId};
use solidcore::SolidError;
use solidcore_convert as convert;

pub use solidcore::curve::arc::{Join, OnOneCircle};
/// Which comparison of a path the kernel left undecided ([`Error::PathUndecided`]).
pub use solidcore::curve::path::PathCheck;
pub use solidcore::geom::certified::Verdict;
/// Why [`DraftCorner::Curvature`] could not close a corner ([`Error::DraftCornerRefused`]): the
/// kernel's own reasons.
pub use solidcore::sweep::api_brep::TaperCornerRefusal as CornerRefusal;

use crate::body::{finish, Body, Expect};
use crate::error::status;
use crate::order::{self, Order};
use crate::session::{run, with_body};
use crate::{Error, Result};

/// A call's own refusal, else the value: as the kernel's calls answer inside [`run`].
type Out<T> = std::result::Result<T, Error>;

/// A coordinate no larger than this (mm, 1000 km), so that the kernel's tolerances stay
/// meaningful.
pub const MAX_COORD: f64 = 1e9;

/// Most reals a curve list may hold.
pub const FLAT_MAX_LEN: usize = 1 << 27;

/// Most stations of one [`sweep_stations`].
pub const MAX_STATIONS: usize = 4096;

/// Most profile curves times stations of one [`sweep_stations`].
pub const MAX_STATION_CURVES: usize = 400_000;

/// Most curves one list may hold.
pub const MAX_CURVES: usize = 16_384;

/// Highest degree of a [`Curve::Nurbs`].
pub const CURVE_MAX_DEGREE: usize = 25;

/// Most control points of a [`Curve::Nurbs`].
pub const CURVE_MAX_POINTS: usize = 100_000;

/// The steepest draft an extrude takes, radians: just short of a quarter turn.
#[allow(
    clippy::float_arithmetic,
    reason = "an input bound ops chooses, not a geometric quantity"
)]
const DRAFT_LIMIT: f64 = PI / 2.0 - 1e-6;

/// The largest angle a revolve takes, radians: a whole turn, to rounding.
#[allow(
    clippy::float_arithmetic,
    reason = "an input bound ops chooses, not a geometric quantity"
)]
const TURN_LIMIT: f64 = std::f64::consts::TAU * (1.0 + 1e-12);

/// Most turns of a screw sweep.
pub const SCREW_MAX_TURNS: f64 = 200.0;

/// Most pairs of a screw sweep's radial law.
pub const SCREW_MAX_LAW: usize = 1024;

/// The tolerances a sweep path is read with: ends, and a straight or round path's points from
/// its line or circle, within 1e-9; segments leaving in the direction the one before arrives
/// in within 1e-12 of parallel; lines longer than 1e-12; open when its ends are more than 1e-6
/// apart (and closed round when they meet within that).
const PATH: PathTolerances = PathTolerances {
    gap: 1e-9,
    turn: 1e-12,
    length: 1e-12,
    closed: 1e-6,
};

/// The tolerances a drafted profile is checked with: one loop to 1e-6, square to the direction
/// to 1e-9.
const DRAFT: ExtrudeTolerances = ExtrudeTolerances {
    loop_gap: 1e-6,
    parallel: 1e-9,
};

/// A 3D curve of a profile, path or section.
#[derive(Clone, Debug, PartialEq)]
pub enum Curve {
    /// From `start` to `end`.
    Line {
        /// Its start.
        start: [f64; 3],
        /// Its end.
        end: [f64; 3],
    },
    /// Counter-clockwise about the unit `axis` from angle `start` to `end` (radians,
    /// 0 < end - start <= 2 pi), angle 0 along the unit `reference` (square to `axis`).
    Arc {
        /// The centre.
        center: [f64; 3],
        /// The axis.
        axis: [f64; 3],
        /// The direction of angle 0.
        reference: [f64; 3],
        /// The radius.
        radius: f64,
        /// The start angle, radians.
        start: f64,
        /// The end angle, radians.
        end: f64,
    },
    /// Control points (x, y, z, weight > 0) and the clamped knot vector (points + degree + 1
    /// knots).
    Nurbs {
        /// The degree.
        degree: usize,
        /// The control points and weights.
        points: Vec<[f64; 4]>,
        /// The knots.
        knots: Vec<f64>,
    },
}

impl Curve {
    /// Copy a trimmed spline or ellipse as the exact bounded NURBS used by the kernel.
    /// Ellipse record intervals use radians. No profile fitting is performed.
    pub fn from_bounded_parameters(
        record: &solidcore_record::brep::Curve,
        interval: [f64; 2],
        forward: bool,
    ) -> Result<Self> {
        use solidcore::curve::from_parameters;
        use solidcore::nurbs::b_spline_curve_n_lib::TrimMode;
        if !matches!(
            record,
            solidcore_record::brep::Curve::Ellipse { .. }
                | solidcore_record::brep::Curve::Spline { .. }
                | solidcore_record::brep::Curve::RationalSpline { .. }
        ) {
            return Err(Error::Argument);
        }
        let parameters = convert::curve(record).map_err(|_| Error::Argument)?;
        run("bounded_sweep_curve", |kernel| {
            let built = from_parameters::from_parameters(kernel, &parameters, interval)?;
            let Some(base) = built.curve.b_spline_base() else {
                return Ok(Err(Error::Argument));
            };
            let mut spline = base.clone();
            let mut domain = built.interval;
            spline.trim(kernel, &mut domain, TrimMode::Silent)?;
            let degree = spline.degree()?;
            let (distinct, multiplicities) = spline.knots(None)?;
            let mut knots: Vec<_> = distinct
                .into_iter()
                .zip(multiplicities)
                .flat_map(|(knot, multiplicity)| std::iter::repeat_n(knot, multiplicity))
                .collect();
            let (control, weights) = spline.control_polygon()?;
            let mut points: Vec<_> = control
                .into_iter()
                .enumerate()
                .map(|(index, point)| {
                    let weight = weights
                        .get(index)
                        .copied()
                        .filter(|weight| *weight > 0.0)
                        .unwrap_or(1.0);
                    [point.x, point.y, point.z, weight]
                })
                .collect();
            if !forward {
                let Some((&first, &last)) = knots.first().zip(knots.last()) else {
                    return Ok(Err(Error::Argument));
                };
                knots.reverse();
                for knot in &mut knots {
                    *knot = first + (last - *knot);
                }
                points.reverse();
            }
            Ok(Ok(Self::Nurbs {
                degree,
                points,
                knots,
            }))
        })?
    }

    /// A planar profile segment placed on `plane` as a sweep curve.
    ///
    /// Lines and arcs stay analytic: a line keeps its two ends, and an arc keeps
    /// its centre, radius and angles, with a negative sweep expressed about the
    /// reversed normal. Cubic and higher Bézier segments become non-rational
    /// [`Curve::Nurbs`] curves; a conic becomes a rational quadratic NURBS that
    /// keeps its weight. Every control point is placed through the plane's
    /// sketch frame: `plane.x` is sketch x, `plane.y` is sketch y and
    /// `plane.origin` is sketch zero.
    ///
    /// Returns `None` for a zero-sweep arc, a conic whose weight is not finite
    /// and positive, and a Bézier whose degree is outside `1..=`[`solidcore_record::MAX_BEZIER_DEGREE`].
    #[must_use]
    pub fn from_seg2(
        segment: &solidcore_record::Seg2,
        plane: &solidcore_record::Plane,
    ) -> Option<Curve> {
        let v3 = |p: Point3| [p.x, p.y, p.z];
        // the kernel places the segment ([`solidcore::prism::profile::seg_on_frame`]); this
        // is its record, field for field
        Some(
            match kp::seg_on_frame(&convert::plane(plane), 0.0, &convert::seg2(segment))? {
                kp::PlacedSeg::Line { a, b } => Curve::Line {
                    start: v3(a),
                    end: v3(b),
                },
                kp::PlacedSeg::Arc {
                    center,
                    axis,
                    reference,
                    radius,
                    start,
                    end,
                } => Curve::Arc {
                    center: v3(center),
                    axis: v3(axis),
                    reference: v3(reference),
                    radius,
                    start,
                    end,
                },
                kp::PlacedSeg::Nurbs {
                    degree,
                    points,
                    knots,
                } => Curve::Nurbs {
                    degree,
                    points,
                    knots,
                },
            },
        )
    }
}

/// `radians` in degrees, for the kernel calls that take degrees: `radians * 180 / PI`.
#[allow(
    clippy::float_arithmetic,
    reason = "the kernel call takes degrees: a unit conversion, not geometry (ruled in #3145)"
)]
fn degrees(radians: f64) -> f64 {
    radians * 180.0 / PI
}

/// How a drafted [`extrude`] closes the gap its offset opens at a sharp corner of the profile.
#[derive(Clone, Copy, Debug, Default, PartialEq, Eq)]
pub enum DraftCorner {
    /// Each wall continues as itself (a line's plane, an arc's cone) until it meets its
    /// neighbour.
    #[default]
    Curvature,
    /// Each offset curve continues straight along its end tangent.
    Tangent,
    /// An arc about the corner.
    Round,
}

/// Which sweep a [`sweep_placed`] took.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SweepRoute {
    /// The linear sweep along a path proved straight: exact.
    Line,
    /// The rotational sweep along arcs proved about one axis: exact.
    Arc,
    /// The sweep piece by piece along lines and arcs proved end to end and turning with it:
    /// exact.
    Segments,
    /// The kernel's curve sweep along the path joined into one curve, carried as the frame
    /// says. With [`SweepFrame::Translate`] it is exact for the joined curve; with
    /// [`SweepFrame::Follow`] it is fitted to a tolerance and carries no certified bound (see
    /// [`sweep_placed`]).
    Curve(SweepFrame),
}

/// How the profile is carried along a [`sweep_placed`] path.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum SweepFrame {
    /// It turns with the path, keeping its attitude to the path's tangent.
    Follow,
    /// It only moves along the path, keeping its orientation.
    Translate,
}

/// How the ends of a [`sweep_stations`] close.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub enum Ends {
    /// Left open: the swept sheet.
    Open,
    /// Capped by the first and last sections: a closed solid.
    Capped,
    /// Joined: the last section lies on the first, the walls' ends glued to their starts.
    Joined,
}

/// An affine map: a point `x` goes to `m[0] x + m[1] y + m[2] z + t` (`m[i]` the image of
/// axis `i`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct Affine {
    /// The images of the axes.
    pub m: [[f64; 3]; 3],
    /// The translation.
    pub t: [f64; 3],
}

impl Affine {
    fn of(t: &Transform) -> Affine {
        let r = |i: usize| t.m.get(i).map_or([0.0; 3], |row| [row[0], row[1], row[2]]);
        Affine {
            m: [r(0), r(1), r(2)],
            t: r(3),
        }
    }

    fn transform(&self) -> Transform {
        let [x, y, z] = self.m;
        let row = |a: [f64; 3], w: f64| [a[0], a[1], a[2], w];
        Transform {
            m: [row(x, 0.0), row(y, 0.0), row(z, 0.0), row(self.t, 1.0)],
        }
    }
}

/// Every coordinate finite and within [`MAX_COORD`].
fn coord_ok(p: &[f64]) -> bool {
    p.iter().all(|x| x.is_finite() && x.abs() <= MAX_COORD)
}

fn components(point: Vec3) -> [f64; 3] {
    [point.x, point.y, point.z]
}

fn v3(p: [f64; 3]) -> Vec3 {
    Vec3::new(p[0], p[1], p[2])
}

fn called<T>(r: solidcore::Result<T>) -> Out<T> {
    r.map_err(status)
}

/// The kernel's refusal of a number this family passed on as given (a direction, a segment's
/// ends: `solidcore::sweep::directed`) as [`Error::Argument`], any other error as its status.
fn directed_or_status(e: SolidError) -> Error {
    match e {
        SolidError::InvalidInput { operation, .. } if operation == directed::OP => Error::Argument,
        e => status(e),
    }
}

/// A kernel refusal of the arguments as [`Error::Argument`], any other error as its status.
fn argument_or_status(e: SolidError) -> Error {
    match e {
        SolidError::InvalidInput { .. } => Error::Argument,
        e => status(e),
    }
}

fn line(start: [f64; 3], end: [f64; 3]) -> Out<KCurve> {
    if !coord_ok(&start) || !coord_ok(&end) {
        return Err(Error::Argument);
    }
    directed::segment_apart(v3(start), v3(end), 1e-9)
        .map(KCurve::from)
        .map_err(directed_or_status)
}

/// An arc's definition as the kernel takes it.
fn definition(
    center: [f64; 3],
    axis: [f64; 3],
    reference: [f64; 3],
    radius: f64,
    start: f64,
    end: f64,
) -> ArcDefinition {
    ArcDefinition {
        centre: v3(center),
        axis: v3(axis),
        reference: v3(reference),
        radius,
        start,
        end,
    }
}

/// An arc's piece: its curve made from its definition by the kernel ([`PathPiece::of_arc`]).
/// TODO(d0b44726f): an exact circle at bound 0 by its label until the kernel proves it.
fn arc(k: &Kernel, d: &ArcDefinition) -> Out<PathPiece> {
    let c = [d.centre.x, d.centre.y, d.centre.z];
    if !coord_ok(&c) || !(d.radius < MAX_COORD) || d.start.abs() > 1e6 {
        return Err(Error::Argument);
    }
    PathPiece::of_arc(k, d).map_err(argument_or_status)
}

fn nurbs(degree: usize, points: &[[f64; 4]], knots: &[f64]) -> Out<KCurve> {
    let count = points.len();
    if !(1..=CURVE_MAX_DEGREE).contains(&degree) || count < degree + 1 || count > CURVE_MAX_POINTS {
        return Err(Error::Argument);
    }
    let mut ps = Vec::new();
    let mut weights = Vec::new();
    let mut rational = false;
    for p in points {
        if !coord_ok(&p[..3]) || !p[3].is_finite() || !(p[3] > 1e-12 && p[3] < 1e12) {
            return Err(Error::Argument);
        }
        ps.push(Vec3::new(p[0], p[1], p[2]));
        weights.push(p[3]);
        rational = rational || p[3] != 1.0;
    }
    if knots.len() != count + degree + 1 || !knots.iter().all(|x| x.is_finite()) {
        return Err(Error::Argument);
    }
    let (mut unique, mut mult): (Vec<f64>, Vec<usize>) = (Vec::new(), Vec::new());
    for (i, &u) in knots.iter().enumerate() {
        match (i.checked_sub(1).and_then(|j| knots.get(j)), mult.last_mut()) {
            (Some(&prev), _) if u < prev => return Err(Error::Argument),
            (Some(&prev), Some(m)) if u == prev => *m += 1,
            _ => {
                unique.push(u);
                mult.push(1);
            }
        }
    }
    let (Some(&first), Some(&last), Some(&m0), Some(&m1)) =
        (unique.first(), unique.last(), mult.first(), mult.last())
    else {
        return Err(Error::Argument);
    };
    #[allow(
        clippy::float_arithmetic,
        reason = "an input check: the knots span more than 1e-12"
    )]
    let spans = last - first > 1e-12;
    if unique.len() < 2 || m0 != degree + 1 || m1 != degree + 1 || !spans {
        return Err(Error::Argument);
    }
    if mult
        .iter()
        .skip(1)
        .take(mult.len().saturating_sub(2))
        .any(|&m| m > degree)
    {
        return Err(Error::Argument);
    }
    let data = CanonicalData {
        dim: 3,
        degree,
        control_points: &ps,
        form: BSplineCurveForm::Unspecified,
        knot_multiplicities: &mult,
        knots: &unique,
        knot_type: KnotType::Unspecified,
        weights: rational.then_some(weights.as_slice()),
        trim: None,
    };
    called(BSplineCurve::create_canonical(&data)).map(KCurve::from)
}

/// A curve list made: each piece (an arc with its definition), and the curves alone.
struct Made {
    pieces: Vec<PathPiece>,
    curves: Vec<KCurve>,
}

impl Made {
    fn refs(&self) -> Vec<Option<&KCurve>> {
        self.curves.iter().map(Some).collect()
    }
}

/// The curves of a curve list. A list of none, more than [`MAX_CURVES`] or more reals than
/// [`FLAT_MAX_LEN`] is [`Error::Argument`].
fn parse(k: &Kernel, curves: &[Curve]) -> Out<Made> {
    if curves.is_empty() || curves.len() > MAX_CURVES {
        return Err(Error::Argument);
    }
    let mut reals = 0usize;
    let mut made = Made {
        pieces: Vec::new(),
        curves: Vec::new(),
    };
    for c in curves {
        let piece = match c {
            Curve::Line { start, end } => {
                reals += 6;
                PathPiece::of_curve(line(*start, *end)?)
            }
            Curve::Arc {
                center,
                axis,
                reference,
                radius,
                start,
                end,
            } => {
                reals += 12;
                if ![*radius, *start, *end].iter().all(|x| x.is_finite()) {
                    return Err(Error::Argument);
                }
                arc(
                    k,
                    &definition(*center, *axis, *reference, *radius, *start, *end),
                )?
            }
            Curve::Nurbs {
                degree,
                points,
                knots,
            } => {
                // (the degree, the counts and the knots are checked by `nurbs`)
                reals = reals
                    .saturating_add(points.len().saturating_mul(5))
                    .saturating_add(knots.len());
                if reals > FLAT_MAX_LEN {
                    return Err(Error::Argument);
                }
                PathPiece::of_curve(nurbs(*degree, points, knots)?)
            }
        };
        if reals > FLAT_MAX_LEN {
            return Err(Error::Argument);
        }
        made.curves.push(piece.curve().clone());
        made.pieces.push(piece);
    }
    Ok(made)
}

/// Runs a call that makes a new body.
fn making(
    call: &'static str,
    f: impl FnOnce(&mut Kernel) -> solidcore::Result<Out<Brep>>,
) -> Result<Body> {
    run(call, f)?.map(Body::new)
}

/// A curve list's own refusal inside a kernel call.
macro_rules! parsed {
    ($e:expr) => {
        match $e {
            Ok(c) => c,
            Err(e) => return Ok(Err(e)),
        }
    };
}

/// A sheet of planar faces bounded by the closed `loops` (`SmApiCreatePlanarFaces`).
///
/// # Errors
/// [`Error::Argument`] for a curve list refused; the kernel's status; [`Error::Empty`].
pub fn planar_faces(loops: &[Curve]) -> Result<Body> {
    making("planar_faces", |k| {
        let made = parsed!(parse(k, loops));
        let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
        let region = b.infinite_region();
        // (the tolerance is not used: the kernel takes the B-rep's)
        let built = build_faces(&mut b, |b, fenv| {
            create_planar_faces_with_3d_curves(k, b, region, &made.curves, 0.01, fenv)
        });
        if let Err(e) = built {
            return Ok(Err(status(e)));
        }
        b.refresh_cached_topology();
        finish(k, b, Expect::FACES)
    })
}

/// The model's zone tolerance, within which consecutive profile curves meet: the tolerance
/// the arcs of a straight extrusion's profile are compared with.
///
/// # Errors
/// Those of the session.
pub fn zone_tolerance() -> Result<f64> {
    run("zone_tolerance", |k| {
        Ok(context_zone_tol_3d(k, None, SmallTopoType::NormalSize))
    })
}

/// Whether two arcs of a curve list lie on one circle to `tol` (certified), and whether they
/// share a frame; `None` when either is no arc.
///
/// # Errors
/// [`Error::Argument`] for an arc without an axis or reference.
pub fn arcs_on_one_circle(a: &Curve, b: &Curve, tol: f64) -> Result<Option<OnOneCircle>> {
    let (Some(a), Some(b)) = (arc_definition(a), arc_definition(b)) else {
        return Ok(None);
    };
    arc::arcs_on_one_circle(&a, &b, tol)
        .map(Some)
        .map_err(argument_or_status)
}

/// Whether the end of curve `a` meets the start of curve `b` to `tol` (certified).
///
/// # Errors
/// [`Error::Argument`] for a curve refused; the kernel's error.
pub fn curves_meet(a: &Curve, b: &Curve, tol: f64) -> Result<Verdict> {
    run("curves_meet", |k| {
        let made = parsed!(parse(k, &[a.clone(), b.clone()]));
        let (Some(x), Some(y)) = (made.curves.first(), made.curves.get(1)) else {
            return Ok(Err(Error::Argument));
        };
        arc::curves_meet(k, x, y, tol).map(Ok)
    })?
}

/// The one arc of a run of arcs on one circle (end to end, proved to `tol`), open or round the
/// full circle with its seam as `join` says.
///
/// # Errors
/// [`Error::Argument`] for a run that is not arcs proved on one circle and end to end.
pub fn join_arcs(run_of: &[Curve], join: Join, tol: f64) -> Result<Curve> {
    run("join_arcs", |k| {
        let made = parsed!(parse(k, run_of));
        Ok(match arc::join_arcs(k, &made.pieces, join, tol) {
            Ok((d, _)) => Ok(Curve::Arc {
                center: [d.centre.x, d.centre.y, d.centre.z],
                axis: [d.axis.x, d.axis.y, d.axis.z],
                reference: [d.reference.x, d.reference.y, d.reference.z],
                radius: d.radius,
                start: d.start,
                end: d.end,
            }),
            Err(e) => Err(argument_or_status(e)),
        })
    })?
}

fn arc_definition(c: &Curve) -> Option<ArcDefinition> {
    match c {
        Curve::Arc {
            center,
            axis,
            reference,
            radius,
            start,
            end,
        } => Some(definition(
            *center, *axis, *reference, *radius, *start, *end,
        )),
        _ => None,
    }
}

/// The planar `profile` extruded `distance` along `direction` (any length; square to the
/// profile's plane), straight (`draft` 0) or drafted (`draft` radians; positive inward), its
/// corners closed by `corner`. The arcs of a straight extrusion's profile are taken as given:
/// an application that wants a circle drawn in pieces to sweep one wall joins them first
/// ([`join_arcs`]).
///
/// # Errors
/// [`Error::Argument`] for a number or curve list refused, or a drafted profile not one closed
/// loop square to the direction; [`Error::DraftCornerRefused`] for a refused corner; the kernel's status;
/// [`Error::Empty`], [`Error::NotSolid`].
pub fn extrude(
    profile: &[Curve],
    direction: [f64; 3],
    distance: f64,
    draft: f64,
    corner: DraftCorner,
    cap: bool,
) -> Result<Body> {
    if !distance.is_finite()
        || !(distance > 1e-9 && distance < MAX_COORD)
        || !draft.is_finite()
        || draft.abs() >= DRAFT_LIMIT
    {
        return Err(Error::Argument);
    }
    making("extrude", |k| {
        let made = parsed!(parse(k, profile));
        let drafted = (draft != 0.0).then(|| Draft {
            angle_deg: degrees(draft),
            corner: match corner {
                DraftCorner::Curvature => OffsetCornerType::CurveExtension,
                DraftCorner::Tangent => OffsetCornerType::LinearExtension,
                DraftCorner::Round => OffsetCornerType::FilletCorner,
            },
        });
        let expect = if cap { Expect::SOLID } else { Expect::FACES };
        match kextrude::extrude(
            k,
            &made.curves,
            v3(direction),
            distance,
            drafted,
            cap,
            &DRAFT,
        ) {
            Ok(TaperExtrude::Solid(r)) => finish(k, r, expect),
            Ok(TaperExtrude::Refused(r)) => Ok(Err(refused(r))),
            Err(SolidError::InvalidInput { operation, .. }) if operation == kextrude::OP => {
                Ok(Err(Error::Argument))
            }
            Err(e) => Ok(Err(status(e))),
        }
    })
}

/// A refused draft corner: [`Error::DraftCornerRefused`], always, with the corner's point when
/// it is finite.
fn refused(r: KRefusal) -> Error {
    let at = [r.corner.x, r.corner.y, r.corner.z];
    Error::DraftCornerRefused {
        why: r.reason,
        at: at.iter().all(|x| x.is_finite()).then_some(at),
    }
}

/// The planar `profile` turned `angle` radians (0 < angle <= 2 pi) right-handed about the axis
/// through `origin` along `axis` (`SmApiCreateRotationalSweep`).
///
/// # Errors
/// [`Error::Argument`] for a number or curve list refused; the kernel's status;
/// [`Error::Empty`], [`Error::NotSolid`].
pub fn revolve(
    profile: &[Curve],
    origin: [f64; 3],
    axis: [f64; 3],
    angle: f64,
    cap: bool,
) -> Result<Body> {
    revolve_with_history(profile, origin, axis, angle, cap, None)
}

/// Original occurrence owners in the order of the delivered revolution curves.
pub struct RevolveHistorySources<'a> {
    /// Owner of the native profile occurrences.
    pub body: &'a Body,
    /// Optional selected face supplying the cap.
    pub face: Option<FaceId>,
    /// Original edges and directed endpoints.
    pub edges: Vec<LinearSweepCurveSource>,
}

/// Revolves a profile while retaining the original ordered native curve occurrences.
pub fn revolve_with_history(
    profile: &[Curve],
    origin: [f64; 3],
    axis: [f64; 3],
    angle: f64,
    cap: bool,
    sources: Option<RevolveHistorySources<'_>>,
) -> Result<Body> {
    if !coord_ok(&origin) || !angle.is_finite() || !(angle > 1e-9 && angle <= TURN_LIMIT) {
        return Err(Error::Argument);
    }
    making("revolve", |k| {
        let made = parsed!(parse(k, profile));
        // a whole turn at most
        let degrees = degrees(angle).min(360.0);
        let (owner, face, edges) = match sources {
            Some(source) => (Some(source.body.lock()), source.face, source.edges),
            None => (None, None, Vec::new()),
        };
        let history = owner.as_deref().map(|source| LinearSweepHistory {
            source,
            face,
            edges,
            rim_roles: [solidcore::geom::object::GenerationRole::FirstCap, solidcore::geom::object::GenerationRole::LastCap],
        });
        match directed::revolve_with_history(
            k, &made.refs(), v3(origin), v3(axis), degrees, cap, history,
        ) {
            Ok(r) => finish(k, r, if cap { Expect::SOLID } else { Expect::FACES }),
            Err(e) => Ok(Err(directed_or_status(e))),
        }
    })
}

/// A curve's B-spline (lines and circles are B-splines too); `None` for another kind.
fn bspline(c: &KCurve) -> solidcore::Result<Option<BSplineCurve>> {
    Ok(match c.kind() {
        CurveKind::BSpline(b) => Some(b.clone()),
        CurveKind::Line(l) => Some(l.base_with_nurb()?.into_owned()),
        CurveKind::Ellipse(e) => Some(e.base().clone()),
        _ => None,
    })
}

/// A path of end-to-end curves as one B-spline (the curve sweep takes one curve).
fn joined(path: &[KCurve]) -> solidcore::Result<Out<BSplineCurve>> {
    let mut parts = Vec::new();
    for c in path {
        let Some(b) = bspline(c)? else {
            return Ok(Err(Error::Argument));
        };
        parts.push(b);
    }
    if parts.len() == 1 {
        return Ok(parts.pop().ok_or(Error::Argument));
    }
    Ok(called(BSplineCurve::create_by_joining(&mut parts, None)))
}

/// The identity placements of a sweep that has not run.
fn unplaced() -> [Affine; 3] {
    [Affine::of(&Transform::IDENTITY); 3]
}

/// An exact native path classification that can sweep existing profile topology.
pub enum ExactSweepMotion {
    /// A certified straight path.
    Line {
        /// The path tangent, directed from its start.
        direction: [f64; 3],
        /// Model-space displacement along the tangent.
        length: f64,
    },
    /// A certified circular path subtending this angle in degrees.
    Arc {
        /// The circle center.
        origin: [f64; 3],
        /// Normal of the oriented circular path.
        axis: [f64; 3],
        /// Positive angular span measured about the oriented axis.
        angle_degrees: f64,
    },
}

/// Certifies an exact straight or circular placement without creating a provisional body.
pub fn exact_sweep_motion(
    path_curves: &[Curve],
    frame: SweepFrame,
) -> Result<Option<ExactSweepMotion>> {
    run("exact_sweep_motion", |k| {
        let along = parsed!(parse(k, path_curves));
        let refs: Vec<&KCurve> = along.curves.iter().collect();
        if let PathShape::Is(line) = path::path_as_line(k, &refs, &PATH)? {
            return Ok(Ok(Some(ExactSweepMotion::Line {
                direction: components(line.direction),
                length: line.length,
            })));
        }
        if frame == SweepFrame::Follow {
            if let PathShape::Is(arc) = path::path_as_arc(k, &along.pieces, &PATH)? {
                return Ok(Ok(Some(ExactSweepMotion::Arc {
                    origin: components(arc.centre),
                    axis: components(arc.axis),
                    angle_degrees: degrees(arc.angle).min(360.0),
                })));
            }
        }
        Ok(Ok(None))
    })?
}

/// `profile` swept along `path`, with the rigid motions that placed it at the start, half way
/// and the end, and the route taken ([`SweepRoute`]). Along a path proved straight the sweep
/// is the linear sweep; with [`SweepFrame::Follow`], along arcs proved about one axis the
/// rotational sweep, and along lines and arcs proved end to end the exact sweep piece by
/// piece. Any other path takes the kernel's curve sweep, once every join of the path is proved
/// to meet (to the path gap).
///
/// The curve sweep is exact for [`SweepFrame::Translate`] (for the path joined into one curve)
/// but not for [`SweepFrame::Follow`]: there it samples the path and skins the sections it
/// places, to a tolerance its own sampling can widen, and returns no bound (the kernel's curve
/// sweep, filed as a solidcore issue). So with `Follow` a path the kernel leaves undecided for
/// every exact shape it is tried as is refused ([`Error::PathUndecided`]) rather than fitted;
/// a path of other curves, or of lines and arcs proved to be none of those shapes (a corner, a
/// closed path), keeps the curve sweep until that issue is fixed.
///
/// # Errors
/// [`Error::Argument`] for a curve list refused; [`Error::PathUndecided`] for a `Follow` path
/// left undecided; [`Error::PathGap`] for a curve-sweep path whose join is not proved to meet,
/// or whose ends neither meet to the path gap nor are proved apart (the closing join, the last);
/// the kernel's status; [`Error::Empty`], [`Error::NotSolid`].
pub fn sweep_placed(
    profile: &[Curve],
    path: &[Curve],
    frame: SweepFrame,
    cap: bool,
) -> Result<(Body, [Affine; 3], SweepRoute)> {
    sweep_placed_with_history(profile, path, frame, cap, None)
}

fn record_sweep_faces(
    result: &mut Brep,
    faces: &[FaceId],
    source: &Brep,
    entity: solidcore::EntityRef,
    role: solidcore::geom::object::GenerationRole,
) -> solidcore::Result<()> {
    for &face in faces {
        crate::provenance::record_generated_contribution(
            result, source, entity, solidcore::EntityRef::Face(face), role,
        )?;
    }
    Ok(())
}

/// The original native occurrences corresponding to ordered sweep inputs.
pub struct SweepHistorySources<'a> {
    /// Delivered profile and its selected face, when present.
    pub profile: (&'a Body, Option<FaceId>),
    /// Generating native edges in the same order as the profile curves.
    pub profile_edges: &'a [LinearSweepCurveSource],
    /// Path owner and ordered native edges.
    pub rail: (&'a Body, &'a [Option<solidcore::EdgeId>]),
}

/// Sweeps a profile and records constructive cap and rail facts beside the native witnesses.
pub fn sweep_placed_with_history(
    profile: &[Curve],
    path: &[Curve],
    frame: SweepFrame,
    cap: bool,
    sources: Option<SweepHistorySources<'_>>,
) -> Result<(Body, [Affine; 3], SweepRoute)> {
    use solidcore::geom::object::GenerationRole;
    use solidcore::EntityRef;

    let contribute = |b: &mut Brep, faces: &[FaceId], source: &Body, entity: EntityRef, role| {
        record_sweep_faces(b, faces, &source.lock(), entity, role)
    };
    let mut placed = unplaced();
    let mut route = SweepRoute::Curve(frame);
    let expect = if cap { Expect::SOLID } else { Expect::FACES };
    let body = making("sweep", |k| {
        let (made, along) = match (parse(k, profile), parse(k, path)) {
            (Ok(c), Ok(p)) => (c, p),
            (Err(e), _) | (_, Err(e)) => return Ok(Err(e)),
        };
        let refs = made.refs();
        let lines: Vec<&KCurve> = along.curves.iter().collect();
        // The first comparison an exact shape was left undecided on.
        let mut doubt: Option<PathDoubt> = None;
        match path::path_as_line(k, &lines, &PATH)? {
            PathShape::Is(l) => {
                let matching_sources = sources
                    .as_ref()
                    .filter(|sources| sources.profile_edges.len() == refs.len());
                let made = if let Some(sources) = matching_sources {
                    let (source, face) = sources.profile;
                    let source = source.lock();
                    let history = source.attribute_store().has_operation_history().then(|| LinearSweepHistory {
                        source: &source,
                        face,
                        edges: sources.profile_edges.to_vec(),
                        rim_roles: [solidcore::geom::object::GenerationRole::FirstCap, solidcore::geom::object::GenerationRole::LastCap],
                    });
                    create_linear_sweep_with_history(k, &refs, l.direction, l.length, cap, history)
                } else {
                    create_linear_sweep(k, &refs, l.direction, l.length, cap)
                };
                let r = match made {
                    Ok(r) => r,
                    Err(e) => return Ok(Err(status(e))),
                };
                placed = line_placements(l.direction, l.length).map(|t| Affine::of(&t));
                route = SweepRoute::Line;
                return finish(k, r, expect);
            }
            PathShape::Undecided(d) => doubt = Some(d),
            PathShape::Not => {}
        }
        let pieces = &along.pieces;
        if frame == SweepFrame::Follow {
            match path::path_as_arc(k, pieces, &PATH)? {
                PathShape::Is(a) => {
                    // a whole turn at most
                    let degrees = degrees(a.angle).min(360.0);
                    let matching_sources = sources
                        .as_ref()
                        .filter(|sources| sources.profile_edges.len() == refs.len());
                    let made = if let Some(sources) = matching_sources {
                        let (source, face) = sources.profile;
                        let source = source.lock();
                        let history = source.attribute_store().has_operation_history().then(|| LinearSweepHistory {
                            source: &source,
                            face,
                            edges: sources.profile_edges.to_vec(),
                            rim_roles: [solidcore::geom::object::GenerationRole::FirstCap, solidcore::geom::object::GenerationRole::LastCap],
                        });
                        create_rotational_sweep_with_history(
                            k, &refs, a.centre, a.axis, degrees, cap, history,
                        )
                    } else {
                        create_rotational_sweep(k, &refs, a.centre, a.axis, degrees, cap)
                    };
                    let r = match made {
                        Ok(r) => r,
                        Err(e) => return Ok(Err(status(e))),
                    };
                    placed = match turn_placements(a.centre, a.axis, degrees) {
                        Ok(t) => t.map(|t| Affine::of(&t)),
                        Err(_) => return Ok(Err(Error::Argument)),
                    };
                    route = SweepRoute::Arc;
                    return finish(k, r, expect);
                }
                PathShape::Undecided(d) => doubt = doubt.or(Some(d)),
                PathShape::Not => {}
            }
            match path::path_as_segments(k, pieces, &PATH)? {
                PathShape::Is(segs) => {
                    let source = sources.as_ref().map(|sources| sources.profile.0.lock());
                    let history = sources
                        .as_ref()
                        .zip(source.as_deref())
                        .and_then(|(sources, source)| {
                            let aligned = sources.profile_edges.len() == made.curves.len();
                            let enabled = source.attribute_store().has_operation_history();
                            (aligned && enabled).then(|| LinearSweepHistory {
                                source,
                                face: None,
                                edges: sources.profile_edges.to_vec(),
                                rim_roles: [solidcore::geom::object::GenerationRole::FirstCap, solidcore::geom::object::GenerationRole::LastCap],
                            })
                        });
                    let record_segment = |result: &mut Brep, feature, faces: &[FaceId]| {
                        let Some((sources, source)) = sources.as_ref().zip(source.as_deref()) else {
                            return Ok(());
                        };
                        let (entity, role) = match feature {
                            SegmentFeature::FirstCap | SegmentFeature::LastCap => {
                                let Some(face) = sources.profile.1 else {
                                    return Ok(());
                                };
                                let role = match feature {
                                    SegmentFeature::FirstCap => GenerationRole::FirstCap,
                                    _ => GenerationRole::LastCap,
                                };
                                (EntityRef::Face(face), role)
                            }
                            SegmentFeature::Wall(index) => {
                                let (rail, edges) = sources.rail;
                                if edges.len() != segs.len() {
                                    return Ok(());
                                }
                                let Some(edge) = edges.get(index).copied().flatten() else {
                                    return Ok(());
                                };
                                let entity = EntityRef::Edge(edge);
                                if !core::ptr::eq(rail, sources.profile.0) {
                                    return contribute(result, faces, rail, entity, GenerationRole::Side);
                                }
                                (entity, GenerationRole::Side)
                            }
                        };
                        record_sweep_faces(result, faces, source, entity, role)
                    };
                    return match sweep_along_segments_with_history(
                        k, &made.curves, &segs, cap, &PATH, history.as_ref(), record_segment,
                    ) {
                        Ok((b, motions)) => {
                            placed = motions.map(|t| Affine::of(&t));
                            route = SweepRoute::Segments;
                            finish(k, b, expect)
                        }
                        Err(e) => Ok(Err(status(e))),
                    };
                }
                PathShape::Undecided(d) => doubt = doubt.or(Some(d)),
                PathShape::Not => {}
            }
            if let Some(PathDoubt { piece, check }) = doubt {
                return Ok(Err(Error::PathUndecided { piece, check }));
            }
        }
        // The curve sweep joins the path into one curve, which would close gaps far wider than
        // the path's: every join must be proved to meet first.
        for (i, (a, b)) in along
            .curves
            .iter()
            .zip(along.curves.iter().skip(1))
            .enumerate()
        {
            if !arc::curves_meet(k, a, b, PATH.gap)?.is_yes() {
                return Ok(Err(Error::PathGap { join: i }));
            }
        }
        let path_curve = match joined(&along.curves)? {
            Ok(b) => KCurve::from(b),
            Err(e) => return Ok(Err(e)),
        };
        // Round a closed path the profile comes back onto itself: the walls close on each other
        // there, where caps would lie on top of each other inside the solid. Closed only when its
        // ends are proved to meet to the path gap, open only when proved apart by more than
        // PATH.closed; between the two the closing join is a gap the stitch would close.
        let (Some(head), Some(tail)) = (along.curves.first(), along.curves.last()) else {
            return Ok(Err(Error::Argument));
        };
        let closed = if arc::curves_meet(k, tail, head, PATH.gap)?.is_yes() {
            true
        } else if arc::curves_meet(k, tail, head, PATH.closed)? == Verdict::No {
            false
        } else {
            return Ok(Err(Error::PathGap {
                join: along.curves.len().saturating_sub(1),
            }));
        };
        let options = SweepOptions {
            cap_ends: cap && !closed,
            translational_sweep: frame == SweepFrame::Translate,
            profile_at_path_start: true,
            ..SweepOptions::default()
        };
        let r = match create_curve_sweep_with_placements(
            k,
            &refs,
            Some(&path_curve),
            None,
            None,
            Some(&options),
        ) {
            Ok(r) => r,
            Err(e) => return Ok(Err(status(e))),
        };
        for (m, p) in placed.iter_mut().zip(&r.placements) {
            *m = Affine::of(&Transform::of_placement(p));
        }
        let mut result = r.sweep;
        if frame == SweepFrame::Translate {
            if let Some(sources) = &sources {
                if !cap && !closed && matches!(profile, [Curve::Line { .. }]) && path.len() == 1 {
                    open_curve_history::record(&mut result.brep, &result.side_faces, r.placements, sources)?;
                }
                if let (source, Some(face)) = sources.profile {
                    for (faces, role) in [
                        (&result.start_faces, GenerationRole::FirstCap),
                        (&result.end_faces, GenerationRole::LastCap),
                    ] {
                        contribute(&mut result.brep, faces, source, EntityRef::Face(face), role)?;
                    }
                }
                let (source, edges) = sources.rail;
                let sources_align = sources.profile_edges.len() == profile.len()
                    && edges.len() == path.len()
                    && edges.iter().all(Option::is_some);
                // Every chosen source edge must carry a history tag, or a wall would be certified
                // from partial evidence.
                let every_edge_has_history = sources_align && {
                    let profile_tagged = {
                        let body = sources.profile.0.lock();
                        body.attribute_store().has_operation_history()
                            && sources.profile_edges.iter().all(|e| {
                                crate::provenance::has_history_tag(&body, EntityRef::Edge(e.edge))
                            })
                    };
                    profile_tagged && {
                        let body = source.lock();
                        body.attribute_store().has_operation_history()
                            && edges.iter().flatten().all(|&e| {
                                crate::provenance::has_history_tag(&body, EntityRef::Edge(e))
                            })
                    }
                };
                let walls = match (every_edge_has_history && !closed).then_some(r.placements[0]) {
                    Some(first) => translate_history::wall_sources(profile, path, first, &result.brep, &result.side_faces)?,
                    None => None,
                };
                if let Some(walls) = walls {
                    for wall in &walls {
                        let faces = [wall.wall];
                        let profile_edge = sources.profile_edges[wall.profile].edge;
                        contribute(&mut result.brep, &faces, sources.profile.0, EntityRef::Edge(profile_edge), GenerationRole::Side)?;
                        if let Some(rail_edge) = edges[wall.rail] {
                            contribute(&mut result.brep, &faces, source, EntityRef::Edge(rail_edge), GenerationRole::Side)?;
                        }
                    }
                    if !cap {
                        let rims = translate_history::open_rims(profile, path, r.placements[0], &result.brep, &walls)?;
                        let profile_body = sources.profile.0.lock();
                        let rail_body = source.lock();
                        let mut named = Vec::new();
                        for rim in rims {
                            let role = if rim.at_end { GenerationRole::LastCap } else { GenerationRole::FirstCap };
                            let (Some(rail_edge), profile_edge) = (edges[rim.rail], &sources.profile_edges[rim.profile]) else {
                                continue;
                            };
                            let target = EntityRef::Edge(rim.edge);
                            crate::provenance::record_generated_contribution(&mut result.brep, &profile_body, EntityRef::Edge(profile_edge.edge), target, role)?;
                            crate::provenance::record_generated_contribution(&mut result.brep, &rail_body, EntityRef::Edge(rail_edge), target, role)?;
                            for (from, to) in profile_edge.vertices.into_iter().zip(rim.vertices) {
                                let (Some(from), false) = (from, named.contains(&to)) else { continue };
                                named.push(to);
                                let target = EntityRef::Vertex(to);
                                crate::provenance::record_generated_contribution(&mut result.brep, &profile_body, EntityRef::Vertex(from), target, role)?;
                                crate::provenance::record_generated_contribution(&mut result.brep, &rail_body, EntityRef::Edge(rail_edge), target, role)?;
                            }
                        }
                    }
                    crate::provenance::record_face_junctions(k, &mut result.brep, crate::provenance::LOFT_JUNCTIONS)?;
                } else if path.len() < 2 {
                    for &edge in edges.iter().flatten() {
                        contribute(&mut result.brep, &result.side_faces, source, EntityRef::Edge(edge), GenerationRole::Side)?;
                    }
                    if let [edge] = sources.profile_edges {
                        contribute(&mut result.brep, &result.side_faces, sources.profile.0, EntityRef::Edge(edge.edge), GenerationRole::Side)?;
                    }
                }
            }
        }
        let mut b = result.brep;
        if closed {
            let tol = b.tolerance();
            match stitch_faces(k, &mut b, tol, None, false) {
                Ok(s) if s.lamina_edges != 0 => return Ok(Err(Error::NotSolid)),
                Ok(_) => b.refresh_cached_topology(),
                Err(e) => return Ok(Err(status(e))),
            }
        }
        finish(k, b, expect)
    })?;
    Ok((body, placed, route))
}

/// A skin through `sections` (`SmApiCreateSkinPrimitive`), `degree` (1 to 3) across them.
///
/// # Errors
/// [`Error::Argument`] for a section or number refused; the kernel's status; [`Error::Empty`],
/// [`Error::NotSolid`].
pub fn loft(sections: &[Vec<Curve>], degree: u32, cap: bool) -> Result<Body> {
    loft_with_cap_sources(sections, degree, cap, [None, None])
}

/// Loft with positive cap correspondence from the construction's native start and end lists.
pub fn loft_with_cap_sources(
    sections: &[Vec<Curve>],
    degree: u32,
    cap: bool,
    sources: [Option<(&Body, FaceId)>; 2],
) -> Result<Body> {
    loft_with_section_options(sections, degree, cap, None, sources)
}

/// Planar section offset used to construct the inner and outer pipe boundaries.
#[derive(Clone, Copy)]
pub struct LoftWall {
    /// Negative offsets inset the section; positive offsets extend it outward.
    pub offset: f64,
    /// Round the offset corners with arcs instead of intersecting their tangents.
    pub rounded: bool,
}

/// Loft through the ordered sections and optionally skin actual native planar offset rings.
pub fn loft_with_section_options(
    sections: &[Vec<Curve>],
    degree: u32,
    cap: bool,
    wall: Option<LoftWall>,
    sources: [Option<(&Body, FaceId)>; 2],
) -> Result<Body> {
    loft_with_source_history(sections, degree, cap, wall, sources, &[])
}

/// Carries native cap and single-edge section history through skinning.
pub fn loft_with_source_history(
    sections: &[Vec<Curve>],
    degree: u32,
    cap: bool,
    wall: Option<LoftWall>,
    sources: [Option<(&Body, FaceId)>; 2],
    single_edges: &[(&Body, solidcore::EdgeId)],
) -> Result<Body> {
    let edges: Vec<_> = single_edges.iter().copied().map(Some).collect();
    loft_with_ordered_source_history(sections, degree, cap, wall, sources, &edges)
}

// The skin receipt identifies a specific natural rim and its ordered section edge.
// Validate the unchanged section endpoints as a unique pairing within that receipt.
fn record_loft_rim_endpoints(
    source: &Brep,
    source_edge: solidcore::EdgeId,
    result: &mut Brep,
    result_edge: solidcore::EdgeId,
    role: solidcore::geom::object::GenerationRole,
) -> solidcore::Result<()> {
    use solidcore::EntityRef;
    use solidcore::topology::{edge, vertex};

    let [Some(source_first), Some(source_last)] = edge::vertices(source, source_edge, None)?[..] else {
        return Ok(());
    };
    let [Some(result_first), Some(result_last)] = edge::vertices(result, result_edge, None)?[..] else {
        return Ok(());
    };
    if source_first == source_last || result_first == result_last {
        return Ok(());
    }
    let matches = |from, to| -> solidcore::Result<bool> {
        let start = vertex::point(source, from)?;
        let end = vertex::point(result, to)?;
        let tolerance = vertex::tolerance(source, from)? + vertex::tolerance(result, to)?;
        Ok(start.distance(end) <= tolerance)
    };
    let checks = (
        matches(source_first, result_first)?,
        matches(source_first, result_last)?,
        matches(source_last, result_first)?,
        matches(source_last, result_last)?,
    );
    let pairing = match checks {
        (true, false, false, true) => [(source_first, result_first), (source_last, result_last)],
        (false, true, true, false) => [(source_first, result_last), (source_last, result_first)],
        _ => return Ok(()),
    };
    for (from, to) in pairing {
        crate::provenance::record_generated_contribution(
            result,
            source,
            EntityRef::Vertex(from),
            EntityRef::Vertex(to),
            role,
        )?;
    }
    Ok(())
}

/// Carries native cap and certified ordered input-edge correspondence through skinning.
pub fn loft_with_ordered_source_history(
    sections: &[Vec<Curve>],
    degree: u32,
    cap: bool,
    wall: Option<LoftWall>,
    sources: [Option<(&Body, FaceId)>; 2],
    section_edges: &[Option<(&Body, solidcore::EdgeId)>],
) -> Result<Body> {
    use solidcore::geom::object::{ConstructionHistory, GenerationRole};
    use solidcore::EntityRef;
    if sections.len() < 2 || sections.len() > MAX_CURVES || !(1..=3).contains(&degree) {
        return Err(Error::Argument);
    }
    making("loft", |k| {
        if sections
            .iter()
            .any(|s| s.is_empty() || s.len() > MAX_CURVES)
        {
            return Ok(Err(Error::Argument));
        }
        let mut curves = Vec::new();
        let mut counts = Vec::with_capacity(sections.len());
        let mut prepared_sources = Vec::new();
        let sources_are_aligned = sections.iter().map(Vec::len).sum::<usize>() == section_edges.len();
        if let Some(wall) = wall {
            if !wall.offset.is_finite() || wall.offset == 0.0 {
                return Ok(Err(Error::Argument));
            }
            let mut start = 0;
            for section in sections {
                let made = parsed!(parse(k, section));
                let offset = loft_offset_ring(k, &made.curves, wall)?;
                if sources_are_aligned {
                    let source_edges = &section_edges[start..start + section.len()];
                    let sources = match made.curves.as_slice() {
                        [profile] => circular_loft_sources(profile, &offset, source_edges[0]).map(Vec::from),
                        profile => {
                            match planar_loft_sources(k, profile, &offset, source_edges, wall.offset) {
                                Ok(sources) => sources,
                                Err(error @ SolidError::Cancelled { .. }) => return Err(error),
                                Err(_) => None,
                            }
                        }
                        _ => None,
                    };
                    if let Some(sources) = sources {
                        prepared_sources.extend(sources);
                    } else {
                        prepared_sources.extend(offset.iter().map(|_| None));
                    }
                }
                start += section.len();
                counts.push(offset.len());
                curves.extend(offset);
            }
        } else {
            let all: Vec<Curve> = sections.iter().flatten().cloned().collect();
            curves = parsed!(parse(k, &all)).curves;
            counts.extend(sections.iter().map(Vec::len));
            prepared_sources.extend(section_edges.iter().map(|source| {
                source.map(|(body, edge)| LoftSectionEdge { body, edge, displaced: false, corner: None })
            }));
        }
        let refs: Vec<_> = curves.iter().map(Some).collect();
        let mut record = |brep: &mut Brep, patches: &[SkinPatchSource]| {
            for patch in patches {
                let selected = patch.curves
                    .iter()
                    .map(|&slot| prepared_sources.get(slot).copied().flatten())
                    .collect::<Option<Vec<_>>>();
                if let Some(selected) = selected.filter(|sources| {
                    sources.iter().all(|source| {
                        source.body.lock()
                            .find_attribute(source.occurrence(), solidcore::geom::attribute::ids::OPERATION_HISTORY)
                            .is_some()
                    })
                }) {
                    for source in selected {
                        source.contribute(brep, EntityRef::Face(patch.face), GenerationRole::Side)?;
                    }
                }
                for rim in patch.rims.iter().flatten() {
                    let Some(source) = prepared_sources.get(rim.curve).copied().flatten() else {
                        continue;
                    };
                    for target in [Some(rim.edge), rim.cap_edge].into_iter().flatten() {
                        source.contribute(brep, EntityRef::Edge(target), rim.role)?;
                        if !source.displaced {
                            record_loft_rim_endpoints(&source.body.lock(), source.edge, brep, target, rim.role)?;
                        }
                    }
                }
            }
            Ok(())
        };
        let has_history = prepared_sources.len() == refs.len() && prepared_sources.iter().any(Option::is_some);
        let history = has_history.then_some(&mut record as &mut _);
        match create_skin_primitive_with_history(k, &counts, &refs, degree as usize, cap, history) {
            Ok(mut result) => {
                for ((faces, source), role) in [
                    (&result.start_faces, sources[0]),
                    (&result.end_faces, sources[1]),
                ]
                .into_iter()
                .zip([GenerationRole::FirstCap, GenerationRole::LastCap])
                {
                    let Some((body, source_face)) = source else {
                        continue;
                    };
                    let source = body.lock();
                    if !source.attribute_store().has_operation_history() {
                        continue;
                    }
                    for &face in faces {
                        result.brep.record_new_operation_history(
                            &source,
                            EntityRef::Face(source_face),
                            EntityRef::Face(face),
                            ConstructionHistory::Generated(role),
                        )?;
                    }
                }
                if wall.is_none() && sections.iter().all(|section| section.len() == 1) {
                    if let [side] = result.side_faces.as_slice() {
                        for (body, edge) in section_edges.iter().flatten() {
                            crate::provenance::record_generated_contribution(
                                &mut result.brep,
                                &body.lock(),
                                EntityRef::Edge(*edge),
                                EntityRef::Face(*side),
                                GenerationRole::Side,
                            )?;
                        }
                    }
                }
                if result.brep.attribute_store().has_operation_history() {
                    crate::provenance::record_face_junctions(k, &mut result.brep, crate::provenance::LOFT_JUNCTIONS)?;
                }
                finish(
                    k,
                    result.brep,
                    if cap { Expect::SOLID } else { Expect::FACES },
                )
            }
            Err(e) => Ok(Err(status(e))),
        }
    })
}

fn loft_offset_ring(
    k: &mut Kernel,
    curves: &[KCurve],
    wall: LoftWall,
) -> solidcore::Result<Vec<KCurve>> {
    use solidcore::nurbs::b_spline_surface_n_lib::p2::OrientType;
    use solidcore::primitive::primitive_creation::p1::offset_profile;
    use solidcore::topology::face::p2::{create_curves_from_face, loops};
    let mut ring = offset_profile(
        k,
        curves,
        1e-7,
        wall.offset.abs(),
        if wall.offset < 0.0 { 1 } else { 2 },
        wall.rounded,
        true,
    )?;
    let invalid = || {
        SolidError::invalid_input(
            "loft",
            "the offset must make one planar ring with two boundaries",
        )
    };
    let [face] = ring.face_list() else {
        return Err(invalid());
    };
    let face = *face;
    if loops(&ring, face, false, None)?.len() != 2 {
        return Err(invalid());
    }
    create_curves_from_face(k, &mut ring, face, OrientType::Same, true, false)?
        .curves_3d
        .ok_or_else(invalid)
}

/// A pyramid from the planar `section` (one closed loop of lines, in order) to `apex` (off the
/// section's plane): the base and a triangle on each line, stitched and oriented.
///
/// # Errors
/// [`Error::Argument`] for a section that is not one closed loop of lines, or an apex not
/// proved off its plane; the kernel's status; [`Error::Empty`], [`Error::NotSolid`].
pub fn loft_to_point(section: &[Curve], apex: [f64; 3]) -> Result<Body> {
    if !coord_ok(&apex) {
        return Err(Error::Argument);
    }
    making("loft_to_point", |k| {
        let made = parsed!(parse(k, section));
        let curves = &made.curves;
        if curves.len() < 3 || !path::closed_loop(k, curves, 1e-6)?.is_yes() {
            return Ok(Err(Error::Argument));
        }
        let mut corners = Vec::new();
        for c in curves {
            if !matches!(c.kind(), CurveKind::Line(_)) {
                return Ok(Err(Error::Argument));
            }
            corners.push(c.ends(k)?.start);
        }
        let top: Point3 = v3(apex);
        match path::point_off_plane_of(k, curves, top, 1e-9) {
            Ok(v) if v.is_yes() => {}
            _ => return Ok(Err(Error::Argument)),
        }
        let mut b = new_brep(k, USE_DEFAULT, USE_DEFAULT)?;
        let region = b.infinite_region();
        let tol = 1e-6;
        let built = build_faces(&mut b, |b, fenv| -> Out<()> {
            let mut face =
                |b: &mut Brep, fenv: &mut FaceBuildEnv<'_, '_>, pts: &[Point3]| -> Out<()> {
                    let mut edges = Vec::new();
                    for (i, &p) in pts.iter().enumerate() {
                        let q = pts.get(i + 1).or_else(|| pts.first()).copied().unwrap_or(p);
                        edges.push(KCurve::from(called(Line::create_line_segment(
                            3, p, q, None,
                        ))?));
                    }
                    called(create_planar_face_with_3d_curves(
                        k, b, region, &edges, tol, fenv,
                    ))
                    .map(|_| ())
                };
            face(b, fenv, &corners)?;
            for (i, &p) in corners.iter().enumerate() {
                let q = corners
                    .get(i + 1)
                    .or_else(|| corners.first())
                    .copied()
                    .unwrap_or(p);
                face(b, fenv, &[p, q, top])?;
            }
            Ok(())
        });
        if let Err(e) = built {
            return Ok(Err(e));
        }
        if let Err(e) = stitch_and_orient(k, &mut b, &StitchAndOrientOptions::default()) {
            return Ok(Err(status(e)));
        }
        b.refresh_cached_topology();
        finish(k, b, Expect::SOLID)
    })
}

/// Each station map finite, its translation within [`MAX_COORD`], its rows shorter than 1e6,
/// and proved regular to 1e-9 of its rows' lengths' product.
fn maps_ok(stations: &[Affine]) -> bool {
    stations.iter().all(|s| {
        let t = s.transform();
        coord_ok(&s.t) && t.row_lengths().iter().all(|&l| l < 1e6) && t.is_regular(1e-9).is_yes()
    })
}

/// The profile placed by each station (an affine map, carried exactly by its control points),
/// its sections skinned through (cubic across them or as high as their number allows), the
/// ends capped, or joined by `SmApiStitchIntoSolid`.
///
/// # Errors
/// [`Error::Argument`] for a station or curve list refused; the kernel's status;
/// [`Error::Empty`], [`Error::NotSolid`].
pub fn sweep_stations(profile: &[Curve], stations: &[Affine], end: Ends) -> Result<Body> {
    if !(2..=MAX_STATIONS).contains(&stations.len()) {
        return Err(Error::Argument);
    }
    making("sweep_stations", |k| {
        if !maps_ok(stations) {
            return Ok(Err(Error::Argument));
        }
        let made = parsed!(parse(k, profile));
        if made.curves.len().saturating_mul(stations.len()) > MAX_STATION_CURVES {
            return Ok(Err(Error::Argument));
        }
        let mut sections = Vec::new();
        let mut counts = Vec::new();
        for s in stations {
            let t = s.transform();
            for c in &made.curves {
                let Some(b) = bspline(c)? else {
                    return Ok(Err(Error::Argument));
                };
                match b.affine_image(&t) {
                    Ok((image, _)) => sections.push(KCurve::from(image)),
                    Err(e) => return Ok(Err(argument_or_status(e))),
                }
            }
            counts.push(made.curves.len());
        }
        let degree = (stations.len() - 1).min(3);
        let refs: Vec<Option<&KCurve>> = sections.iter().map(Some).collect();
        let mut r = match create_skin_primitive(k, &counts, &refs, degree, end == Ends::Capped) {
            Ok(r) => r.brep,
            Err(e) => return Ok(Err(status(e))),
        };
        if end == Ends::Joined {
            match api_stitch_into_solid(k, Some(&mut r)) {
                Ok(s) if s.produces_a_solid => {}
                Ok(_) => return Ok(Err(Error::NotSolid)),
                Err(e) => return Ok(Err(status(e))),
            }
        }
        finish(
            k,
            r,
            if end == Ends::Open {
                Expect::FACES
            } else {
                Expect::SOLID
            },
        )
    })
}

/// The screw sweep of `profile` about the axis through `origin` along `axis`: `turns` turns
/// rising `pitch` each, the walls within `tolerance` of their screw surfaces, capped; with a
/// `law`, the section moved off the axis by the piecewise linear offset of its (turn, offset)
/// pairs as it turns (`sweep::screw`).
///
/// # Errors
/// [`Error::Argument`] for a number, law or curve list refused (and the kernel's refusals of
/// them); the kernel's status; [`Error::Empty`], [`Error::NotSolid`].
pub fn screw_sweep(
    profile: &[Curve],
    origin: [f64; 3],
    axis: [f64; 3],
    pitch: f64,
    turns: f64,
    law: Option<&[(f64, f64)]>,
    tolerance: f64,
) -> Result<Body> {
    let ok = coord_ok(&origin)
        && pitch.is_finite()
        && pitch.abs() > 1e-6
        && pitch.abs() < MAX_COORD
        && turns.is_finite()
        && (1e-3..=SCREW_MAX_TURNS).contains(&turns)
        && tolerance.is_finite()
        && (1e-6..1e3).contains(&tolerance);
    if !ok {
        return Err(Error::Argument);
    }
    if let Some(law) = law {
        if law.is_empty()
            || law.len() > SCREW_MAX_LAW
            || !law.iter().all(|(t, o)| t.is_finite() && o.is_finite())
        {
            return Err(Error::Argument);
        }
        for (i, (t, o)) in law.iter().enumerate() {
            let ascending = i == 0 || law.get(i - 1).is_some_and(|(p, _)| t > p);
            if !(*t >= 0.0 && *t <= turns) || !ascending || !(o.abs() < MAX_COORD) {
                return Err(Error::Argument);
            }
        }
    }
    let call = if law.is_some() {
        "screw_sweep_radial"
    } else {
        "screw_sweep"
    };
    making(call, |k| {
        let made = parsed!(parse(k, profile));
        let built = match law {
            None => screw::screw_sweep_body(
                k,
                &made.curves,
                v3(origin),
                v3(axis),
                pitch,
                turns,
                tolerance,
            ),
            Some(l) => screw::screw_sweep_radial_body(
                k,
                &made.curves,
                v3(origin),
                v3(axis),
                pitch,
                turns,
                l,
                tolerance,
            ),
        };
        match built {
            Ok(b) => finish(k, b, Expect::SOLID),
            Err(e) => Ok(Err(argument_or_status(e))),
        }
    })
}

/// `c` as the NURBS it is, with its interval; [`Error::Unsupported`] for a curve that is no
/// B-spline or whose knots are not clamped.
fn put_curve(c: &KCurve) -> solidcore::Result<Out<(Curve, [f64; 2])>> {
    let Some(b) = bspline(c)? else {
        return Ok(Err(Error::Unsupported("a curve that is no B-spline")));
    };
    let can = b.canonical()?;
    let degree = can.degree;
    let count = can.control_points.len();
    let mut knots = Vec::new();
    for (&u, &m) in can.knots.iter().zip(&can.knot_multiplicities) {
        knots.extend(std::iter::repeat_n(u, m));
    }
    let clamped = can.knot_multiplicities.first().is_some_and(|&m| m > degree)
        && can.knot_multiplicities.last().is_some_and(|&m| m > degree);
    if !(1..=CURVE_MAX_DEGREE).contains(&degree)
        || count < degree + 1
        || count > CURVE_MAX_POINTS
        || knots.len() != count + degree + 1
        || !clamped
    {
        return Ok(Err(Error::Unsupported(
            "a curve whose degree, points or knots are out of range or not clamped",
        )));
    }
    let points = can
        .control_points
        .iter()
        .enumerate()
        .map(|(i, p)| [p.x, p.y, p.z, can.weights.get(i).copied().unwrap_or(1.0)])
        .collect();
    let ivl = c.natural_interval();
    Ok(Ok((
        Curve::Nurbs {
            degree,
            points,
            knots,
        },
        [ivl.min(), ivl.max()],
    )))
}

/// The kernel face of `b` that record index `i` names through `order` (the [`Order`] of `b`'s
/// record): an index past the record's faces, or one naming a face `b` does not have (an
/// order taken before an edit removed it), is [`Error::Argument`].
fn face_of(b: &Brep, order: &Order, i: usize) -> Result<FaceId> {
    let f = order::face(order, i)?;
    if b.face_list().contains(&f) {
        Ok(f)
    } else {
        Err(Error::Argument)
    }
}

/// The curve tolerance of [`project_curves`] and [`face_section`].
fn tolerance_ok(tolerance: f64) -> bool {
    tolerance.is_finite() && (1e-9..1e3).contains(&tolerance)
}

/// `curves` projected along `direction` (any length; from them toward the face) onto record
/// face `face` of `body` (through `order`, its record's [`Order`]:
/// `SmBrep::CreateParallelProjectionCurves` on that face), each within `tolerance` of the true
/// projection, as NURBS with their intervals.
///
/// # Errors
/// [`Error::Argument`] for a number or curve list refused, or an index past the record's faces
/// or naming a face the body does not have; the kernel's status;
/// [`Error::Empty`] when nothing projects.
pub fn project_curves(
    body: &Body,
    order: &Order,
    face: usize,
    curves: &[Curve],
    direction: [f64; 3],
    tolerance: f64,
) -> Result<Vec<(Curve, [f64; 2])>> {
    if !direction.iter().all(|x| x.is_finite()) || !tolerance_ok(tolerance) {
        return Err(Error::Argument);
    }
    with_body("project_curves", body, |k, b| {
        let given = parsed!(parse(k, curves));
        let face = parsed!(face_of(b, order, face));
        let faces = [face];
        let opts = ParallelProjectionOptions {
            approx_tol_3d: Some(tolerance),
            subset_faces: Some(&faces),
            want_3d: true,
            ..ParallelProjectionOptions::default()
        };
        let mut out = Vec::new();
        for c in &given.curves {
            // a line, an arc and a B-spline are their own root curve, and go in as themselves
            if !matches!(
                c.kind(),
                CurveKind::BSpline(_) | CurveKind::Line(_) | CurveKind::Ellipse(_)
            ) {
                return Ok(Err(Error::Argument));
            }
            let projected = match directed::project_along(k, b, c, v3(direction), &opts) {
                Ok(m) => m.curves_3d.unwrap_or_default(),
                Err(e) => return Ok(Err(directed_or_status(e))),
            };
            for m in &projected {
                match put_curve(m)? {
                    Ok(x) => out.push(x),
                    Err(e) => return Ok(Err(e)),
                }
            }
        }
        Ok(if out.is_empty() {
            Err(Error::Empty)
        } else {
            Ok(out)
        })
    })?
}

/// The section of record face `face` of `body` (through `order`, its record's [`Order`]) by the
/// plane through `plane_point` square to `plane_normal` (any length), as NURBS with their
/// intervals.
///
/// # Errors
/// [`Error::Argument`] for a number refused, or an index past the record's faces or naming a
/// face the body does not have; the kernel's status;
/// [`Error::Unsupported`] when the kernel does not say which face each curve lies on;
/// [`Error::Empty`] when the plane misses the face.
pub fn face_section(
    body: &Body,
    order: &Order,
    face: usize,
    plane_point: [f64; 3],
    plane_normal: [f64; 3],
    tolerance: f64,
) -> Result<Vec<(Curve, [f64; 2])>> {
    if !plane_point
        .iter()
        .chain(&plane_normal)
        .all(|x| x.is_finite())
        || !tolerance_ok(tolerance)
    {
        return Err(Error::Argument);
    }
    with_body("face_section", body, |k, b| {
        let face = parsed!(face_of(b, order, face));
        // UV curves are asked for, so the classify is forced: an analytic face's intersector
        // makes none, and without it the trim drops the whole section (solidcore#1769).
        let opts = PlanarSectionOptions {
            approx_tol_3d: Some(tolerance),
            outputs: SectionOutputs {
                curves_3d: true,
                uv_curves: true,
                faces: true,
            },
            force_uv_classify: true,
            ..PlanarSectionOptions::default()
        };
        let made = match directed::section_square_to(k, b, v3(plane_point), v3(plane_normal), &opts)
        {
            Ok(m) => m,
            Err(e) => return Ok(Err(directed_or_status(e))),
        };
        let curves = made.curves_3d.unwrap_or_default();
        let faces = made.faces.unwrap_or_default();
        if faces.len() != curves.len() {
            return Ok(Err(Error::Unsupported(
                "the kernel does not say which face each section curve lies on",
            )));
        }
        let mut out = Vec::new();
        for (c, &f) in curves.iter().zip(&faces) {
            if f == face {
                match put_curve(c)? {
                    Ok(x) => out.push(x),
                    Err(e) => return Ok(Err(e)),
                }
            }
        }
        Ok(if out.is_empty() {
            Err(Error::Empty)
        } else {
            Ok(out)
        })
    })?
}

#[cfg(test)]
mod tests {
    //! Tests for profile-segment placement and the loft it feeds.

    use super::*;
    use solidcore_record::profile::Seg2;

    /// The four lines of a square profile with the given half-width, in order.
    fn square(half: f64) -> Vec<Seg2> {
        let p = [
            solidcore_record::Vec2::new(-half, -half),
            solidcore_record::Vec2::new(half, -half),
            solidcore_record::Vec2::new(half, half),
            solidcore_record::Vec2::new(-half, half),
        ];
        (0..4)
            .map(|i| Seg2::Line {
                a: p[i],
                b: p[(i + 1) % 4],
            })
            .collect()
    }

    /// A profile line and arc take the plane's origin, axes and normal.
    #[test]
    fn a_profile_line_and_arc_place_on_the_plane() {
        let line = Curve::from_seg2(
            &Seg2::Line {
                a: solidcore_record::Vec2::new(0.0, 0.0),
                b: solidcore_record::Vec2::new(2.0, 0.0),
            },
            &solidcore_record::Plane::XY,
        )
        .expect("line");
        assert!(matches!(
            line,
            Curve::Line {
                start: [0.0, 0.0, 0.0],
                end: [2.0, 0.0, 0.0]
            }
        ));

        let arc = Curve::from_seg2(
            &Seg2::Arc {
                center: solidcore_record::Vec2::new(0.0, 0.0),
                radius: 1.0,
                start: 0.0,
                sweep: std::f64::consts::FRAC_PI_2,
            },
            &solidcore_record::Plane::XY,
        )
        .expect("arc");
        let Curve::Arc {
            axis, start, end, ..
        } = arc
        else {
            panic!("arc");
        };
        assert_eq!(axis, [0.0, 0.0, 1.0]);
        assert!((end - start - std::f64::consts::FRAC_PI_2).abs() < 1.0e-12);
    }

    /// Cubic, conic and higher Bézier segments become NURBS curves.
    #[test]
    fn curved_profile_segments_become_nurbs() {
        let v = |x, y| solidcore_record::Vec2::new(x, y);
        let cubic = Curve::from_seg2(
            &Seg2::Cubic {
                p0: v(0.0, 0.0),
                p1: v(1.0, 0.0),
                p2: v(1.0, 1.0),
                p3: v(0.0, 1.0),
            },
            &solidcore_record::Plane::XY,
        )
        .expect("cubic");
        let Curve::Nurbs {
            degree,
            points,
            knots,
        } = cubic
        else {
            panic!("cubic is a NURBS");
        };
        assert_eq!(degree, 3);
        assert_eq!(points.len(), 4);
        assert_eq!(knots, [0.0, 0.0, 0.0, 0.0, 1.0, 1.0, 1.0, 1.0]);
        assert_eq!(points[1], [1.0, 0.0, 0.0, 1.0]);

        let conic = Curve::from_seg2(
            &Seg2::Conic {
                a: v(0.0, 0.0),
                apex: v(1.0, 1.0),
                b: v(2.0, 0.0),
                w: 0.5,
            },
            &solidcore_record::Plane::XY,
        )
        .expect("conic");
        let Curve::Nurbs {
            degree,
            points,
            knots,
        } = conic
        else {
            panic!("conic is a NURBS");
        };
        assert_eq!(degree, 2);
        assert_eq!(points[1], [1.0, 1.0, 0.0, 0.5]);
        assert_eq!(knots, [0.0, 0.0, 0.0, 1.0, 1.0, 1.0]);
        // At t = 1/2 the rational quadratic's Euclidean point is
        // (a + 2 w apex + b) / (2 + 2 w), with the ends at weight 1.
        let at = |index: usize| points[index][..3].to_vec();
        let weight = points[1][3];
        let mid = [
            (at(0)[0] + 2.0 * weight * at(1)[0] + at(2)[0]) / (2.0 + 2.0 * weight),
            (at(0)[1] + 2.0 * weight * at(1)[1] + at(2)[1]) / (2.0 + 2.0 * weight),
            (at(0)[2] + 2.0 * weight * at(1)[2] + at(2)[2]) / (2.0 + 2.0 * weight),
        ];
        assert!((mid[0] - 1.0).abs() < 1.0e-12);
        assert!((mid[1] - 1.0 / 3.0).abs() < 1.0e-12);

        let mut bezier_points = [v(0.0, 0.0); solidcore_record::MAX_BEZIER_CTRL];
        for (index, point) in bezier_points.iter_mut().enumerate().take(5) {
            *point = v(index as f64, 0.0);
        }
        let bezier = Curve::from_seg2(
            &Seg2::Bezier {
                n: 4,
                p: bezier_points,
            },
            &solidcore_record::Plane::XY,
        )
        .expect("bezier");
        let Curve::Nurbs {
            degree,
            points,
            knots,
        } = bezier
        else {
            panic!("bezier is a NURBS");
        };
        assert_eq!(degree, 4);
        assert_eq!(points.len(), 5);
        assert_eq!(points[4], [4.0, 0.0, 0.0, 1.0]);
        assert_eq!(knots.len(), 10);

        assert!(Curve::from_seg2(
            &Seg2::Bezier {
                n: 0,
                p: bezier_points,
            },
            &solidcore_record::Plane::XY,
        )
        .is_none());
        assert!(Curve::from_seg2(
            &Seg2::Conic {
                a: v(0.0, 0.0),
                apex: v(1.0, 1.0),
                b: v(2.0, 0.0),
                w: 0.0,
            },
            &solidcore_record::Plane::XY,
        )
        .is_none());
    }

    /// Two square profile sections loft into the expected closed box.
    #[test]
    fn two_profile_sections_loft_to_a_closed_box() {
        let lower: Vec<Curve> = square(2.0)
            .iter()
            .map(|s| Curve::from_seg2(s, &solidcore_record::Plane::XY).expect("lower"))
            .collect();
        let upper: Vec<Curve> = square(2.0)
            .iter()
            .map(|s| {
                Curve::from_seg2(
                    s,
                    &solidcore_record::Plane {
                        origin: solidcore_record::Vec3::new(0.0, 0.0, 6.0),
                        ..solidcore_record::Plane::XY
                    },
                )
                .expect("upper")
            })
            .collect();
        let body = loft(&[lower, upper], 1, true).expect("loft");
        assert_eq!(body.counts().expect("counts"), [6, 12, 8]);
        assert!((body.volume(1.0e-3).expect("volume") - 96.0).abs() < 1.0e-6);
    }
    /// Only the whole sweep's ends are caps; a rim shared by two pieces of a segmented Follow
    /// sweep is an intermediate cross section.
    #[test]
    fn segment_joint_rims_are_cross_sections_not_caps() {
        use crate::provenance::{Entity, GenerationRole, HistoryOperand, HistoryRelation, HistoryRow};
        use solidcore::sweep::api_brep::LinearSweepCurveSource;
        use solidcore::topology::{edge, face::p4, vertex};

        // The x = 0 face of a unit box is the profile; the path runs 4 along x, then a
        // quarter turn about z through (4, 2, 0).
        let source = Body::seeded_box([0.0; 3], [1.0; 3]).expect("box");
        let order = source.inspection_order().expect("order").expect("seeded");
        let index = (0..order.faces.len())
            .find(|i| {
                let (lo, hi) = source
                    .bounds_for_order(&order, &[*i], &[], &[])
                    .expect("bounds")
                    .expect("face");
                lo[0].abs() < 1e-8 && hi[0].abs() < 1e-8
            })
            .expect("x = 0 face");
        source.seed_operation_history(&order, 1).expect("seed");
        let profile_face = order.faces[index];
        let (profile, sources) = {
            let brep = source.lock();
            let ids = p4::edges(&brep, profile_face, None, false, None).expect("edges");
            let mut curves = Vec::new();
            for &id in &ids {
                let ends = edge::vertices(&brep, id, None).expect("ends");
                let at = |v: Option<solidcore::VertexId>| {
                    let p = vertex::point(&brep, v.expect("vertex")).expect("point");
                    [p.x, p.y, p.z]
                };
                curves.push(Curve::Line {
                    start: at(ends[0]),
                    end: at(ends[1]),
                });
            }
            let sources: Vec<_> = ids.into_iter().map(LinearSweepCurveSource::unoriented).collect();
            (curves, sources)
        };
        let path = vec![
            Curve::Line {
                start: [0.0; 3],
                end: [4.0, 0.0, 0.0],
            },
            Curve::Arc {
                center: [4.0, 2.0, 0.0],
                axis: [0.0, 0.0, 1.0],
                reference: [0.0, -1.0, 0.0],
                radius: 2.0,
                start: 0.0,
                end: core::f64::consts::FRAC_PI_2,
            },
        ];
        let rail_edges = [None, None];
        let (result, _, route) = sweep_placed_with_history(
            &profile,
            &path,
            SweepFrame::Follow,
            true,
            Some(SweepHistorySources {
                profile: (&source, Some(profile_face)),
                profile_edges: &sources,
                rail: (&source, &rail_edges),
            }),
        )
        .expect("sweep");
        assert_eq!(route, SweepRoute::Segments);
        let result_order = result.inspection_order().expect("order").expect("order");
        let mapping = result
            .read_operation_history(&result_order, &[HistoryOperand::direct(1)])
            .expect("history");
        // Rim roles follow the station each rim lies at. The start and end rims are `Partial` rows
        // (their cap faces are built apart from the walls), the joint rims are `Known`; every one
        // keeps the role links of the piece sweep that made it through the stitch.
        let rims: Vec<(Vec<[f64; 3]>, Vec<GenerationRole>)> = {
            let brep = result.lock();
            mapping
                .edges
                .iter()
                .enumerate()
                .filter_map(|(i, row)| {
                    let (HistoryRow::Created { links, .. }
                    | HistoryRow::Known(links)
                    | HistoryRow::Partial(links)) = row
                    else {
                        return None;
                    };
                    let roles: Vec<_> = links
                        .iter()
                        .filter(|l| l.kind == Entity::Edge)
                        .filter_map(|l| match l.relation {
                            HistoryRelation::Generated(role) => Some(role),
                            _ => None,
                        })
                        .collect();
                    if roles.is_empty() {
                        return None;
                    }
                    let ends = edge::vertices(&brep, result_order.edges[i], None).expect("ends");
                    let points = ends
                        .iter()
                        .map(|v| {
                            let p = vertex::point(&brep, v.expect("vertex")).expect("point");
                            [p.x, p.y, p.z]
                        })
                        .collect();
                    Some((points, roles))
                })
                .collect()
        };
        let rims_where = |on: &dyn Fn(&[f64; 3]) -> bool| -> Vec<&Vec<GenerationRole>> {
            rims.iter()
                .filter(|(points, _)| points.iter().all(|p| on(p)))
                .map(|(_, roles)| roles)
                .collect()
        };
        let start = rims_where(&|p| p[0].abs() < 1e-8);
        let joint = rims_where(&|p| (p[0] - 4.0).abs() < 1e-8);
        let end = rims_where(&|p| (p[1] - 2.0).abs() < 1e-8);
        assert_eq!(rims.len(), 12, "every linked rim lies at the start, the joint or the end");
        assert_eq!(start.len(), 4);
        assert!(start.iter().all(|roles| roles.iter().all(|r| *r == GenerationRole::FirstCap)));
        assert_eq!(joint.len(), 4);
        assert!(joint.iter().all(|roles| roles.iter().all(|r| *r == GenerationRole::CrossSection)));
        assert_eq!(end.len(), 4);
        assert!(end.iter().all(|roles| roles.iter().all(|r| *r == GenerationRole::LastCap)));
        // Topology is unchanged: a box-section rod along a line and a quarter turn.
        assert_eq!(result.counts().expect("counts"), [10, 20, 12]);
    }
}
