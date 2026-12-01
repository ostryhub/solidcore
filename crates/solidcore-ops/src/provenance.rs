//! The provenance hook: data an application attaches to faces and edges, which the kernel's
//! operations carry through their edits as SMLib's `SmAObject::Notify` does. A face or edge cut
//! in two hands it to both pieces, two merged into one hand theirs to the result, a copy carries
//! it, and where a boolean finds one operand's entity lying on the other's the survivor gets it.
//!
//! What the data is and how it joins is the application's ([`Provenance`]); ops only stores it on
//! the kernel's attribute store and calls the application's rule at each event. An application's
//! construction history is built on it.

use solidcore::geom::attribute::ids;
use solidcore::geom::attribute::{
    ApplicationValue, Attribute, AttributeHandlers, AttributeValue, AttributeView, Behavior,
    ObjectKey, Placement,
};
use solidcore::{Brep, EntityRef};

mod operation_history;
pub(crate) use operation_history::{SourceCylinders, capture_source_cylinders, record_cylinder_continuations, SourcePlanes, capture_source_planes, record_face_junctions, record_trimmed_planar_supports, BLEND_JUNCTIONS, LOFT_JUNCTIONS, SHELL_JUNCTIONS, record_offset_topology, record_opening_boundaries, record_retained_union_edges};

pub(crate) use operation_history::record_generated_contribution;
pub(crate) use operation_history::{has_history_tag, record_generated_path};

pub use operation_history::{
    ConstructionStage, HistoryAddress, HistoryLink, HistoryOperand, HistoryRelation, HistoryRow,
    HistoryStage, OperationHistory, SplitBranch,
};
pub use solidcore::geom::object::{ConstructionHistory, GenerationRole};

/// An application's provenance data and its rules for the kernel's edits. Each rule returns what
/// the entity it names carries afterwards: `Some` replaces what it carried (`None` there before
/// means it carried none), `None` leaves it as it was.
pub trait Provenance: Clone + PartialEq + std::fmt::Debug + Send + Sync + 'static {
    /// The attribute id this data is stored under, above the kernel's own (`ids::USER_1`
    /// and up); one id per kind of data an application attaches.
    const ID: u64;

    #[doc(hidden)]
    const HISTORY_KEY: Option<operation_history::HistoryAttributeKey> = None;

    /// `self` was on an entity cut in two; `child` is one piece and what it carries now.
    fn split(&self, child: Option<&Self>) -> Option<Self>;

    /// `self` was on one of two entities merged into one; `result` is what the survivor carries
    /// now (the survivor may be the other entity, or this one).
    fn merge(&self, result: Option<&Self>) -> Option<Self>;

    /// `self` was on an entity found lying on another, which survives; `onto` is what that one
    /// carries now.
    fn coincident(&self, onto: Option<&Self>) -> Option<Self>;

    /// Both split results read the pre-event payload. Default retains ordinary attribute behavior.
    fn split_pair(
        &self,
        children: [Option<&Self>; 2],
        retained: [bool; 2],
        _distinct: bool,
    ) -> [Option<Self>; 2] {
        std::array::from_fn(|i| {
            if retained[i] {
                None
            } else {
                self.split(children[i])
            }
        })
    }

    /// Supplies both input values, even when one is the survivor.
    fn merge_pair(
        &self,
        sources: [Option<&Self>; 2],
        retained: [bool; 2],
        result: Option<&Self>,
        _distinct: bool,
    ) -> Option<Self> {
        let mut merged = None;
        for (source, stays) in sources.into_iter().zip(retained) {
            if stays {
                continue;
            }
            if let Some(next) = source.and_then(|value| value.merge(merged.as_ref().or(result))) {
                merged = Some(next);
            }
        }
        merged
    }

    /// Construction events are opt-in, independent of ordinary copy behavior.
    fn constructed(&self, _relation: ConstructionHistory, _target: Option<&Self>) -> Option<Self> {
        None
    }

    /// A generated occurrence with jointly required sources and an optional prior target.
    fn constructed_inputs(
        &self,
        _sources: &[Option<&Self>],
        _target: Option<&Self>,
        _role: GenerationRole,
    ) -> Option<Self> {
        None
    }
}

/// The lowest [`Provenance::ID`] an application may take.
pub const FIRST_ID: u64 = ids::USER_1;

/// `P::ID` is an application's, checked when the code using `P` is compiled.
struct ApplicationId<P>(std::marker::PhantomData<P>);

impl<P: Provenance> ApplicationId<P> {
    const OK: () = assert!(
        P::ID >= FIRST_ID || (P::ID == ids::OPERATION_HISTORY && P::HISTORY_KEY.is_some()),
        "a provenance ID below ids::USER_1 is the kernel's"
    );
}

/// The attribute id `P`'s data is stored under, [`Provenance::ID`], checked when the code using
/// it is compiled: an ID below [`FIRST_ID`] is the kernel's and does not build.
///
/// ```
/// # use solidcore_ops::provenance::{id, Provenance, FIRST_ID};
/// # #[derive(Clone, PartialEq, Debug)]
/// # struct Mine;
/// # impl Provenance for Mine {
/// #     const ID: u64 = FIRST_ID;
/// #     fn split(&self, _: Option<&Self>) -> Option<Self> { None }
/// #     fn merge(&self, _: Option<&Self>) -> Option<Self> { None }
/// #     fn coincident(&self, _: Option<&Self>) -> Option<Self> { None }
/// # }
/// assert_eq!(id::<Mine>(), FIRST_ID);
/// ```
///
/// ```compile_fail,E0080
/// # use solidcore_ops::provenance::{id, Provenance, FIRST_ID};
/// # #[derive(Clone, PartialEq, Debug)]
/// # struct Kernels;
/// # impl Provenance for Kernels {
/// #     const ID: u64 = FIRST_ID - 1;
/// #     fn split(&self, _: Option<&Self>) -> Option<Self> { None }
/// #     fn merge(&self, _: Option<&Self>) -> Option<Self> { None }
/// #     fn coincident(&self, _: Option<&Self>) -> Option<Self> { None }
/// # }
/// let _ = id::<Kernels>();
/// ```
#[must_use]
pub const fn id<P: Provenance>() -> u64 {
    let () = ApplicationId::<P>::OK;
    P::ID
}

/// Which provenance type took each ID: one type per ID, so one kind of data never reads as
/// another.
static TAKEN: std::sync::Mutex<Vec<(u64, std::any::TypeId)>> = std::sync::Mutex::new(Vec::new());

/// `P` takes its ID, or has it already.
///
/// # Errors
/// [`Error::Argument`](crate::Error::Argument) when another type took `P::ID` first.
pub(crate) fn take<P: Provenance>() -> crate::Result<()> {
    let id = id::<P>();
    let me = std::any::TypeId::of::<P>();
    let mut taken = TAKEN
        .lock()
        .unwrap_or_else(std::sync::PoisonError::into_inner);
    match taken.iter().find(|(i, _)| *i == id) {
        Some((_, t)) if *t == me => Ok(()),
        Some(_) => Err(crate::Error::Argument),
        None => {
            taken.push((id, me));
            Ok(())
        }
    }
}

/// The data as the kernel's application attribute, its handlers the application's rules.
#[derive(Clone, Debug, PartialEq)]
pub(crate) struct Carried<P: Provenance>(pub(crate) P);

fn on<P: Provenance>(
    view: &AttributeView<'_>,
    x: ObjectKey,
) -> Option<(solidcore::geom::attribute::AttributeHandle, P)> {
    let (h, a) = view.find_attribute(x, P::ID)?;
    a.application_value::<Carried<P>>()
        .map(|c| (h, c.0.clone()))
}

/// What `x` carries afterwards, as placements: `new` replacing what it carries.
fn place<P: Provenance>(view: &AttributeView<'_>, x: ObjectKey, new: Option<P>) -> Vec<Placement> {
    let Some(new) = new else { return Vec::new() };
    if let Some((handle, _)) = view.find_attribute(x, P::ID) {
        return vec![Placement::Edit {
            handle,
            value: AttributeValue::Application(ApplicationValue::new(Carried(new))),
        }];
    }
    vec![Placement::Add {
        on: x,
        attribute: Attribute::application(P::ID, Behavior::Copy, Carried(new)),
    }]
}

impl<P: Provenance> AttributeHandlers for Carried<P> {
    fn split(
        &self,
        view: &AttributeView<'_>,
        split: ObjectKey,
        a: ObjectKey,
        b: ObjectKey,
    ) -> solidcore::Result<Vec<Placement>> {
        let children = [a, b];
        let carried = children.map(|key| on::<P>(view, key).map(|(_, value)| value));
        let retained = children.map(|key| key == split);
        let updates = self
            .0
            .split_pair(carried.each_ref().map(Option::as_ref), retained, a != b);
        Ok(children
            .into_iter()
            .zip(updates)
            .flat_map(|(key, value)| place(view, key, value))
            .collect())
    }

    fn merge(
        &self,
        view: &AttributeView<'_>,
        a: ObjectKey,
        b: ObjectKey,
        result: ObjectKey,
    ) -> solidcore::Result<Vec<Placement>> {
        let inputs = [a, b];
        let sources = inputs.map(|key| on::<P>(view, key).map(|(_, value)| value));
        let retained = inputs.map(|key| key == result);
        let existing = on::<P>(view, result).map(|(_, value)| value);
        let merged = self.0.merge_pair(
            sources.each_ref().map(Option::as_ref),
            retained,
            existing.as_ref(),
            a != b,
        );
        Ok(place(view, result, merged))
    }

    fn constructed(
        &self,
        view: &AttributeView<'_>,
        to: ObjectKey,
        relation: ConstructionHistory,
    ) -> solidcore::Result<Vec<Placement>> {
        let target = on::<P>(view, to).map(|(_, value)| value);
        Ok(place(
            view,
            to,
            self.0.constructed(relation, target.as_ref()),
        ))
    }

    fn constructed_inputs(
        &self,
        view: &AttributeView<'_>,
        inputs: &[Option<ObjectKey>],
        to: ObjectKey,
        role: GenerationRole,
    ) -> solidcore::Result<Vec<Placement>> {
        let sources: Vec<_> = inputs
            .iter()
            .map(|key| key.and_then(|key| on::<P>(view, key)).map(|(_, value)| value))
            .collect();
        let contributions: Vec<_> = sources.iter().map(Option::as_ref).collect();
        let target = on::<P>(view, to).map(|(_, value)| value);
        let updated = self.0.constructed_inputs(&contributions, target.as_ref(), role);
        Ok(place(view, to, updated))
    }

    fn coincident(
        &self,
        view: &AttributeView<'_>,
        _from: ObjectKey,
        to: ObjectKey,
    ) -> solidcore::Result<Vec<Placement>> {
        let now = on::<P>(view, to).map(|(_, p)| p);
        Ok(place(view, to, self.0.coincident(now.as_ref())))
    }
}

/// Attaches `data` to `e` (a face or an edge), replacing what of its kind `e` carried. `P` takes
/// its ID first ([`take`]): an ID below [`FIRST_ID`] does not compile, one another type took is
/// refused.
///
/// # Errors
/// [`Error::Argument`](crate::Error::Argument) for an ID another type took; the kernel's, for an
/// entity not in `b`.
#[allow(dead_code)] // the application's handle on it comes with the record's order
pub(crate) fn attach<P: Provenance>(b: &mut Brep, e: EntityRef, data: P) -> crate::Result<()> {
    take::<P>()?;
    replace(b, e, Some(data))
}

fn replace<P: Provenance>(b: &mut Brep, e: EntityRef, data: Option<P>) -> crate::Result<()> {
    let old = b
        .entity_attributes(e)
        .into_iter()
        .find(|(_, a)| a.attribute_id() == P::ID)
        .map(|(h, _)| h);
    if let Some(h) = old {
        b.remove_attribute(e, h).map_err(crate::error::status)?;
    }
    if let Some(data) = data {
        b.add_attribute(
            e,
            Attribute::application(P::ID, Behavior::Copy, Carried(data)),
        )
        .map_err(crate::error::status)?;
    }
    Ok(())
}

/// What of kind `P` `e` carries.
#[must_use]
#[allow(dead_code)] // as attach
pub(crate) fn read<P: Provenance>(b: &Brep, e: EntityRef) -> Option<P> {
    let (_, a) = b
        .entity_attributes(e)
        .into_iter()
        .find(|(_, a)| a.attribute_id() == P::ID)?;
    a.application_value::<Carried<P>>().map(|c| c.0.clone())
}

/// The kinds of record occurrences that can carry application provenance.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum Entity {
    /// A face occurrence in the record order.
    Face,
    /// An edge occurrence in the record order.
    Edge,
    /// A vertex occurrence in the record order.
    Vertex,
}

/// A provenance snapshot addressed by canonical record topology positions.
pub struct ProvenanceTable<P> {
    /// Provenance in record face order.
    pub faces: Vec<Option<P>>,
    /// Provenance in record edge order.
    pub edges: Vec<Option<P>>,
    /// Provenance in record vertex order.
    pub vertices: Vec<Option<P>>,
}

impl Entity {
    fn at(self, order: &crate::Order, index: usize) -> crate::Result<EntityRef> {
        match self {
            Self::Face => order.faces.get(index).copied().map(EntityRef::Face),
            Self::Edge => order.edges.get(index).copied().map(EntityRef::Edge),
            Self::Vertex => order.vertices.get(index).copied().map(EntityRef::Vertex),
        }
        .ok_or(crate::Error::Argument)
    }
}

impl crate::Body {
    /// Replaces or clears the given entries atomically under a single edit snapshot.
    /// Each native entity may be addressed at most once, even if the order aliases it.
    pub fn replace_provenance<P: Provenance>(
        &self,
        order: &crate::Order,
        updates: Vec<(Entity, usize, Option<P>)>,
    ) -> crate::Result<()> {
        let mut seen = std::collections::BTreeSet::new();
        let mut addressed = Vec::with_capacity(updates.len());
        for (entity, index, value) in updates {
            let target = entity.at(order, index)?;
            if !seen.insert(target) {
                return Err(crate::Error::Argument);
            }
            addressed.push((target, value));
        }
        take::<P>()?;
        crate::session::with_body("replace_provenance", self, |_, body| {
            for (target, _) in &addressed {
                validate(body, *target)?;
            }
            for (target, value) in addressed {
                if let Err(error) = replace(body, target, value) {
                    return Ok(Err(error));
                }
            }
            Ok(Ok(()))
        })?
    }

    /// Reads every face, edge and vertex in the supplied order under one session.
    pub fn read_provenance<P: Provenance>(
        &self,
        order: &crate::Order,
    ) -> crate::Result<ProvenanceTable<P>> {
        take::<P>()?;
        crate::session::read_body("read_provenance", self, |_, body| {
            Ok(Ok(ProvenanceTable {
                faces: read_all(body, order.faces.iter().copied().map(EntityRef::Face))?,
                edges: read_all(body, order.edges.iter().copied().map(EntityRef::Edge))?,
                vertices: read_all(body, order.vertices.iter().copied().map(EntityRef::Vertex))?,
            }))
        })?
    }

    /// Replaces the provenance carried by a topology occurrence in this body's order.
    pub fn set_provenance<P: Provenance>(
        &self,
        order: &crate::Order,
        entity: Entity,
        index: usize,
        value: P,
    ) -> crate::Result<()> {
        let occurrence = entity.at(order, index)?;
        crate::session::with_body("set_provenance", self, |_, body| {
            Ok(attach(body, occurrence, value))
        })?
    }

    /// Reads the provenance carried by a topology occurrence in this body's order.
    pub fn provenance<P: Provenance>(
        &self,
        order: &crate::Order,
        entity: Entity,
        index: usize,
    ) -> crate::Result<Option<P>> {
        let occurrence = entity.at(order, index)?;
        take::<P>()?;
        crate::session::read_body("provenance", self, |_, body| {
            validate(body, occurrence)?;
            Ok(read(body, occurrence))
        })
    }
}

fn read_all<P: Provenance>(
    body: &Brep,
    entities: impl Iterator<Item = EntityRef>,
) -> solidcore::Result<Vec<Option<P>>> {
    entities
        .map(|entity| {
            validate(body, entity)?;
            Ok(read(body, entity))
        })
        .collect()
}

fn validate(body: &Brep, entity: EntityRef) -> solidcore::Result<()> {
    match entity {
        EntityRef::Face(face) => body.face(face).map(drop),
        EntityRef::Edge(edge) => body.edge(edge).map(drop),
        EntityRef::Vertex(vertex) => body.vertex(vertex).map(drop),
        _ => unreachable!("provenance addresses only faces, edges and vertices"),
    }
}
