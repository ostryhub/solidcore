//! Immediate construction evidence carried by one keyed application attribute.

mod cylinder_continuations;
mod face_junctions;
mod shell_openings;
mod support_faces;
mod surface_identity;
mod surface_edit_topology;
mod union_boundaries;
pub(crate) use cylinder_continuations::{SourceCylinders, capture_source_cylinders, record_cylinder_continuations};
pub(crate) use face_junctions::{BLEND_JUNCTIONS, LOFT_JUNCTIONS, SHELL_JUNCTIONS, record_face_junctions};
pub(crate) use shell_openings::record_opening_boundaries;
pub(crate) use surface_edit_topology::record_offset_topology;
pub(crate) use support_faces::{SourcePlanes, capture_source_planes, record_trimmed_planar_supports};
pub(crate) use union_boundaries::record_retained_union_edges;

use std::collections::{BTreeMap, BTreeSet};
use std::sync::Arc;
use std::sync::atomic::{AtomicU64, Ordering};

use solidcore::geom::attribute::ids;

use super::{ConstructionHistory, Entity, GenerationRole, Provenance};
use crate::{Body, Order, Result};

/// The host-assigned identity of a direct operand, in the order passed to the operation.
#[derive(Clone, Copy, Debug)]
pub struct HistoryOperand {
    body_identity: u64,
    exact_copy: CopyProof,
}

#[derive(Clone, Copy, Debug)]
enum CopyProof {
    None,
    Faces,
    Topology,
}

impl CopyProof {
    fn covers(self, kind: Entity) -> bool {
        matches!(self, Self::Topology) || matches!((self, kind), (Self::Faces, Entity::Face))
    }
}

impl HistoryOperand {
    /// A direct operand whose carried tags convey ancestry until a native event certifies more.
    #[must_use]
    pub const fn direct(body_identity: u64) -> Self {
        Self {
            body_identity,
            exact_copy: CopyProof::None,
        }
    }

    /// The operation's construction proves that its copied topology keeps its identity.
    #[must_use]
    pub const fn exact_copy(body_identity: u64) -> Self {
        Self {
            body_identity,
            exact_copy: CopyProof::Topology,
        }
    }

    /// The operation preserves copied face patches unless a recorded edit changes them.
    #[must_use]
    pub const fn exact_faces(body_identity: u64) -> Self {
        Self {
            body_identity,
            exact_copy: CopyProof::Faces,
        }
    }
}

/// The certified relationship or the weaker fact of carried ancestry.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum HistoryRelation {
    /// The operation proves exact same-kind correspondence.
    Identity,
    /// A native edit certifies same-kind continuation.
    Modified,
    /// The source participated in constructing a new occurrence.
    Generated(GenerationRole),
    /// Carried or coincident ancestry alone.
    Ancestry,
}

/// A witnessed edit in a construction expression, ordered from operand to result.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub enum ConstructionStage {
    /// A same-kind edit.
    Modified,
    /// A construction with a semantic role.
    Generated(GenerationRole),
}

/// A path in the construction expression. Paths share their input prefixes.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct HistoryStage {
    depth: u8,
    stage: ConstructionStage,
    input: Option<Arc<Self>>,
}

impl HistoryStage {
    const MAX_DEPTH: u8 = 64;

    /// The last witnessed edit on this path.
    pub const fn stage(&self) -> ConstructionStage {
        self.stage
    }

    /// The expression to which this edit was applied.
    pub fn input(&self) -> Option<&Self> {
        self.input.as_deref()
    }

    fn append(input: &mut Option<Arc<Self>>, stage: ConstructionStage) -> bool {
        let depth = input.as_ref().map_or(1, |node| node.depth + 1);
        if depth > Self::MAX_DEPTH {
            return false;
        }
        *input = Some(Arc::new(Self {
            depth,
            stage,
            input: input.take(),
        }));
        true
    }
}

/// One branch decision in an execution-local split path.
#[derive(Clone, Copy, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct SplitBranch {
    /// An event ID unique within the native execution realm.
    pub event: u64,
    /// Which child of this event the link passed through.
    pub branch: u8,
}

/// A positive relationship to one direct input occurrence.
#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
pub struct HistoryLink {
    /// Position of the source body in the direct operand list.
    pub operand: usize,
    /// Kind of the source occurrence, which may differ from the result kind.
    pub kind: Entity,
    /// Position in the operand's canonical order for the source kind.
    pub index: usize,
    /// Strength and construction role of the link.
    pub relation: HistoryRelation,
    /// The complete edit path for an exact relationship.
    pub expression: Option<Arc<HistoryStage>>,
    /// Ordered split decisions made while constructing the result.
    pub split: Vec<SplitBranch>,
}

/// Evidence for a canonical result occurrence.
#[derive(Clone, Debug, PartialEq, Eq)]
pub enum HistoryRow {
    /// A newly constructed occurrence with an optional semantic slot and typed input links.
    Created {
        /// Semantic construction slot.
        seed: Option<u8>,
        /// Certified source relationships, when construction supplies them.
        links: Vec<HistoryLink>,
    },
    /// Positive links with no known missing contributor. Links may still convey ancestry only.
    Known(Vec<HistoryLink>),
    /// Positive links remain, but some expected contributor is unavailable or ambiguous.
    Partial(Vec<HistoryLink>),
    /// No source evidence is available.
    Unknown,
    /// No unique source or result occurrence can be addressed.
    Ambiguous,
}

/// The topology rows are in the caller's canonical result order.
pub struct OperationHistory {
    /// Rows in canonical face order.
    pub faces: Vec<HistoryRow>,
    /// Rows in canonical edge order.
    pub edges: Vec<HistoryRow>,
    /// Rows in canonical vertex order.
    pub vertices: Vec<HistoryRow>,
}

/// Whether a canonical occurrence can own its native attribute independently.
#[derive(Clone, Copy)]
pub enum HistoryAddress {
    /// A unique canonical address for this entity.
    Unique,
    /// First canonical alias, used to seed uncertainty on the shared entity once.
    AliasFirst,
    /// Further canonical alias of the same shared entity.
    Alias,
}

impl HistoryAddress {
    /// Finds aliases by the native entity identity in the supplied canonical order.
    #[must_use]
    pub fn classify<T: Copy + Ord>(entities: &[T]) -> Vec<Self> {
        let mut first_indices = BTreeMap::new();
        let mut addresses = Vec::with_capacity(entities.len());
        for (index, &entity) in entities.iter().enumerate() {
            match first_indices.entry(entity) {
                std::collections::btree_map::Entry::Vacant(entry) => {
                    entry.insert(index);
                    addresses.push(Self::Unique);
                }
                std::collections::btree_map::Entry::Occupied(entry) => {
                    addresses[*entry.get()] = Self::AliasFirst;
                    addresses.push(Self::Alias);
                }
            }
        }
        addresses
    }
}

#[derive(Clone, Debug, PartialEq, Eq, PartialOrd, Ord)]
struct CarriedLink {
    body_identity: u64,
    kind: Entity,
    index: usize,
    relation: HistoryRelation,
    expression: Option<Arc<HistoryStage>>,
    split: Vec<SplitBranch>,
    /// Coincidence may report ancestry but cannot later be upgraded to continuation.
    continues: bool,
}

impl CarriedLink {
    fn weaken(&mut self) {
        self.relation = HistoryRelation::Ancestry;
        self.expression = None;
        self.split.clear();
        self.continues = false;
    }
}

#[derive(Clone, Debug, Default, PartialEq)]
struct HistoryTag {
    links: Vec<CarriedLink>,
    incomplete: bool,
    ambiguous: bool,
}

impl HistoryTag {
    fn seed(body_identity: u64, kind: Entity, index: usize) -> Self {
        Self {
            links: vec![CarriedLink {
                body_identity,
                kind,
                index,
                relation: HistoryRelation::Ancestry,
                expression: None,
                split: Vec::new(),
                continues: true,
            }],
            incomplete: false,
            ambiguous: false,
        }
    }

    fn append(&mut self, other: &Self) {
        self.links.extend(other.links.iter().cloned());
        self.links.sort_unstable();
        self.links.dedup();
        self.incomplete |= other.incomplete;
        self.ambiguous |= other.ambiguous;
    }

    fn modified(&self) -> Self {
        let mut result = self.clone();
        result.apply(ConstructionHistory::Modified);
        result
    }

    fn apply(&mut self, relation: ConstructionHistory) {
        for link in &mut self.links {
            if !link.continues {
                continue;
            }
            let stage = match relation {
                ConstructionHistory::DiscardContinuation => {
                    link.weaken();
                    continue;
                }
                ConstructionHistory::Identity => {
                    if link.relation == HistoryRelation::Ancestry {
                        link.relation = HistoryRelation::Identity;
                    }
                    continue;
                }
                ConstructionHistory::Modified => ConstructionStage::Modified,
                ConstructionHistory::Generated(role) => ConstructionStage::Generated(role),
                ConstructionHistory::Ancestry => {
                    unreachable!("ancestry uses coincident propagation")
                }
            };
            if !HistoryStage::append(&mut link.expression, stage) {
                self.incomplete = true;
                link.weaken();
                continue;
            }
            link.relation = match stage {
                ConstructionStage::Generated(role) => HistoryRelation::Generated(role),
                ConstructionStage::Modified
                    if matches!(link.relation, HistoryRelation::Generated(_)) =>
                {
                    link.relation
                }
                ConstructionStage::Modified => HistoryRelation::Modified,
            };
        }
    }

    fn split_child(&self, resident: Option<&Self>, witness: Option<SplitBranch>) -> Self {
        let mut result = self.modified();
        for link in &mut result.links {
            if link.continues {
                link.split.extend(witness);
            }
        }
        // A pre-existing copy of the parent is superseded by the witnessed branch.
        if let Some(other) = resident.filter(|other| *other != self) {
            let mut carried = other.clone();
            // A resident link naming a source the parent already carries is that source's
            // earlier, less detailed record, not a second parent.
            carried.links.retain(|link| {
                !self.links.iter().any(|own| {
                    own.body_identity == link.body_identity
                        && own.kind == link.kind
                        && own.index == link.index
                })
            });
            result.ambiguous |= !carried.links.is_empty();
            result.append(&carried.as_ancestry());
        }
        let needs_witness = self.links.iter().any(|link| link.continues);
        result.incomplete |= needs_witness && witness.is_none();
        result
    }

    fn as_ancestry(&self) -> Self {
        let mut ancestry = self.clone();
        for link in &mut ancestry.links {
            link.weaken();
        }
        ancestry
    }
}

static SPLIT_EVENTS: AtomicU64 = AtomicU64::new(1);

/// Private capability for the kernel-owned provenance slot.
pub struct HistoryAttributeKey(());

impl Provenance for HistoryTag {
    const ID: u64 = ids::OPERATION_HISTORY;
    const HISTORY_KEY: Option<HistoryAttributeKey> = Some(HistoryAttributeKey(()));

    fn split(&self, _child: Option<&Self>) -> Option<Self> {
        // This attribute receives both children in split_pair.
        None
    }

    fn merge(&self, _result: Option<&Self>) -> Option<Self> {
        // This attribute receives both operands in merge_pair.
        None
    }

    fn split_pair(
        &self,
        children: [Option<&Self>; 2],
        _retained: [bool; 2],
        distinct: bool,
    ) -> [Option<Self>; 2] {
        if !distinct {
            return [None, None];
        }
        let has_continuation = self.links.iter().any(|link| link.continues);
        let event = if has_continuation {
            SPLIT_EVENTS
                .fetch_update(Ordering::Relaxed, Ordering::Relaxed, |next| {
                    next.checked_add(1)
                })
                .ok()
        } else {
            None
        };
        std::array::from_fn(|branch| {
            let witness = event.map(|event| SplitBranch {
                event,
                branch: branch as u8,
            });
            Some(self.split_child(children[branch], witness))
        })
    }

    fn merge_pair(
        &self,
        sources: [Option<&Self>; 2],
        _retained: [bool; 2],
        result: Option<&Self>,
        distinct: bool,
    ) -> Option<Self> {
        if !distinct {
            return None;
        }
        let mut merged = Self::default();
        for source in sources {
            if let Some(source) = source {
                merged.append(&source.modified());
            } else {
                merged.incomplete = true;
            }
        }
        if let Some(existing) = result.filter(|result| !sources.contains(&Some(*result))) {
            merged.append(&existing.as_ancestry());
            merged.ambiguous = true;
        }
        Some(merged)
    }

    fn coincident(&self, onto: Option<&Self>) -> Option<Self> {
        let mut result = onto.cloned().unwrap_or_default();
        result.append(&self.as_ancestry());
        Some(result)
    }

    fn constructed(&self, relation: ConstructionHistory, target: Option<&Self>) -> Option<Self> {
        if relation == ConstructionHistory::Ancestry {
            return self.coincident(target);
        }
        let mut constructed = self.clone();
        constructed.apply(relation);
        if let Some(existing) =
            target.filter(|existing| *existing != self && *existing != &constructed)
        {
            constructed.append(existing);
            constructed.ambiguous = true;
        }
        Some(constructed)
    }

    fn constructed_inputs(
        &self,
        sources: &[Option<&Self>],
        target: Option<&Self>,
        role: GenerationRole,
    ) -> Option<Self> {
        let mut joint = Self::default();
        for source in sources.iter().copied() {
            if let Some(source) = source {
                let mut contribution = source.clone();
                contribution.apply(ConstructionHistory::Generated(role));
                joint.append(&contribution);
            } else {
                joint.incomplete = true;
            }
        }
        if let Some(existing) = target.filter(|existing| *existing != &joint) {
            joint.append(existing);
            joint.ambiguous = true;
        }
        Some(joint)
    }
}

/// Whether `entity` of `source` carries a history tag a contribution could be read from.
pub(crate) fn has_history_tag(source: &solidcore::Brep, entity: solidcore::EntityRef) -> bool {
    super::read::<HistoryTag>(source, entity).is_some()
}

pub(crate) fn record_generated_contribution(
    result: &mut solidcore::Brep,
    source: &solidcore::Brep,
    from: solidcore::EntityRef,
    to: solidcore::EntityRef,
    role: GenerationRole,
) -> solidcore::Result<()> {
    record_generated_path(result, source, from, to, [role])
}

pub(crate) fn record_generated_path(
    result: &mut solidcore::Brep,
    source: &solidcore::Brep,
    from: solidcore::EntityRef,
    to: solidcore::EntityRef,
    path: impl IntoIterator<Item = GenerationRole>,
) -> solidcore::Result<()> {
    let Some(mut contribution) = super::read::<HistoryTag>(source, from) else {
        return Ok(());
    };
    for role in path {
        contribution.apply(ConstructionHistory::Generated(role));
    }
    let mut tag = super::read::<HistoryTag>(result, to).unwrap_or_else(|| contribution.clone());
    tag.append(&contribution);
    super::attach(result, to, tag).map_err(|_| {
        solidcore::SolidError::invalid_input("construction history", "invalid result occurrence")
    })
}

impl Body {
    /// Certifies the retained incidences of a result with exact displaced planar face owners.
    /// Both bodies must belong to the same modelling command.
    pub fn certify_planar_topology_from(&self, source: &Body) -> Result<bool> {
        use crate::session::{require_finished, run_on};

        if core::ptr::eq(self, source) {
            return Ok(false);
        }
        let operation = "planar_topology_history";
        run_on(operation, &[("source", source), ("result", self)], |_| {
            for body in [source, self] {
                if let Err(error) = require_finished(body, operation) {
                    return Ok(Err(error));
                }
            }
            let mut result = self.lock();
            if !result.attribute_store().has_operation_history() {
                return Ok(Ok(false));
            }
            let original = source.lock();
            let certified = surface_edit_topology::record_planar_topology_bijection(&original, &mut result)?;
            Ok(Ok(certified))
        })?
    }

    /// Adds the selected limit to the unique native last-cap witness of a stopped sweep.
    pub fn register_sweep_limit(&self, limit: &Body, limit_face_index: usize) -> Result<()> {
        self.register_radial_sweep_limit(limit, limit_face_index, true)
    }

    /// Adds the chosen radial limit to the actual terminal cap, rims and corners.
    pub fn register_radial_sweep_limit(
        &self,
        limit: &Body,
        limit_face_index: usize,
        capped: bool,
    ) -> Result<()> {
        use solidcore::topology::face;

        let Some(limit_order) = limit.inspection_order()? else {
            return Err(crate::Error::Argument);
        };
        let Some(limit_tag) =
            limit.provenance::<HistoryTag>(&limit_order, Entity::Face, limit_face_index)?
        else {
            return Ok(());
        };
        if limit_tag.ambiguous || limit_tag.incomplete {
            return Ok(());
        }
        let Some(contribution) = limit_tag.constructed(
            ConstructionHistory::Generated(GenerationRole::TerminatingLimit),
            None,
        ) else {
            return Ok(());
        };
        let Some(order) = self.inspection_order()? else {
            return Ok(());
        };
        let provenance = self.read_provenance::<HistoryTag>(&order)?;
        let last_cap = |tag: &HistoryTag| {
            !tag.incomplete
                && !tag.ambiguous
                && tag.links.iter().any(|link| {
                    link.continues
                        && link.relation == HistoryRelation::Generated(GenerationRole::LastCap)
                })
        };
        let mut updates = Vec::new();
        let boundary = if capped {
            let mut caps = provenance
                .faces
                .into_iter()
                .enumerate()
                .filter_map(|(index, tag)| tag.filter(&last_cap).map(|tag| (index, tag)));
            let Some((index, mut tag)) = caps.next() else {
                return Ok(());
            };
            if caps.next().is_some() {
                return Ok(());
            }
            let cap = order.faces[index];
            let result = self.lock();
            let edges = face::p4::edges(&result, cap, None, false, None)
                .map_err(crate::error::status)?
                .into_iter()
                .collect::<BTreeSet<_>>();
            let vertices = face::p4::vertices(&result, cap, None, false, None)
                .map_err(crate::error::status)?
                .into_iter()
                .collect::<BTreeSet<_>>();
            tag.append(&contribution);
            updates.push((Entity::Face, index, Some(tag)));
            Some((edges, vertices))
        } else {
            None
        };
        for (index, tag) in provenance.edges.into_iter().enumerate() {
            if boundary.as_ref().is_none_or(|(edges, _)| edges.contains(&order.edges[index])) {
                if let Some(mut tag) = tag.filter(&last_cap) {
                    tag.append(&contribution);
                    updates.push((Entity::Edge, index, Some(tag)));
                }
            }
        }
        for (index, tag) in provenance.vertices.into_iter().enumerate() {
            if boundary.as_ref().is_none_or(|(_, vertices)| vertices.contains(&order.vertices[index])) {
                if let Some(mut tag) = tag.filter(&last_cap) {
                    tag.append(&contribution);
                    updates.push((Entity::Vertex, index, Some(tag)));
                }
            }
        }
        if !updates.is_empty() {
            self.replace_provenance(&order, updates)?;
        }
        Ok(())
    }

    /// Adds directly used rail edges to faces created as walls by a native linear or rotational sweep.
    pub fn register_exact_sweep_rail(&self, rail: &Body, edges: &[usize]) -> Result<()> {
        let Some(rail_order) = rail.inspection_order()? else {
            return Err(crate::Error::Argument);
        };
        let Some(order) = self.inspection_order()? else {
            return Ok(());
        };
        let rail_tags = rail.read_provenance::<HistoryTag>(&rail_order)?;
        let mut contributions = Vec::new();
        for &index in edges {
            if let Some(tag) = rail_tags.edges.get(index).and_then(Option::as_ref) {
                if let Some(side) = tag.constructed(ConstructionHistory::Generated(GenerationRole::Side), None) {
                    contributions.push(side);
                }
            }
        }
        if contributions.is_empty() {
            return Ok(());
        }
        let history = self.read_provenance::<HistoryTag>(&order)?;
        let updates = history.faces.into_iter().enumerate().filter_map(|(index, tag)| {
            let mut tag = tag?;
            let is_side = tag.links.iter().any(|link| {
                link.continues && link.relation == HistoryRelation::Generated(GenerationRole::Side)
            });
            if !is_side {
                return None;
            }
            for contribution in &contributions {
                tag.append(contribution);
            }
            Some((Entity::Face, index, Some(tag)))
        }).collect();
        self.replace_provenance(&order, updates)
    }

    pub(crate) fn copy_part_history(
        &self,
        source_order: &Order,
        destination: &Body,
        destination_order: &Order,
        part: &solidcore_record::brep::part::Part,
    ) -> Result<()> {
        let source = self.read_provenance::<HistoryTag>(source_order)?;
        let mut updates = Vec::new();
        for (kind, count, indices, tags) in [
            (
                Entity::Face,
                destination_order.faces.len(),
                &part.faces,
                &source.faces,
            ),
            (
                Entity::Edge,
                destination_order.edges.len(),
                &part.edges,
                &source.edges,
            ),
            (
                Entity::Vertex,
                destination_order.vertices.len(),
                &part.vertices,
                &source.vertices,
            ),
        ] {
            if count != indices.len() {
                return Err(crate::Error::Argument);
            }
            for (target, &index) in indices.iter().enumerate() {
                let tag = tags.get(index as usize).ok_or(crate::Error::Argument)?;
                if let Some(tag) = tag {
                    updates.push((kind, target, Some(tag.clone())));
                }
            }
        }
        destination.replace_provenance(destination_order, updates)
    }

    /// Seeds direct occurrences after the previous operation's history has been read.
    ///
    /// # Errors
    /// Returns an error if the canonical order names missing topology or attributes cannot be stored.
    pub fn seed_operation_history(&self, order: &Order, body_identity: u64) -> Result<()> {
        let faces = HistoryAddress::classify(&order.faces);
        let edges = HistoryAddress::classify(&order.edges);
        let vertices = HistoryAddress::classify(&order.vertices);
        let updates = [(Entity::Face, faces), (Entity::Edge, edges), (Entity::Vertex, vertices)]
            .into_iter()
            .flat_map(|(kind, addresses)| {
                addresses
                    .into_iter()
                    .enumerate()
                    .filter_map(move |(index, address)| {
                        let tag = match address {
                            HistoryAddress::Unique => HistoryTag::seed(body_identity, kind, index),
                            HistoryAddress::AliasFirst => HistoryTag {
                                ambiguous: true,
                                ..HistoryTag::default()
                            },
                            HistoryAddress::Alias => return None,
                        };
                        Some((kind, index, Some(tag)))
                    })
            })
            .collect();
        self.replace_provenance(order, updates)
    }

    /// Seeds copies from a canonical record part with the source record's ordinals.
    ///
    /// # Errors
    /// The order must describe this body and have one entry per source index.
    pub fn seed_extraction_history(
        &self,
        order: &Order,
        source: u64,
        part: &solidcore_record::brep::part::Part,
    ) -> Result<()> {
        if order.faces.len() != part.faces.len()
            || order.edges.len() != part.edges.len()
            || order.vertices.len() != part.vertices.len()
        {
            return Err(crate::Error::Argument);
        }
        let updates = [
            (Entity::Face, HistoryAddress::classify(&order.faces), &part.faces),
            (Entity::Edge, HistoryAddress::classify(&order.edges), &part.edges),
            (Entity::Vertex, HistoryAddress::classify(&order.vertices), &part.vertices),
        ]
        .into_iter()
        .flat_map(|(kind, addresses, original)| {
            addresses
                .into_iter()
                .zip(original)
                .enumerate()
                .filter_map(move |(index, (address, &original))| {
                    let tag = match address {
                        HistoryAddress::Unique => HistoryTag::seed(source, kind, original as usize),
                        HistoryAddress::AliasFirst => HistoryTag {
                            ambiguous: true,
                            ..HistoryTag::default()
                        },
                        HistoryAddress::Alias => return None,
                    };
                    Some((kind, index, Some(tag)))
                })
        })
        .collect();
        self.replace_provenance(order, updates)
    }

    /// Reads typed positive facts for the given direct operands. Foreign or ambiguous
    /// identities cannot become exact operand-slot addresses.
    ///
    /// # Errors
    /// Returns an error if the order cannot be read from this body.
    pub fn read_operation_history(
        &self,
        order: &Order,
        operands: &[HistoryOperand],
    ) -> Result<OperationHistory> {
        let values = self.read_provenance::<HistoryTag>(order)?;
        let mut slots = BTreeMap::new();
        for (slot, operand) in operands.iter().enumerate() {
            slots
                .entry(operand.body_identity)
                .and_modify(|entry| *entry = None)
                .or_insert(Some((
                    slot,
                    if operands.len() == 1 {
                        operand.exact_copy
                    } else {
                        CopyProof::None
                    },
                )));
        }
        Ok(OperationHistory {
            faces: read_rows(
                values.faces,
                HistoryAddress::classify(&order.faces),
                Entity::Face,
                &slots,
            ),
            edges: read_rows(
                values.edges,
                HistoryAddress::classify(&order.edges),
                Entity::Edge,
                &slots,
            ),
            vertices: read_rows(
                values.vertices,
                HistoryAddress::classify(&order.vertices),
                Entity::Vertex,
                &slots,
            ),
        })
    }
}

fn read_rows(
    values: Vec<Option<HistoryTag>>,
    addresses: Vec<HistoryAddress>,
    kind: Entity,
    slots: &BTreeMap<u64, Option<(usize, CopyProof)>>,
) -> Vec<HistoryRow> {
    let mut counts = BTreeMap::new();
    let mut rows: Vec<_> = values
        .into_iter()
        .zip(addresses)
        .map(|(value, address)| {
            if !matches!(address, HistoryAddress::Unique) {
                return HistoryRow::Ambiguous;
            }
            let Some(value) = value else {
                return HistoryRow::Unknown;
            };
            let mut incomplete = value.incomplete;
            let mut ambiguous = value.ambiguous;
            let mut links = Vec::new();
            for source in value.links {
                let (operand, exact_copy) = match slots.get(&source.body_identity) {
                    Some(Some(address)) => *address,
                    Some(None) => {
                        ambiguous = true;
                        continue;
                    }
                    None => {
                        incomplete = true;
                        continue;
                    }
                };
                let mut relation = source.relation;
                if source.kind == kind {
                    *counts.entry((operand, source.index)).or_insert(0usize) += 1;
                    let is_exact_copy = exact_copy.covers(kind);
                    let can_promote = source.continues && relation == HistoryRelation::Ancestry;
                    if is_exact_copy && can_promote {
                        relation = HistoryRelation::Identity;
                    }
                }
                links.push(HistoryLink {
                    operand,
                    kind: source.kind,
                    index: source.index,
                    relation,
                    expression: source.expression,
                    split: source.split,
                });
            }
            links.sort_unstable();
            links.dedup();
            if links.is_empty() && ambiguous {
                return HistoryRow::Ambiguous;
            }
            match (links.is_empty(), incomplete || ambiguous) {
                (true, _) => HistoryRow::Unknown,
                (false, true) => HistoryRow::Partial(links),
                (false, false) => HistoryRow::Known(links),
            }
        })
        .collect();
    for row in &mut rows {
        let (links, complete) = match row {
            HistoryRow::Known(links) => (links, true),
            HistoryRow::Partial(links) => (links, false),
            _ => continue,
        };
        let single = links.len() == 1;
        for link in &mut *links {
            let unique = counts.get(&(link.operand, link.index)) == Some(&1);
            let is_identity = link.relation == HistoryRelation::Identity;
            let has_exclusive_coverage = complete && single && unique;
            if is_identity && !has_exclusive_coverage {
                link.relation = HistoryRelation::Ancestry;
                link.expression = None;
            }
        }
        links.sort_unstable();
        links.dedup();
    }
    rows
}

#[cfg(test)]
mod tests;
