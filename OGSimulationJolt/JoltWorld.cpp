// SPDX-License-Identifier: MPL-2.0
// docs/JoltWorld-rationale.md · docs/JoltWorld-guards.md

#include "OGSimulationJolt/JoltWorld.h"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cstdio>
#include <variant>

#include <Jolt/Core/Reference.h>
#include <Jolt/Physics/Body/Body.h>
#include <Jolt/Physics/Body/BodyLockInterface.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>

#include "OGSimulation/OGAssert.h"
#include "OGSimulationJolt/JoltBodyDefaults.h"
#include "OGSimulationJolt/JoltFpEnvironment.h"
#include "OGSimulationJolt/JoltFrame.h"
#include "OGSimulationJolt/JoltPhysicsBodyAdapter.h"

namespace
{
	double steadyClockSeconds()
	{
		return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
	}

	JoltLayerKey templateLayerKeyOf(const PhysicalObjectDescriptor& descriptor)
	{
		const ShapeDescriptor& shape = descriptor.shapes.front();
		return JoltLayerKey{ JoltBroadPhaseClass::Moving, shape.categories.bits, shape.blockingCategories.bits };
	}

	std::vector<JoltLayerKey> layerKeysOf(const JoltWorldConfig& config)
	{
		std::vector<JoltLayerKey> keys = config.staticLayers;
		for (const SlotBodyTemplate& slotTemplate : config.slotTemplate)
		{
			OG_CHECK(slotTemplate.descriptor.shapes.size() == 1,
				"JoltWorld: a slot template body must have exactly one shape (multi-shape slot bodies are not supported in M1)");
			if (!slotTemplate.descriptor.shapes.empty())
			{
				keys.push_back(templateLayerKeyOf(slotTemplate.descriptor));
			}
		}
		for (const JoltLayerKey& key : config.staticLayers)
		{
			OG_CHECK(key.broadPhaseClass == JoltBroadPhaseClass::Static, "JoltWorld: JoltWorldConfig::staticLayers holds a non-static key");
		}
		return keys;
	}

	JPH::RefConst<JPH::Shape> shapeOf(const QueryGeometry& geometry)
	{
		if (const SphereGeometry* sphere = std::get_if<SphereGeometry>(&geometry))
		{
			return new JPH::SphereShape(sphere->radius);
		}
		if (const BoxGeometry* box = std::get_if<BoxGeometry>(&geometry))
		{
			const JPH::Vec3 halfExtents = joltSeam::toJolt(box->halfExtents);
			const float convexRadius = std::min(JPH::cDefaultConvexRadius, halfExtents.ReduceMin());
			return new JPH::BoxShape(halfExtents, convexRadius);
		}
		const CapsuleGeometry& capsule = std::get<CapsuleGeometry>(geometry);
		const float radius = capsule.radius;
		const float cylinderHalfHeight = capsule.halfHeight - capsule.radius;
		OG_CHECK(cylinderHalfHeight >= 0.f, "JoltWorld: CapsuleGeometry::halfHeight is the TOTAL half height and must be >= radius");
		if (cylinderHalfHeight <= 0.f)
		{
			return new JPH::SphereShape(radius);
		}
		return joltFrame::capsuleShape(cylinderHalfHeight, radius);
	}

	constexpr const char* overflowName(JoltContactOverflow kind)
	{
		switch (kind)
		{
		case JoltContactOverflow::ManifoldCacheFull: return "ManifoldCacheFull";
		case JoltContactOverflow::BodyPairCacheFull: return "BodyPairCacheFull";
		case JoltContactOverflow::ContactConstraintsFull: return "ContactConstraintsFull";
		case JoltContactOverflow::Count: break;
		}
		return "?";
	}

	constexpr const char* overflowRemedy(JoltContactOverflow kind)
	{
		switch (kind)
		{
		case JoltContactOverflow::ManifoldCacheFull: return "raise JoltWorldConfig::maxContactConstraints";
		case JoltContactOverflow::BodyPairCacheFull: return "raise JoltWorldConfig::maxBodyPairs";
		case JoltContactOverflow::ContactConstraintsFull: return "raise JoltWorldConfig::maxContactConstraints";
		case JoltContactOverflow::Count: break;
		}
		return "?";
	}

	constexpr JPH::EPhysicsUpdateError overflowFlag(JoltContactOverflow kind)
	{
		switch (kind)
		{
		case JoltContactOverflow::ManifoldCacheFull: return JPH::EPhysicsUpdateError::ManifoldCacheFull;
		case JoltContactOverflow::BodyPairCacheFull: return JPH::EPhysicsUpdateError::BodyPairCacheFull;
		case JoltContactOverflow::ContactConstraintsFull: return JPH::EPhysicsUpdateError::ContactConstraintsFull;
		case JoltContactOverflow::Count: break;
		}
		return JPH::EPhysicsUpdateError::None;
	}

	class SaveFilter final : public JPH::StateRecorderFilter
	{
	public:
		SaveFilter(const JPH::BodyLockInterface& bodies, std::vector<JPH::BodyID>& savedBodies,
			std::vector<uint32_t>* reservedContacts, uint32_t reservedFirst, uint32_t reservedCount)
			: m_bodies(bodies)
			, m_savedBodies(savedBodies)
			, m_reservedContacts(reservedContacts)
			, m_reservedFirst(reservedFirst)
			, m_reservedCount(reservedCount)
		{
		}

		bool ShouldSaveBody(const JPH::Body& body) const override
		{
			if (body.IsStatic())
			{
				return false;
			}
			m_savedBodies.push_back(body.GetID());
			return true;
		}

		bool ShouldSaveContact(const JPH::BodyID& first, const JPH::BodyID& second) const override
		{
			const bool saved = isNonStatic(first) || isNonStatic(second);
			if (saved && m_reservedContacts != nullptr)
			{
				noteReserved(first);
				noteReserved(second);
			}
			return saved;
		}

	private:
		bool isNonStatic(const JPH::BodyID& id) const
		{
			const JPH::Body* body = m_bodies.TryGetBody(id);
			return body != nullptr && !body->IsStatic();
		}

		void noteReserved(const JPH::BodyID& id) const
		{
			const uint32_t index = id.GetIndex();
			if (index >= m_reservedFirst && index - m_reservedFirst < m_reservedCount)
			{
				m_reservedContacts->push_back(index);
			}
		}

		const JPH::BodyLockInterface& m_bodies;
		std::vector<JPH::BodyID>& m_savedBodies;
		std::vector<uint32_t>* m_reservedContacts = nullptr;
		uint32_t m_reservedFirst = 0;
		uint32_t m_reservedCount = 0;
	};

	class StateHash
	{
	public:
		void bytes(const void* data, size_t count)
		{
			const auto* bytes = static_cast<const uint8_t*>(data);
			for (size_t i = 0; i < count; ++i)
			{
				m_value ^= bytes[i];
				m_value *= 1099511628211ull;
			}
		}

		void u32(uint32_t value)
		{
			uint8_t littleEndian[4];
			for (int i = 0; i < 4; ++i)
			{
				littleEndian[i] = static_cast<uint8_t>(value >> (8 * i));
			}
			bytes(littleEndian, sizeof(littleEndian));
		}

		void f32(float value) { u32(std::bit_cast<uint32_t>(value)); }

		[[nodiscard]] uint64_t value() const { return m_value; }

	private:
		uint64_t m_value = 14695981039346656037ull;
	};
}

JoltWorld::JoltWorld(JoltRuntime& runtime, const JoltWorldConfig& config, JoltWorldLoggerFn logger)
	: m_logger(std::move(logger))
	, m_clock(config.clock != nullptr ? config.clock : &steadyClockSeconds)
	, m_accessCheck(config.accessCheck)
	, m_simulatableSlots(config.simulatableSlots)
	, m_layers(layerKeysOf(config))
	, m_tempAllocator(config.tempAllocatorBytes)
	, m_jobSystem(JPH::cMaxPhysicsJobs)
	, m_ring(config.ringDepthTicks, config.ringSlotBytes,
		config.simulatableSlots * static_cast<uint32_t>(config.slotTemplate.size()))
{
	(void)runtime;
	OG_CHECK(config.simulatableSlots <= kMaxSimulatableSlots, "JoltWorld: simulatableSlots exceeds kMaxSimulatableSlots (BodySlotOccupancy has one bit per slot)");
	m_simulatableSlots = std::min(config.simulatableSlots, kMaxSimulatableSlots);

	m_physics.Init(config.maxBodies, 0, config.maxBodyPairs, config.maxContactConstraints,
		m_layers.broadPhaseLayers(), m_layers.objectVsBroadPhaseFilter(), m_layers.objectLayerPairFilter());
	// ⛔G-01  docs/JoltWorld-guards.md
	JPH::PhysicsSettings settings = m_physics.GetPhysicsSettings();
	settings.mMinVelocityForRestitution = config.minVelocityForRestitution;
	m_physics.SetPhysicsSettings(settings);
	m_physics.SetGravity(joltSeam::toJolt(config.gravity));
	m_physics.SetCombineFriction(&joltBodyDefaults::combineFrictionAverageExceptRoots);
	m_physics.SetCombineRestitution(&joltBodyDefaults::combineRestitutionAverage);

	m_liveBodies.reserve(config.maxBodies);
	buildSlotBodies(config);
}

JoltWorld::~JoltWorld()
{
	JPH::BodyInterface& bodyInterface = m_physics.GetBodyInterfaceNoLock();
	m_physics.GetBodies(m_liveBodies);
	for (const JPH::BodyID& id : m_liveBodies)
	{
		if (bodyInterface.IsAdded(id))
		{
			bodyInterface.RemoveBody(id);
		}
		bodyInterface.DestroyBody(id);
	}
}

void JoltWorld::buildSlotBodies(const JoltWorldConfig& config)
{
	JPH::BodyInterface& bodyInterface = m_physics.GetBodyInterfaceNoLock();
	const JPH::RVec3 parkingPosition = joltSeam::toJolt(config.parkingPosition);

	std::vector<JPH::RefConst<JPH::Shape>> shapes;
	for (const SlotBodyTemplate& slotTemplate : config.slotTemplate)
	{
		const PhysicalObjectDescriptor& descriptor = slotTemplate.descriptor;
		const bool hasShape = !descriptor.shapes.empty();
		m_template.push_back(TemplateBody{
			hasShape ? m_layers.layerOf(templateLayerKeyOf(descriptor)) : m_layers.parkedLayer(),
			descriptor.body.enableGravity ? 1.f : 0.f });
		shapes.push_back(hasShape ? shapeOf(descriptor.shapes.front().geometry) : JPH::RefConst<JPH::Shape>(new JPH::SphereShape(0.01f)));
		OG_CHECK(shapes.back()->GetCenterOfMass() == JPH::Vec3::sZero(),
			"JoltWorld: a slot template shape's centre of mass is not at its origin (the body seam carries the origin, so a pose written and captured back could change its position bits; og-sim-metres-yup task 25 replaced the seam-write tripwire with this check)");
	}

	for (uint32_t slot = 0; slot < m_simulatableSlots; ++slot)
	{
		for (uint32_t templateIndex = 0; templateIndex < m_template.size(); ++templateIndex)
		{
			const BodyDescriptor& body = config.slotTemplate[templateIndex].descriptor.body;
			JPH::BodyCreationSettings settings(shapes[templateIndex], parkingPosition, JPH::Quat::sIdentity(),
				body.simulatePhysics ? JPH::EMotionType::Dynamic : JPH::EMotionType::Kinematic, m_layers.parkedLayer());
			settings.mAllowSleeping = false;
			settings.mGravityFactor = 0.f;
			settings.mUserData = joltBodyUserData::encodeUnbound(body.isRoot);
			if (body.lockRotation)
			{
				settings.mAllowedDOFs = JPH::EAllowedDOFs::TranslationX | JPH::EAllowedDOFs::TranslationY | JPH::EAllowedDOFs::TranslationZ;
			}

			const JPH::BodyID id = slotBodyId(slot, templateIndex);
			JPH::Body* created = bodyInterface.CreateBodyWithID(id, settings);
			OG_CHECK(created != nullptr, "JoltWorld: CreateBodyWithID failed for a slot body (maxBodies too small, or the id is taken)");
			if (created != nullptr)
			{
				bodyInterface.AddBody(id, JPH::EActivation::Activate);
			}
		}
	}
	m_nextStaticBodyIndex = 1u + m_simulatableSlots * static_cast<uint32_t>(m_template.size());

	applyBodySlotOccupancyToSlots(BodySlotOccupancy{}, true);
}

JPH::BodyID JoltWorld::slotBodyId(uint32_t slot, uint32_t templateIndex) const
{
	OG_CHECK(slot < m_simulatableSlots && templateIndex < m_template.size(), "JoltWorld::slotBodyId - slot or template index out of range");
	return JPH::BodyID(1u + slot * static_cast<uint32_t>(m_template.size()) + templateIndex);
}

JPH::ObjectLayer JoltWorld::templateLayer(uint32_t templateIndex) const
{
	OG_CHECK(templateIndex < m_template.size(), "JoltWorld::templateLayer - template index out of range");
	return m_template[templateIndex].layer;
}

JPH::BodyID JoltWorld::createStaticBody(const JPH::BodyCreationSettings& settings)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::createStaticBody: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	OG_CHECK(settings.mMotionType == JPH::EMotionType::Static, "JoltWorld::createStaticBody - the settings are not static");
	OG_CHECK(m_layers.keyOf(settings.mObjectLayer).broadPhaseClass == JoltBroadPhaseClass::Static,
		"JoltWorld::createStaticBody - the object layer is not a STATIC-class layer of this world's table");
	const JPH::BodyID id(m_nextStaticBodyIndex);
	JPH::Body* created = bodies().CreateBodyWithID(id, settings);
	OG_CHECK(created != nullptr, "JoltWorld::createStaticBody - CreateBodyWithID failed (maxBodies too small?)");
	if (created == nullptr)
	{
		return JPH::BodyID();
	}
	++m_nextStaticBodyIndex;
	return id;
}

uint32_t JoltWorld::reserveStaticBodyIds(uint32_t count)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::reserveStaticBodyIds: called off the world's owning thread, outside a step and the world lock. "
		"Was og-simulationscheduler-withjolt task 39's RW2 m4");
	OG_CHECK(m_reservedStaticCount == 0u && count > 0u,
		"JoltWorld::reserveStaticBodyIds: a world reserves one non-empty range of static body ids, once, after its start statics");
	OG_CHECK(m_nextStaticBodyIndex + count <= m_physics.GetMaxBodies(),
		"JoltWorld::reserveStaticBodyIds: the reserved range ends beyond JoltWorldConfig::maxBodies");
	m_reservedStaticFirst = m_nextStaticBodyIndex;
	m_reservedStaticCount = count;
	m_nextStaticBodyIndex += count;
	return m_reservedStaticFirst;
}

bool JoltWorld::isReservedStatic(uint32_t bodyIndex) const
{
	return bodyIndex >= m_reservedStaticFirst && bodyIndex - m_reservedStaticFirst < m_reservedStaticCount;
}

bool JoltWorld::createReservedStaticBody(JPH::BodyID id, const JPH::BodyCreationSettings& settings)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::createReservedStaticBody: called off the world's owning thread, outside a step and the world lock. "
		"Was og-simulationscheduler-withjolt task 39's RW2 m4");
	OG_CHECK(isReservedStatic(id.GetIndex()), "JoltWorld::createReservedStaticBody - the id is outside the reserved static range");
	OG_CHECK(settings.mMotionType == JPH::EMotionType::Static, "JoltWorld::createReservedStaticBody - the settings are not static");
	OG_CHECK(m_layers.keyOf(settings.mObjectLayer).broadPhaseClass == JoltBroadPhaseClass::Static,
		"JoltWorld::createReservedStaticBody - the object layer is not a STATIC-class layer of this world's table");
	if (!isReservedStatic(id.GetIndex()))
	{
		return false;
	}
	JPH::Body* created = bodies().CreateBodyWithID(id, settings);
	OG_CHECK(created != nullptr, "JoltWorld::createReservedStaticBody - CreateBodyWithID failed (the id is taken)");
	return created != nullptr;
}

void JoltWorld::destroyReservedStaticBodies(uint32_t firstIndex, uint32_t count)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::destroyReservedStaticBodies: called off the world's owning thread, outside a step and the world lock. "
		"Was og-simulationscheduler-withjolt task 39's RW2 m4");
	OG_CHECK(count == 0u || (isReservedStatic(firstIndex) && isReservedStatic(firstIndex + count - 1u)),
		"JoltWorld::destroyReservedStaticBodies - the range leaves the reserved static range");
	JPH::BodyInterface& bodyInterface = bodies();
	const JPH::BodyLockInterface& lockInterface = m_physics.GetBodyLockInterfaceNoLock();
	JPH::BodyIDVector added;
	JPH::BodyIDVector existing;
	for (uint32_t index = firstIndex; index < firstIndex + count; ++index)
	{
		const JPH::BodyID id(index);
		if (!isReservedStatic(index) || lockInterface.TryGetBody(id) == nullptr)
		{
			continue;
		}
		existing.push_back(id);
		if (bodyInterface.IsAdded(id))
		{
			added.push_back(id);
		}
	}
	if (!added.empty())
	{
		bodyInterface.RemoveBodies(added.data(), static_cast<int>(added.size()));
	}
	if (!existing.empty())
	{
		bodyInterface.DestroyBodies(existing.data(), static_cast<int>(existing.size()));
	}
}

bool JoltWorld::heldStateHasContactWith(uint32_t firstIndex, uint32_t count) const
{
	OG_CHECK(callerMayAccess(), "JoltWorld::heldStateHasContactWith: called off the world's owning thread, outside a step and the world lock. "
		"Was og-simulationscheduler-withjolt task 39's RW2 m4");
	for (const ReservedContactsOfSlot& entry : m_heldReservedContacts)
	{
		if (m_ring.find(entry.tick) != entry.slot)
		{
			continue;
		}
		for (const uint32_t index : entry.bodyIndices)
		{
			if (index >= firstIndex && index - firstIndex < count)
			{
				return true;
			}
		}
	}
	return false;
}

void JoltWorld::recordReservedContacts(const JoltStateSlot& slot, SimTick tick, const std::vector<uint32_t>& bodyIndices)
{
	for (ReservedContactsOfSlot& entry : m_heldReservedContacts)
	{
		if (entry.slot == &slot)
		{
			entry.tick = tick;
			entry.bodyIndices = bodyIndices;
			return;
		}
	}
	m_heldReservedContacts.push_back(ReservedContactsOfSlot{ &slot, tick, bodyIndices });
}

void JoltWorld::step(float dt)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::step: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	{
		JoltStepFpScope fpScope;
		OG_CHECK(isExpectedJoltStepFpMode(readJoltFpMode()),
			"JoltWorld::step - the FP environment is not FTZ + DAZ + round-to-nearest inside the step scope; every thread must step under the same FP mode");

		const JPH::EPhysicsUpdateError errors = m_physics.Update(dt, 1, &m_tempAllocator, &m_jobSystem);
		++m_physicsStepCount;
		if (errors != JPH::EPhysicsUpdateError::None)
		{
			reportUpdateErrors(errors);
		}
	}
	if (m_afterStep != nullptr)
	{
		m_afterStep(m_afterStepContext);
	}
}

void JoltWorld::setAfterStepObserver(JoltWorldAfterStepFn observer, void* context)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::setAfterStepObserver: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	OG_CHECK(observer == nullptr || m_afterStep == nullptr,
		"JoltWorld::setAfterStepObserver - an observer is already set; clear it (nullptr) before setting another");
	m_afterStep = observer;
	m_afterStepContext = observer != nullptr ? context : nullptr;
}

void JoltWorld::reportUpdateErrors(JPH::EPhysicsUpdateError errors)
{
	const double now = m_clock();
	for (size_t index = 0; index < m_overflow.size(); ++index)
	{
		const JoltContactOverflow kind = static_cast<JoltContactOverflow>(index);
		if ((errors & overflowFlag(kind)) == JPH::EPhysicsUpdateError::None)
		{
			continue;
		}
		OverflowLog& entry = m_overflow[index];
		++entry.occurrences;
		if (entry.lastLineSeconds.has_value() && now - *entry.lastLineSeconds < 1.0)
		{
			continue;
		}
		char lastTick[16] = "none";
		if (m_lastSavedTick.has_value())
		{
			std::snprintf(lastTick, sizeof(lastTick), "%u", *m_lastSavedTick);
		}
		char line[320];
		std::snprintf(line, sizeof(line),
			"[Warning] JoltWorld: Jolt dropped contacts: %s at physics step %llu (last saved sim tick %s); %llu step(s) with this flag since the last line; %s",
			overflowName(kind), static_cast<unsigned long long>(m_physicsStepCount), lastTick,
			static_cast<unsigned long long>(entry.occurrences - entry.occurrencesAtLastLine), overflowRemedy(kind));
		log(line);
		entry.lastLineSeconds = now;
		entry.occurrencesAtLastLine = entry.occurrences;
	}
}

void JoltWorld::saveTick(SimTick tick)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::saveTick: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	JoltStateSlot* slot = m_ring.slotForSave(tick);
	if (slot == nullptr)
	{
		return;
	}
	saveInto(*slot, tick);
	m_lastSavedTick = tick;
	if (m_reservedStaticCount > 0u)
	{
		recordReservedContacts(*slot, tick, m_savedReservedContacts);
	}
}

void JoltWorld::saveScratch()
{
	OG_CHECK(callerMayAccess(), "JoltWorld::saveScratch: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	saveInto(m_ring.scratch(), 0u);
	if (m_reservedStaticCount > 0u)
	{
		m_scratchReservedContacts = m_savedReservedContacts;
	}
}

void JoltWorld::commitScratch(SimTick tick)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::commitScratch: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	m_ring.commit(m_ring.scratch(), tick);
	m_lastSavedTick = tick;
	if (m_reservedStaticCount > 0u)
	{
		if (const JoltStateSlot* committed = m_ring.find(tick))
		{
			recordReservedContacts(*committed, tick, m_scratchReservedContacts);
		}
	}
}

void JoltWorld::saveInto(JoltStateSlot& slot, SimTick tick)
{
	slot.valid = false;
	slot.bodyIds.clear();
	m_savedReservedContacts.clear();
	SaveFilter filter(m_physics.GetBodyLockInterfaceNoLock(), slot.bodyIds,
		m_reservedStaticCount > 0u ? &m_savedReservedContacts : nullptr, m_reservedStaticFirst, m_reservedStaticCount);
	m_recorder.beginWrite(slot.bytes.data(), slot.bytes.size());
	m_physics.SaveState(m_recorder, JPH::EStateRecorderState::All, &filter);
	if (m_recorder.IsFailed())
	{
		char line[192];
		std::snprintf(line, sizeof(line),
			"[Warning] JoltWorld: snapshot of tick %u does not fit in JoltWorldConfig::ringSlotBytes (%u); the tick is not held",
			tick, static_cast<unsigned>(slot.bytes.size()));
		log(line);
		OG_CHECK(false, "JoltWorld: a snapshot overflowed its ring slot; raise JoltWorldConfig::ringSlotBytes");
		return;
	}
	slot.byteCount = static_cast<uint32_t>(m_recorder.bytesWritten());
	slot.sidecar = ConfigSidecar{ m_appliedBodySlotOccupancy, m_shapeEnables.bits() };
	slot.stateHash = liveStateHash();
	slot.tick = tick;
	slot.valid = true;
}

bool JoltWorld::restoreTick(SimTick tick)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::restoreTick: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	const JoltStateSlot* slot = m_ring.find(tick);
	if (slot == nullptr)
	{
		return false;
	}
	return restoreSlot(*slot, RestoreUndo::Take, "restoreTick");
}

bool JoltWorld::restoreFromSnapshot(const JoltStateSlot& slot)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::restoreFromSnapshot: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	if (!slot.valid)
	{
		log("[Warning] JoltWorld: restoreFromSnapshot refused: the slot holds no snapshot; the world is unchanged");
		return false;
	}
	return restoreSlot(slot, RestoreUndo::Skip, "restoreFromSnapshot");
}

bool JoltWorld::restoreSlot(const JoltStateSlot& slot, RestoreUndo undo, const char* caller)
{
	if (!liveBodySetMatches(slot))
	{
		char line[224];
		std::snprintf(line, sizeof(line),
			"[Warning] JoltWorld: %s(%u) refused: the snapshot's body set differs from the live body set; the world is unchanged",
			caller, slot.tick);
		log(line);
		return false;
	}

	JoltStateSlot* undoSlot = nullptr;
	if (undo == RestoreUndo::Take)
	{
		undoSlot = &m_ring.restoreUndo();
		saveInto(*undoSlot, slot.tick);
	}

	if (!restoreBytes(slot))
	{
		const bool undone = undoSlot != nullptr && undoSlot->valid && restoreBytes(*undoSlot);
		char line[224];
		std::snprintf(line, sizeof(line),
			"[Warning] JoltWorld: %s: RestoreState failed for tick %u after pre-validation; the pre-restore world was %s",
			caller, slot.tick, undone ? "restored" : (undoSlot != nullptr ? "NOT restored" : "not saved (no undo)"));
		log(line);
		OG_CHECK(false, "JoltWorld::restoreTick / restoreFromSnapshot - Jolt RestoreState returned false on a pre-validated snapshot");
		return false;
	}

	applyBodySlotOccupancyToSlots(slot.sidecar.occupancy, true);
	m_shapeEnables.restore(slot.sidecar.shapeEnables);
	return true;
}

bool JoltWorld::restoreBytes(const JoltStateSlot& slot)
{
	m_recorder.beginRead(slot.bytes.data(), slot.byteCount);
	const bool restored = m_physics.RestoreState(m_recorder);
	return restored && !m_recorder.IsFailed() && m_recorder.fullyRead();
}

bool JoltWorld::liveBodySetMatches(const JoltStateSlot& slot)
{
	const JPH::BodyLockInterface& lockInterface = m_physics.GetBodyLockInterfaceNoLock();
	for (const JPH::BodyID& id : slot.bodyIds)
	{
		const JPH::Body* body = lockInterface.TryGetBody(id);
		if (body == nullptr || !body->IsInBroadPhase() || body->IsStatic())
		{
			return false;
		}
	}

	m_physics.GetBodies(m_liveBodies);
	size_t liveNonStatic = 0;
	for (const JPH::BodyID& id : m_liveBodies)
	{
		const JPH::Body* body = lockInterface.TryGetBody(id);
		if (body != nullptr && body->IsInBroadPhase() && !body->IsStatic())
		{
			++liveNonStatic;
		}
	}
	return liveNonStatic == slot.bodyIds.size();
}

bool JoltWorld::hasTick(SimTick tick) const
{
	OG_CHECK(callerMayAccess(), "JoltWorld::hasTick: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	return m_ring.find(tick) != nullptr;
}

std::optional<SimTick> JoltWorld::oldestHeldTick() const
{
	OG_CHECK(callerMayAccess(), "JoltWorld::oldestHeldTick: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	return m_ring.oldestHeldTick();
}

void JoltWorld::invalidateAllTicks()
{
	OG_CHECK(callerMayAccess(), "JoltWorld::invalidateAllTicks: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	m_ring.invalidateAll();
}

std::optional<uint64_t> JoltWorld::stateHash(SimTick tick) const
{
	OG_CHECK(callerMayAccess(), "JoltWorld::stateHash: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	const JoltStateSlot* slot = m_ring.find(tick);
	return slot != nullptr ? std::optional<uint64_t>(slot->stateHash) : std::nullopt;
}

void JoltWorld::applyBodySlotOccupancy(const BodySlotOccupancy& occupancy)
{
	OG_CHECK(callerMayAccess(), "JoltWorld::applyBodySlotOccupancy: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	applyBodySlotOccupancyToSlots(occupancy, false);
}

void JoltWorld::applyBodySlotOccupancyToSlots(const BodySlotOccupancy& occupancy, bool forceEverySlot)
{
	JPH::BodyInterface& bodyInterface = m_physics.GetBodyInterfaceNoLock();
	for (uint32_t slot = 0; slot < m_simulatableSlots; ++slot)
	{
		const bool occupied = occupancy.occupied.test(slot);
		if (!forceEverySlot && occupied == m_appliedBodySlotOccupancy.occupied.test(slot))
		{
			continue;
		}
		for (uint32_t templateIndex = 0; templateIndex < m_template.size(); ++templateIndex)
		{
			const JPH::BodyID id = slotBodyId(slot, templateIndex);
			const JPH::ObjectLayer layer = occupied ? m_template[templateIndex].layer : m_layers.parkedLayer();
			if (bodyInterface.GetObjectLayer(id) != layer)
			{
				bodyInterface.SetObjectLayer(id, layer);
			}
			bodyInterface.SetGravityFactor(id, occupied ? m_template[templateIndex].gravityFactor : 0.f);
			if (!occupied)
			{
				bodyInterface.SetLinearAndAngularVelocity(id, JPH::Vec3::sZero(), JPH::Vec3::sZero());
			}
		}
	}
	m_appliedBodySlotOccupancy = occupancy;
}

uint64_t JoltWorld::liveStateHash() const
{
	OG_CHECK(callerMayAccess(), "JoltWorld::liveStateHash: called off the world's owning thread, outside a step and the world lock. Was og-simulationscheduler-withjolt task 39's RW2 m4");
	const JPH::BodyInterface& bodyInterface = m_physics.GetBodyInterfaceNoLock();
	StateHash hash;
	for (uint32_t slot = 0; slot < m_simulatableSlots; ++slot)
	{
		if (!m_appliedBodySlotOccupancy.occupied.test(slot))
		{
			continue;
		}
		for (uint32_t templateIndex = 0; templateIndex < m_template.size(); ++templateIndex)
		{
			const JPH::BodyID id = slotBodyId(slot, templateIndex);
			const JPH::RVec3 position = bodyInterface.GetCenterOfMassPosition(id);
			const JPH::Quat rotation = bodyInterface.GetRotation(id);
			const JPH::Vec3 linear = bodyInterface.GetLinearVelocity(id);
			const JPH::Vec3 angular = bodyInterface.GetAngularVelocity(id);
			hash.u32(id.GetIndexAndSequenceNumber());
			hash.f32(position.GetX());
			hash.f32(position.GetY());
			hash.f32(position.GetZ());
			hash.f32(rotation.GetX());
			hash.f32(rotation.GetY());
			hash.f32(rotation.GetZ());
			hash.f32(rotation.GetW());
			hash.f32(linear.GetX());
			hash.f32(linear.GetY());
			hash.f32(linear.GetZ());
			hash.f32(angular.GetX());
			hash.f32(angular.GetY());
			hash.f32(angular.GetZ());
		}
	}
	hash.u32(static_cast<uint32_t>(m_appliedBodySlotOccupancy.occupied.to_ulong()));
	return hash.value();
}

void JoltWorld::log(const char* message) const
{
	if (m_logger)
	{
		m_logger(message);
	}
}
