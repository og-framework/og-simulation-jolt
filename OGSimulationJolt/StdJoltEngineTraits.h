#pragma once
// SPDX-License-Identifier: MPL-2.0
// docs/StdJoltEngineTraits-rationale.md

#include <cstdint>
#include <mutex>
#include <optional>
#include <vector>

#include "OGSimulation/StaticGeometry.h"
#include "OGSimulationJolt/JoltDeterminismFingerprint.h"
#include "OGSimulationJolt/JoltPhysicsBodyAdapter.h"
#include "OGSimulationJolt/JoltPhysicsBodyReaderAdapter.h"
#include "OGSimulationJolt/JoltPhysicsFactory.h"
#include "OGSimulationJolt/JoltRuntime.h"
#include "OGSimulationJolt/JoltSpatialQueryAdapter.h"
#include "OGSimulationJolt/JoltTickWorldHost.h"

template <typename EngineT, void (*LogFn)(const char*)>
struct StdJoltEngineTraits
{
	using BodyAdapter   = JoltPhysicsBodyAdapter;
	using ReaderAdapter = JoltPhysicsBodyReaderAdapter;
	using QueryAdapter  = JoltSpatialQueryAdapter;
	using Factory       = JoltPhysicsFactory;
	using VizQuery      = JoltSpatialQueryAdapter;
	using VizReader     = JoltPhysicsBodyReaderAdapter;
	using CategoryTable = int;
	using Statics       = JoltTickStatics;

	static constexpr char kName[] = "jolt";

	template <typename SimulatableT>
	using WorldHost = JoltTickWorldHost<SimulatableT, std::mutex, EngineT>;

	static std::optional<std::uint64_t> computeDeterminismFingerprint(void (*logger)(const char*))
	{
		JoltRuntime& runtime = JoltRuntime::acquire(logger);
		const std::uint64_t value = determinismFingerprint(runtime).value();
		JoltRuntime::release();
		return value;
	}

	static Statics splitStatics(const StaticWorldDescription& description, const std::vector<std::uint8_t>& physicsOnly)
	{
		return joltTickWorldHost::splitStatics(description, physicsOnly);
	}

	static void logEngineMessage(const char* message) { LogFn(message); }
};
