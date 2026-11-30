<!-- SPDX-License-Identifier: MPL-2.0 -->
# `StdJoltEngineTraits.h` — rationale

`StdJoltEngineTraits<Engine, LogFn>` is og-simulation-jolt's engine traits for a session host that is not Unreal: the types and
statics og-sim-session's `SessionRuntime` reads from its `EngineTraits` (the body, reader and query adapters, the factory, the
visualization query and reader, the statics, the world host, the backend's name and fingerprint, the static-world split and the
engine's log). og-brawler-bevy task 3 moved it here from og-sim-session's headless test, where it was the test's own engine
traits, so that every engine-free host (og-sim-host's Std port, og-brawler-bevy's game) takes one copy.

## §1 The two parameters

- **`EngineT`** is the session's step engine, which the Jolt world host is templated on
  (`JoltTickWorldHost<Simulatable, std::mutex, EngineT>`). og-simulation-jolt cannot name og-sim-host's engine (tier 2 does not include tier 4), so the host
  passes its own.
- **`LogFn`** is the function the Jolt runtime and the world host log through (`logEngineMessage`). It is a template parameter,
  not a member, because the traits are a type with static members only: the runtime and the world config take a plain function
  pointer.

Unreal keeps its own engine traits, whose world host locks with Unreal's mutex wrapper and steps on Unreal's engine
(`og-simulation-ue: Source/OGSimulationJoltUnreal/JoltEngineTraitsUImpl.h:34`); these are the standard-library twin.

## §2 What each member is

- The adapters and the factory are og-simulation-jolt's (`JoltPhysicsBodyAdapter`, `JoltPhysicsBodyReaderAdapter`,
  `JoltSpatialQueryAdapter`, `JoltPhysicsFactory`); the visualization query and reader are the same two.
- `CategoryTable` is `int`: the Std host maps no engine categories.
- `kName` is `"jolt"`, the name the runtime prints on its `[SimHost.Backend]` line.
- `computeDeterminismFingerprint` acquires the Jolt runtime, reads its determinism fingerprint and releases it.
- `splitStatics` is the world host's own split of the static world into Jolt's statics (`joltTickWorldHost::splitStatics`).
