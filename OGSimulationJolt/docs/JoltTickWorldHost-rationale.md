<!-- SPDX-License-Identifier: MPL-2.0 -->
# `JoltTickWorldHost.h` / `JoltTickWorldHost.cpp` — rationale

`JoltTickWorldHost` is the Jolt half of a tick-driver host: it owns the physics worlds a simulation steps,
emplaces the session's three adapters over the step world, binds characters into fixed body slots, keeps a
game-thread copy of the step world for queries (the shadow world), streams batches of static geometry in and
out (§16), and logs the contacts each step touched.
It is engine-free and game-agnostic: the game supplies the simulatable type and the owner keys, the engine
supplies a clock, a frame number, a log sink and a lock. The sources hold the licence, the docs pointers,
the code, the `static_assert` and `OG_CHECK` messages, the log strings and five guard tags; everything that
explains them is here. Prohibitions are in `JoltTickWorldHost-guards.md`.

**If this file and the sources disagree, the sources are authoritative and this file is stale.** Fix this
file; do not soften the sources to match it.

⚠ **This file ships with og-simulation-jolt under MPL-2.0.** Everything below is true to a reader with no
game engine and no other repository. The code it replaced lived in a game's engine module; §15 names it.

---

## §1 What it is for, and what it is not

A tick driver (og-simulation's `SimulationTickDriver`) runs a `SimulationStepDriver` over a physics world.
It needs a world host that models `TickDriverWorldHost` (`TickDriverConcepts.h`): a `World`, a step lock, the
two step doors and the thread context. This class is that host for Jolt. Besides the concept's members it
gives the session what it needs from the physics side at world build, at a character's join and leave, and
once per frame on the game thread.

It also models og-simulation's `TickBackendWorldHost` and `TickBackendWorldBuild` (`SimulationTickBackend.h`), the
members og-simulation's `SimulationTickBackend` calls (`build`, `bindIntegratedTickSource`, `rootDeclarationIndex`,
`acquire`, `bind`, `release`, `slotOf` and the three visualization doors), so a game can let that backend drive it.
Two `static_assert`s at the end of the header check both, over og-simulation's simulatable archetype, `std::mutex`,
the self-check engine and the three real adapter optionals; that is why the header includes
`SimulationTickBackend.h`. The archetype checks the declarations; the bodies compile where a game instantiates
the backend with its own simulatable.

It does **not** step anything. The driver opens the step scope, calls `runTick` and calls the two step
doors; this class only answers them. It does not read cvars, own actors, import level geometry or convert
engine units: the engine side does those and passes the results in (`JoltTickWorldHostConfig`, the two
static descriptions, the owner keys and names).

## §2 The template parameters, and how the host learns the diagnostics switch

`JoltTickWorldHost<SimulatableT, LockT, EngineT, LineAllocatorT = std::allocator<char>>`:

- **`SimulatableT`** is the game's character type. The host reads only its physics composite: the slot
  template is folded from `getPhysicsComposite()`'s type (§5), and `bind` writes the bindings through
  `editPhysicsComposite()`. Each declaration must model og-simulation's `PhysicsDeclaration`, and the
  composite must be a `SimulationComposite` (the shadow hand-over slots are sized from its declaration
  count at compile time).
- **`LockT`** is the world lock, "J2" in the design that introduced it. It must model og-simulation's
  `BasicLockable` (`lock()`, `unlock()`); an engine mutex with other member names is wrapped first, as the
  test does with the kit's `WrapperOverLockUnlockOnly`.
- **`EngineT`** models `JoltTickHostEngine` (this header): a constant-expression `kHostDiagnostics`,
  `nowSeconds()`, `frameNumber()`, `logEnabled(level)` and `log(level, line)`. It is the subset of
  og-simulation's `TickDriverEngine` this class uses, so the engine type a tick driver is built with
  models it too. The concept's self-check namespace holds one conforming and two non-conforming shapes.
- **`LineAllocatorT`** is the allocator of the host's three line buffers (§12). Production code keeps the
  default; the test passes a counting allocator to show that a step's Verbose lines allocate nothing.

**The diagnostics switch is a template parameter, through `EngineT`.** The step doors are called by the
driver with the arguments `TickDriverWorldHost` fixes (`afterTick_Step(outcome)`,
`afterRunTick_Step(step, outcome)`), and the second one logs. The host therefore has to hold the engine
anyway; the switch comes with it as `EngineT::kHostDiagnostics`, read once into the private
`kDiagnostics`. Every diagnostic is in the header, behind `if constexpr (kDiagnostics)`:
the bind-table comparison and its two lines, the shadow window and its line, the hash check after a
restore, the shadow build's body-count check, the visualization-door counters, and the overwrite's
visitor. With diagnostics off none of them is compiled; the `[SimHost.Shadow] built` line, the
contact lines and every other line stay. The constants the old code declared only in development builds
(`joltTickWorldHost::kShadowWindowFrames`) are plain declarations, so both settings compile in one
build, and the test instantiates both.

The `.cpp` holds no diagnostic code (§3).

## §3 One copy of the thread-context state per library

`TickDriverThreadContext.h`'s masks and owner counts are `inline thread_local` variables. Each shared
library that compiles a read or write of them gets its own copy (`TickDriverThreadContext-rationale.md`
§7 in og-simulation's docs). In a build where og-simulation-jolt is its own shared library, the host's
`.cpp` is compiled there, while the header template is instantiated where the game names the host. So:

- **every use of the thread context is in the header template**: `configure`, the `WorldLockScope`s
  (`lockForStep`, the build's scope, `bind`'s scope), the step-scope check in the contact recorder, the
  predicates and the two counter reads of the shadow window;
- **the `.cpp` touches none of it.** Its functions, all in namespace `joltTickWorldHost`:
  `splitStatics`, `rootDeclarationIndexOf`, `stepWorldConfigOf`, `buildStatics`, `slotRootBodyId`,
  `boundBodyCount`, `prepareShadowStateSlot` and `copySavedState`. None reads or writes the
  `tickDriverThread` state, none takes a lock scope, and none logs.
- The access predicates handed to `JoltSpatialQueryAdapter` are function pointers to the header's
  instantiation, so the adapter (compiled in og-simulation-jolt) calls code that reads the instantiating
  library's copy.

The runtime lease (`JoltTickRuntimeLease`) is also in the header: `JoltRuntime::acquire` passes the
caller's `JPH_VERSION_ID` to the library, which refuses a caller compiled with other Jolt defines. Moved
into the `.cpp`, that check would compare the library with itself.

## §4 Lifetime and member order

- **`JoltTickWorlds`** holds the runtime lease, the contact counter, the step world, the shadow world, the
  shadow world's three adapters and the slot template. Members are destroyed in reverse declaration
  order, and two `static_assert`s keep the order that matters: the lease outlives both worlds (the last
  `JoltRuntime::release` unregisters Jolt's types and deletes its factory); the counter outlives the step
  world (the world holds a raw pointer to its contact listener until it is destroyed); the shadow world
  outlives its adapters, and its body adapter outlives the reader and the query adapter (the reader holds
  the body adapter's bind table).
- **The step world's adapters are the session's**, not the host's: `build` takes references to three
  `std::optional` objects the caller owns and emplaces them. The caller declares them after the host, so
  they are destroyed first, while the step world they reference is still alive. The host keeps pointers
  to the three optionals for `bind`, `release`, the visualization doors and the bind-table comparison.
- **The thread context** is configured once, by `build`, on the calling thread. Destroy the host on that
  thread where practical; destroyed elsewhere, the owner count stays raised on the configuring thread,
  which is safe (`TickDriverThreadContext-rationale.md` §3). A `FreeRunning` host is built on its runner
  thread and destroyed on the frame thread after the runner is joined, or on the runner itself, never on a
  thread started after the runner ended (§14).
- The host is neither copyable nor movable (the deleted copy operations suppress the moves), and must not
  be: the step world's after-step observer holds `this`.

## §5 `build`

`build(config, queryableStatics, physicsOnlyStatics, bodyAdapter, readerAdapter, queryAdapter)`, on the
thread that will own the world (the game thread in an engine; the runner thread for a `FreeRunning`
authority, §14), in this order:

1. **The stepping mode and the thread context, first.** An `OG_CHECK` refuses `config.freeRunning` on a
   client or together with `config.runInline`. The mode is og-simulation's `StepThreading`: `FreeRunning`
   when `config.freeRunning`; otherwise `Inline` for the authority and for a client with
   `config.runInline`, and `FrameBounded` (a worker client) for any other client. `configure(role, mode)`
   records the role bit (authority 1, client 2) and the mode, marks the calling thread as the role's owner
   and fixes the step and shadow predicates. Then one
   `[SimHost.Mode] role=… stepping=<inline|worker|runner> viz=<stepWorld|shadowWorld|none>` Warning:
   `inline` and `stepWorld` for `Inline`, `worker` and `shadowWorld` for `FrameBounded`, `runner` and `none`
   for `FreeRunning`. The viz word follows the same condition as the shadow world's build (step 6). This must precede
   every adapter emplacement: the query adapter is built with the predicate, and an inline host's game
   thread may register a volume between steps without the lock only because it is the owner thread. An
   `OG_CHECK` right before the first emplacement holds the order (it names what it replaced); the
   `WorldLockScope` the build takes before it also fails its own check if the role is not chosen yet.
2. **The runtime lease** (§3).
3. **The slot template**, folded from the simulatable's physics composite: one `SlotBodyTemplate` per
   declaration, in declaration order, with the declaration index as its index. The factory binds in
   template order, so that order must be the composite's. `rootDeclarationIndexOf` `OG_CHECK`s that
   exactly one declaration is `isRoot` (the body a renderer moves) and returns its index, which a
   presenter reads through `rootDeclarationIndex()`.
4. **The step world's configuration** (`stepWorldConfigOf`): `kMaxSimulatableSlots` slots, the slot
   template, the static layer keys of both static parts (queryable first), the gravity, and a ring of
   `config.clientRingDepthTicks` on a client and none on the authority, which never resimulates. The
   default ring depth is og-simulation's `rollbackWindowHardCap` plus 2. Its `accessCheck` is the
   context's `entryCheck()`: the step predicate in `FreeRunning`, `nullptr` in the other two modes (§14).
5. **Under the world lock:** the step world; if `config.contactCounts`, the contact counter as its
   listener, the after-step observer and the contact buffer's reservation (§9); the statics
   (`buildStatics`, below); the body adapter, the reader over its bind table, the query adapter with
   `config.mappedCategories` and the step predicate; the physics-only statics excluded from queries; one
   `[SimHost.World]` Warning with the slot count, bodies per slot, ring depth and the two parts' shape
   and body counts. Nothing contends for the lock at build; a worker client's query predicate demands it.
6. **The shadow world**, for `FrameBounded` only, that is on a worker client (§11).
7. **One `[SimHost.Contacts] installed=…` Warning**, and an `OG_CHECK` that the step world's listener is
   set exactly when the counter was installed and that the shadow world has none.

**The statics.** `buildStatics` runs two `JoltStaticWorldBuilder`s on one world, the queryable part first,
then the physics-only part, and returns each builder's body ids. Both worlds are built by this one
function, so they get the same calls in the same order and the same static body ids; a query hit's
static key is the body index, so the order must also be the same on every peer. `splitStatics` splits
an imported description into the two parts by a per-shape flag, the shape order kept; it
`OG_CHECK`s one flag per shape.

**`[SimHost.World]`'s counts** are shapes (`statics=`, `physicsOnlyStatics=`) and bodies (`staticBodies=`,
`physicsOnlyBodies=`). A builder may put several shapes into one body (a chunk), so the two differ.

## §6 Slots

A character owns one of the world's fixed slots from its first acquire until it leaves, and the same slot
on every peer. The bookkeeping is og-simulation's `TickSlotTable` (its rationale has the rule, the waits and
the `[SimHost.Slot]` lines); the host adds the Jolt parts.

- **`acquire(key, name, isAuthority, replicatedSlot, publish)`** asks `slotOf(key)` first, then the table's
  `acquire`, and calls `publish(slot)` only when the peer is the authority, the acquire returned a slot and
  the key held none before. An acquire for a key that already holds a slot returns the same slot, and the
  authority's replicated slot must be written once.
- **`release(key, id, pushBodySlotOccupancy)`** frees the key's slot in the table, then calls
  `pushBodySlotOccupancy(slot, false)`, clears the slot's bind-table entries in the step world, logs
  `[SimHost.Bind] release id=… slot=… boundBodies=… slotsInUse=…` (Warning; `slotsInUse` read after the
  table forgot the key), and mirrors the release into the shadow world (§11). It returns the slot, or
  nothing for a key that held none (then it does nothing else).
- **Occupancy is never applied here.** A slot's bodies stay parked until the step applies the occupancy
  command the caller pushes; `pushBodySlotOccupancy` is the caller's door to that command ring (the tick driver's
  `pushBodySlotOccupancy`). The release clears the bind table on the calling thread without the lock, as the code
  it replaced did (§14). A caller whose step thread can still read a released slot's bind-table entries
  needs the release under the lock.
- `slotOf(key)` and `slotsInUse()` expose the table's two queries.
- **In `FreeRunning`**, `acquire` and `release` first `OG_CHECK` that the caller is the owner thread, the
  runner (§14).

## §7 `bind`

`bind(slot, id, simulatable, staticData, onWorldLockWait)` binds the slot's bodies to one character, for a
slot `acquire` returned.

1. It takes the world lock, timing the wait with the engine clock, and hands the wait to
   `onWorldLockWait(seconds)` (the tick driver's `noteWorldLockWait`).
2. Under the lock: a `JoltPhysicsFactory` over the session's body adapter, the slot template, the slot and
   `id` as the simulatable id, with the session query adapter's `registerShape` as the shape registrar;
   then, for each declaration in composite order, `createPhysicalObject`, and the bindings written: the
   body id, the parent (the slot's root body), the attachment offset and shape ids, and each declaration
   volume registered with the root as the ignored body. The lock covers all of it: on a worker client the
   step reads the bodies, the bind table and the query adapter's tables, and the query adapter's predicate
   refuses a registration outside it.
3. After the lock: one `[SimHost.Bind] bind id=… slot=… body0=… boundBodies=… slotsInUse=…` Warning. `body0`
   is the Jolt body index of the slot's first template body, so two peers' lines show the same body ids,
   not only the same slot.
4. The bind mirrored into the shadow world (§11).

`id` must be the same on every peer (the game's peer-stable key), because the query adapter orders hits by
it. The lock is not recursive: do not call `bind` with the world lock held. In `FreeRunning`, `bind` first
`OG_CHECK`s that the caller is the owner thread, the runner (§14).

## §8 The visualization doors

`editVizQuery()` and `getVizReader()` return the step world's query adapter and reader on an inline host
(the game thread steps, so it may query between steps), and the shadow world's on a worker client.
`registerVizVolume(descriptor, key, name, isAuthority, replicatedSlot, publish)` acquires the key's slot as
`acquire` does and registers the volume, with the slot's root body as the ignored body, in the same world
the two doors hand out; while the acquire waits it returns nothing and the caller retries. With diagnostics
on, each door counts which world it handed out, for the shadow window (§11). A `FreeRunning` authority has
no game-thread viz world, so each of the three doors is refused there by an `OG_CHECK` (§14).

## §9 The step doors

- **`lockForStep()`** returns a `WorldLockScope<LockT, JoltWorldAccessScope>`: the lock, the Jolt access
  scope and this role's "lock held" bit. The driver holds it for the whole `runTick` and opens the step
  scope itself.
- **`afterTick_Step(outcome)`**, from the driver's `afterTick` hook, hands the step's saved state to the
  shadow world (§11). It does nothing on an inline host.
- **`afterRunTick_Step(physicsStep, outcome)`**, after `runTick` returns, logs that `runTick`'s contact
  steps when the counter is installed.

**The contact steps.** The step driver runs a resimulation's replayed steps and the forward step inside
one `runTick`, and its hooks fire once per `runTick`, never during the replay. So the per-step record comes
from the step world's after-step observer: after every world step, forward or replayed, it drains the
counter into a buffer with the integrated tick and the world's step count. `afterRunTick_Step` then checks
that it drained exactly `replayedTicks + 1` records, logs every record but the last as replayed, and clears
the buffer. The buffer is reserved at build for the ring depth plus one (a replay never exceeds the ring);
an `OG_CHECK` fires before a push past it.

**The integrated tick** is the manager's: call `bindIntegratedTickSource(manager)` once, before the first
step, with any object that has `currentIntegratedTick()`. The host stores a pointer and a captureless
thunk. An `OG_CHECK` fires if a step records a contact step without one. Nothing else reads it.

**The Verbose line**, one per contact step that touched a contact, only when the engine has Verbose
enabled:

```
[Verbose][SimHost.Contacts] tick=%u step=%llu worldStep=%llu replay=%d manifolds=%u added=%u rootRoot=%u rootChild=%u rootStatic=%u childChild=%u childStatic=%u staticStatic=%u ids=%s idsDropped=%u declarationsDropped=%u
```

`ids` lists each simulatable id that took part, as `id:rootRoot/rootChild/rootStatic/childChild/childStatic:0x<child declarations>`
in the counter's order, or a dash; the field meanings are `JoltContactCounter-rationale.md`'s. The ids are
formatted piece by piece into a reserved buffer and the line into another (§12), so a step at Verbose
allocates nothing while both fit their reservations.

## §10 The game-thread doors

- **`restore_GameThread(frameNumber, onRestore)`**, once per frame before anything reads the shadow world,
  on a worker client (on an inline host it returns at once). It peeks the newest handed-over state and
  restores it only if its sequence is newer than the last one restored: each published state is restored
  at most once, and a frame with nothing newer counts as unchanged. A restored state's timing and whether
  it was refused go to `onRestore(seconds, refused)` (the tick driver's `noteShadowRestore`), timed with the
  engine clock. A refused state (its body set differs; og-simulation-jolt logs the Warning) is not retried.
  It records `frameNumber` for the overwrite's check.
- **`overwriteShadowPoses_GameThread(poses, forEachTargetSlot, visitor)`**, after the restore, writes the
  rendered poses into the shadow world's slot bodies so the visualizations query what is shown.
  `forEachTargetSlot(visit)` calls `visit(id, slot)` once per render target that holds a slot, in the
  caller's target order (it is the spec's slot lookup). For each declaration with a pose in `poses` and a
  bound shadow body, the pose's position and, where it has one, rotation are set. With diagnostics on,
  `visitor(id, declarationIndex, pose, readBack)` is then called, where `readBack()` returns the shadow
  reader's transform of that body, for the caller's tolerance check and its Warning; the read happens only
  if the visitor calls it. An `OG_CHECK` requires the restore to have run in
  the engine's current frame: a restore after the overwrite would put the newest step back.

## §11 The shadow world

On a worker client the step runs on another thread, so the game thread may not query the step world. The
visualizations query a second world instead, which only the game thread touches and which is restored once
per frame from the newest state the step saved. `Inline` and `FreeRunning` hosts build none.

- **Construction** (end of `build`): the step world's configuration with two fields changed, a ring depth of
  0 (it never saves a tick) and a 64 KiB temp allocator (`kShadowTempAllocatorBytes`; it never steps, where
  the step world's default is 16 MiB); its `accessCheck` set to `nullptr` explicitly, so a check installed on
  the step world is never inherited (the shadow is the game thread's world, and its query adapter's shadow
  predicate is its check; in `FrameBounded`, the only mode that builds it, the step world has no check
  either, so the value is the step world's); the statics by `buildStatics` from the same two descriptions; its own
  body adapter, reader and query adapter, the physics-only statics excluded as in the step world, and the
  shadow predicate (the owner thread only). An `OG_CHECK` first requires the step world's ring slots to have
  `JoltWorldConfig`'s default size, the size the hand-over slots are pre-reserved to.
- **The build check.** The restore compares only slot bodies (the save filter skips statics), so a shadow
  whose statics differed would restore without complaint. One `[SimHost.Shadow] built bodies step=…
  shadow=… sameStatics=…` Warning on every build, and, with diagnostics on, an `OG_CHECK` that the slot
  plus static body counts and the static body ids agree.
- **Mirroring.** A step-world bind writes things no saved state carries: the bind table, the query
  adapter's shape registrations and each body's defaults and user data. So every bind runs the same factory
  bind over the shadow's adapters (same template, slot, id and options), and every release clears the
  shadow's bind table for the slot. Declaration volumes are not registered in the shadow; the
  visualizations use only the volume `registerVizVolume` registers there.
- **The comparison** (diagnostics on), after each mirrored bind and release: every slot body's id,
  binding and locked-rotation inertia must agree between the two bind tables, and after a bind the body,
  shape and parent ids the two factories returned too. `[SimHost.Shadow] bindCompare … equal=1` at Log, or
  `equal=0` with the differing count at Warning.
- **The hand-over** (`afterTick_Step`, the step's thread): only when the step saved a state
  (`stepAllocatesFrontierSlot`; a Stall step saves none) and only on a worker client. The ring's state for
  the step's tick is copied into a pooled slot of a three-slot `SnapshotChannel` (bytes into storage sized
  at construction, body ids into a vector reserved for every slot body), stamped with a sequence number and
  committed. A tick the ring does not hold counts as missing. The game thread holds at most one slot, so
  the writer always finds a free one; an `OG_CHECK` holds that.
- **The window** (diagnostics on): every `kShadowWindowFrames` (600) frames one `[SimHost.Shadow]
  role=Client …` line at Log with the frames, restores, unchanged frames, refusals, states published and
  missing, hash agreements after a restore, the last restore's occupied slots, tick and the slowest restore,
  the visualization doors' counts, the predicate counters of this thread (shadow-predicate calls, and
  step-predicate calls on the owner thread outside the lock), the bind comparisons so far and the channel's
  drops. The first window counts the thread's predicate calls from zero, the later ones from the previous
  window's end. A restore whose live hash differs from the saved one logs one `[SimHost.Shadow] HASH`
  Warning per window.

## §12 Lines, levels and buffers

| line | level | when |
|---|---|---|
| `[SimHost.Mode]` | Warning | `build`, first |
| `[SimHost.World]` | Warning | `build` |
| `[SimHost.Shadow] built` | Warning | `build`, worker client |
| `[SimHost.Contacts] installed` | Warning | `build`, last |
| `[SimHost.Slot] wait` / `assigned` | Log | `acquire` (the table's) |
| `[SimHost.Bind] bind` / `release` | Warning | `bind` / `release` |
| `[SimHost.Shadow] bindCompare` | Log (`equal=1`), Warning (`equal=0`) | after a mirrored bind or release, diagnostics on |
| `[SimHost.Shadow] HASH` | Warning | after a restore, once per window, diagnostics on |
| `[SimHost.Shadow] role=Client` | Log | every 600 restore frames, diagnostics on |
| `[Verbose][SimHost.Contacts]` | Verbose | `afterRunTick_Step`, counter installed |
| `[SimHost.Stream] reserved` | Warning | `build`, streamed slots configured (§16.6) |
| `[SimHost.Stream] slot=` | Warning | `applyStreamedStatics_Step`, one per change (§16.6) |

- Every format string but the two `[SimHost.Stream]` lines is the old code's, byte for byte; a line is formatted only
  when the engine has its level enabled.
- The game-thread lines share one buffer, the step thread's contact lines use two others and its stream lines a fourth,
  so the two threads never write one buffer. Each is reserved at construction (`kReservedLineChars`,
  `kReservedContactIdsChars`) and formatted with og-simulation's `formatHostLine`, which never truncates and
  grows a buffer only for a line longer than its capacity.

## §13 Tests and poisons

`JoltTickWorldHostTest.cpp` in og-simulation-tests (`[JoltTickWorldHost]`) runs real Jolt worlds with the
tick-driver kit's fake engine and a two-declaration test simulatable:

- `JoltTickWorldHost.Build.InlineHostRegistersAVolumeFromTheConfiguringThreadWithoutTheLock`: an inline
  authority and an inline client register a volume on the step query adapter from the building thread,
  without the lock, right after `build`.
- `JoltTickWorldHost.Build.WorkerClientBuildsAShadowWorldWithTheSameStatics`: the built line with
  `sameStatics=1`, and both worlds' static bodies where a reference world built queryable-first puts them.
- `JoltTickWorldHost.Bind.BindReleaseAndRebindLeaveTheTwoBindTablesEqual` and
  `JoltTickWorldHost.Bind.TheAuthorityPublishesOnlyANewAssignment`.
- `JoltTickWorldHost.Shadow.HandOverPublishesOnlyOnFrontierSavingStepsAndRestoresOncePerSequence`,
  `JoltTickWorldHost.Shadow.InlineHostHasNoHandOverAndNoRestore` and
  `JoltTickWorldHost.Shadow.OverwriteWritesTheRenderPosesIntoTheRestoredShadow` (both diagnostics settings).
- `JoltTickWorldHost.Contacts.OneRunTickWithAFiveTickReplayRecordsSixContactSteps`: a real
  `SimulationStepDriver` with a five-tick replay; six records, five marked replayed, no line-buffer
  allocation at Verbose, nothing formatted at Log.
- `JoltTickWorldHost.Predicates.RefuseANonStepNonLockCallerInWorkerMode`.
- `JoltTickWorldHost.Lines.MatchTheGoldens`: every line above except `HASH` (a consistent pair of worlds
  restores to an equal hash, and the hand-over has no test seam), with both diagnostics settings.
- `JoltTickWorldHost.Statics.SplitByThePhysicsOnlyFlags`.
- `JoltTickWorldHost.Build.AFreeRunningAuthorityBuildsOnItsRunnerWithoutAShadowWorld`: a `FreeRunning`
  authority built on a `std::thread`, kept alive while the test thread probes. On that thread: the owner
  query, `FreeRunning`, no shadow world, an entry check and `callerMayAccess()` true. On the test thread,
  which owns no authority context: `callerMayAccess()` false. The three build lines, the Mode line reading
  `stepping=runner viz=none`. Then the host is destroyed on the test thread while the runner lives: the test
  thread's authority owner count is unchanged, and the runner's stays raised by one (§14).
- `JoltTickWorldHost.Bind.AFreeRunningHostBindsOnTheRunnerUnderTheEntryCheck`: two slots acquired and bound
  on a runner thread under the installed check give the same result as an inline authority's binds of the
  same keys, names and ids: every slot body's id, binding and locked-rotation inertia, the bound-body count,
  the declaration bindings, and the `[SimHost.Slot]` and `[SimHost.Bind]` lines. The test thread reads the
  check before the inline authority exists (false) and after it is built on the test thread (true: §14's
  role scope).

Poisons seen failing on 2026-10-16 (each applied, built, run and reverted byte-exactly): the thread context
configured after the adapter emplacement (an `OG_CHECK` aborts `build`; with checks compiled out the
inline registration case fails); the physics-only statics built first (the static positions differ from the
reference); a state restored twice (the restore count); the bind mirror or the release mirror deleted, or
the shadow keeping the step's ring depth (the bind-table and line goldens); occupancy applied on the game
thread instead of pushed; the bind outside the lock on a worker client (the query adapter's `OG_CHECK`); the
contact line's buffer released after each `runTick` (the allocation count); the Verbose gate or the replay
flag lost; a hand-over on a Stall step.

Poisons seen failing on 2026-11-13, for the `FreeRunning` build (each replacement counted once, built, run
by name, restored and recompiled): the shadow world built on `!stepsInline()` instead of `FrameBounded` only
(the Build case: a shadow world exists, and the lines read `viz=shadowWorld` with a `[SimHost.Shadow] built`
line); the step world's `accessCheck` left unset (the Build case's test-thread check and the Bind case's
first test-thread check both read true).

## §14 `FreeRunning`: the build on the runner

`config.freeRunning` selects og-simulation's `StepThreading::FreeRunning`: an authority whose steps run on a
dedicated runner thread, which pumps, steps and idles in og-simulation's `SimulationTickDriver` authority
loop. Only the authority runs it, and never together with `runInline`; `build` refuses both by an
`OG_CHECK` before it configures anything.

- **The build runs on the runner.** The runner calls `build` (og-simulation's
  `SimulationTickBackend::runAuthorityLoop` does it first), so `configure` marks the runner as the role's
  owner. Every later call that reaches the world, from the statics and the adapter emplacement in `build`
  to every bind and release, runs on that thread, with the world lock where it is taken today.
- **No shadow world.** The game thread queries nothing in this mode: it reaches the authority through
  queues and snapshots only. `build` builds the shadow world for `FrameBounded` only, the Mode line reads
  `viz=none`, and `editVizQuery`, `getVizReader` and `registerVizVolume` are refused by an `OG_CHECK`.
  `afterTick_Step`, `restore_GameThread` and `overwriteShadowPoses_GameThread` do nothing, as on an inline
  host.
- **Owner-only slot calls.** `acquire`, `release` and `bind` `OG_CHECK` that the caller is the owner thread.
  The game thread hands a join or a leave to the runner through the game's own queue.
- **The installed entry check.** The step world's `accessCheck` is the context's `entryCheck()`, the
  authority's inline predicate owned by the runner. The runner passes it outside a step and the lock; any
  other thread passes only inside a step of the role or under the role's world lock. Every state-touching
  entry of `JoltWorld` and of the two body adapters `OG_CHECK`s it (`JoltWorld-rationale.md` §15). The
  other two modes get `nullptr`, so they keep exactly the checks they had.
- **The check is per role and thread, not per world.** The predicate asks whether the calling thread owns
  an authority context, not this one. A thread that owns another authority host (an `Inline` one built on
  it) passes this world's check too. A game runs one authority per process, so the frame thread owns none
  in this mode; the Bind case reads both sides.
- **Which thread destroys.** The runner is dedicated: one thread per loop, which exits when the loop
  returns (`TickDriverThreadContext-rationale.md` §8). Destroy the host on the frame thread after joining
  the runner, or on the runner, never on a thread started after the runner ended: such a thread can reuse
  the runner's thread id, pass the context's destructor condition and wrap its own owner count.
  Destroyed on the frame thread, the context leaves the frame thread's count untouched and the runner's
  raised, which ends with the runner thread. The Build case destroys it so and reads both counts.
- **Nothing else changes.** `Inline` and `FrameBounded` take the same branches, print the same lines (the
  goldens are unmodified) and install no entry check.

## §15 Provenance

Moved from the brawler game's engine module, where the Jolt backend host held the same code in its
JoltBackendUImpl files (historical name; TickDriverBackendUImpl since og-tickdriver task 15b) (og-tickdriver task 6): the runtime lease and the worlds struct with its two
destruction-order asserts, the stepping-mode decision, the world build, the shadow world's build, bind
mirror, release and bind-table comparison, the slot release, the bind, the root-body and bound-body
helpers, the visualization doors, the shadow hand-over and restore with its window, the shadow overwrite,
and the contact recorder and its lines. Its static import split moved here as `splitStatics`. Every
`checkf` became an `OG_CHECK` without printf arguments, and each message names the check it replaced. The
slot table had already moved to og-simulation's `TickSlotTable`. Prohibitions that guarded the moved code
there are now this file's G-01 to G-05 (the guards doc names each predecessor). The `FreeRunning` build (§14)
was added by og-input-latency task P11-7. Streamed statics (§16) were added by og-brawler-bevy task 9.

## §16 Streamed statics (added 2026-12-01)

A host can load and evict batches of static geometry while it steps: terrain chunks and props, each a
`StaticWorldDescription` in a **slot**. The queue, the order, the refusals and the slot bookkeeping are og-tickdriver's
`StreamedStaticSlots` (`StreamedStaticSlots-rationale.md`); this host adds the configuration, the two doors, the apply
point, the shadow world's mirror, the line, and Jolt's three backend members.

### §16.1 The configuration

`JoltTickWorldHostConfig::streamed` is a `StreamedStaticConfig`: `slots`, `bodiesPerSlot`, `layerKeys`.
- **`slots = 0`, the default, changes nothing.** No layer key is added, `maxBodies` keeps its default, nothing is
  reserved and no `[SimHost.Stream]` line is printed, so the body count and every body id equal a host's without the
  field (`JoltStreamedStatics.Default.NoStreamedSlotsReserveNothingAndKeepTodaysBodyIds`).
- **`slots > 0`:**
  - `addStreamedStatics` adds each layer key as a static-class key to the step world's configuration, because the layer
    table is fixed when the world is built;
  - it raises `maxBodies` to at least `1 + slot bodies + start-static shapes + slots · bodiesPerSlot`. A start shape makes
    at most one body, so that is an upper bound;
  - after the start statics are built, `JoltWorld::reserveStaticBodyIds(slots · bodiesPerSlot)` reserves the run of ids
    that follows them. The shadow world, built from the same configuration by the same calls, reserves the same run; an
    `OG_CHECK` compares the first ids.
- **An `OG_CHECK`** refuses `slots > 0` with `bodiesPerSlot = 0`.

The start statics are identical on every peer, so the first reserved id is too, and so is every slot's run
(`StreamedStaticSlots-rationale.md` §3).

### §16.2 The doors

- `queueStreamedBatch(slot, batch, physicsOnlyShapes = {})` queues a load. `physicsOnlyShapes` has the meaning of the
  start statics' flags; a batch with any flag set is refused (`StreamedStaticSlots-rationale.md` §8).
- `queueStreamedRemove(slot)` queues an evict.

Both are the owner thread's (an `OG_CHECK`): the frame thread of an `Inline` or `FrameBounded` host, the runner of a
`FreeRunning` one. Each builds the change and pushes it with og-tickdriver's `StreamedStaticSlots::queueChange` on the
64-change queue; an `OG_CHECK` fires if no step has drained a full queue.

### §16.3 The apply, per run mode

`applyStreamedStatics_Step()` is called by `TickDriverStepHooks::beforeTick` on every role, once per `runTick`, before the
step driver's resimulation check. It reads the queue's size and returns when nothing is queued: Unreal's sessions use this
host, so that read is a per-step cost with nothing queued. Otherwise an `OG_CHECK` requires a step scope on this thread, and
it calls og-tickdriver's `StreamedStaticSlots::applyQueued` over the step world, which applies the changes in queue order;
the host logs one line per result (§16.6) and, with a shadow world, hands each change and its outcome to the mirror
(§16.5).

| run mode | role | thread | when |
|---|---|---|---|
| `FreeRunning` | authority | the runner | at the start of each step the runner runs |
| `FrameBounded` | client | the step worker | at the start of each step of a dispatched batch |
| `Inline` | authority, or a client stepping inline | the frame thread | between steps: at the start of the next step |

In every mode the driver holds `lockForStep()` for the whole `runTick`, so the change is applied under the world lock. A
change queued between two steps is in the world for the second; one queued while a worker batch runs is applied by the
next step the worker runs.

### §16.4 Jolt's part

`joltTickWorldHost::StreamedBackend` models og-tickdriver's `StreamedStaticBackend` over one world:
- **create with ids:** `buildStreamedBatch` builds the batch with a fresh `JoltStaticWorldBuilder` whose
  `reservedBodyIds` is the slot's run (`JoltStaticWorldBuilder-rationale.md` §13). The builder plans every body first, so
  a batch that needs more bodies than the run creates none;
- **destroy:** `JoltWorld::destroyReservedStaticBodies`;
- **the held-contact query:** `JoltWorld::heldStateHasContactWith`, whether a state the world's ring still holds saved a
  contact pair with one of the bodies (`JoltWorld-rationale.md` §16). A world with no ring (an authority, the shadow world)
  holds none.

### §16.5 The shadow world's mirror

A `FrameBounded` client has a shadow world (§11). It follows the step world: `applyQueued` pushes each change the step
applied, with its outcome, on a follow queue (step worker → frame thread), and `restore_GameThread` drains it first thing
each frame through `followStreamed_GameThread` (an `OG_CHECK` requires the owner thread), with a second
`StreamedStaticSlots` and its own `StreamedBackend`. A refused change is counted and not applied; an applied one is applied
to the shadow world and decides as the step did (`StreamedStaticSlots-rationale.md` §6). So the shadow world never removes a
batch the step kept, also when a held-contact refusal's check is compiled out. The shadow world reserved the same run, so a
followed body has the step world's id, and a query that hits it reports the same static key (a static hit's key is its body
index). The step's table counts and logs, the mirror only counts.

From the step's apply to the next frame's restore, the step world holds a change the shadow world does not yet hold. Only
visualization queries read the shadow world, and the shadow restore checks only the slot bodies (§11), so for at most that
frame a visualization query may miss a just-loaded batch or still hit a just-evicted one.

### §16.6 The line

One line per change, from the step, at Warning, into its own buffer:

```
[SimHost.Stream] slot=%u key=0x%016llx op=%s tick=%u bodies=%u
[SimHost.Stream] slot=%u key=0x%016llx op=refused tick=%u bodies=%u reason=%s
```

- `op` is `add`, `remove` or `refused`; `reason` is the outcome's name (`slotOutOfRange`, `slotOccupied`, `slotEmpty`,
  `physicsOnly`, `undeclaredLayer`, `tooManyBodies`, `heldContact`).
- `key` is the batch's `staticWorldChecksum`: for a load, the queued batch's; for an evict, the evicted batch's; 0 for a
  refused evict of an empty or unknown slot.
- `tick` is the integrated tick source's current tick when one is bound (`bindIntegratedTickSource`), else 0. The change
  is in the world from the next tick on.
- `bodies` is the number created or destroyed; for `tooManyBodies`, the number the batch needed.

At build, a host with `slots > 0` prints one more line after `[SimHost.World]`:
`[SimHost.Stream] reserved slots=%u bodiesPerSlot=%u firstBody=%u layerKeys=%u maxBodies=%u`.

### §16.7 How a session host reaches the doors

The world host is owned by the session host, which builds a `SimulationTickBackend` over it by reference; the backend's
`SimulationTickDriver` holds a pointer to it and runs the apply through its step hooks (§16.3). Neither the backend nor a
session host forwards the two doors today. A session host that streams adds those forwards and calls them on the owner
thread: its frame thread, or for a `FreeRunning` authority its runner, where its acquires and binds already run.

### §16.8 Tests

og-simulation-tests' `Jolt/JoltStreamedStaticsTest.cpp` (`[JoltTickWorldHost]`) drives a one-capsule simulatable over a
box floor and two 65-sample height-field chunks with this host's doors, stepping as the driver does (the apply, then the
world step and the ring save, under `lockForStep` and a step scope). Rule R's control, its candidates and its poisons are
in `StreamedStaticSlots-rationale.md` §9. Also:
- the reserved run follows the start statics, and a slot's ids are the same whichever order the batches arrive in;
- each refusal: one body too many, an undeclared layer key, a physics-only shape; refused batches create no body;
- the step world holds a batch, and loses it, at its next apply, and the shadow world at the next `restore_GameThread`; the
  two tables' counts are equal;
- a remove and then an add to one slot in one drain apply in queue order;
- with checks compiled out (the standalone Release build only), a refused removal leaves the shadow world agreeing with the
  step, and a later add to that slot is refused by both;
- `TickDriverStepHooks::beforeTick` applies the queue on both roles;
- the lines, against goldens;
- a hidden death case (`[.][OGSimDeath]`) for the held-contact check, and a hidden survey (`[.][JoltStreamedStaticsSurvey]`)
  that prints the first differing tick of each candidate and poison.
