<!-- SPDX-License-Identifier: MPL-2.0 -->
# `JoltStaticWorldBuilder.h` / `JoltStaticWorldBuilder.cpp` — rationale

Builds a `JoltWorld`'s static geometry (the arena) from og-simulation's engine-independent
`StaticWorldDescription` (`StaticGeometry.h`). It is the Jolt implementation of the `StaticWorldBuilder`
concept; a `static_assert` at the end of the header checks the signature.

**If this file and the sources disagree, the sources are authoritative and this file is stale.**

---

## §1 Use and lifetime

1. The host imports its level into a `StaticWorldDescription`.
2. The world is built with that description's layer keys:
   `JoltWorldConfig::staticLayers = staticLayerKeysOf(description)` (`JoltLayerTable-rationale.md` §6).
   Layers are allocated once, when the world is built, so the builder cannot add one later.
3. A `JoltStaticWorldBuilder` is made over the world and `build(description)` is called **once**,
   before the first saved tick. A second call fails an `OG_CHECK` and adds nothing (with checks
   compiled out it logs a warning).

The statics are never removed and never saved: `JoltWorld`'s snapshot filter skips static bodies
(`JoltWorld-rationale.md`), and every peer builds the same statics from the same description (§5). A streamed batch is
the exception: its own builder builds it into reserved ids at any tick, and the world removes it (§13).

The builder takes its own logger (the same function type as the world's), and an optional
`JoltStaticWorldBuilderOptions`.

## §2 Shape mapping

| `StaticShape` alternative | Jolt shape |
|---|---|
| `StaticBox` | box, with a convex radius (§3) |
| `StaticSphere` | sphere |
| `StaticCapsule` | Jolt capsule (Y axis, the frame's up) built by `joltFrame::capsuleShapeFromSettings` (`JoltFrame-rationale.md`); cylinder half height = `totalHalfHeight` − `radius`. A capsule with `totalHalfHeight` equal to `radius` is a sphere; one with `totalHalfHeight` < `radius` is invalid (§6) |
| `StaticConvexHull` | convex hull of the points, with a convex radius (§3) |
| `StaticTriangleMesh` | mesh shape; the triangles keep the description's winding (guard G-02) |
| `StaticHeightField` | height-field shape, one static body of its own (§12) |

The shape builder is a visitor over the `StaticShape` variant, so a new alternative does not compile
until it has an arm. A `static_assert` on `kStaticShapeTypeCount` also names the build summary line,
which prints one count per type.

Cylinders and planes are follow-on 16 (they are not in `StaticShape` yet).

**Units.** Every length (half extents, radii, points, vertices, translations) is og-simulation metres,
Jolt's unit too, and passes unconverted; the builder only copies glm vectors into Jolt vectors.
Scale factors are unitless.

## §3 Convex radius: the host engine's collision margin

Jolt rounds the edges of boxes and convex hulls by a convex radius: the core shape is shrunk by the
radius and the radius is added back, so faces stay where they are and only edges and corners round
off. The host engine whose levels the first importer reads does the same with a collision margin for
boxes and convexes: by default 5% of the shape's size, capped at 10 cm (DefaultCollisionMarginFraction
= 0.05 and DefaultCollisionMarginMax = 10 in that engine's rigid evolution header). Which size that
engine measures (a full or a half extent) was not checked.

The builder uses the same rule by default (`JoltStaticWorldBuilderOptions` ::
`convexRadiusFractionOfMinExtent` = 0.05, `maxConvexRadius` = 0.1 m, the host engine's 10 cm). The
smallest extent is the
smallest full edge of a box, or of the axis-aligned bounds of a hull's points. Jolt can lower the
radius further for a hull it cannot shrink that far. This replaces Jolt's own default (a fixed 5 cm)
so that a capsule sliding over an arena edge meets the same rounding as before. Whether the two engines
then behave the same at an edge is for the parity playtest to judge; nothing here measures it.

## §4 Grouping into bodies, and chunks

Every Jolt body has one object layer, one friction and one restitution. So elements are grouped by:

1. the layer key: (Static, `categories`, `blockingCategories`), one layer per body; and
2. the surface: friction and restitution, compared as bit patterns.

The design named only the first. The second is added because a static compound body has a single
friction and restitution, so two elements with different surfaces in one body would lose one surface.
On ThirdPersonMap every element has the same layer key and the same surface (0.7, 0.3), so its ten
elements become one group, one chunk and one body.

Each group is cut into **chunks** of at most `JoltStaticWorldBuilderOptions` :: `maxShapesPerChunk`
elements (default 256), in sorted order. Each chunk becomes one static compound shape, whose children
carry the elements' placements, and one body at the origin with identity rotation. A chunk of one
element is still built through the static compound settings; Jolt then returns the shape itself, or
the shape inside a rotated-translated shape when it is placed away from the origin.

The chunk limit keeps a compound's children within Jolt's sub-shape id budget (32 bits shared by every
level of nesting; a mesh uses many of them). If Jolt still refuses a chunk, the builder logs it, counts
it in `JoltStaticBuildStats` :: `chunksSplitIntoSingles`, and builds that chunk's elements as one body
each, in the same order.

The design pictured each element wrapped in a rotated-translated shape and then combined. A
compound child already carries a position and a rotation, so the builder places the children directly
and builds no rotated-translated wrapper of its own. (While the frame was Z-up the capsule needed one,
because Jolt's capsule lies along its Y axis; in the Y-up frame it is a plain capsule.) A scale is applied
to an element with Jolt's scale-shape operation (§6).

## §5 Order: the same arena on every peer

The elements are sorted by (layer key, surface, `stableKey`, content hash, content words) (guard G-01), then grouped
and chunked in that order, and the bodies are created in that order through `JoltWorld::createStaticBody`,
which hands out consecutive explicit ids after the slot bodies. Two peers given the same set of
elements in any order therefore build identical chunks, identical child order and identical body ids.

The content hash (FNV-1a 64 over the shape, the transform, both category sets and the surface, bit
exact) only matters when two elements share a `stableKey`. The importer can emit duplicates; the
builder counts them (`duplicateStableKeys`) and the hash orders them by content instead of by their
position in the description. Exact duplicates are interchangeable: after the sort the builder reads only
the layer key, the surface and the descriptor's `stableKey`, `localToWorld` and shape, and every one of
those is in the sort key or the content.

**The order is total (task 23).** `std::sort` leaves elements that compare equal in an order it does
not specify, and MSVC's STL and libc++ need not leave them alike, so every tie between two elements
that differ has to be broken by the comparison itself. After the hash, one tie is left: two different
elements whose 64-bit hashes collide (same layer key, surface and `stableKey`). The last comparison is
therefore the content itself: `contentWordsOf` emits the 32-bit words the hash consumes, in the same
order (one `feedContent` feeds both the hash and the word list), and the two lists are compared
lexicographically. Equal lists mean an exact duplicate, which is interchangeable. The words are built
only when the four key fields tie, so a description without exact duplicates or a collision never
builds them. The comparison changes no order that existed before: it is consulted only where the old
comparison returned "equal" both ways.
`JoltSortTotalOrder.StaticElementsWithCollidingContentHashesSortByContent` builds two boxes that share
a `stableKey`, a layer and a surface, with translations chosen offline so that their content hashes
collide, in both description orders, and requires the same element first in both.

All bodies are then added in **one batch** (Jolt's add-bodies prepare and finalize), not activated
(statics never are), followed by exactly **one** broadphase optimization. One batch and one
optimization give one broadphase layout from one input order. They also make a large arena cheap: Jolt
documents that adding bodies one at a time leaves the broadphase inefficient until it is optimized.

`JoltStaticWorldBuilder.ShuffledDescriptionGivesIdenticalStateAfter300TicksOfRestingCapsules` builds a
20-element arena (all five shape types, two collision pairs, three surfaces, a zero surface, chunks of
three) in its original order, reversed, and in two random shuffles. Each world drops eight brawler
capsules onto it and runs 300 ticks. All four end with the same body ids, the same `stateHash` and
byte-identical full Jolt state.

## §6 Transforms and scale

`localToWorld` is decomposed into a translation (already in metres, copied), a rotation and a per-axis scale
(the lengths of the matrix's first three columns; a negative determinant puts the sign on X). The
rotation is the normalized quaternion of the matrix with the scale divided out.

The first importer emits rigid transforms: it bakes the host's scale into the shape (the importer's
rationale, transforms section). The builder still accepts a scaled transform. A scale within 1e-4 of
1 on every axis is treated as rigid. Any other scale is applied with Jolt's scale-shape operation, which
picks the nearest scale the shape supports (a sphere only takes a uniform scale). When that differs
from the requested scale the element is counted in `approximatedScales` and logged.

An element is **skipped**, counted in `skippedInvalidShape` and logged when its transform has a zero
or non-finite axis, or when Jolt refuses its shape: a hull Jolt cannot build (for example one with no points), a mesh whose
index count is not a multiple of 3 or which names a vertex out of range, a capsule shorter than its
diameter. Skipping is deterministic, so every peer skips the same elements. Per-element warnings stop
after 16 lines; the counts in the summary line are complete.

## §7 Surface: friction and restitution

Each body takes its group's friction and restitution. How Jolt combines them with a capsule's is set
once for the whole world by the world's constructor (`JoltWorld-rationale.md` §2), not here.

**Zero surface.** The first importer emits friction = restitution = 0 for a static whose
component has no simple physical material, instead of the host engine's default material. The
description has no field that says "no material", so the builder treats **both values exactly zero** as
"no material". It counts them in `zeroSurfaceElements`, logs one warning line, and by default gives
them `kUnrealDefaultPhysicalMaterialSurface` (friction 0.7, restitution 0.3: the values the host
engine's physical material constructor sets). Setting `JoltStaticWorldBuilderOptions` ::
`surfaceForZeroFrictionAndRestitution` to empty keeps 0/0, and the warning still names them.

A static that really has friction 0 and restitution 0 is changed by the default as well; the warning
line says so. Neither case occurs on ThirdPersonMap, where every static carries the project default
(0.7, 0.3). The clean fix is a material flag in the description, which is follow-on 16 (M1 adds no core
fields).

## §8 Logging and statistics

One summary line per build, without a level prefix: shapes built of shapes given, per type, bodies,
groups, chunks, splits, seconds, and every skip and approximation count. The height-field count
(`heightfield=N`, after `trimesh=`) is printed only when N is not zero (guard G-03), so a build without
height fields, every Unreal build among them, logs the line it logged before height fields existed. Problems are separate lines
starting with "[Warning] ", as `JoltWorld` does. `JoltStaticBuildStats` keeps the same counts and the
static body ids in creation order, so a host or a test can read them without parsing the log, and the number of bodies
the build planned (`bodiesNeeded`) and whether a reserved-id build was refused for it (§13).
`StaticWorldBuildReport` (the concept's return value) carries the per-type counts and the build time.

## §9 Evidence (2026-10-07, Win64 Development)

Catch2 cases, tags `[Jolt][StaticGeometry]`, in `JoltStaticWorldBuilderTest.cpp`:

- `JoltStaticWorldBuilder.EachShapeTypeIsQueryableAtTheExpectedPlace`: one element of each type, placed
  with a translation and (except the sphere and capsule) a rotation. Rays from above hit the expected
  top within 0.0005 m (0.05 cm) and miss just outside. The capsule's top is at centre + `totalHalfHeight`
  (so it lies along the frame's up), and a ray along X meets its side at centre + radius. The mesh is hit from above and not from below.
- `JoltStaticWorldBuilder.GroupsByCollisionPairAndSurfaceIntoStaticBodiesOnTheirLayer`: three groups and
  four chunks become four static, inactive bodies with consecutive ids, each on a Static-class layer with
  its group's surface; seven children in total.
- `JoltStaticWorldBuilder.ZeroFrictionAndRestitutionGetTheUnrealDefaultSurfaceAndAreLogged`: §7, both
  option settings.
- `JoltStaticWorldBuilder.ScaleIsAppliedOrApproximatedAndInvalidElementsAreSkipped`: §6.
- `JoltStaticWorldBuilder.ShuffledDescriptionGivesIdenticalStateAfter300TicksOfRestingCapsules`: §5.
- `JoltStaticWorldBuilder.ThreeHundredElementsBuildWithinBound`: 300 elements (60 of each of the five
  non-height-field types, two collision pairs, two surfaces) build in about 2 ms; the test allows 1 s.

The height-field cases are in `JoltHeightFieldTest.cpp` (§12.6).

## §10 Limits and follow-ons

- The arena is rebuilt from the description on every peer. Cooking it to a binary shape blob is a
  follow-on.
- Elements the host marks query-only or physics-only arrive with their categories like any other; what
  queries may find is the spatial query adapter's decision.
- Cylinders and planes: follow-on 16, as is a "no material" flag (§7).

## §11 Guards

- **G-01** — the sort order of the elements (§5).
- **G-02** — the triangle winding (§2).
- **G-03** — the summary line's height-field count, printed only when not zero (§8).

## §12 Height fields (added 2026-12-01)

### §12.1 The shape

A `StaticHeightField` (`StaticGeometry-rationale.md` §2.2) becomes a Jolt `HeightFieldShape`:

| Jolt setting | value |
|---|---|
| `mOffset` | the translation of `localToWorld` |
| `mScale` | (`spacing`, 1, `spacing`) |
| `mSampleCount` | `samplesPerSide` |
| `mHeightSamples` | `heights` in the description's order (Jolt's sample (x, y) is index y · count + x, the same row-major, x-fastest layout); a hole sample becomes Jolt's no-collision value |
| `mBlockSize` | §12.2 |
| `mBitsPerSample` | 16 (§12.3) |
| `mMinHeightValue`, `mMaxHeightValue` | left at Jolt's defaults, so Jolt takes the range from the shape's own samples (§12.3) |
| materials | none; `surfaceTags` are not read |

og's frame and Jolt's agree (+Y up, metres), so nothing is converted. Jolt splits every quad along the
diagonal from sample (x, y) to (x + 1, y + 1), the diagonal `StaticGeometry-rationale.md` §2.2 states.
A no-collision sample removes every triangle that uses it.

**Placement.** The shape carries its translation in `mOffset`, and the body stands at the origin with
the identity rotation, like the chunk bodies (§4). A `localToWorld` with a rotation or a scale (outside
the 1e-4 tolerance of §6, a mirror included) is refused: the element is skipped and counted in
`skippedInvalidShape`. So is a malformed field: fewer than 2 samples per side, a spacing that is not a
positive finite number, `heights` not `samplesPerSide`², a non-finite height or Jolt's own no-collision
value among the heights, `holes` neither empty nor one per sample or holding a value other than 0 and 1,
`surfaceTags` neither empty nor one per quad. A field Jolt itself refuses (for example one too small for
two blocks) is skipped the same way, with Jolt's message.

**The tolerance is dropped, not applied.** A rotation within the tolerance (a quaternion within 1e-4 of the
identity, about 2e-4 rad) or a scale within 1e-4 of 1 is accepted, and the field is built unrotated and
unscaled. Across a 64 m chunk that is up to about 13 mm of tilt and 6 mm of stretch at the far edge. A host
that streams height fields gives them an exact translation-only `localToWorld`.

**One body per height field.** Height fields are grouped and sorted with every other element (§4, §5),
but they never join a chunk's compound: after a group's chunk bodies, each height field of the group
becomes a body of its own, in sorted order. A group with no height field builds exactly the bodies it
built before.

### §12.2 Block size, and where collision ends

Jolt culls by blocks of `mBlockSize` × `mBlockSize` samples, a value in [2, 8], and needs at least two
blocks per side. When the block size does not divide the sample count, Jolt rounds the count **up** to a
block multiple and pads the added rows and columns with no-collision samples.

The builder takes the largest block size in [2, 8] that divides `samplesPerSide` and leaves at least two
blocks; if there is none (11, 257 and 4097 samples, for example), it takes 2 and lets Jolt pad.
`JoltStaticBuildStats` :: `paddedHeightFields` counts the padded fields. Jolt's padding has no
collision, so the surface still ends at the last real sample: a quad between the last sample and a
padding sample has a no-collision corner and no triangles. A builder that padded with copies of the edge
samples instead would extend the surface by one quad (seen failing, §12.6).

### §12.3 Quantisation: 16 bits, and the range per shape

Jolt stores heights lossily, in two stages:

1. Each sample is quantised to 16 bits against the shape's range (`floor(scale · (h − min))`, with
   scale = 65534 / (max − min)); the range is the samples' own minimum and maximum, widened by
   `mMinHeightValue`/`mMaxHeightValue` if those lie outside it.
2. Each block re-quantises the **float** sample against the block's own range (its stage-1 minimum and
   maximum + 1, so at least one stage-1 step), to `mBitsPerSample` bits.

At 16 bits the second stage's step is the block's range / 65535. The stage-1 range only rounds a block's
range up to a whole stage-1 step, so the size of that step barely matters: a range 20 km wide (a stage-1 step
of about 0.3 m) whose minimum lies at the surface gives a 0.031 mm seam, against 0.029 mm per shape.

What does matter is **float32 precision in the decode.** Jolt stores the range's minimum in the shape's
offset (`mOffset.y` = the translation's height + the minimum) and decodes a sample as `mOffset.y` +
`mScale.y` · (the block's offset + the sample's value · the block's scale), in float32. The result can be no
more exact than one float32 step at the decoded height, and a minimum far below the surface makes it worse
(the two large terms cancel). So:

- the seam between two chunks is about the larger of half the block range / 65535 and one to two float32
  steps at the surface's absolute height; a float32 step is 0.061 mm between 512 m and 1024 m, 0.122 mm from
  1024 m, 0.49 mm from 4096 m and 0.98 mm from 8192 m;
- a world-fixed range whose minimum lies 10 km below the surface adds cancellation against that minimum:
  1.93 mm at any height.

**The choice: the range is per shape** (Jolt's default, from the shape's own samples), never world-wide.
Two neighbouring chunks therefore quantise against different ranges, and their shared edge can step. That
step was measured (`JoltHeightField.SeamsAcrossASharedChunkEdgeStayWithinATenthOfAMillimetre` and the hidden
`JoltHeightField.Survey`; two 65-sample chunks, spacing 1 m, sharing one edge, one with 0–2 m of relief, one
rising to about 200 m; down rays every 5 cm along the edge, 1280 rays; the lifted rows add the same height to
both chunks' translations):

| range, 16 bits per sample | lift 0 | lift 500 m | lift 1 km | lift 1.5 km | lift 5 km | lift 10 km |
|---|---|---|---|---|---|---|
| per shape (the builder) | 0.0293 mm | 0.0587 mm | 0.0608 mm | 0.126 mm | 0.488 mm | 0.977 mm |
| world-fixed, [lift − 10 km, lift + 10 km] | 1.93 mm | 1.93 mm | 1.93 mm | 1.93 mm | 1.93 mm | 1.93 mm |
| world-fixed, [lift, lift + 20 km] (the same stage-1 step, minimum at the surface) | 0.0308 mm | 0.0329 mm | 0.0626 mm | 0.121 mm | 0.477 mm | 0.954 mm |

and at lift 0: world-fixed [0, 200] m 0.0275 mm; per shape at 8 bits per sample (the control) 7.03 mm.

In these measurements a per-shape range was at most 0.026 mm worse than a world-fixed range whose minimum
lies at the surface (0.0587 against 0.0329 mm at 500 m), and far better than one whose minimum lies far
below it. A world-fixed range would need its minimum placed at every chunk's own surface to keep that small
gain, which is a per-chunk range again, so the builder has no quantisation-range option. The bits per sample stay at 16: at 8 the same
seam is 7 mm.

**The 0.1 mm bound holds only near zero height.** A per-shape range keeps the seam within 0.1 mm while the
surface stays below about 1 km of absolute height (measured 0.061 mm at 1 km, 0.126 mm at 1.5 km; the float32
step doubles to 0.122 mm at 1024 m). A host whose terrain lies farther from zero rebases its heights before
they reach og-sim, so that every chunk's surface is near zero (the world anchor's job); otherwise it accepts a
seam of about one float32 step at its height (0.5 mm at 5 km, 1 mm at 10 km).

### §12.4 Height bounds

`JoltStaticWorldBuilderOptions` :: `heightFieldBounds` takes the world's declared height bounds (in metres,
in og's frame; a host's manifest declares them). When set, the builder counts every solid sample whose
height (the translation's height plus the sample) lies outside them, in
`JoltStaticBuildStats` :: `heightFieldSamplesOutsideBounds`, and logs one warning per height field that
has any ("a height field leaves its bounds", with the count and the bounds). Those warnings share the
16-line cap of every per-element warning (§6), so from the seventeenth warning of a build on they are not
logged; the count stays complete. The bounds do not change
the shape: a host whose samples leave its declared bounds is told so, and the shape is built from the
samples as given. Holes are not counted. Empty (the default) counts nothing.

### §12.5 The report and the summary line

`StaticWorldBuildReport` counts height fields like any other type (`countOf<StaticHeightField>()`). The
summary line prints `heightfield=N` only when N is not zero (§8, guard G-03).

### §12.6 Evidence (2026-12-01, Win64 Development)

Catch2 cases, tags `[Jolt][StaticGeometry]`, in `JoltHeightFieldTest.cpp`:

- `ACapsuleDroppedOnAFlatFieldRestsAtItsHeightPlusItsHalfHeight`: the brawler capsule (total half height
  0.96 m) dropped on a flat 33-sample field at 1.25 m, the height carried once by the translation and once by
  the samples, rests at 2.21 m within 1 mm after 240 ticks (measured: 2.2100000, the same as on a box whose
  top is at 1.25 m).
- `ADownRayOnATwentyDegreePlaneHitsItsAnalyticHeight`: 1677 down rays on a 20° plane hit within 0.5 mm
  of the analytic height (measured worst 0.0038 mm).
- `CollisionEndsAtTheLastSampleWhereJoltPadsTheBlocks`: 11 samples (padded to 12) and 12 samples (block
  6): rays 1 cm inside the last sample hit, rays 1 cm beyond it miss. Seen failing with the samples padded
  by copies of the edge: 42 rays beyond the edge hit.
- `AHoleSampleRemovesExactlyTheTrianglesThatUseIt`: one ray at the centroid of every triangle of a
  9-sample field. With an inner hole exactly the six triangles that use it miss; with a corner hole the two
  triangles of its quad. Seen failing with the holes ignored (0 misses).
- `TheQuadDiagonalRunsFromSampleIJToSampleIPlusOneJPlusOne`: one raised sample; the heights at the quad's
  centre and in each half match the (i, j)–(i + 1, j + 1) split, not the other.
- `SeamsAcrossASharedChunkEdgeStayWithinATenthOfAMillimetre`: §12.3's table at lift 0, plus the per-shape
  seam lifted 10 km. The builder's seam equals a test-local Jolt build with the same settings (a
  self-check). The case pins the mechanism: the world-fixed [0, 20 000] m range (the same stage-1 step as
  [−10 000, 10 000] m, minimum at the surface) stays within 0.1 mm, while [−10 000, 10 000] m, the 8-bit
  build and the per-shape seam lifted 10 km each exceed it. Seen failing with 16 bits replaced by 8 in the
  builder: 7.03 mm. The lifted rows of §12.3's table come from the hidden survey.
- `SamplesOutsideTheHeightBoundsAreCountedAndLogged`: §12.4. Seen failing with the translation left out
  of the comparison: 2 counted instead of 3.
- `TheReportCountsHeightFieldsAndTheSummaryNamesThemOnlyWhenPresent`: two height fields beside a box
  are three bodies (one chunk), each height-field body with its group's friction 0.7 and restitution 0.3;
  the summary line names them, and without them it is the old line. A third section gives one field its
  own surface (0.5, 0.1) and one field 0/0, which takes the fallback surface. Seen failing with the
  height-field bodies given a fixed surface (0.2, 0): both sections fail.
- `ARotatedScaledOrMalformedFieldIsSkippedAsInvalid`: each refusal of §12.1, one at a time, beside a
  valid field.

A hidden case, `JoltHeightField.Survey` (`[.][JoltHeightFieldSurvey]`), prints the raw measurements: the
resting heights on a height field and on a box after 120, 240 and 480 ticks, and the seam for every row of
§12.3's table.

## §13 Reserved ids: a streamed batch (added 2026-12-01)

`JoltStaticWorldBuilderOptions::reservedBodyIds = { firstIndex, count }` makes the builder build one streamed batch into a
run of ids the world reserved (`JoltWorld-rationale.md` §16). A streaming world host makes one builder per batch, at any
tick, inside a step (`JoltTickWorldHost-rationale.md` §16.4).

- **Plan, then create.** Every build first plans its bodies (shape, layer and surface, in the order §4 and §5 give), then
  creates them in that order. Without reserved ids, each takes the next `createStaticBody` id, so a start-static build
  creates the same bodies under the same ids it did before the plan step existed. With them, the plan's body `i` takes
  `firstIndex + i` through `JoltWorld::createReservedStaticBody`.
- **Refused before any body is created.** If the plan needs more bodies than `count`, the builder logs
  `[Warning] JoltStaticWorldBuilder: the batch needs N static bodies, more than its M reserved body ids; no body was created`,
  sets `JoltStaticBuildStats::refusedForReservedIds`, and creates nothing. The summary line still prints, with 0 bodies.
  `bodiesNeeded` holds the plan's size on every build.
- **No broad-phase optimization.** A start-static build ends with `OptimizeBroadPhase`, which rebuilds the broad phase's
  trees. A batch only adds its bodies through Jolt's batch add, as the start build does, and returns. Measured
  (og-simulation-tests' `JoltStreamedStaticsTest.cpp`, 2026-12-01): with `OptimizeBroadPhase` after every streamed add,
  every streaming case, the pinned per-tick hash digest included, is unchanged. It is left out for its cost on the step
  thread, not for determinism.
