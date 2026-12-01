// SPDX-License-Identifier: MPL-2.0
// docs/JoltStaticWorldBuilder-rationale.md · docs/JoltStaticWorldBuilder-guards.md

#include "OGSimulationJolt/JoltStaticWorldBuilder.h"

#include <algorithm>
#include <bit>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <tuple>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

#include <Jolt/Core/Reference.h>
#include <Jolt/Physics/Body/BodyCreationSettings.h>
#include <Jolt/Physics/Collision/Shape/BoxShape.h>
#include <Jolt/Physics/Collision/Shape/ConvexHullShape.h>
#include <Jolt/Physics/Collision/Shape/HeightFieldShape.h>
#include <Jolt/Physics/Collision/Shape/MeshShape.h>
#include <Jolt/Physics/Collision/Shape/SphereShape.h>
#include <Jolt/Physics/Collision/Shape/StaticCompoundShape.h>

#include "glm/common.hpp"
#include "glm/geometric.hpp"
#include "glm/gtc/quaternion.hpp"
#include "glm/mat3x3.hpp"
#include "OGSimulation/OGAssert.h"
#include "OGSimulationJolt/JoltFrame.h"

namespace
{
	static_assert(kStaticShapeTypeCount == 6,
		"JoltStaticWorldBuilder: StaticShape gained or lost an alternative; give it a Jolt shape in ElementShapeBuilder and a name in the build summary line");

	constexpr float kRigidScaleTolerance = 1e-4f;
	constexpr uint32_t kMaxPerElementWarnings = 16;
	constexpr uint32_t kHeightFieldBitsPerSample = 16;
	constexpr uint32_t kHeightFieldSmallestBlock = 2;
	constexpr uint32_t kHeightFieldLargestBlock = 8;

	static_assert(kHeightFieldBitsPerSample <= JPH::HeightFieldShapeConstants::cMaxBitsPerSample,
		"JoltStaticWorldBuilder: Jolt stores at most cMaxBitsPerSample bits per height sample");

	uint32_t heightFieldBlockSize(uint32_t samplesPerSide)
	{
		for (uint32_t block = kHeightFieldLargestBlock; block >= kHeightFieldSmallestBlock; --block)
		{
			if (samplesPerSide % block == 0 && samplesPerSide / block >= 2)
			{
				return block;
			}
		}
		return kHeightFieldSmallestBlock;
	}

	class ContentHash
	{
	public:
		void u32(uint32_t value)
		{
			for (int i = 0; i < 4; ++i)
			{
				m_value ^= static_cast<uint8_t>(value >> (8 * i));
				m_value *= 1099511628211ull;
			}
		}

		void f32(float value) { u32(std::bit_cast<uint32_t>(value)); }
		void vec3(const glm::vec3& value) { f32(value.x); f32(value.y); f32(value.z); }
		[[nodiscard]] uint64_t value() const { return m_value; }

	private:
		uint64_t m_value = 14695981039346656037ull;
	};

	class ContentWords
	{
	public:
		void u32(uint32_t value) { m_words.push_back(value); }
		void f32(float value) { u32(std::bit_cast<uint32_t>(value)); }
		void vec3(const glm::vec3& value) { f32(value.x); f32(value.y); f32(value.z); }
		[[nodiscard]] std::vector<uint32_t> take() { return std::move(m_words); }

	private:
		std::vector<uint32_t> m_words;
	};

	template <typename Sink>
	struct ContentVisitor
	{
		Sink& sink;

		void operator()(const StaticBox& box) const { sink.vec3(box.halfExtents); }
		void operator()(const StaticSphere& sphere) const { sink.f32(sphere.radius); }
		void operator()(const StaticCapsule& capsule) const { sink.f32(capsule.radius); sink.f32(capsule.totalHalfHeight); }
		void operator()(const StaticConvexHull& hull) const
		{
			sink.u32(static_cast<uint32_t>(hull.points.size()));
			for (const glm::vec3& point : hull.points)
			{
				sink.vec3(point);
			}
		}
		void operator()(const StaticTriangleMesh& mesh) const
		{
			sink.u32(static_cast<uint32_t>(mesh.vertices.size()));
			for (const glm::vec3& vertex : mesh.vertices)
			{
				sink.vec3(vertex);
			}
			sink.u32(static_cast<uint32_t>(mesh.indices.size()));
			for (const uint32_t index : mesh.indices)
			{
				sink.u32(index);
			}
		}
		void operator()(const StaticHeightField& field) const
		{
			sink.u32(field.samplesPerSide);
			sink.f32(field.spacing);
			sink.u32(static_cast<uint32_t>(field.heights.size()));
			for (const float height : field.heights)
			{
				sink.f32(height);
			}
			sink.u32(static_cast<uint32_t>(field.holes.size()));
			for (const uint8_t hole : field.holes)
			{
				sink.u32(hole);
			}
			sink.u32(static_cast<uint32_t>(field.surfaceTags.size()));
			for (const uint8_t tag : field.surfaceTags)
			{
				sink.u32(tag);
			}
		}
	};

	template <typename Sink>
	void feedContent(Sink& sink, const StaticShapeDescriptor& descriptor)
	{
		sink.u32(static_cast<uint32_t>(descriptor.shape.index()));
		std::visit(ContentVisitor<Sink>{ sink }, descriptor.shape);
		for (int column = 0; column < 4; ++column)
		{
			for (int row = 0; row < 4; ++row)
			{
				sink.f32(descriptor.localToWorld[column][row]);
			}
		}
		sink.u32(descriptor.categories.bits);
		sink.u32(descriptor.blockingCategories.bits);
		sink.f32(descriptor.friction);
		sink.f32(descriptor.restitution);
	}

	uint64_t contentHashOf(const StaticShapeDescriptor& descriptor)
	{
		ContentHash hash;
		feedContent(hash, descriptor);
		return hash.value();
	}

	std::vector<uint32_t> contentWordsOf(const StaticShapeDescriptor& descriptor)
	{
		ContentWords words;
		feedContent(words, descriptor);
		return words.take();
	}

	struct Placement
	{
		JPH::Vec3 positionMetres = JPH::Vec3::sZero();
		JPH::Quat rotation = JPH::Quat::sIdentity();
		JPH::Vec3 scale = JPH::Vec3::sReplicate(1.f);
		bool rigid = true;
		bool valid = true;
	};

	Placement placementOf(const glm::mat4& localToWorld)
	{
		Placement placement;
		const glm::vec3 axisX(localToWorld[0]);
		const glm::vec3 axisY(localToWorld[1]);
		const glm::vec3 axisZ(localToWorld[2]);
		glm::vec3 scale(glm::length(axisX), glm::length(axisY), glm::length(axisZ));
		if (!(scale.x > 0.f && scale.y > 0.f && scale.z > 0.f) || !std::isfinite(scale.x + scale.y + scale.z))
		{
			placement.valid = false;
			return placement;
		}
		if (glm::dot(axisX, glm::cross(axisY, axisZ)) < 0.f)
		{
			scale.x = -scale.x;
		}
		const glm::mat3 rotation(axisX / scale.x, axisY / scale.y, axisZ / scale.z);
		const glm::quat quaternion = glm::normalize(glm::quat_cast(rotation));
		placement.rotation = JPH::Quat(quaternion.x, quaternion.y, quaternion.z, quaternion.w).Normalized();
		placement.positionMetres = JPH::Vec3(localToWorld[3].x, localToWorld[3].y, localToWorld[3].z);
		placement.scale = JPH::Vec3(scale.x, scale.y, scale.z);
		placement.rigid = std::abs(scale.x - 1.f) <= kRigidScaleTolerance && std::abs(scale.y - 1.f) <= kRigidScaleTolerance
			&& std::abs(scale.z - 1.f) <= kRigidScaleTolerance;
		return placement;
	}

	bool isTranslationOnly(const Placement& placement)
	{
		return placement.rigid && placement.rotation.IsClose(JPH::Quat::sIdentity(), kRigidScaleTolerance * kRigidScaleTolerance);
	}

	const char* heightFieldProblem(const StaticHeightField& field, const Placement& placement)
	{
		if (!isTranslationOnly(placement))
		{
			return "StaticHeightField: localToWorld must be a translation only (no rotation and no scale)";
		}
		const size_t samples = size_t(field.samplesPerSide) * size_t(field.samplesPerSide);
		if (field.samplesPerSide < 2)
		{
			return "StaticHeightField: samplesPerSide is less than 2";
		}
		if (!(field.spacing > 0.f) || !std::isfinite(field.spacing))
		{
			return "StaticHeightField: spacing is not a positive finite number";
		}
		if (field.heights.size() != samples)
		{
			return "StaticHeightField: heights does not hold samplesPerSide * samplesPerSide samples";
		}
		if (!field.holes.empty() && field.holes.size() != samples)
		{
			return "StaticHeightField: holes is neither empty nor one per sample";
		}
		const size_t quads = size_t(field.samplesPerSide - 1) * size_t(field.samplesPerSide - 1);
		if (!field.surfaceTags.empty() && field.surfaceTags.size() != quads)
		{
			return "StaticHeightField: surfaceTags is neither empty nor one per quad";
		}
		for (const float height : field.heights)
		{
			if (!std::isfinite(height) || height == JPH::HeightFieldShapeConstants::cNoCollisionValue)
			{
				return "StaticHeightField: heights holds a non-finite sample or Jolt's no-collision value";
			}
		}
		for (const uint8_t hole : field.holes)
		{
			if (hole > 1)
			{
				return "StaticHeightField: holes holds a value other than 0 or 1";
			}
		}
		return nullptr;
	}

	struct ElementShapeBuilder
	{
		const JoltStaticWorldBuilderOptions& options;
		const Placement* placement = nullptr;

		float convexRadiusForMinExtent(float minFullExtent) const
		{
			const float radius = std::min(options.convexRadiusFractionOfMinExtent * minFullExtent, options.maxConvexRadius);
			return std::max(radius, 0.f);
		}

		JPH::Shape::ShapeResult operator()(const StaticBox& box) const
		{
			const float minFullExtent = 2.f * std::min({ box.halfExtents.x, box.halfExtents.y, box.halfExtents.z });
			return JPH::BoxShapeSettings(JPH::Vec3(box.halfExtents.x, box.halfExtents.y, box.halfExtents.z), convexRadiusForMinExtent(minFullExtent)).Create();
		}

		JPH::Shape::ShapeResult operator()(const StaticSphere& sphere) const
		{
			return JPH::SphereShapeSettings(sphere.radius).Create();
		}

		JPH::Shape::ShapeResult operator()(const StaticCapsule& capsule) const
		{
			if (capsule.totalHalfHeight < capsule.radius)
			{
				JPH::Shape::ShapeResult result;
				result.SetError("StaticCapsule::totalHalfHeight is less than its radius");
				return result;
			}
			const float cylinderHalfHeight = capsule.totalHalfHeight - capsule.radius;
			const float radius = capsule.radius;
			if (cylinderHalfHeight <= 0.f)
			{
				return JPH::SphereShapeSettings(radius).Create();
			}
			return joltFrame::capsuleShapeFromSettings(cylinderHalfHeight, radius);
		}

		JPH::Shape::ShapeResult operator()(const StaticConvexHull& hull) const
		{
			if (hull.points.empty())
			{
				JPH::Shape::ShapeResult result;
				result.SetError("StaticConvexHull has no points");
				return result;
			}
			JPH::Array<JPH::Vec3> points;
			points.reserve(hull.points.size());
			glm::vec3 lower = hull.points.front();
			glm::vec3 upper = hull.points.front();
			for (const glm::vec3& point : hull.points)
			{
				points.push_back(JPH::Vec3(point.x, point.y, point.z));
				lower = glm::min(lower, point);
				upper = glm::max(upper, point);
			}
			const glm::vec3 extent = upper - lower;
			const float minFullExtent = std::min({ extent.x, extent.y, extent.z });
			return JPH::ConvexHullShapeSettings(points, convexRadiusForMinExtent(minFullExtent)).Create();
		}

		JPH::Shape::ShapeResult operator()(const StaticTriangleMesh& mesh) const
		{
			JPH::Shape::ShapeResult result;
			if (mesh.indices.empty() || mesh.indices.size() % 3 != 0)
			{
				result.SetError("StaticTriangleMesh::indices is empty or not a multiple of 3");
				return result;
			}
			for (const uint32_t index : mesh.indices)
			{
				if (index >= mesh.vertices.size())
				{
					result.SetError("StaticTriangleMesh::indices references a vertex out of range");
					return result;
				}
			}
			JPH::VertexList vertices;
			vertices.reserve(mesh.vertices.size());
			for (const glm::vec3& vertex : mesh.vertices)
			{
				JPH::Float3 stored;
				JPH::Vec3(vertex.x, vertex.y, vertex.z).StoreFloat3(&stored);
				vertices.push_back(stored);
			}
			JPH::IndexedTriangleList triangles;
			triangles.reserve(mesh.indices.size() / 3);
			for (size_t first = 0; first < mesh.indices.size(); first += 3)
			{
				// ⛔G-02  docs/JoltStaticWorldBuilder-guards.md
				triangles.push_back(JPH::IndexedTriangle(mesh.indices[first], mesh.indices[first + 1], mesh.indices[first + 2], 0));
			}
			return JPH::MeshShapeSettings(std::move(vertices), std::move(triangles)).Create();
		}

		JPH::Shape::ShapeResult operator()(const StaticHeightField& field) const
		{
			if (const char* problem = heightFieldProblem(field, *placement))
			{
				JPH::Shape::ShapeResult result;
				result.SetError(problem);
				return result;
			}
			JPH::HeightFieldShapeSettings settings;
			settings.mOffset = placement->positionMetres;
			settings.mScale = JPH::Vec3(field.spacing, 1.f, field.spacing);
			settings.mSampleCount = field.samplesPerSide;
			settings.mBlockSize = heightFieldBlockSize(field.samplesPerSide);
			settings.mBitsPerSample = kHeightFieldBitsPerSample;
			settings.mHeightSamples.assign(field.heights.begin(), field.heights.end());
			for (size_t sample = 0; sample < field.holes.size(); ++sample)
			{
				if (field.holes[sample] != 0)
				{
					settings.mHeightSamples[sample] = JPH::HeightFieldShapeConstants::cNoCollisionValue;
				}
			}
			return settings.Create();
		}
	};

	uint32_t samplesOutside(const StaticHeightField& field, float offsetMetres, const JoltHeightBounds& bounds)
	{
		uint32_t outside = 0;
		for (size_t sample = 0; sample < field.heights.size(); ++sample)
		{
			if (!field.holes.empty() && field.holes[sample] != 0)
			{
				continue;
			}
			const double height = double(offsetMetres) + double(field.heights[sample]);
			if (height < double(bounds.minimum) || height > double(bounds.maximum))
			{
				++outside;
			}
		}
		return outside;
	}

	struct SortedElement
	{
		const StaticShapeDescriptor* descriptor = nullptr;
		JoltLayerKey layerKey;
		JoltStaticSurface surface;
		uint64_t contentHash = 0;
	};

	auto surfaceOrderOf(const JoltStaticSurface& surface)
	{
		return std::make_tuple(std::bit_cast<uint32_t>(surface.friction), std::bit_cast<uint32_t>(surface.restitution));
	}

	bool sameBody(const SortedElement& first, const SortedElement& second)
	{
		return first.layerKey == second.layerKey && surfaceOrderOf(first.surface) == surfaceOrderOf(second.surface);
	}

	struct PreparedElement
	{
		uint64_t stableKey = 0;
		JPH::RefConst<JPH::Shape> shape;
		Placement placement;
	};

	struct PlannedBody
	{
		JPH::RefConst<JPH::Shape> shape;
		JPH::ObjectLayer layer = 0;
		JoltStaticSurface surface;
	};

	double steadySeconds()
	{
		return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
	}
}

JoltStaticWorldBuilder::JoltStaticWorldBuilder(JoltWorld& world, JoltWorldLoggerFn logger, JoltStaticWorldBuilderOptions options)
	: m_world(world)
	, m_logger(std::move(logger))
	, m_options(options)
{
	OG_CHECK(m_options.maxShapesPerChunk >= 1, "JoltStaticWorldBuilder: maxShapesPerChunk must be at least 1");
	m_options.maxShapesPerChunk = std::max(m_options.maxShapesPerChunk, 1u);
}

StaticWorldBuildReport JoltStaticWorldBuilder::build(const StaticWorldDescription& description)
{
	StaticWorldBuildReport report;
	OG_CHECK(!m_built, "JoltStaticWorldBuilder::build - a builder builds its world's statics once");
	if (m_built)
	{
		log("[Warning] JoltStaticWorldBuilder: build called twice; the second call added nothing");
		return report;
	}
	m_built = true;
	const double startSeconds = steadySeconds();

	std::vector<SortedElement> sorted;
	sorted.reserve(description.shapes.size());
	for (const StaticShapeDescriptor& descriptor : description.shapes)
	{
		SortedElement element;
		element.descriptor = &descriptor;
		element.layerKey = JoltLayerKey{ JoltBroadPhaseClass::Static, descriptor.categories.bits, descriptor.blockingCategories.bits };
		element.surface = JoltStaticSurface{ descriptor.friction, descriptor.restitution };
		if (descriptor.friction == 0.f && descriptor.restitution == 0.f)
		{
			++m_stats.zeroSurfaceElements;
			if (m_options.surfaceForZeroFrictionAndRestitution.has_value())
			{
				element.surface = *m_options.surfaceForZeroFrictionAndRestitution;
			}
		}
		element.contentHash = contentHashOf(descriptor);
		sorted.push_back(element);
	}
	// ⛔G-01  docs/JoltStaticWorldBuilder-guards.md
	std::sort(sorted.begin(), sorted.end(), [](const SortedElement& first, const SortedElement& second)
	{
		const auto firstKey = std::make_tuple(first.layerKey, surfaceOrderOf(first.surface), first.descriptor->stableKey, first.contentHash);
		const auto secondKey = std::make_tuple(second.layerKey, surfaceOrderOf(second.surface), second.descriptor->stableKey, second.contentHash);
		if (firstKey != secondKey)
		{
			return firstKey < secondKey;
		}
		return contentWordsOf(*first.descriptor) < contentWordsOf(*second.descriptor);
	});
	for (size_t index = 1; index < sorted.size(); ++index)
	{
		if (sorted[index].descriptor->stableKey == sorted[index - 1].descriptor->stableKey)
		{
			++m_stats.duplicateStableKeys;
		}
	}

	if (m_stats.zeroSurfaceElements > 0)
	{
		char line[256];
		std::snprintf(line, sizeof(line),
			"[Warning] JoltStaticWorldBuilder: %u static element(s) arrived with friction = restitution = 0 (a host with no physical material); %s",
			m_stats.zeroSurfaceElements,
			m_options.surfaceForZeroFrictionAndRestitution.has_value() ? "they use the configured fallback surface" : "they keep 0/0 (no fallback configured)");
		log(line);
	}

	ElementShapeBuilder shapeBuilder{ m_options };
	uint32_t elementWarnings = 0;
	const auto warnElement = [this, &elementWarnings](const char* what, uint64_t stableKey, const char* detail)
	{
		if (elementWarnings++ >= kMaxPerElementWarnings)
		{
			return;
		}
		char line[320];
		std::snprintf(line, sizeof(line), "[Warning] JoltStaticWorldBuilder: %s (stableKey 0x%016llx): %s", what,
			static_cast<unsigned long long>(stableKey), detail);
		log(line);
	};

	std::vector<PlannedBody> planned;
	const auto createBody = [&planned](const JPH::Shape* shape, JPH::ObjectLayer layer, const JoltStaticSurface& surface)
	{
		planned.push_back(PlannedBody{ shape, layer, surface });
	};
	const auto compoundOf = [](const PreparedElement* first, size_t count)
	{
		JPH::StaticCompoundShapeSettings compound;
		for (size_t index = 0; index < count; ++index)
		{
			compound.AddShape(first[index].placement.positionMetres, first[index].placement.rotation, first[index].shape);
		}
		return compound.Create();
	};

	size_t groupBegin = 0;
	while (groupBegin < sorted.size())
	{
		size_t groupEnd = groupBegin + 1;
		while (groupEnd < sorted.size() && sameBody(sorted[groupBegin], sorted[groupEnd]))
		{
			++groupEnd;
		}
		++m_stats.groups;

		const std::optional<JPH::ObjectLayer> layer = m_world.layers().findLayer(sorted[groupBegin].layerKey);
		if (!layer.has_value())
		{
			m_stats.skippedNoLayer += static_cast<uint32_t>(groupEnd - groupBegin);
			char line[256];
			std::snprintf(line, sizeof(line),
				"[Warning] JoltStaticWorldBuilder: no STATIC layer for categories 0x%08x / blocking 0x%08x in the world's table; %u element(s) skipped",
				sorted[groupBegin].layerKey.categories, sorted[groupBegin].layerKey.blockingCategories, static_cast<unsigned>(groupEnd - groupBegin));
			log(line);
			OG_CHECK(false, "JoltStaticWorldBuilder: the world was built without the description's static layer keys (JoltWorldConfig::staticLayers = staticLayerKeysOf(description))");
			groupBegin = groupEnd;
			continue;
		}

		std::vector<PreparedElement> prepared;
		std::vector<PreparedElement> heightFields;
		prepared.reserve(groupEnd - groupBegin);
		for (size_t index = groupBegin; index < groupEnd; ++index)
		{
			const StaticShapeDescriptor& descriptor = *sorted[index].descriptor;
			PreparedElement element;
			element.stableKey = descriptor.stableKey;
			element.placement = placementOf(descriptor.localToWorld);
			if (!element.placement.valid)
			{
				++m_stats.skippedInvalidShape;
				warnElement("skipped an element", descriptor.stableKey, "localToWorld has a zero or non-finite axis");
				continue;
			}
			shapeBuilder.placement = &element.placement;
			JPH::Shape::ShapeResult shape = std::visit(shapeBuilder, descriptor.shape);
			if (shape.IsValid() && !element.placement.rigid)
			{
				const JPH::Vec3 validScale = shape.Get()->MakeScaleValid(element.placement.scale);
				if (!validScale.IsClose(element.placement.scale, 1e-12f))
				{
					++m_stats.approximatedScales;
					warnElement("approximated a scale", descriptor.stableKey, "the shape cannot take this localToWorld scale exactly; Jolt's nearest valid scale is used");
				}
				shape = shape.Get()->ScaleShape(element.placement.scale);
			}
			if (!shape.IsValid())
			{
				++m_stats.skippedInvalidShape;
				warnElement("skipped an element", descriptor.stableKey, shape.HasError() ? shape.GetError().c_str() : "Jolt returned no shape");
				continue;
			}
			element.shape = shape.Get();
			++report.shapeCountByType[descriptor.shape.index()];
			++m_stats.shapesBuilt;
			if (const StaticHeightField* field = std::get_if<StaticHeightField>(&descriptor.shape))
			{
				if (field->samplesPerSide % heightFieldBlockSize(field->samplesPerSide) != 0)
				{
					++m_stats.paddedHeightFields;
				}
				if (m_options.heightFieldBounds.has_value())
				{
					const uint32_t outside = samplesOutside(*field, element.placement.positionMetres.GetY(), *m_options.heightFieldBounds);
					if (outside > 0)
					{
						m_stats.heightFieldSamplesOutsideBounds += outside;
						char detail[160];
						std::snprintf(detail, sizeof(detail), "%u of %u height samples lie outside the configured height bounds [%.3f, %.3f] m",
							outside, static_cast<unsigned>(field->heights.size()), m_options.heightFieldBounds->minimum, m_options.heightFieldBounds->maximum);
						warnElement("a height field leaves its bounds", descriptor.stableKey, detail);
					}
				}
				heightFields.push_back(std::move(element));
				continue;
			}
			prepared.push_back(std::move(element));
		}

		for (size_t chunkBegin = 0; chunkBegin < prepared.size(); chunkBegin += m_options.maxShapesPerChunk)
		{
			const size_t chunkCount = std::min<size_t>(m_options.maxShapesPerChunk, prepared.size() - chunkBegin);
			++m_stats.chunks;
			JPH::Shape::ShapeResult chunk = compoundOf(&prepared[chunkBegin], chunkCount);
			if (chunk.IsValid())
			{
				createBody(chunk.Get(), *layer, sorted[groupBegin].surface);
				continue;
			}
			++m_stats.chunksSplitIntoSingles;
			warnElement("split a chunk into one body per element", prepared[chunkBegin].stableKey,
				chunk.HasError() ? chunk.GetError().c_str() : "Jolt returned no compound");
			for (size_t index = chunkBegin; index < chunkBegin + chunkCount; ++index)
			{
				JPH::Shape::ShapeResult single = compoundOf(&prepared[index], 1);
				if (single.IsValid())
				{
					createBody(single.Get(), *layer, sorted[groupBegin].surface);
				}
				else
				{
					++m_stats.skippedInvalidShape;
					warnElement("skipped an element", prepared[index].stableKey, single.HasError() ? single.GetError().c_str() : "Jolt returned no shape");
				}
			}
		}
		for (const PreparedElement& field : heightFields)
		{
			createBody(field.shape.GetPtr(), *layer, sorted[groupBegin].surface);
		}
		groupBegin = groupEnd;
	}

	m_stats.bodiesNeeded = static_cast<uint32_t>(planned.size());
	m_stats.refusedForReservedIds = m_options.reservedBodyIds.has_value() && planned.size() > m_options.reservedBodyIds->count;
	if (m_stats.refusedForReservedIds)
	{
		char line[224];
		std::snprintf(line, sizeof(line),
			"[Warning] JoltStaticWorldBuilder: the batch needs %u static bodies, more than its %u reserved body ids; no body was created",
			m_stats.bodiesNeeded, m_options.reservedBodyIds->count);
		log(line);
		planned.clear();
	}

	std::vector<JPH::BodyID> created;
	created.reserve(planned.size());
	for (size_t index = 0; index < planned.size(); ++index)
	{
		const PlannedBody& body = planned[index];
		JPH::BodyCreationSettings settings(body.shape.GetPtr(), JPH::RVec3::sZero(), JPH::Quat::sIdentity(), JPH::EMotionType::Static, body.layer);
		settings.mFriction = body.surface.friction;
		settings.mRestitution = body.surface.restitution;
		if (m_options.reservedBodyIds.has_value())
		{
			const JPH::BodyID id(m_options.reservedBodyIds->firstIndex + static_cast<uint32_t>(index));
			if (m_world.createReservedStaticBody(id, settings))
			{
				created.push_back(id);
			}
			continue;
		}
		const JPH::BodyID id = m_world.createStaticBody(settings);
		if (!id.IsInvalid())
		{
			created.push_back(id);
		}
	}

	m_stats.bodies = created;
	if (!created.empty())
	{
		JPH::BodyInterface& bodyInterface = m_world.bodies();
		JPH::BodyInterface::AddState addState = bodyInterface.AddBodiesPrepare(created.data(), static_cast<int>(created.size()));
		bodyInterface.AddBodiesFinalize(created.data(), static_cast<int>(created.size()), addState, JPH::EActivation::DontActivate);
	}
	if (!m_options.reservedBodyIds.has_value())
	{
		m_world.physics().OptimizeBroadPhase();
	}

	report.buildSeconds = steadySeconds() - startSeconds;

	char heightFieldCount[32] = "";
	// ⛔G-03  docs/JoltStaticWorldBuilder-guards.md
	if (report.countOf<StaticHeightField>() > 0)
	{
		std::snprintf(heightFieldCount, sizeof(heightFieldCount), " heightfield=%u", report.countOf<StaticHeightField>());
	}
	char summary[440];
	std::snprintf(summary, sizeof(summary),
		"JoltStaticWorldBuilder: built %u of %u shapes (box=%u sphere=%u capsule=%u convex=%u trimesh=%u%s) into %u static bodies (%u groups, %u chunks, %u split) in %.4f s; skipped invalid=%u noLayer=%u; zeroSurface=%u duplicateKeys=%u approximatedScale=%u",
		m_stats.shapesBuilt, static_cast<unsigned>(description.shapes.size()),
		report.countOf<StaticBox>(), report.countOf<StaticSphere>(), report.countOf<StaticCapsule>(), report.countOf<StaticConvexHull>(),
		report.countOf<StaticTriangleMesh>(), heightFieldCount, static_cast<unsigned>(m_stats.bodies.size()), m_stats.groups, m_stats.chunks,
		m_stats.chunksSplitIntoSingles, report.buildSeconds, m_stats.skippedInvalidShape, m_stats.skippedNoLayer, m_stats.zeroSurfaceElements,
		m_stats.duplicateStableKeys, m_stats.approximatedScales);
	log(summary);
	return report;
}

void JoltStaticWorldBuilder::log(const char* message) const
{
	if (m_logger)
	{
		m_logger(message);
	}
}
