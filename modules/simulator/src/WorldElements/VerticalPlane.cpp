/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <box2d/b2_common.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/version.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/VerticalPlane.h>

#include <array>
#include <cmath>
#include <iostream>
#include <mutex>
#include <rapidxml.hpp>

#include "JointXMLnode.h"
#include "xml_utils.h"

using namespace rapidxml;
using namespace mvsim;
using namespace std;

namespace
{
mrpt::math::TPoint3Df withZ(const mrpt::math::TPoint2Df& p, float z) { return {p.x, p.y, z}; }

// Box2D merges polygon vertices closer than half b2_linearSlop (2.5 mm), and
// aborts on the resulting degenerate polygons: minimum length and thickness of
// wall collision pieces, with a 2x margin.
constexpr float kMinThickness = b2_linearSlop;

std::once_flag frontCullWarning;
}  // namespace

VerticalPlane::VerticalPlane(World* parent, const rapidxml::xml_node<char>* root)
	: WorldElementBase(parent)
{
	// Create opengl object: in this class, we'll store most state data directly
	// in the mrpt::viz object.
	VerticalPlane::loadConfigFrom(root);
}

bool VerticalPlane::Opening::overlaps(float pos_start, float pos_end) const
{
	const float opening_start = position - width * 0.5f;
	const float opening_end = position + width * 0.5f;

	return !(opening_end < pos_start || opening_start > pos_end);
}

void VerticalPlane::loadConfigFrom(const rapidxml::xml_node<char>* root)
{
	ASSERT_(root);

	// Common setup for simulable objects:
	// -----------------------------------------------------------
	{
		ParseSimulableParams p;
		p.init_pose_mandatory = false;

		JointXMLnode<> jnode;
		jnode.add(root);
		parseSimulable(jnode, p);
	}

	TParameterDefinitions params;
	params["color"] = TParamEntry("%color", &color_);
	params["enable_shadows"] = TParamEntry("%bool", &enableShadows_);

	params["x0"] = TParamEntry("%f", &x0_);
	params["x1"] = TParamEntry("%f", &x1_);
	params["y0"] = TParamEntry("%f", &y0_);
	params["y1"] = TParamEntry("%f", &y1_);
	params["z"] = TParamEntry("%f", &z_);
	params["height"] = TParamEntry("%f", &height_);
	params["thickness"] = TParamEntry("%f", &thickness_);
	params["cull_face"] = TParamEntry("%s", &cull_faces_);

	params["texture"] = TParamEntry("%s", &textureFileName_);
	params["texture_size_x"] = TParamEntry("%lf", &textureSizeX_);
	params["texture_size_y"] = TParamEntry("%lf", &textureSizeY_);
	params["normal_map"] = TParamEntry("%s", &normalMapFileName_);

	parse_xmlnode_children_as_param(*root, params, world_->user_defined_variables());

	if (std::hypot(x1_ - x0_, y1_ - y0_) < kMinThickness)
	{
		THROW_EXCEPTION_FMT(
			"vertical_plane from (%g,%g) to (%g,%g): its length must be at least %g m", x0_, y0_,
			x1_, y1_, kMinThickness);
	}
	if (thickness_ < kMinThickness)
	{
		THROW_EXCEPTION_FMT(
			"vertical_plane from (%g,%g) to (%g,%g): <thickness> must be at least %g m (got %g)",
			x0_, y0_, x1_, y1_, kMinThickness, thickness_);
	}
	if (cull_faces_ == "FRONT")
	{
		std::call_once(
			frontCullWarning,
			[this]()
			{
				parent()->logFmt(
					mrpt::system::LVL_WARN,
					"vertical_plane from (%g,%g) to (%g,%g): <cull_face>FRONT</cull_face> hides "
					"the faces seen from outside, since all faces of vertical planes point "
					"outwards: use BACK (the default) or NONE. (Shown once.)",
					x0_, y0_, x1_, y1_);
			});
	}

	// Parse openings (doors and windows):
	// --------------------------------------------------------
	openings_.clear();

	for (xml_node<>* node = root->first_node(); node; node = node->next_sibling())
	{
		const std::string tagName = node->name();

		if (tagName == "door" || tagName == "window")
		{
			Opening opening;
			opening.type = (tagName == "door") ? Opening::Type::DOOR : Opening::Type::WINDOW;

			// Default values
			opening.position = 0.5f;  // Middle of wall
			opening.width = 1.0f;
			opening.z_min = 0.0f;
			opening.z_max = 2.1f;

			// Parse attributes
			for (xml_attribute<>* attr = node->first_attribute(); attr;
				 attr = attr->next_attribute())
			{
				const std::string attrName = attr->name();
				const std::string attrValue = attr->value();

				if (attrName == "position")
				{
					opening.position = std::stof(attrValue);
				}
				else if (attrName == "width")
				{
					opening.width = std::stof(attrValue);
				}
				else if (attrName == "z_min" || attrName == "z_start")
				{
					opening.z_min = std::stof(attrValue);
				}
				else if (attrName == "z_max" || attrName == "z_end")
				{
					opening.z_max = std::stof(attrValue);
				}
				else if (attrName == "name")
				{
					opening.name = attrValue;
				}
			}

			// Parse child elements
			TParameterDefinitions opening_params;
			opening_params["position"] = TParamEntry("%f", &opening.position);
			opening_params["width"] = TParamEntry("%f", &opening.width);
			opening_params["z_min"] = TParamEntry("%f", &opening.z_min);
			opening_params["z_max"] = TParamEntry("%f", &opening.z_max);
			opening_params["name"] = TParamEntry("%s", &opening.name);

			parse_xmlnode_children_as_param(
				*node, opening_params, world_->user_defined_variables());

			// Validate and add
			if (opening.position < 0.0f || opening.position > 1.0f)
			{
				std::cerr << "[VerticalPlane] Warning: Opening position must be in [0,1], got "
						  << opening.position << ". Clamping." << std::endl;
				opening.position = std::max(0.0f, std::min(1.0f, opening.position));
			}

			if (opening.width <= 0.0f)
			{
				std::cerr << "[VerticalPlane] Warning: Opening width must be positive, got "
						  << opening.width << ". Ignoring opening." << std::endl;
				continue;
			}

			openings_.push_back(opening);
		}
	}

	// Create box2d fixtures:
	createPhysicsBodies();
}

void VerticalPlane::createPhysicsBodies()
{
	// Clean up old fixtures if they exist
	if (b2dBody_)
	{
		for (auto* fixture : fixtures_)
		{
			if (fixture)
			{
				b2dBody_->DestroyFixture(fixture);
			}
		}
		fixtures_.clear();
		world_->getBox2DWorld()->DestroyBody(b2dBody_);
		b2dBody_ = nullptr;
	}

	b2World& world = *world_->getBox2DWorld();

	// Define the static body
	b2BodyDef bodyDef;
	bodyDef.type = b2_staticBody;
	b2dBody_ = world.CreateBody(&bodyDef);

	const mrpt::math::TPoint2Df p0 = {x0_, y0_};
	const mrpt::math::TPoint2Df p1 = {x1_, y1_};
	ASSERT_(p0 != p1);

	const auto v01 = p1 - p0;
	const float wall_length = v01.norm();
	const mrpt::math::TPoint2Df dir = v01.unitarize();
	const mrpt::math::TPoint2Df normal = {-dir.y, dir.x};

	// Calculate inner and outer wall surfaces based on thickness
	const auto w_inner = normal * (thickness_ * 0.5f);
	const auto w_outer = normal * (-thickness_ * 0.5f);

	// Collect all door openings (windows still have collision)
	std::vector<std::pair<float, float>> door_ranges;  // (start_pos, end_pos) in meters

	for (const auto& opening : openings_)
	{
		if (opening.type == Opening::Type::DOOR)
		{
			const float pos_meters = opening.position * wall_length;
			const float half_width = opening.width * 0.5f;
			door_ranges.emplace_back(pos_meters - half_width, pos_meters + half_width);
		}
	}

	// Sort door ranges by start position
	std::sort(door_ranges.begin(), door_ranges.end());

	// Merge overlapping door ranges
	std::vector<std::pair<float, float>> merged_doors;
	for (const auto& range : door_ranges)
	{
		if (merged_doors.empty() || merged_doors.back().second < range.first)
		{
			merged_doors.push_back(range);
		}
		else
		{
			merged_doors.back().second = std::max(merged_doors.back().second, range.second);
		}
	}

	// Create wall segments between doors (skipping slivers too short for Box2D)
	float current_pos = 0.0f;

	for (const auto& door : merged_doors)
	{
		if (door.first - current_pos >= kMinThickness)
		{
			// Create segment before this door
			const float seg_start = current_pos;
			const float seg_end = door.first;

			const auto seg_p0 = p0 + dir * seg_start;
			const auto seg_p1 = p0 + dir * seg_end;

			// Create a rectangular box with proper thickness
			const auto seg_p00 = seg_p0 + w_inner;
			const auto seg_p01 = seg_p0 + w_outer;
			const auto seg_p10 = seg_p1 + w_inner;
			const auto seg_p11 = seg_p1 + w_outer;

			std::vector<b2Vec2> pts;
			pts.emplace_back(seg_p00.x, seg_p00.y);
			pts.emplace_back(seg_p01.x, seg_p01.y);
			pts.emplace_back(seg_p11.x, seg_p11.y);
			pts.emplace_back(seg_p10.x, seg_p10.y);

			b2PolygonShape blockPoly;
			blockPoly.Set(&pts[0], 4);

			b2FixtureDef fixtureDef;
			fixtureDef.shape = &blockPoly;
			fixtureDef.restitution = restitution_;

			fixtures_.push_back(b2dBody_->CreateFixture(&fixtureDef));
		}

		current_pos = door.second;
	}

	// Create final segment after last door
	if (wall_length - current_pos >= kMinThickness)
	{
		const float seg_start = current_pos;
		const float seg_end = wall_length;

		const auto seg_p0 = p0 + dir * seg_start;
		const auto seg_p1 = p0 + dir * seg_end;

		const auto seg_p00 = seg_p0 + w_inner;
		const auto seg_p01 = seg_p0 + w_outer;
		const auto seg_p10 = seg_p1 + w_inner;
		const auto seg_p11 = seg_p1 + w_outer;

		std::vector<b2Vec2> pts;
		pts.emplace_back(seg_p00.x, seg_p00.y);
		pts.emplace_back(seg_p01.x, seg_p01.y);
		pts.emplace_back(seg_p11.x, seg_p11.y);
		pts.emplace_back(seg_p10.x, seg_p10.y);

		b2PolygonShape blockPoly;
		blockPoly.Set(&pts[0], 4);

		b2FixtureDef fixtureDef;
		fixtureDef.shape = &blockPoly;
		fixtureDef.restitution = restitution_;

		fixtures_.push_back(b2dBody_->CreateFixture(&fixtureDef));
	}

	// If no segments were created (entire wall is doors), create a dummy fixture
	if (fixtures_.empty())
	{
		// This shouldn't happen in practice, but handle it gracefully
		std::cerr << "[VerticalPlane] Warning: VerticalPlane has no collision geometry (all doors)."
				  << std::endl;
	}

	// Init pos: (the vertices already have the global coordinates)
	b2dBody_->SetTransform(b2Vec2(0, 0), 0);
}

void VerticalPlane::internalGuiUpdate(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	const mrpt::optional_ref<mrpt::viz::Scene>& physical, [[maybe_unused]] bool childrenOnly)
{
	using namespace mrpt::math;
	using namespace std::string_literals;

	if (!glGroup_) glGroup_ = mrpt::viz::CSetOfObjects::Create();

	// Create visual representation on first call
	if (!gl_plane_ && !gl_plane_text_ && viz && physical)
	{
		createVisualRepresentation(viz, physical);
	}

	// Update them:
	// If "viz" does not have a value, it's because we are already inside a
	// setPose() change event, so my caller already holds the mutex and we
	// don't need/can't acquire it again:
	const auto objectPoseOrg = viz.has_value() ? getPose() : getPoseNoLock();
	const auto objectPose = parent()->applyWorldRenderOffset(objectPoseOrg);

	glGroup_->setPose(objectPose);
}

void VerticalPlane::createVisualRepresentation(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	const mrpt::optional_ref<mrpt::viz::Scene>& physical)
{
	using namespace mrpt::math;
	using namespace std::string_literals;

	const mrpt::math::TPoint2Df p0 = {x0_, y0_};
	const mrpt::math::TPoint2Df p1 = {x1_, y1_};

	ASSERT_(p0 != p1);
	const auto v01 = p1 - p0;
	const float wall_length = v01.norm();
	const auto dir = v01.unitarize();
	const mrpt::math::TPoint2Df normal = {-dir.y, dir.x};

	// Offsets to the faces on the left (inner) and right (outer) of p0->p1:
	const auto w_inner = normal * (thickness_ * 0.5f);
	const auto w_outer = normal * (-thickness_ * 0.5f);

	// Load texture if specified
	mrpt::img::CImage texture;
	const bool has_texture = !textureFileName_.empty();

	if (has_texture)
	{
		texture = world_->getTextureImage(textureFileName_);
	}

	gl_plane_text_ = mrpt::viz::CSetOfTexturedTriangles::Create();
	gl_plane_text_->setName("VerticalPlane_"s + getName());
	// Smooth (not blocky) texture close to the camera:
	gl_plane_text_->enableTextureLinearInterpolation(true);
	gl_plane_text_->enableLight(enableShadows_);

	// Render both faces
	renderWallFace(p0, p1, w_inner, true, has_texture);
	renderWallFace(p0, p1, w_outer, false, has_texture);

	// Render edges (top, bottom, and sides) if wall has visible thickness
	if (thickness_ > 0.05f)	 // Only render edges for walls thicker than 5cm
	{
		renderWallEdges(p0, p1, w_inner, w_outer, has_texture);

		// Render reveals around door and window openings
		renderOpeningReveals(p0, dir, w_inner, w_outer, wall_length, has_texture);
	}

	if (has_texture)
	{
		gl_plane_text_->assignImage(texture);

		if (!normalMapFileName_.empty())
		{
			gl_plane_text_->assignNormalMap(world_->getTextureImage(normalMapFileName_));
		}
	}

	gl_plane_text_->cullFaces(
		mrpt::typemeta::TEnumType<mrpt::viz::TCullFace>::name2value(cull_faces_));

	glGroup_->insert(gl_plane_text_);
	insertIntoScene(viz->get(), glGroup_);
	insertIntoScene(physical->get(), glGroup_);
}

void VerticalPlane::addFaceQuad(
	const std::array<mrpt::math::TPoint3Df, 4>& corners, float right0, float right1, float up0,
	float up1, bool has_texture)
{
	// Texture coordinates are needed even without a texture: equal UVs at
	// all vertices make the shading tangents degenerate (black faces).
	// The first image row is at v=0, so v decreases upwards:
	const auto uv = [this](float right, float up)
	{
		return mrpt::math::TPoint2Df(
			static_cast<float>(right / textureSizeX_), static_cast<float>(-up / textureSizeY_));
	};
	const std::array<mrpt::math::TPoint2Df, 4> uvs = {
		uv(right0, up0), uv(right1, up0), uv(right1, up1), uv(right0, up1)};

	// Two triangles, counterclockwise seen from outside:
	const std::array<std::array<int, 3>, 2> order = {{{0, 1, 2}, {0, 2, 3}}};
	for (const auto& tri : order)
	{
		mrpt::viz::CSetOfTexturedTriangles::TTriangle t;
		for (int i = 0; i < 3; i++)
		{
			t.vertices[i].xyzrgba.pt = corners[tri[i]];
			t.vertices[i].uv = uvs[tri[i]];
		}
		if (!has_texture)
		{
			t.setColor(color_);
		}
		t.computeNormals();
		gl_plane_text_->insertTriangle(t);
	}
}

void VerticalPlane::renderWallFace(
	const mrpt::math::TPoint2Df& p0, const mrpt::math::TPoint2Df& p1,
	const mrpt::math::TPoint2Df& normal_offset, bool is_left_face, bool has_texture)
{
	using namespace mrpt::math;

	const auto v01 = p1 - p0;
	const float wall_length = v01.norm();
	const auto dir = v01.unitarize();

	// Build list of wall segments to render
	struct WallSegment
	{
		float pos_start;  // Position along wall (meters)
		float pos_end;
		float z_start;
		float z_end;
	};

	std::vector<WallSegment> segments;

	// Start with full wall
	segments.push_back({0.0f, wall_length, z_, z_ + height_});

	// Subtract each opening (its heights are above the wall base)
	for (const auto& opening : openings_)
	{
		const float opening_pos = opening.position * wall_length;
		const float half_width = opening.width * 0.5f;
		const float opening_start = opening_pos - half_width;
		const float opening_end = opening_pos + half_width;
		const float opening_bottom = z_ + opening.z_min;
		const float opening_top = z_ + opening.z_max;

		std::vector<WallSegment> new_segments;

		for (const auto& seg : segments)
		{
			// Check if opening intersects this segment vertically
			if (opening_top <= seg.z_start || opening_bottom >= seg.z_end)
			{
				new_segments.push_back(seg);
				continue;
			}

			// Check horizontal intersection
			if (opening_end <= seg.pos_start || opening_start >= seg.pos_end)
			{
				new_segments.push_back(seg);
				continue;
			}

			// Opening intersects - split segment

			// Left segment
			if (seg.pos_start < opening_start)
			{
				new_segments.push_back(
					{seg.pos_start, std::min(opening_start, seg.pos_end), seg.z_start, seg.z_end});
			}

			// Right segment
			if (seg.pos_end > opening_end)
			{
				new_segments.push_back(
					{std::max(opening_end, seg.pos_start), seg.pos_end, seg.z_start, seg.z_end});
			}

			// Bottom segment
			if (seg.z_start < opening_bottom)
			{
				new_segments.push_back(
					{std::max(seg.pos_start, opening_start), std::min(seg.pos_end, opening_end),
					 seg.z_start, std::min(opening_bottom, seg.z_end)});
			}

			// Top segment
			if (seg.z_end > opening_top)
			{
				new_segments.push_back(
					{std::max(seg.pos_start, opening_start), std::min(seg.pos_end, opening_end),
					 std::max(opening_top, seg.z_start), seg.z_end});
			}
		}

		segments = new_segments;
	}

	// Create visual geometry for each segment. The texture starts at the
	// bottom-left corner of the face seen from outside: (x1,y1) for the left
	// face of p0->p1, (x0,y0) for the right one.
	for (const auto& seg : segments)
	{
		const auto a = p0 + dir * seg.pos_start + normal_offset;
		const auto b = p0 + dir * seg.pos_end + normal_offset;
		const TPoint3Df a0(a.x, a.y, seg.z_start);
		const TPoint3Df b0(b.x, b.y, seg.z_start);
		const TPoint3Df b1(b.x, b.y, seg.z_end);
		const TPoint3Df a1(a.x, a.y, seg.z_end);
		const float up0 = seg.z_start - z_;
		const float up1 = seg.z_end - z_;

		if (is_left_face)
		{
			addFaceQuad(
				{b0, a0, a1, b1}, wall_length - seg.pos_end, wall_length - seg.pos_start, up0, up1,
				has_texture);
		}
		else
		{
			addFaceQuad({a0, b0, b1, a1}, seg.pos_start, seg.pos_end, up0, up1, has_texture);
		}
	}
}

void VerticalPlane::renderWallEdges(
	const mrpt::math::TPoint2Df& p0, const mrpt::math::TPoint2Df& p1,
	const mrpt::math::TPoint2Df& w_inner, const mrpt::math::TPoint2Df& w_outer, bool has_texture)
{
	const float wall_length = (p1 - p0).norm();

	// Points at corners of the wall
	const auto p0_inner = p0 + w_inner;
	const auto p0_outer = p0 + w_outer;
	const auto p1_inner = p1 + w_inner;
	const auto p1_outer = p1 + w_outer;

	const float z0 = z_;
	const float z1 = z_ + height_;

	// Spans along p0->p1 of the top (or bottom) edge: the wall length without
	// the openings that cross that edge, or start at the bottom one.
	const auto edgeSpans = [&](bool top)
	{
		std::vector<std::pair<float, float>> cuts;
		for (const auto& o : openings_)
		{
			const bool crosses =
				top ? o.z_min < height_ && o.z_max > height_ : o.z_min <= 0.0f && o.z_max > 0.0f;
			if (crosses)
			{
				const float c = o.position * wall_length;
				cuts.emplace_back(c - 0.5f * o.width, c + 0.5f * o.width);
			}
		}
		std::sort(cuts.begin(), cuts.end());
		std::vector<std::pair<float, float>> spans;
		float from = 0.0f;
		for (const auto& [a, b] : cuts)
		{
			const float end = std::min(a, wall_length);
			if (end > from)
			{
				spans.emplace_back(from, end);
			}
			from = std::max(from, b);
		}
		if (from < wall_length)
		{
			spans.emplace_back(from, wall_length);
		}
		return spans;
	};
	const auto dir = (p1 - p0).unitarize();
	const auto at = [&](float s)
	{ return s <= 0.0f ? p0 : (s >= wall_length ? p1 : p0 + dir * s); };

	// Corners as seen from outside: bottom-left first, counterclockwise. The
	// top and bottom run from p0 to p1, with the image top towards the
	// inner (top) or outer (bottom) side.

	// Top edge (horizontal surface at top of wall)
	for (const auto& [a, b] : edgeSpans(true))
	{
		addFaceQuad(
			{withZ(at(a) + w_outer, z1), withZ(at(b) + w_outer, z1), withZ(at(b) + w_inner, z1),
			 withZ(at(a) + w_inner, z1)},
			a, b, 0, thickness_, has_texture);
	}

	// Bottom edge (horizontal surface at bottom of wall)
	for (const auto& [a, b] : edgeSpans(false))
	{
		addFaceQuad(
			{withZ(at(a) + w_inner, z0), withZ(at(b) + w_inner, z0), withZ(at(b) + w_outer, z0),
			 withZ(at(a) + w_outer, z0)},
			a, b, 0, thickness_, has_texture);
	}

	// Start edge (vertical surface at p0)
	addFaceQuad(
		{withZ(p0_inner, z0), withZ(p0_outer, z0), withZ(p0_outer, z1), withZ(p0_inner, z1)}, 0,
		thickness_, 0, height_, has_texture);

	// End edge (vertical surface at p1)
	addFaceQuad(
		{withZ(p1_outer, z0), withZ(p1_inner, z0), withZ(p1_inner, z1), withZ(p1_outer, z1)}, 0,
		thickness_, 0, height_, has_texture);
}

void VerticalPlane::renderOpeningReveals(
	const mrpt::math::TPoint2Df& p0, const mrpt::math::TPoint2Df& dir,
	const mrpt::math::TPoint2Df& w_inner, const mrpt::math::TPoint2Df& w_outer, float wall_length,
	bool has_texture)
{
	// Render reveals for each opening
	for (const auto& opening : openings_)
	{
		const float opening_pos = opening.position * wall_length;
		const float half_width = opening.width * 0.5f;
		const float opening_start = opening_pos - half_width;
		const float opening_end = opening_pos + half_width;

		// Calculate the 4 corner positions of the opening
		const auto opening_p0 = p0 + dir * opening_start;  // Left edge
		const auto opening_p1 = p0 + dir * opening_end;	 // Right edge

		const auto opening_p0_inner = opening_p0 + w_inner;
		const auto opening_p0_outer = opening_p0 + w_outer;
		const auto opening_p1_inner = opening_p1 + w_inner;
		const auto opening_p1_outer = opening_p1 + w_outer;

		// The part of the opening within the wall height (none: no reveals):
		const float z_bottom = z_ + std::max(opening.z_min, 0.0f);
		const float z_top = z_ + std::min(opening.z_max, height_);
		if (z_top <= z_bottom)
		{
			continue;
		}

		// Corners as seen from inside the opening: bottom-left first,
		// counterclockwise. The top and bottom reveals run along p0->p1.
		// Textures continue those of the wall faces: heights from z_, and
		// lengths along p0->p1 from p0.

		// 1. LEFT REVEAL (vertical surface at left edge of opening)
		addFaceQuad(
			{withZ(opening_p0_outer, z_bottom), withZ(opening_p0_inner, z_bottom),
			 withZ(opening_p0_inner, z_top), withZ(opening_p0_outer, z_top)},
			0, thickness_, z_bottom - z_, z_top - z_, has_texture);

		// 2. RIGHT REVEAL (vertical surface at right edge of opening)
		addFaceQuad(
			{withZ(opening_p1_inner, z_bottom), withZ(opening_p1_outer, z_bottom),
			 withZ(opening_p1_outer, z_top), withZ(opening_p1_inner, z_top)},
			0, thickness_, z_bottom - z_, z_top - z_, has_texture);

		// 3. TOP REVEAL (horizontal surface at top of opening, facing down),
		// unless the opening goes past the top of the wall
		if (opening.z_max <= height_)
		{
			addFaceQuad(
				{withZ(opening_p0_inner, z_top), withZ(opening_p1_inner, z_top),
				 withZ(opening_p1_outer, z_top), withZ(opening_p0_outer, z_top)},
				opening_start, opening_end, 0, thickness_, has_texture);
		}

		// 4. BOTTOM REVEAL (horizontal surface at bottom of opening, facing up),
		// only if there is wall below the opening: a sill at the wall base would
		// be coplanar with the floor, and flicker (z-fighting)
		if (opening.z_min > 0.0f)
		{
			addFaceQuad(
				{withZ(opening_p0_outer, z_bottom), withZ(opening_p1_outer, z_bottom),
				 withZ(opening_p1_inner, z_bottom), withZ(opening_p0_inner, z_bottom)},
				opening_start, opening_end, 0, thickness_, has_texture);
		}
	}
}

void VerticalPlane::simul_pre_timestep(const TSimulContext& context)
{
	Simulable::simul_pre_timestep(context);
}

void VerticalPlane::simul_post_timestep(const TSimulContext& context)
{
	Simulable::simul_post_timestep(context);
}