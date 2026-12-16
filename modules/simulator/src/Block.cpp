/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/core/bits_math.h>
#include <mrpt/core/format.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/math/TPose2D.h>
#include <mrpt/math/geometry.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/version.h>
#include <mrpt/viz/CBox.h>
#include <mrpt/viz/CCylinder.h>
#include <mrpt/viz/CPolyhedron.h>
#include <mrpt/viz/CSetOfTriangles.h>
#include <mrpt/viz/CSphere.h>
#include <mvsim/Block.h>
#include <mvsim/World.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <functional>
#include <map>
#include <optional>
#include <rapidxml.hpp>
#include <string>
#include <tuple>
#include <vector>

#include "JointXMLnode.h"
#include "XMLClassesRegistry.h"
#include "xml_utils.h"

using namespace mvsim;
using namespace std;

static XmlClassesRegistry block_classes_registry("block:class");

namespace
{
using mrpt::math::TPoint2Df;
using mrpt::math::TPoint3Df;
using mrpt::math::TVector3Df;
using TexturedTriangles = mrpt::viz::CSetOfTexturedTriangles;

constexpr float kPi = static_cast<float>(M_PI);

/** Texture coordinates from distances in meters along a face, rightwards
 * and upwards as seen from outside, divided by the meters per texture repeat;
 * and the vertex color, which multiplies the texture. */
struct TextureMapping
{
	float sizeX = 1.0f;
	float sizeY = 1.0f;
	mrpt::img::TColor color;

	TPoint2Df uv(float right, float up) const
	{
		// The first image row (v=0) is its top:
		return {right / sizeX, -up / sizeY};
	}
};

struct Vertex
{
	TPoint3Df p;
	TPoint2Df uv;
	std::optional<TVector3Df> normal;  //!< Default: flat shading
};

/** Adds a triangle, counterclockwise as seen from outside. Zero-area
 * triangles are skipped. */
void addTriangle(
	TexturedTriangles& o, const TextureMapping& m, const Vertex& a, const Vertex& b,
	const Vertex& c)
{
	if ((b.p - a.p).cross(c.p - a.p).norm() < 1e-12f)
	{
		return;
	}
	const std::array<const Vertex*, 3> vs = {&a, &b, &c};
	TexturedTriangles::TTriangle t;
	for (size_t i = 0; i < vs.size(); i++)
	{
		t.vertices[i].xyzrgba.pt = vs[i]->p;
		t.vertices[i].uv = vs[i]->uv;
	}
	t.setColor(m.color);
	t.computeNormals();
	for (size_t i = 0; i < vs.size(); i++)
	{
		if (vs[i]->normal)
		{
			t.vertices[i].normal = *vs[i]->normal;
		}
	}
	o.insertTriangle(t);
}

void addQuad(
	TexturedTriangles& o, const TextureMapping& m, const Vertex& a, const Vertex& b,
	const Vertex& c, const Vertex& d)
{
	addTriangle(o, m, a, b, c);
	addTriangle(o, m, a, c, d);
}

/** Distances (rightwards, upwards) in meters of a point of a cap, as seen
 * from outside, for the top (true) or bottom cap. */
using CapMapping = std::function<TPoint2Df(const TPoint2Df& p, bool top)>;

/** Optional objects, with their own texture images and mappings, for the top
 * and bottom caps of an extrusion. Null: those of its sides. */
struct CapTextures
{
	TexturedTriangles::Ptr top;
	TextureMapping topMapping;
	TexturedTriangles::Ptr bottom;
	TextureMapping bottomMapping;
};

/** Adds the polygon `poly` (counterclockwise) extruded along +Z from z0 to
 * z1. Sides mapped by the length along the perimeter (restarting at each side
 * unless `continuousU`) and z; caps by `capMapping`, or x and y if empty, fan
 * triangulated as untextured prisms, into `caps` if given. `smooth`: averaged
 * normals at the vertices of the sides (curved surfaces). */
void addExtrusion(
	TexturedTriangles& o, const TextureMapping& m, const std::vector<TPoint2Df>& poly, float z0,
	float z1, bool smooth, bool continuousU, const CapMapping& capMapping = {},
	const CapTextures& caps = {})
{
	const size_t n = poly.size();

	// Outward normal of each side, from vertex i to i+1:
	std::vector<TVector3Df> sideNormals(n);
	for (size_t i = 0; i < n; i++)
	{
		const auto d = poly[(i + 1) % n] - poly[i];
		const float len = d.norm();
		sideNormals[i] = len > 0 ? TVector3Df(d.y / len, -d.x / len, 0) : TVector3Df(0, 0, 0);
	}
	const auto vertexNormal = [&](size_t i) -> std::optional<TVector3Df>
	{
		if (!smooth)
		{
			return {};
		}
		return (sideNormals[(i + n - 1) % n] + sideNormals[i]).unitarize();
	};

	float perimeter = 0;
	for (size_t i = 0; i < n; i++)
	{
		const size_t i1 = (i + 1) % n;
		const auto& a = poly[i];
		const auto& b = poly[i1];
		const float u0 = continuousU ? perimeter : 0.0f;
		const float u1 = u0 + (b - a).norm();
		perimeter += (b - a).norm();

		addQuad(
			o, m, {{a.x, a.y, z0}, m.uv(u0, z0), vertexNormal(i)},
			{{b.x, b.y, z0}, m.uv(u1, z0), vertexNormal(i1)},
			{{b.x, b.y, z1}, m.uv(u1, z1), vertexNormal(i1)},
			{{a.x, a.y, z1}, m.uv(u0, z1), vertexNormal(i)});
	}

	auto& oTop = caps.top ? *caps.top : o;
	const auto& mTop = caps.top ? caps.topMapping : m;
	auto& oBottom = caps.bottom ? *caps.bottom : o;
	const auto& mBottom = caps.bottom ? caps.bottomMapping : m;
	const auto capVertex = [&](const TPoint2Df& p, bool top) -> Vertex
	{
		const auto rightUp = capMapping ? capMapping(p, top) : p;
		return {{p.x, p.y, top ? z1 : z0}, (top ? mTop : mBottom).uv(rightUp.x, rightUp.y), {}};
	};
	for (size_t i = 1; i + 1 < n; i++)
	{
		addTriangle(
			oTop, mTop, capVertex(poly[0], true), capVertex(poly[i], true),
			capVertex(poly[i + 1], true));
		addTriangle(
			oBottom, mBottom, capVertex(poly[0], false), capVertex(poly[i + 1], false),
			capVertex(poly[i], false));
	}
}

/** Counterclockwise polygon with `n` vertices on an ellipse centered at the
 * origin, starting on +X, as the vertices of mrpt::viz::CCylinder. */
std::vector<TPoint2Df> ellipsePolygon(float rx, float ry, int n)
{
	std::vector<TPoint2Df> poly;
	for (int i = 0; i < n; i++)
	{
		const float a = 2 * kPi * static_cast<float>(i) / static_cast<float>(n);
		poly.emplace_back(rx * std::cos(a), ry * std::sin(a));
	}
	return poly;
}

/** Adds a sphere centered at the origin, as a latitude-longitude grid with
 * poles along Z, mapped by the arc lengths along the equator and the
 * meridians: the texture shrinks along the parallels towards the poles. */
void addSphere(TexturedTriangles& o, const TextureMapping& m, float r, int nDivs)
{
	const int nLat = std::max(nDivs - 1, 2);
	const int nLon = std::max(nDivs, 3);

	const auto vertex = [&](int iLat, float lon) -> Vertex
	{
		const float lat = kPi * (static_cast<float>(iLat) / static_cast<float>(nLat) - 0.5f);
		const TVector3Df n(
			std::cos(lat) * std::cos(lon), std::cos(lat) * std::sin(lon), std::sin(lat));
		return {n * r, m.uv(r * lon, r * (lat + 0.5f * kPi)), n};
	};

	for (int i = 0; i < nLat; i++)
	{
		for (int j = 0; j < nLon; j++)
		{
			const float lon0 = 2 * kPi * static_cast<float>(j) / static_cast<float>(nLon);
			const float lon1 = 2 * kPi * static_cast<float>(j + 1) / static_cast<float>(nLon);
			const float lonMid = 0.5f * (lon0 + lon1);
			if (i == 0)
			{
				addTriangle(o, m, vertex(0, lonMid), vertex(1, lon1), vertex(1, lon0));
			}
			else if (i == nLat - 1)
			{
				addTriangle(o, m, vertex(i, lon0), vertex(i, lon1), vertex(nLat, lonMid));
			}
			else
			{
				addQuad(
					o, m, vertex(i, lon0), vertex(i, lon1), vertex(i + 1, lon1),
					vertex(i + 1, lon0));
			}
		}
	}
}

/** Adds a ramp (same faces as untextured ones: no bottom). Each face is
 * mapped by its own two directions: the slope by its width and its length up
 * the incline, vertical faces by their width and z. */
void addRamp(TexturedTriangles& o, const TextureMapping& m, float lx, float ly, float lz)
{
	const TPoint3Df p0(0, -ly * 0.5f, 0);
	const TPoint3Df p1(lx, -ly * 0.5f, lz);
	const TPoint3Df p2(0, ly * 0.5f, 0);
	const TPoint3Df p3(lx, ly * 0.5f, lz);
	const TPoint3Df p4(lx, -ly * 0.5f, 0);
	const TPoint3Df p5(lx, ly * 0.5f, 0);

	const auto planar = [&](const TPoint3Df& p, const TVector3Df& uDir, const TVector3Df& vDir) {
		return Vertex{p, m.uv(p.dot(uDir), p.dot(vDir)), {}};
	};

	const TVector3Df up(0, 0, 1);
	const TVector3Df upSlope = TVector3Df(lx, 0, lz).unitarize();
	const TVector3Df slopeU(0, -1, 0);
	addQuad(
		o, m, planar(p0, slopeU, upSlope), planar(p1, slopeU, upSlope), planar(p3, slopeU, upSlope),
		planar(p2, slopeU, upSlope));

	const TVector3Df sideU(1, 0, 0);
	addTriangle(o, m, planar(p0, sideU, up), planar(p4, sideU, up), planar(p1, sideU, up));
	addTriangle(o, m, planar(p5, -sideU, up), planar(p2, -sideU, up), planar(p3, -sideU, up));

	const TVector3Df backU(0, 1, 0);
	addQuad(
		o, m, planar(p4, backU, up), planar(p5, backU, up), planar(p3, backU, up),
		planar(p1, backU, up));
}
}  // namespace

// Protected ctor:
Block::Block(World* parent) : CVisualObject(parent), Simulable(parent)
{
	// Default shape:
	block_poly_.emplace_back(-0.5, -0.5);
	block_poly_.emplace_back(-0.5, 0.5);
	block_poly_.emplace_back(0.5, 0.5);
	block_poly_.emplace_back(0.5, -0.5);
	updateMaxRadiusFromPoly();
}

/** Register a new class of vehicles from XML description of type
 * "<vehicle:class name='name'>...</vehicle:class>".  */
void Block::register_block_class(const World& parent, const rapidxml::xml_node<char>* xml_node)
{
	// Sanity checks:
	if (!xml_node) throw runtime_error("[Block::register_vehicle_class] XML node is nullptr");
	if (0 != strcmp(xml_node->name(), "block:class"))
		throw runtime_error(mrpt::format(
			"[Block::register_block_class] XML element is '%s' "
			"('block:class' expected)",
			xml_node->name()));

	// Parse XML to solve for includes:
	block_classes_registry.add(xml_to_str_solving_includes(parent, xml_node));
}

Block::Ptr Block::factory(World* parent, const rapidxml::xml_node<char>* rootIn)
{
	using namespace std;
	using namespace rapidxml;

	if (!rootIn) throw runtime_error("[Block::factory] XML node is nullptr");
	if (0 != strcmp(rootIn->name(), "block"))
		throw runtime_error(mrpt::format(
			"[Block::factory] XML root element is '%s' ('block' expected)", rootIn->name()));

	// Resolve <include> and <if> tags found at any depth inside the instance
	// definition. The resolved document must exist during this whole function scope.
	const auto [resolvedDoc, root] = xml_node_solving_includes(*parent, rootIn);
	(void)resolvedDoc;

	// "class": When there is a 'class="XXX"' attribute, look for each parameter
	//  in the set of "root" + "class_root" XML nodes:
	// --------------------------------------------------------------------------------
	JointXMLnode<> nodes;
	const rapidxml::xml_node<char>* class_root = nullptr;
	{
		// Always search in root. Also in the class root, if any:
		nodes.add(root);
		if (const xml_attribute<>* block_class = root->first_attribute("class"); block_class)
		{
			const string sClassName = block_class->value();
			if (class_root = block_classes_registry.get(sClassName); !class_root)
				THROW_EXCEPTION_FMT(
					"[Block::factory] Block class '%s' undefined", sClassName.c_str());

			nodes.add(class_root);
		}
	}

	// Build object (we don't use class factory for blocks)
	// ----------------------------------------------------
	Block::Ptr block = std::make_shared<Block>(parent);

	// Init params
	// -------------------------------------------------
	// attrib: name
	{
		const xml_attribute<>* attrib_name = root->first_attribute("name");
		if (attrib_name && attrib_name->value())
		{
			// World variables, e.g. for names in <for> loops:
			block->name_ =
				mvsim::parse_variables(attrib_name->value(), parent->user_defined_variables(), {});
		}
		else
		{
			// Default name:
			static int cnt = 0;
			block->name_ = mrpt::format("block%03i", ++cnt);
		}
	}

	// Params: those of the class, then those of the instance, which override them:
	// -----------------------------------------------------------
	if (class_root)
	{
		parse_xmlnode_children_as_param(
			*class_root, block->params_, parent->user_defined_variables(), "[Block::factory]");
	}
	parse_xmlnode_children_as_param(
		*root, block->params_, parent->user_defined_variables(), "[Block::factory]");

	// Optional texture (visual only, read when first rendered):
	if (!block->textureFileName_.empty())
	{
		if (block->textureSizeX_ <= 0 || block->textureSizeY_ <= 0)
		{
			THROW_EXCEPTION_FMT(
				"Block '%s': texture_size_x and texture_size_y must be positive",
				block->name_.c_str());
		}

		// Untinted texture, unless a color is given:
		if (!nodes.first_node("color"))
		{
			block->block_color_ = mrpt::img::TColor(0xff, 0xff, 0xff);
		}
	}
	const bool hasCapTextures =
		!block->textureTopFileName_.empty() || !block->textureBottomFileName_.empty();
	if (hasCapTextures && block->textureFileName_.empty())
	{
		THROW_EXCEPTION_FMT(
			"Block '%s': <texture_top> and <texture_bottom> require a <texture>",
			block->name_.c_str());
	}
	for (const auto& [normalMap, texture, tag] :
		 {std::tuple{&block->normalMapFileName_, &block->textureFileName_, "normal_map"},
		  std::tuple{&block->normalMapTopFileName_, &block->textureTopFileName_, "normal_map_top"},
		  std::tuple{
			  &block->normalMapBottomFileName_, &block->textureBottomFileName_,
			  "normal_map_bottom"}})
	{
		if (!normalMap->empty() && texture->empty())
		{
			THROW_EXCEPTION_FMT(
				"Block '%s': <%s> requires the texture it goes with", block->name_.c_str(), tag);
		}
	}
	if (block->textureTopSizeX_ < 0 || block->textureTopSizeY_ < 0 ||
		block->textureBottomSizeX_ < 0 || block->textureBottomSizeY_ < 0)
	{
		THROW_EXCEPTION_FMT(
			"Block '%s': texture_top_size_x/y and texture_bottom_size_x/y must not be negative",
			block->name_.c_str());
	}

	// Custom visualization 3D model:
	// -----------------------------------------------------------
	const bool hasVisualModel = block->parseVisual(nodes);

	// Shape node (optional, fallback to default shape if none found)
	if (const auto* xml_shape = nodes.first_node("shape"); xml_shape)
	{
		mvsim::parse_xmlnode_shape(*xml_shape, block->block_poly_, "[Block::factory]");
		block->updateMaxRadiusFromPoly();
	}
	else if (const auto* xml_geom = nodes.first_node("geometry"); xml_geom)
	{
		block->internal_parseGeometry(*xml_geom);
	}

	if (!block->textureFileName_.empty() && hasVisualModel &&
		block->geometryType() == GeometryType::Invalid)
	{
		parent->logFmt(
			mrpt::system::LVL_WARN,
			"Block '%s': <texture> is ignored, since it has a <visual> model and no <geometry>",
			block->name_.c_str());
	}
	else if (!block->textureFileName_.empty())
	{
		const auto type = block->geometryType();
		if (hasCapTextures && (type == GeometryType::Sphere || type == GeometryType::Ramp ||
							   type == GeometryType::SemiCylinderBump))
		{
			parent->logFmt(
				mrpt::system::LVL_WARN,
				"Block '%s': <texture_top> and <texture_bottom> are ignored in '%s' geometries "
				"(only boxes, cylinders and prisms have them)",
				block->name_.c_str(), block->geomParams_.typeStr.c_str());
			block->textureTopFileName_.clear();
			block->textureBottomFileName_.clear();
			block->normalMapTopFileName_.clear();
			block->normalMapBottomFileName_.clear();
		}

		// Fail now, not when rendered (the images are only decoded then):
		for (const auto* file :
			 {&block->textureFileName_, &block->textureTopFileName_, &block->textureBottomFileName_,
			  &block->normalMapFileName_, &block->normalMapTopFileName_,
			  &block->normalMapBottomFileName_})
		{
			if (file->empty())
			{
				continue;
			}
			const auto textureFile = parent->xmlPathToActualPath(*file);
			if (!mrpt::system::fileExists(textureFile))
			{
				THROW_EXCEPTION_FMT(
					"Block '%s': texture file '%s' not found", block->name_.c_str(),
					textureFile.c_str());
			}
		}
	}

	// Auto shape node from visual?
	if (const rapidxml::xml_node<char>* xml_shape_viz = nodes.first_node("shape_from_visual");
		xml_shape_viz)
	{
		const auto& bbVis = block->collisionShape();
		if (!bbVis.has_value())
		{
			THROW_EXCEPTION(
				"Error: Tag <shape_from_visual/> found but neither <visual> "
				"nor <geometry> entries, while parsing <block>");
		}
		const auto& bb = bbVis.value();

		if (bb.volume() == 0)
		{
			THROW_EXCEPTION(
				"Error: Tag <shape_from_visual/> found but bounding box of "
				"visual object seems incorrect, while parsing <block>");
		}

		// Set contour polygon:
		block->block_poly_ = bb.getContour();
		block->block_z_min(bb.zMin());
		block->block_z_max(bb.zMax());
	}
	else
	{
		// set zmin/zmax to defaults, if not set explicitly by the user in the
		// XML file, and we didn't have a "shaped_from_visual" tag:
		if (block->default_block_z_min_max())
		{
			block->block_z_min(0.0);
			block->block_z_max(1.0);
		}
	}

	block->updateMaxRadiusFromPoly();

	// Common setup for simulable objects:
	// -----------------------------------------------------------
	block->parseSimulable(nodes);

	// Register bodies, fixtures, etc. in Box2D simulator:
	// ----------------------------------------------------
	block->create_multibody_system(*parent->getBox2DWorld());

	if (block->b2dBody_)
	{
		// Init pos:
		const auto q = parent->applyWorldRenderOffset(block->getPose());
		const auto dq_com = block->getComVelocityGlobal();

		block->b2dBody_->SetTransform(
			b2Vec2(static_cast<float>(q.x), static_cast<float>(q.y)), static_cast<float>(q.yaw));

		// Init vel:
		block->b2dBody_->SetLinearVelocity(
			b2Vec2(static_cast<float>(dq_com.vx), static_cast<float>(dq_com.vy)));
		block->b2dBody_->SetAngularVelocity(static_cast<float>(dq_com.omega));
	}

	return block;
}

Block::Ptr Block::factory(World* parent, const std::string& xml_text)
{
	// Parse the string as if it was an XML file:
	std::stringstream s;
	s.str(xml_text);

	char* input_str = const_cast<char*>(xml_text.c_str());
	rapidxml::xml_document<> xml;
	try
	{
		xml.parse<0>(input_str);
	}
	catch (rapidxml::parse_error& e)
	{
		unsigned int line = static_cast<long>(std::count(input_str, e.where<char>(), '\n') + 1);
		throw std::runtime_error(mrpt::format(
			"[Block::factory] XML parse error (Line %u): %s", static_cast<unsigned>(line),
			e.what()));
	}
	return Block::factory(parent, xml.first_node());
}

void Block::simul_pre_timestep(const TSimulContext& context)
{
	Simulable::simul_pre_timestep(context);
}

/** Override to do any required process right after the integration of
 * dynamic equations for each timestep */
void Block::simul_post_timestep(const TSimulContext& context)
{
	Simulable::simul_post_timestep(context);
}

void Block::internalGuiUpdate(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	const mrpt::optional_ref<mrpt::viz::Scene>& physical, bool childrenOnly)
{
	// Textured <geometry>: replace the untextured model when first rendered
	// (kept if the texture cannot be used):
	if (viz && physical && glGeometryGroup_)
	{
		if (const auto glTextured = createTexturedVisual(); !glTextured.empty())
		{
			glGeometryGroup_->clear();
			for (const auto& o : glTextured)
			{
				glGeometryGroup_->insert(o);
			}
		}
		glGeometryGroup_.reset();
	}

	// 1st time call?? -> Create objects
	// ----------------------------------
	if (!childrenOnly)
	{
		if (!gl_block_ && viz && physical)
		{
			gl_block_ = mrpt::viz::CSetOfObjects::Create();
			gl_block_->setName(name_);

			// Block shape:
			if (const auto glTextured = createTexturedVisual(); !glTextured.empty())
			{
				for (const auto& o : glTextured)
				{
					gl_block_->insert(o);
				}
			}
			else
			{
				auto gl_poly = mrpt::viz::CPolyhedron::CreateCustomPrism(
					block_poly_, block_z_max_ - block_z_min_);
				gl_poly->setLocation(0, 0, block_z_min_);
				gl_poly->setColor_u8(block_color_);

				// Hide back faces:
				// gl_poly->cullFaces(mrpt::viz::TCullFace::FRONT);

				gl_block_->insert(gl_poly);
			}

			insertIntoScene(viz->get(), gl_block_);
			insertIntoScene(physical->get(), gl_block_);
		}

		// Update them:
		// If "viz" does not have a value, it's because we are already
		// inside a setPose() change event, so my caller already holds the
		// mutex and we don't need/can't acquire it again:
		const auto objectPose = viz.has_value() ? getPose() : getPoseNoLock();

		if (gl_block_)
		{
			gl_block_->setPose(parent()->applyWorldRenderOffset(objectPose));
		}
	}

	if (!gl_forces_ && viz)
	{
		// Visualization of forces:
		gl_forces_ = mrpt::viz::CSetOfLines::Create();
		gl_forces_->setLineWidth(3.0);
		gl_forces_->setColor_u8(0xff, 0xff, 0xff);

		gl_forces_->setPose(parent()->applyWorldRenderOffset(mrpt::poses::CPose3D::Identity()));

		insertIntoScene(viz->get(), gl_forces_);  // forces are in global coords
	}

	// Other common stuff:
	if (viz)
	{
		internal_internalGuiUpdate_forces(viz->get());
	}
}

void Block::internal_internalGuiUpdate_forces(	//
	[[maybe_unused]] mrpt::viz::Scene& scene)
{
	if (world_->guiOptions_.show_forces)
	{
		std::lock_guard<std::mutex> csl(force_segments_for_rendering_cs_);
		gl_forces_->clear();
		gl_forces_->appendLines(force_segments_for_rendering_);
		gl_forces_->setVisibility(true);
	}
	else
	{
		gl_forces_->setVisibility(false);
	}
}

void Block::updateMaxRadiusFromPoly()
{
	using namespace mrpt::math;

	maxRadius_ = 0.001f;
	for (const auto& segment : block_poly_)
	{
		const float n = segment.norm();
		mrpt::keep_max(maxRadius_, n);
	}
}

/** Create bodies, fixtures, etc. for the dynamical simulation */
void Block::create_multibody_system(b2World& world)
{
	// Update collision shape from shape loaded from XML or set manually
	// (also for intangible blocks, whose shape is still drawn):
	{
		Shape2p5 cs;
		cs.setShapeManual(block_poly_, block_z_min_, block_z_max_);
		setCollisionShape(cs);
	}
	if (intangible_)
	{
		return;
	}

	// Define the dynamic body. We set its position and call the body
	// factory.
	b2BodyDef bodyDef;
	bodyDef.type = b2_dynamicBody;
	bodyDef.linearDamping = linear_damping_;
	bodyDef.angularDamping = angular_damping_;

	b2dBody_ = world.CreateBody(&bodyDef);

	// Define shape of block:
	// ------------------------------
	{
		// Convert shape into Box2D format:
		const size_t nPts = block_poly_.size();
		ASSERT_(nPts >= 3);
		ASSERT_LE_(nPts, (size_t)b2_maxPolygonVertices);
		std::vector<b2Vec2> pts(nPts);
		for (size_t i = 0; i < nPts; i++)
		{
			pts[i] = b2Vec2(block_poly_[i].x, block_poly_[i].y);
		}

		b2PolygonShape blockPoly;
		blockPoly.Set(&pts[0], nPts);

		// FIXED value by design in b2Box: The "skin" depth of the body
		blockPoly.m_radius = 2.5e-3;  // b2_polygonRadius;

		// Define the dynamic body fixture.
		b2FixtureDef fixtureDef;
		fixtureDef.shape = &blockPoly;
		fixtureDef.restitution = restitution_;

		// Set the box density to be non-zero, so it will be dynamic.
		b2MassData mass;
		blockPoly.ComputeMass(&mass, 1);  // Mass with density=1 => compute area
		fixtureDef.density = mass_ / mass.mass;

		// Override the default friction.
		fixtureDef.friction = lateral_friction_;  // 0.3f;

		// Add the shape to the body.
		fixture_block_ = b2dBody_->CreateFixture(&fixtureDef);

		// Static (does not move at all) vs dynamic object:
		b2dBody_->SetType(isStatic_ ? b2_staticBody : b2_dynamicBody);

		// Compute center of mass:
		b2MassData vehMass;
		fixture_block_->GetMassData(&vehMass);
		block_com_.x = vehMass.center.x;
		block_com_.y = vehMass.center.y;
	}

	// Create "archor points" to simulate friction with the ground:
	// -----------------------------------------------------------------
	const size_t nContactPoints = 2;
	const double weight_per_contact_point = mass_ * parent()->get_gravity() / nContactPoints;
	const double mu = groundFriction_;
	const double max_friction = mu * weight_per_contact_point;

	// Location (local coords) of each contact-point:
	const mrpt::math::TPoint2D pt_loc[nContactPoints] = {
		mrpt::math::TPoint2D(maxRadius_, 0), mrpt::math::TPoint2D(-maxRadius_, 0)};

	b2FrictionJointDef fjd;

	fjd.bodyA = world_->getBox2DGroundBody();
	fjd.bodyB = b2dBody_;

	for (size_t i = 0; i < nContactPoints; i++)
	{
		const b2Vec2 local_pt = b2Vec2(pt_loc[i].x, pt_loc[i].y);

		fjd.localAnchorA = b2dBody_->GetWorldPoint(local_pt);
		fjd.localAnchorB = local_pt;
		fjd.maxForce = max_friction;
		fjd.maxTorque = 0;

		b2FrictionJoint* b2_friction =
			dynamic_cast<b2FrictionJoint*>(world_->getBox2DWorld()->CreateJoint(&fjd));
		friction_joints_.push_back(b2_friction);
	}
}

void Block::apply_force(const mrpt::math::TVector2D& force, const mrpt::math::TPoint2D& applyPoint)
{
	if (intangible_)
	{
		return;
	}
	ASSERT_(b2dBody_);
	// Application point -> world coords
	const b2Vec2 wPt = b2dBody_->GetWorldPoint(b2Vec2(applyPoint.x, applyPoint.y));
	b2dBody_->ApplyForce(b2Vec2(force.x, force.y), wPt, true /*wake up*/);
}

bool Block::isStatic() const
{
	if (intangible_) return true;
	ASSERT_(b2dBody_);
	return b2dBody_->GetType() == b2_staticBody;
}

void Block::setIsStatic(bool b)
{
	if (intangible_)
	{
		return;
	}
	ASSERT_(b2dBody_);
	b2dBody_->SetType(b ? b2_staticBody : b2_dynamicBody);
}

// Protected ctor:
DummyInvisibleBlock::DummyInvisibleBlock(World* parent) : CVisualObject(parent), Simulable(parent)
{
}

void DummyInvisibleBlock::internalGuiUpdate(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	const mrpt::optional_ref<mrpt::viz::Scene>& physical, [[maybe_unused]] bool childrenOnly)
{
	if (!viz || !physical)
	{
		return;
	}
	for (auto& s : sensors_) s->guiUpdate(viz, physical);
}

void Block::internal_parseGeometry(const rapidxml::xml_node<char>& xml_geom_node)
{
	using namespace mrpt::literals;	 // _deg

	auto& _ = geomParams_;

	parse_xmlnode_attribs(
		xml_geom_node, _.params, world_->user_defined_variables(),
		"[Block::internal_parseGeometry]");

	if (_.typeStr.empty())
	{
		THROW_EXCEPTION(
			"Geometry type attribute is missing, i.e. <geometry type='...' ... "
			"/>");
	}
	// This will throw on error:
	_.type = mrpt::typemeta::str2enum<GeometryType>(_.typeStr);

	switch (_.type)
	{
		case GeometryType::Cylinder:
		{
			ASSERTMSG_(_.radius > 0, "Missing 'radius' attribute for cylinder geometry");
			ASSERTMSG_(_.length > 0, "Missing 'length' attribute for cylinder geometry");

			if (_.vertex_count == 0)
			{
				_.vertex_count = 10;  // default
			}
			ASSERTMSG_(_.vertex_count >= 3, "'vertex_count' must be at least 3");

			auto glCyl = mrpt::viz::CCylinder::Create();
			glCyl->setHeight(_.length);
			glCyl->setRadius(_.radius);
			glCyl->setSlicesCount(_.vertex_count);
			glCyl->setColor_u8(block_color_);
			addGeometryVisual(glCyl);
		}
		break;

		case GeometryType::Sphere:
		{
			ASSERTMSG_(_.radius > 0, "Missing 'radius' attribute for cylinder geometry");

			if (_.vertex_count == 0)
			{
				_.vertex_count = 10;  // default
			}
			ASSERTMSG_(_.vertex_count >= 3, "'vertex_count' must be at least 3");

			auto glSph = mrpt::viz::CSphere::Create(_.radius, _.vertex_count);
			glSph->setColor_u8(block_color_);
			addGeometryVisual(glSph);
		}
		break;

		case GeometryType::Box:
		{
			ASSERTMSG_(_.lx > 0, "Missing 'lx' attribute for box geometry");
			ASSERTMSG_(_.ly > 0, "Missing 'ly' attribute for box geometry");
			ASSERTMSG_(_.lz > 0, "Missing 'lz' attribute for box geometry");

			auto glBox = mrpt::viz::CBox::Create();
			glBox->setBoxCorners({0, 0, 0}, {_.lx, _.ly, _.lz});
			glBox->setColor_u8(block_color_);
			addGeometryVisual(glBox);
		}
		break;

		case mvsim::GeometryType::SemiCylinderBump:
		{
			ASSERTMSG_(_.lx > 0, "Missing 'lx' attribute for semi_cylinder_bump geometry");
			ASSERTMSG_(_.ly > 0, "Missing 'ly' attribute for semi_cylinder_bump geometry");
			ASSERTMSG_(_.lz > 0, "Missing 'lz' attribute for semi_cylinder_bump geometry");

			if (_.vertex_count == 0)
			{
				_.vertex_count = 10;  // default
			}
			ASSERTMSG_(_.vertex_count >= 3, "'vertex_count' must be at least 3");

			auto glCyl = mrpt::viz::CCylinder::Create();
			glCyl->setHeight(_.lx);
			glCyl->setRadius(_.ly * 0.5);
			glCyl->setScale(2 * _.lz / _.ly, 1.0, 1.0);

			glCyl->setSlicesCount(_.vertex_count);
			glCyl->setColor_u8(block_color_);

			addGeometryVisual(
				glCyl, mrpt::poses::CPose3D::FromXYZYawPitchRoll(
						   -0.5 * _.lx, .0, .0, .0_deg, 90.0_deg, .0_deg));
		}
		break;

		case mvsim::GeometryType::Ramp:
		{
			ASSERTMSG_(_.lx > 0, "Missing 'lx' attribute for ramp geometry");
			ASSERTMSG_(_.ly > 0, "Missing 'ly' attribute for ramp geometry");
			ASSERTMSG_(_.lz > 0, "Missing 'lz' attribute for ramp geometry");

			auto glRamp = mrpt::viz::CSetOfTriangles::Create();

			const auto p0 = mrpt::math::TPoint3Df(0, -_.ly * 0.5, 0);
			const auto p1 = mrpt::math::TPoint3Df(_.lx, -_.ly * 0.5, _.lz);
			const auto p2 = mrpt::math::TPoint3Df(0, _.ly * 0.5, 0);
			const auto p3 = mrpt::math::TPoint3Df(_.lx, _.ly * 0.5, _.lz);
			const auto p4 = mrpt::math::TPoint3Df(_.lx, -_.ly * 0.5, 0);
			const auto p5 = mrpt::math::TPoint3Df(_.lx, _.ly * 0.5, 0);

			mrpt::viz::TTriangle t;
			t.setColor(block_color_);
			// T0
			t.vertex(0) = p0;
			t.vertex(1) = p1;
			t.vertex(2) = p2;
			t.computeNormals();
			glRamp->insertTriangle(t);
			// T1
			t.vertex(0) = p2;
			t.vertex(1) = p1;
			t.vertex(2) = p3;
			t.computeNormals();
			glRamp->insertTriangle(t);
			// T2
			t.vertex(0) = p0;
			t.vertex(1) = p4;
			t.vertex(2) = p1;
			t.computeNormals();
			glRamp->insertTriangle(t);
			// T3
			t.vertex(0) = p5;
			t.vertex(1) = p3;
			t.vertex(2) = p2;
			t.computeNormals();
			glRamp->insertTriangle(t);
			// T4
			t.vertex(0) = p4;
			t.vertex(1) = p5;
			t.vertex(2) = p1;
			t.computeNormals();
			glRamp->insertTriangle(t);
			// T5
			t.vertex(0) = p3;
			t.vertex(1) = p1;
			t.vertex(2) = p5;
			t.computeNormals();
			glRamp->insertTriangle(t);

			// done:
			addGeometryVisual(glRamp);
		}
		break;

		default:
			THROW_EXCEPTION_FMT("Unknown type in <geometry type='%s'...>", _.typeStr.c_str());
	};
}

void Block::addGeometryVisual(
	const mrpt::viz::CVisualObject::Ptr& glModel, const mrpt::poses::CPose3D& modelPose)
{
	auto glGroup = addCustomVisualization(glModel, modelPose);
	if (!textureFileName_.empty())
	{
		glGeometryGroup_ = glGroup;	 // see internalGuiUpdate()
	}
}

std::vector<mrpt::viz::CVisualObject::Ptr> Block::createTexturedVisual() const
{
	if (textureFileName_.empty())
	{
		return {};
	}

	const auto texturedObject =
		[this](const std::string& file, const std::string& normalMapFile) -> TexturedTriangles::Ptr
	{
		mrpt::img::CImage image;
		try
		{
			image = world_->getTextureImage(file);
		}
		catch (const std::exception& e)
		{
			world_->logFmt(
				mrpt::system::LVL_ERROR, "Block '%s': drawn without its texture '%s': %s",
				name_.c_str(), file.c_str(), e.what());
			return {};
		}
		auto o = TexturedTriangles::Create();
		// Same options as textured planes, so they can share the GPU texture:
		o->enableTextureLinearInterpolation(true);
		o->assignImage(image);
		if (!normalMapFile.empty())
		{
			try
			{
				o->assignNormalMap(world_->getTextureImage(normalMapFile));
			}
			catch (const std::exception& e)
			{
				world_->logFmt(
					mrpt::system::LVL_ERROR, "Block '%s': drawn without its normal map '%s': %s",
					name_.c_str(), normalMapFile.c_str(), e.what());
			}
		}
		return o;
	};
	const auto mapping = [this](double sizeX, double sizeY)
	{
		TextureMapping m;
		m.sizeX = static_cast<float>(sizeX > 0 ? sizeX : textureSizeX_);
		m.sizeY = static_cast<float>(sizeY > 0 ? sizeY : textureSizeY_);
		m.color = block_color_;
		return m;
	};

	const auto o = texturedObject(textureFileName_, normalMapFileName_);
	if (!o)
	{
		return {};
	}
	const TextureMapping m = mapping(textureSizeX_, textureSizeY_);

	// Caps with their own textures (if they cannot be used, the main one):
	CapTextures caps;
	if (!textureTopFileName_.empty())
	{
		caps.top = texturedObject(textureTopFileName_, normalMapTopFileName_);
		caps.topMapping = mapping(textureTopSizeX_, textureTopSizeY_);
	}
	if (!textureBottomFileName_.empty())
	{
		caps.bottom = texturedObject(textureBottomFileName_, normalMapBottomFileName_);
		caps.bottomMapping = mapping(textureBottomSizeX_, textureBottomSizeY_);
	}

	// Same vertices and frames as the untextured models:
	const auto& g = geomParams_;
	switch (g.type)
	{
		case GeometryType::Box:
			addExtrusion(
				*o, m, {{0, 0}, {g.lx, 0}, {g.lx, g.ly}, {0, g.ly}}, 0, g.lz, false, false, {},
				caps);
			break;
		case GeometryType::Cylinder:
			addExtrusion(
				*o, m, ellipsePolygon(g.radius, g.radius, g.vertex_count), 0, g.length, true, true,
				{}, caps);
			break;
		case GeometryType::SemiCylinderBump:
			// In the frame of the untextured model: a scaled cylinder along +Z,
			// which is the block +X, with its X along the block -Z. Its ends
			// (at -X and +X in the block frame) are upright from outside:
			addExtrusion(
				*o, m, ellipsePolygon(g.lz, 0.5f * g.ly, g.vertex_count), 0, g.lx, true, true,
				[](const TPoint2Df& p, bool top) -> TPoint2Df {
					return {top ? p.y : -p.y, -p.x};
				});
			break;
		case GeometryType::Sphere:
			addSphere(*o, m, g.radius, g.vertex_count);
			break;
		case GeometryType::Ramp:
			addRamp(*o, m, g.lx, g.ly, g.lz);
			break;
		default:
		{
			// Prism from the block shape:
			std::vector<TPoint2Df> poly;
			for (const auto& p : block_poly_)
			{
				poly.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
			}
			if (mrpt::math::signedArea(block_poly_) < 0)
			{
				std::reverse(poly.begin(), poly.end());
			}
			addExtrusion(
				*o, m, poly, static_cast<float>(block_z_min_), static_cast<float>(block_z_max_),
				false, true, {}, caps);
		}
		break;
	};

	std::vector<mrpt::viz::CVisualObject::Ptr> objects = {o};
	for (const auto& cap : {caps.top, caps.bottom})
	{
		if (cap)
		{
			objects.push_back(cap);
		}
	}
	return objects;
}

bool Block::default_block_z_min_max() const
{
	// true if any of the limits is a nan:
	return block_z_max_ != block_z_max_ || block_z_min_ != block_z_min_;
}

std::optional<float> mvsim::Block::getElevationAt(const mrpt::math::TPoint2D& worldXY) const
{
	// Intangible blocks don't affect the dynamics, terrain included:
	if (intangible_)
	{
		return {};
	}

	// Is the point within the block?
	const auto& myPose = getCPose3D();

	const auto localPt = myPose.inverseComposePoint(mrpt::math::TPoint3D(worldXY.x, worldXY.y, .0));

	// Quick discard? (saves much time):
	if (std::abs(localPt.x) > maxRadius_ || std::abs(localPt.y) > maxRadius_) return {};

	// If we are close, then check the exact polygon:
	if (!blockShape().contains({localPt.x, localPt.y})) return {};

	// Yes, the query point is within my 2D shape. We need to evaluate the block height at that
	// point:

	const auto& _ = geomParams_;
	switch (_.type)
	{
		case GeometryType::Cylinder:
		case GeometryType::Box:
		case GeometryType::Invalid:
		default:
			return myPose.z() + block_z_max_;

		case GeometryType::Ramp:
			return myPose.z() + _.lz * localPt.x / _.lx;

		case GeometryType::SemiCylinderBump:
		{
			const auto f =
				std::sqrt(std::max<double>(.0, 1.0 - mrpt::square(2.0 * localPt.y / _.ly)));
			return myPose.z() + _.lz * f;
		}
	};
}
