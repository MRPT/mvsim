/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Textured blocks (no GPU needed): every triangle of each geometry type must
// have texture coordinates giving a shading tangent not parallel to its normal
// (MRPT falls back to (1,0,0) for degenerate ones, and lit faces along +-X
// then render black), in meters divided by the meters per texture repeat, and
// faces wound outwards with upright, unmirrored images. Textures do not change
// the physics, untextured blocks keep their models, and all the elements using
// the same texture file share its image data (hence its GPU texture). Top and
// bottom faces can have their own textures.

#include <mrpt/img/CImage.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CBox.h>
#include <mrpt/viz/CMesh.h>
#include <mrpt/viz/CPolyhedron.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/CSetOfTexturedTriangles.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>

#include <chrono>
#include <cmath>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "test_utils.h"

int g_failures = 0;

namespace
{
using mrpt::math::TPoint3Df;
using mrpt::math::TVector3Df;
using M44 = mrpt::math::CMatrixDouble44;

std::string makeTexture(const mrpt::img::TColor& c, const std::string& file = {})
{
	mrpt::img::CImage img(16, 16, mrpt::img::CH_RGB);
	img.filledRectangle({0, 0}, {15, 15}, c);
	const auto f = file.empty() ? mrpt::system::getTempFileName() + ".png" : file;
	ASSERT_(img.saveToFile(f));
	return f;
}

// Meters per texture repeat: different along U and V to catch swapped axes.
constexpr float kSizeX = 0.5f;
constexpr float kSizeY = 2.0f;

// Geometries of the textured blocks (each with an untextured twin):
const std::vector<std::pair<std::string, std::string>> kBlocks = {
	{"box", R"(<geometry type="box" lx="1.5" ly="1.0" lz="1.2"/><shape_from_visual/>)"},
	{"cylinder",
	 R"(<geometry type="cylinder" radius="0.4" length="3.0" vertex_count="16"/><shape_from_visual/>)"},
	{"sphere", R"(<geometry type="sphere" radius="0.5" vertex_count="12"/><shape_from_visual/>)"},
	{"ramp", R"(<geometry type="ramp" lx="2.0" ly="1.0" lz="0.5"/><shape_from_visual/>)"},
	{"bump",
	 R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.5" lz="0.2" vertex_count="10"/><shape_from_visual/>)"},
	{"prism",
	 "<zmin>0.2</zmin><zmax>1.7</zmax><shape><pt>0 0</pt><pt>0 1</pt><pt>1 1.5</pt><pt>2 "
	 "1</pt><pt>2 0</pt></shape>"},
	{"default_shape", ""},
};

std::string blocksWorldXml(const std::string& tex)
{
	const std::string texTags = "<texture>" + tex +
								"</texture><texture_size_x>0.5</texture_size_x>"
								"<texture_size_y>2.0</texture_size_y>";
	std::string xml = R"(<mvsim_world version="1.0">
  <block:class name="tex_box">)" +
					  texTags + kBlocks.at(0).second + R"(<mass>10</mass></block:class>
  <block name="box_class" class="tex_box"><init_pose>0 -5 0</init_pose></block>
  <block name="box_override" class="tex_box"><init_pose>5 -5 0</init_pose>
    <texture_size_x>0.25</texture_size_x><color>#ff0000</color><mass>20</mass></block>
)";
	int x = 0;
	for (const auto& [name, geom] : kBlocks)
	{
		// Rotated, to check the block frame too:
		const std::string pose = mrpt::format("<init_pose>%d 0 30</init_pose>", 5 * x++);
		xml += "<block name=\"" + name + "\">" + pose + texTags + geom + "</block>\n";
		xml += "<block name=\"plain_" + name + "\">" + pose + geom + "</block>\n";
	}
	return xml + "</mvsim_world>";
}

/** Whether the tangent MRPT derives from the texture coordinates (or its
 * (1,0,0) fallback) is parallel to the triangle normal. */
bool degenerateTangent(const mrpt::viz::TTriangle& t)
{
	const auto& p0 = t.vertices[0].xyzrgba.pt;
	const auto e1 = t.vertices[1].xyzrgba.pt - p0;
	const auto e2 = t.vertices[2].xyzrgba.pt - p0;
	const float du1 = t.u(1) - t.u(0);
	const float dv1 = t.v(1) - t.v(0);
	const float du2 = t.u(2) - t.u(0);
	const float dv2 = t.v(2) - t.v(0);
	const float det = du1 * dv2 - du2 * dv1;
	TVector3Df tangent(1.0f, 0.0f, 0.0f);
	if (std::abs(det) > 1e-12f)
	{
		tangent = (e1 * dv2 - e2 * dv1) * (1.0f / det);
	}
	const auto n = e1.cross(e2);
	return n.cross(tangent).norm() < 1e-3 * n.norm() * tangent.norm();
}

/** Gradients of the texture coordinates (u,v) along the triangle plane. */
void uvGradients(const mrpt::viz::TTriangle& t, TVector3Df& gradU, TVector3Df& gradV)
{
	const auto& p0 = t.vertices[0].xyzrgba.pt;
	const auto e1 = t.vertices[1].xyzrgba.pt - p0;
	const auto e2 = t.vertices[2].xyzrgba.pt - p0;
	// grad = a e1 + b e2, with grad . e1 = d1 and grad . e2 = d2:
	const float g11 = e1.dot(e1);
	const float g12 = e1.dot(e2);
	const float g22 = e2.dot(e2);
	const float det = g11 * g22 - g12 * g12;
	const auto grad = [&](float d1, float d2)
	{
		const float a = (g22 * d1 - g12 * d2) / det;
		const float b = (g11 * d2 - g12 * d1) / det;
		return e1 * a + e2 * b;
	};
	gradU = grad(t.u(1) - t.u(0), t.u(2) - t.u(0));
	gradV = grad(t.v(1) - t.v(0), t.v(2) - t.v(0));
}

mvsim::Block& blockByName(mvsim::World& world, const std::string& name)
{
	const auto& blocks = world.getListOfBlocks();
	const auto it = blocks.find(name);
	ASSERT_(it != blocks.end());
	return *it->second;
}

/** The visual objects of a block (only the first call adds them to a scene) */
std::shared_ptr<mrpt::viz::Scene> blockScene(mvsim::World& world, const std::string& name)
{
	mrpt::viz::Scene viz;
	auto physical = std::make_shared<mrpt::viz::Scene>();
	blockByName(world, name).guiUpdate(viz, *physical);
	return physical;
}

mrpt::viz::CSetOfTexturedTriangles::Ptr texturedObjectOf(
	mvsim::World& world, const std::string& name)
{
	return blockScene(world, name)->getByClass<mrpt::viz::CSetOfTexturedTriangles>();
}

/** Appends the textured triangles of `o` and its children, transformed by
 * `parent` and their own poses and scales. */
void collectTriangles(
	const mrpt::viz::CVisualObject::Ptr& o, const M44& parent,
	std::vector<mrpt::viz::TTriangle>& out)
{
	if (!o)
	{
		return;
	}
	M44 scale = M44::Identity();
	scale(0, 0) = o->getScaleX();
	scale(1, 1) = o->getScaleY();
	scale(2, 2) = o->getScaleZ();
	const M44 m = parent * o->getCPose().getHomogeneousMatrixVal<M44>() * scale;
	if (const auto set = std::dynamic_pointer_cast<mrpt::viz::CSetOfObjects>(o); set)
	{
		for (const auto& child : *set)
		{
			collectTriangles(child, m, out);
		}
		return;
	}
	const auto tt = std::dynamic_pointer_cast<mrpt::viz::CSetOfTexturedTriangles>(o);
	if (!tt)
	{
		return;
	}
	for (size_t i = 0; i < tt->getTrianglesCount(); i++)
	{
		auto t = tt->getTriangle(i);
		for (auto& v : t.vertices)
		{
			const auto p = v.xyzrgba.pt;
			for (int r = 0; r < 3; r++)
			{
				v.xyzrgba.pt[r] =
					static_cast<float>(m(r, 0) * p.x + m(r, 1) * p.y + m(r, 2) * p.z + m(r, 3));
			}
		}
		out.push_back(t);
	}
}

/** The textured triangles of a block, in the block frame. */
std::vector<mrpt::viz::TTriangle> blockFrameTriangles(mvsim::World& world, const std::string& name)
{
	const auto scene = blockScene(world, name);
	const auto worldToBlock =
		blockByName(world, name).getCPose3D().getInverseHomogeneousMatrixVal<M44>();
	std::vector<mrpt::viz::TTriangle> tris;
	for (const auto& o : *scene->getViewport())
	{
		collectTriangles(o, worldToBlock, tris);
	}
	return tris;
}

/** Checks all the triangles of a textured block. For spheres, the texture
 * scale is only exact along the equator and the meridians: it checks the
 * total range of (u,v) instead. */
void checkBlock(
	mvsim::World& world, const std::string& name, float sizeX, float sizeY,
	const mrpt::img::TColor& color, bool isSphere = false, float sphereRadius = 0)
{
	const auto tris = blockFrameTriangles(world, name);
	EXPECT_GT(tris.size(), 0U);
	if (tris.empty())
	{
		return;
	}
	TPoint3Df center(0, 0, 0);
	for (const auto& t : tris)
	{
		for (const auto& v : t.vertices)
		{
			center = center + v.xyzrgba.pt * (1.0f / (3 * tris.size()));
		}
	}

	int badTangent = 0;
	int badScale = 0;
	int badColor = 0;
	int badOrientation = 0;
	float uMin = 1e9f;
	float uMax = -1e9f;
	float vMin = 1e9f;
	float vMax = -1e9f;
	const TVector3Df x(1, 0, 0);
	const TVector3Df y(0, 1, 0);
	const TVector3Df z(0, 0, 1);
	for (const auto& t : tris)
	{
		if (degenerateTangent(t))
		{
			badTangent++;
		}
		for (int k = 0; k < 3; k++)
		{
			uMin = std::min(uMin, t.u(k));
			uMax = std::max(uMax, t.u(k));
			vMin = std::min(vMin, t.v(k));
			vMax = std::max(vMax, t.v(k));
			const auto& c = t.vertices[k].xyzrgba;
			if (c.r != color.R || c.g != color.G || c.b != color.B)
			{
				badColor++;
			}
		}
		TVector3Df gu;
		TVector3Df gv;
		uvGradients(t, gu, gv);
		if (!isSphere)
		{
			const float tol = 1e-3f;
			if (std::abs(gu.norm() * sizeX - 1) > tol || std::abs(gv.norm() * sizeY - 1) > tol ||
				std::abs(gu.dot(gv)) > tol * gu.norm() * gv.norm())
			{
				badScale++;
			}
		}

		// Orientation, in the block frame: wound outwards, the image not
		// mirrored seen from outside (except on bottom faces), and its top
		// (v decreases upwards) up on vertical faces, towards +Y on top
		// faces, uphill on slopes, and along +X on the curved side of bumps:
		const auto& p0 = t.vertices[0].xyzrgba.pt;
		const auto n =
			(t.vertices[1].xyzrgba.pt - p0).cross(t.vertices[2].xyzrgba.pt - p0).unitarize();
		const auto right = gu.unitarize();
		const auto up = (gv * -1.0f).unitarize();
		const auto mid =
			(t.vertices[0].xyzrgba.pt + t.vertices[1].xyzrgba.pt + t.vertices[2].xyzrgba.pt) *
			(1.0f / 3);
		bool ok = n.dot(mid - center) > 0;
		if (n.z > -0.999f)
		{
			ok = ok && right.cross(up).dot(n) > 0;
		}
		if (name == "bump" && std::abs(n.x) < 0.999f)
		{
			ok = ok && up.dot(x) > 0.999f;
		}
		else if (std::abs(n.z) < 1e-3f)
		{
			ok = ok && up.dot(z) > 0.999f;
		}
		else if (n.z > 0.999f)
		{
			ok = ok && up.dot(y) > 0.999f;
		}
		else if (n.z > -0.999f)
		{
			ok = ok && up.z > 0;
		}
		if (!ok)
		{
			badOrientation++;
		}
	}
	if (isSphere)
	{
		const float pi = static_cast<float>(M_PI);
		EXPECT_NEAR((uMax - uMin) * sizeX, 2 * pi * sphereRadius, 1e-3);
		EXPECT_NEAR((vMax - vMin) * sizeY, pi * sphereRadius, 1e-3);
	}
	std::cout << name << ": " << tris.size() << " triangles, " << badTangent
			  << " with a degenerate tangent, " << badScale << " with a wrong texture scale, "
			  << badOrientation << " with a wrong orientation, " << badColor
			  << " vertices with a wrong color\n";
	EXPECT_TRUE(badTangent == 0);
	EXPECT_TRUE(badScale == 0);
	EXPECT_TRUE(badOrientation == 0);
	EXPECT_TRUE(badColor == 0);
}

void test_textured_blocks()
{
	const auto tex = makeTexture({0x80, 0x40, 0x20});
	mvsim::World world;
	world.load_from_XML(blocksWorldXml(tex));

	// Default color: white (the texture as is):
	const mrpt::img::TColor white(0xff, 0xff, 0xff);
	for (const auto& [name, geom] : kBlocks)
	{
		const bool isSphere = name == "sphere";
		checkBlock(world, name, kSizeX, kSizeY, white, isSphere, 0.5f);

		// Same physics as the untextured twin (from <shape_from_visual/>, if
		// given):
		const auto& a = blockByName(world, name);
		const std::string plainName = "plain_" + name;
		const auto& b = blockByName(world, plainName);
		EXPECT_TRUE(a.blockShape() == b.blockShape());
		EXPECT_NEAR(a.block_z_min(), b.block_z_min(), 0);
		EXPECT_NEAR(a.block_z_max(), b.block_z_max(), 0);
		EXPECT_TRUE(a.collisionShape()->getContour() == b.collisionShape()->getContour());
	}
	// Footprints from the visual models, not the default square:
	{
		mrpt::math::TPoint2D bbMin;
		mrpt::math::TPoint2D bbMax;
		blockByName(world, "box").blockShape().getBoundingBox(bbMin, bbMax);
		EXPECT_NEAR(bbMin.x, 0.0, 1e-3);
		EXPECT_NEAR(bbMax.x, 1.5, 1e-3);
		EXPECT_NEAR(blockByName(world, "box").block_z_max(), 1.2, 1e-3);
	}

	// Class parameters, inherited and overridden by the instance:
	checkBlock(world, "box_class", kSizeX, kSizeY, white);
	checkBlock(world, "box_override", 0.25f, kSizeY, {0xff, 0x00, 0x00});
	EXPECT_NEAR(blockByName(world, "box_class").getMass(), 10.0, 1e-9);
	EXPECT_NEAR(blockByName(world, "box_override").getMass(), 20.0, 1e-9);

	// Untextured blocks keep their models:
	{
		const auto sc = blockScene(world, "plain_box");
		EXPECT_TRUE(sc->getByClass<mrpt::viz::CSetOfTexturedTriangles>() == nullptr);
		EXPECT_TRUE(sc->getByClass<mrpt::viz::CBox>() != nullptr);
	}
	{
		const auto sc = blockScene(world, "plain_prism");
		EXPECT_TRUE(sc->getByClass<mrpt::viz::CSetOfTexturedTriangles>() == nullptr);
		EXPECT_TRUE(sc->getByClass<mrpt::viz::CPolyhedron>() != nullptr);
	}
}

const uint8_t* imageDataOf(const mrpt::viz::VisualObjectParams_TexturedTriangles& o)
{
	return o.getTextureImage().ptrLine<uint8_t>(0);
}

void test_shared_texture_data()
{
	const auto tex = makeTexture({0x10, 0x80, 0x10});
	const auto otherTex = makeTexture({0x10, 0x10, 0x80});
	const std::string xml = R"(<mvsim_world version="1.0">
  <element class="horizontal_plane"><x_min>-5</x_min><x_max>5</x_max><y_min>-5</y_min><y_max>5</y_max>
    <z>0</z><texture>)" + tex +
							R"(</texture></element>
  <element class="vertical_plane"><x0>0</x0><y0>0</y0><x1>5</x1><y1>0</y1><height>2</height>
    <texture>)" + tex + R"(</texture></element>
  <element class="vertical_plane"><x0>0</x0><y0>0</y0><x1>0</x1><y1>5</y1><height>2</height>
    <texture>)" + tex + R"(</texture></element>
  <element class="elevation_map"><elevation_data_matrix>[0 0; 0 0]</elevation_data_matrix>
    <resolution>1</resolution><corner_min_x>20</corner_min_x><corner_min_y>0</corner_min_y>
    <texture_image>)" + tex +
							R"(</texture_image></element>
  <block name="b1"><init_pose>1 1 0</init_pose><texture>)" +
							tex + R"(</texture></block>
  <block name="b2"><init_pose>3 1 0</init_pose><texture>)" +
							tex + R"(</texture><geometry type="box" lx="1" ly="1" lz="1"/></block>
  <block name="b3"><init_pose>3 3 0</init_pose><texture>)" +
							otherTex + R"(</texture></block>
</mvsim_world>)";

	mvsim::World world;
	world.load_from_XML(xml);

	const uint8_t* data = world.getTextureImage(tex).ptrLine<uint8_t>(0);
	EXPECT_TRUE(data == world.getTextureImage(tex).ptrLine<uint8_t>(0));
	EXPECT_TRUE(data != world.getTextureImage(otherTex).ptrLine<uint8_t>(0));

	int elements = 0;
	for (const auto& e : world.getListOfWorldElements())
	{
		mrpt::viz::Scene viz;
		mrpt::viz::Scene physical;
		e->guiUpdate(viz, physical);
		if (auto o = physical.getByClass<mrpt::viz::CSetOfTexturedTriangles>(); o)
		{
			EXPECT_TRUE(imageDataOf(*o) == data);
			elements++;
		}
		if (auto o = physical.getByClass<mrpt::viz::CMesh>(); o)
		{
			EXPECT_TRUE(imageDataOf(*o) == data);
			elements++;
		}
	}
	EXPECT_TRUE(elements == 4);

	EXPECT_TRUE(imageDataOf(*texturedObjectOf(world, "b1")) == data);
	EXPECT_TRUE(imageDataOf(*texturedObjectOf(world, "b2")) == data);
	EXPECT_TRUE(imageDataOf(*texturedObjectOf(world, "b3")) != data);
	std::cout << "Shared texture data: " << elements << " world elements and 2 blocks\n";
}

void test_texture_file_changes()
{
	namespace fs = std::filesystem;
	const fs::path dir = fs::path(mrpt::system::getTempFileName() + "_dir");
	fs::create_directories(dir);
	const std::string file = (dir / "tex.png").string();
	makeTexture({0xff, 0x00, 0x00}, file);

	mvsim::World world;
	const auto red = world.getTextureImage(file);
	EXPECT_TRUE(red.at<uint8_t>(0, 0, 0) == 0xff);

	// The same file through another path:
	const auto same = world.getTextureImage((dir / "." / "tex.png").string());
	EXPECT_TRUE(same.ptrLine<uint8_t>(0) == red.ptrLine<uint8_t>(0));

	// Through a symbolic link, ".." is resolved as the OS does:
	// dir/a/link -> dir/b/sub, so dir/a/link/../tex.png is dir/b/tex.png
	fs::create_directories(dir / "a");
	fs::create_directories(dir / "b" / "sub");
	const std::string otherFile = (dir / "b" / "tex.png").string();
	makeTexture({0x00, 0x00, 0xff}, otherFile);
	fs::create_directory_symlink(dir / "b" / "sub", dir / "a" / "link");
	const auto viaLink = world.getTextureImage((dir / "a" / "link" / ".." / "tex.png").string());
	EXPECT_TRUE(viaLink.at<uint8_t>(0, 0, 2) == 0xff);
	EXPECT_TRUE(
		viaLink.ptrLine<uint8_t>(0) == world.getTextureImage(otherFile).ptrLine<uint8_t>(0));

	// Rewritten (with a later time, as file systems may store coarse times):
	const auto t0 = fs::last_write_time(file);
	makeTexture({0x00, 0xff, 0x00}, file);
	fs::last_write_time(file, t0 + std::chrono::seconds(1));
	const auto green = world.getTextureImage(file);
	EXPECT_TRUE(green.at<uint8_t>(0, 0, 0) == 0x00);
	EXPECT_TRUE(green.at<uint8_t>(0, 0, 1) == 0xff);
	// Images already returned are not modified:
	EXPECT_TRUE(red.at<uint8_t>(0, 0, 0) == 0xff);

	fs::remove_all(dir);
}

void test_texture_not_read_unless_rendered()
{
	// A minimal 3D model:
	const std::string model = mrpt::system::getTempFileName() + ".obj";
	{
		std::ofstream f(model);
		f << "v 0 0 0\nv 1 0 0\nv 0 1 0\nv 0 0 1\nf 1 3 2\nf 1 2 4\nf 1 4 3\nf 2 3 4\n";
	}
	// An existing file that is not an image:
	const std::string notAnImage = mrpt::system::getTempFileName() + ".png";
	{
		std::ofstream f(notAnImage);
		f << "not an image\n";
	}
	const std::string missing = "/nonexistent/texture.png";
	const std::string xml = R"(<mvsim_world version="1.0">
  <block name="box"><init_pose>0 0 0</init_pose><texture>)" +
							notAnImage +
							R"(</texture><geometry type="box" lx="1" ly="1" lz="1"/></block>
  <block name="prism"><init_pose>-3 0 0</init_pose><texture>)" +
							notAnImage + R"(</texture></block>
  <block name="model"><init_pose>3 0 0</init_pose><texture>)" +
							missing + R"(</texture>
    <visual><model_uri>)" + model +
							R"(</model_uri></visual><shape_from_visual/></block>
</mvsim_world>)";

	mvsim::World world;
	int warnings = 0;
	int errors = 0;
	world.logRegisterCallback(
		[&](std::string_view msg, const mrpt::system::VerbosityLevel level, std::string_view,
			const mrpt::Clock::time_point)
		{
			if (level == mrpt::system::LVL_WARN &&
				msg.find("<texture> is ignored") != std::string_view::npos)
			{
				warnings++;
			}
			if (level == mrpt::system::LVL_ERROR &&
				msg.find("drawn without its texture") != std::string_view::npos)
			{
				errors++;
			}
		});

	// Loading does not decode the texture files, nor needs the ignored one:
	bool loaded = false;
	try
	{
		world.load_from_XML(xml);
		loaded = true;
	}
	catch (const std::exception& e)
	{
		std::cerr << e.what() << "\n";
	}
	EXPECT_TRUE(loaded);
	EXPECT_TRUE(warnings == 1);

	if (loaded)
	{
		// Rendering does not throw: blocks with a texture that cannot be
		// decoded keep their untextured models, with an error log:
		bool rendered = false;
		try
		{
			blockScene(world, "model");
			const auto box = blockScene(world, "box");
			EXPECT_TRUE(box->getByClass<mrpt::viz::CSetOfTexturedTriangles>() == nullptr);
			EXPECT_TRUE(box->getByClass<mrpt::viz::CBox>() != nullptr);
			const auto prism = blockScene(world, "prism");
			EXPECT_TRUE(prism->getByClass<mrpt::viz::CSetOfTexturedTriangles>() == nullptr);
			EXPECT_TRUE(prism->getByClass<mrpt::viz::CPolyhedron>() != nullptr);
			rendered = true;
		}
		catch (const std::exception& e)
		{
			std::cerr << e.what() << "\n";
		}
		EXPECT_TRUE(rendered);
		EXPECT_TRUE(errors == 2);

		// A missing texture file is an error when the block is created, so
		// inserting it at runtime fails cleanly:
		std::string error;
		try
		{
			world.insertEntitiesFromXML(
				"<block name=\"late_box\"><init_pose>0 5 0</init_pose><texture>" + missing +
				"</texture><geometry type=\"box\" lx=\"1\" ly=\"1\" lz=\"1\"/></block>");
		}
		catch (const std::exception& e)
		{
			error = e.what();
		}
		EXPECT_TRUE(error.find("late_box") != std::string::npos);
		EXPECT_TRUE(world.getListOfBlocks().count("late_box") == 0);
	}
	std::cout << "Texture files: decoded only when rendered (" << errors
			  << " errors for an invalid image), required at load time; " << warnings
			  << " warning for a texture on a 3D model\n";
}

/** The textured triangle objects of a block, in scene order. */
std::vector<mrpt::viz::CSetOfTexturedTriangles::Ptr> texturedObjectsOf(
	const mrpt::viz::CVisualObject::Ptr& o)
{
	std::vector<mrpt::viz::CSetOfTexturedTriangles::Ptr> out;
	if (const auto set = std::dynamic_pointer_cast<mrpt::viz::CSetOfObjects>(o); set)
	{
		for (const auto& child : *set)
		{
			const auto v = texturedObjectsOf(child);
			out.insert(out.end(), v.begin(), v.end());
		}
	}
	else if (const auto tt = std::dynamic_pointer_cast<mrpt::viz::CSetOfTexturedTriangles>(o); tt)
	{
		out.push_back(tt);
	}
	return out;
}

std::vector<mrpt::viz::CSetOfTexturedTriangles::Ptr> texturedObjectsOf(
	mvsim::World& world, const std::string& name)
{
	std::vector<mrpt::viz::CSetOfTexturedTriangles::Ptr> out;
	const auto scene = blockScene(world, name);
	const auto viewport = scene->getViewport();
	for (const auto& o : *viewport)
	{
		const auto v = texturedObjectsOf(o);
		out.insert(out.end(), v.begin(), v.end());
	}
	return out;
}

/** Checks that the triangles of `o` are a cap at height `z` (in the object
 * frame), facing up (top) or down, with (u,v) = (x/sizeX, -y/sizeY). With
 * `alsoSides`, `o` may have other triangles too (not at that height and
 * horizontal), which are skipped. */
void checkCap(
	const mrpt::viz::CSetOfTexturedTriangles& o, float z, bool top, float sizeX, float sizeY,
	bool alsoSides = false)
{
	int checked = 0;
	int bad = 0;
	for (size_t i = 0; i < o.getTrianglesCount(); i++)
	{
		const auto t = o.getTriangle(i);
		const auto& p0 = t.vertices[0].xyzrgba.pt;
		const TVector3Df n = (t.vertices[1].xyzrgba.pt - p0).cross(t.vertices[2].xyzrgba.pt - p0);
		bool atZ = std::abs(n.z) > 0.99f * n.norm();
		for (const auto& v : t.vertices)
		{
			atZ = atZ && std::abs(v.xyzrgba.pt.z - z) < 1e-5f;
		}
		if (alsoSides && !atZ)
		{
			continue;
		}
		checked++;
		if (!atZ || (top ? n.z : -n.z) <= 0)
		{
			bad++;
		}
		for (const auto& v : t.vertices)
		{
			const auto& p = v.xyzrgba.pt;
			if (std::abs(v.uv.x - p.x / sizeX) > 1e-4f || std::abs(v.uv.y + p.y / sizeY) > 1e-4f)
			{
				bad++;
			}
		}
	}
	EXPECT_GT(checked, 0);
	EXPECT_TRUE(bad == 0);
}

/** Whether `o` has a triangle facing up or down. */
bool hasHorizontalTriangles(const mrpt::viz::CSetOfTexturedTriangles& o)
{
	for (size_t i = 0; i < o.getTrianglesCount(); i++)
	{
		const auto t = o.getTriangle(i);
		const auto& p0 = t.vertices[0].xyzrgba.pt;
		const TVector3Df n = (t.vertices[1].xyzrgba.pt - p0).cross(t.vertices[2].xyzrgba.pt - p0);
		if (std::abs(n.z) > 0.99f * n.norm())
		{
			return true;
		}
	}
	return false;
}

std::string notAnImageFile()
{
	const std::string f = mrpt::system::getTempFileName() + ".png";
	std::ofstream(f) << "not an image\n";
	return f;
}

/** <texture_top> and <texture_bottom>: own images and sizes on the caps of
 * boxes, cylinders and prisms; inherited from block classes; ignored, with a
 * warning, in other geometries; load errors if invalid. */
void test_cap_textures()
{
	const auto sides = makeTexture({0x80, 0x80, 0x80});
	const auto top = makeTexture({0x80, 0x20, 0x20});
	const auto bottom = makeTexture({0x20, 0x20, 0x80});
	const auto notAnImage = notAnImageFile();
	const std::string sideTags = "<texture>" + sides +
								 "</texture><texture_size_x>0.5</texture_size_x>"
								 "<texture_size_y>2.0</texture_size_y>";
	const std::string topTags = "<texture_top>" + top +
								"</texture_top><texture_top_size_x>3</texture_top_size_x>"
								"<texture_top_size_y>4</texture_top_size_y>";
	const std::string bottomTags = "<texture_bottom>" + bottom + "</texture_bottom>";
	const std::string xml =
		R"(<mvsim_world version="1.0">
  <block:class name="slab">)" +
		sideTags + topTags + bottomTags +
		R"(<geometry type="box" lx="6" ly="5" lz="0.3"/></block:class>
  <block name="box" class="slab"><init_pose>0 0 0</init_pose></block>
  <block name="box_override" class="slab"><init_pose>0 10 0</init_pose>
    <texture_bottom></texture_bottom><texture_top_size_x>0</texture_top_size_x></block>
  <block name="cylinder"><init_pose>10 0 0</init_pose>)" +
		sideTags + topTags +
		R"(<geometry type="cylinder" radius="0.5" length="2" vertex_count="12"/></block>
  <block name="prism"><init_pose>20 0 0</init_pose><zmin>0.2</zmin><zmax>1.7</zmax>)" +
		sideTags + bottomTags +
		R"(<shape><pt>0 0</pt><pt>2 0</pt><pt>1 2</pt></shape></block>
  <block name="no_caps"><init_pose>40 0 0</init_pose>)" +
		sideTags + R"(<geometry type="box" lx="1" ly="1" lz="1"/></block>
  <block name="sphere"><init_pose>30 0 0</init_pose>)" +
		sideTags + "<texture_top>" + notAnImage + "</texture_top>" +
		R"(<geometry type="sphere" radius="0.5" vertex_count="12"/></block>
  <block name="ramp"><init_pose>30 5 0</init_pose>)" +
		sideTags + bottomTags + R"(<geometry type="ramp" lx="2" ly="1" lz="0.5"/></block>
  <block name="bump"><init_pose>30 10 0</init_pose>)" +
		sideTags + topTags +
		R"(<geometry type="semi_cylinder_bump" lx="1" ly="0.5" lz="0.2" vertex_count="10"/></block>
  <block name="bad_bottom"><init_pose>50 0 0</init_pose>)" +
		sideTags + "<texture_bottom>" + notAnImage +
		R"(</texture_bottom><texture_bottom_size_x>3</texture_bottom_size_x>
    <geometry type="box" lx="1" ly="1" lz="1"/></block>
</mvsim_world>)";

	mvsim::World world;
	int warnings = 0;
	int errors = 0;
	world.logRegisterCallback(
		[&](std::string_view msg, const mrpt::system::VerbosityLevel level, std::string_view,
			const mrpt::Clock::time_point)
		{
			if (level == mrpt::system::LVL_WARN &&
				msg.find("<texture_bottom> are ignored") != std::string_view::npos)
			{
				warnings++;
			}
			if (level == mrpt::system::LVL_ERROR &&
				msg.find("drawn without its texture") != std::string_view::npos)
			{
				errors++;
			}
		});
	world.load_from_XML(xml);
	EXPECT_TRUE(warnings == 3);

	const uint8_t* sidesData = world.getTextureImage(sides).ptrLine<uint8_t>(0);
	const uint8_t* topData = world.getTextureImage(top).ptrLine<uint8_t>(0);
	const uint8_t* bottomData = world.getTextureImage(bottom).ptrLine<uint8_t>(0);

	// Box (from its class): sides, top and bottom objects; the bottom with
	// the sizes of <texture>:
	{
		const auto objs = texturedObjectsOf(world, "box");
		EXPECT_TRUE(objs.size() == 3);
		if (objs.size() == 3)
		{
			EXPECT_TRUE(imageDataOf(*objs[0]) == sidesData);
			EXPECT_TRUE(imageDataOf(*objs[1]) == topData);
			EXPECT_TRUE(imageDataOf(*objs[2]) == bottomData);
			EXPECT_TRUE(!hasHorizontalTriangles(*objs[0]));
			checkCap(*objs[1], 0.3f, true, 3.0f, 4.0f);
			checkCap(*objs[2], 0.0f, false, kSizeX, kSizeY);
		}
	}
	// The instance clears the class bottom, and a size of 0 is the main one:
	{
		const auto objs = texturedObjectsOf(world, "box_override");
		EXPECT_TRUE(objs.size() == 2);
		if (objs.size() == 2)
		{
			EXPECT_TRUE(imageDataOf(*objs[1]) == topData);
			checkCap(*objs[1], 0.3f, true, kSizeX, 4.0f);
			checkCap(*objs[0], 0.0f, false, kSizeX, kSizeY, true);
		}
	}
	// Cylinder: top only, the bottom with the side texture:
	{
		const auto objs = texturedObjectsOf(world, "cylinder");
		EXPECT_TRUE(objs.size() == 2);
		if (objs.size() == 2)
		{
			EXPECT_TRUE(imageDataOf(*objs[0]) == sidesData);
			EXPECT_TRUE(imageDataOf(*objs[1]) == topData);
			EXPECT_TRUE(objs[1]->getTrianglesCount() == 10);
			checkCap(*objs[1], 2.0f, true, 3.0f, 4.0f);
			checkCap(*objs[0], 0.0f, false, kSizeX, kSizeY, true);
		}
	}
	// Prism: bottom only, at zmin:
	{
		const auto objs = texturedObjectsOf(world, "prism");
		EXPECT_TRUE(objs.size() == 2);
		if (objs.size() == 2)
		{
			EXPECT_TRUE(imageDataOf(*objs[0]) == sidesData);
			EXPECT_TRUE(imageDataOf(*objs[1]) == bottomData);
			checkCap(*objs[1], 0.2f, false, kSizeX, kSizeY);
			checkCap(*objs[0], 1.7f, true, kSizeX, kSizeY, true);
		}
	}
	// Without caps, one object as before; ignored caps (warned above) are not
	// even decoded:
	EXPECT_TRUE(texturedObjectsOf(world, "no_caps").size() == 1);
	for (const auto* name : {"sphere", "ramp", "bump"})
	{
		EXPECT_TRUE(texturedObjectsOf(world, name).size() == 1);
	}
	EXPECT_TRUE(errors == 0);

	// A cap image that cannot be decoded: its faces use <texture>, with its
	// mapping, and an error log:
	{
		const auto objs = texturedObjectsOf(world, "bad_bottom");
		EXPECT_TRUE(objs.size() == 1);
		EXPECT_TRUE(errors == 1);
		if (objs.size() == 1)
		{
			EXPECT_TRUE(objs[0]->getTrianglesCount() == 12);
			checkCap(*objs[0], 0.0f, false, kSizeX, kSizeY, true);
		}
	}

	// Load errors, naming the block:
	const auto loadError = [](const std::string& blockTags)
	{
		mvsim::World w;
		try
		{
			w.load_from_XML(
				"<mvsim_world version=\"1.0\"><block name=\"bad_block\"><init_pose>0 0 "
				"0</init_pose>" +
				blockTags + "</block></mvsim_world>");
		}
		catch (const std::exception& e)
		{
			return std::string(e.what());
		}
		return std::string();
	};
	for (const auto& [tags, error] : std::vector<std::pair<std::string, std::string>>{
			 {topTags, "require a <texture>"},
			 {sideTags + bottomTags + "<texture_bottom_size_x>-1</texture_bottom_size_x>",
			  "must not be negative"},
			 {sideTags + "<texture_top>/nonexistent/top.png</texture_top>", "not found"}})
	{
		const auto msg = loadError(tags);
		EXPECT_TRUE(msg.find(error) != std::string::npos);
		EXPECT_TRUE(msg.find("bad_block") != std::string::npos);
	}
	std::cout << "Cap textures: own images and sizes on boxes, cylinders and prisms\n";
}

/** <normal_map>, <normal_map_top> and <normal_map_bottom>: assigned to the
 * object of their texture; load errors if invalid. */
void test_normal_maps()
{
	const auto sides = makeTexture({0x80, 0x80, 0x80});
	const auto top = makeTexture({0x80, 0x20, 0x20});
	const auto sidesNormals = makeTexture({0x80, 0x90, 0xf0});
	const auto topNormals = makeTexture({0x90, 0x80, 0xf0});
	const std::string box = "<geometry type=\"box\" lx=\"1\" ly=\"1\" lz=\"1\"/>";
	const std::string xml =
		"<mvsim_world version=\"1.0\"><block name=\"box\"><init_pose>0 0 0</init_pose><texture>" +
		sides + "</texture><normal_map>" + sidesNormals + "</normal_map><texture_top>" + top +
		"</texture_top><normal_map_top>" + topNormals + "</normal_map_top>" + box +
		"</block><block name=\"plain\"><init_pose>5 0 0</init_pose><texture>" + sides +
		"</texture>" + box + "</block></mvsim_world>";
	mvsim::World world;
	world.load_from_XML(xml);
	{
		const auto objs = texturedObjectsOf(world, "box");
		EXPECT_TRUE(objs.size() == 2);
		if (objs.size() == 2)
		{
			EXPECT_TRUE(objs[0]->normalMapHasBeenAssigned());
			EXPECT_TRUE(objs[1]->normalMapHasBeenAssigned());
			EXPECT_TRUE(
				objs[0]->getNormalMapImage().ptrLine<uint8_t>(0) ==
				world.getTextureImage(sidesNormals).ptrLine<uint8_t>(0));
			EXPECT_TRUE(
				objs[1]->getNormalMapImage().ptrLine<uint8_t>(0) ==
				world.getTextureImage(topNormals).ptrLine<uint8_t>(0));
		}
	}
	{
		const auto objs = texturedObjectsOf(world, "plain");
		EXPECT_TRUE(objs.size() == 1);
		if (objs.size() == 1)
		{
			EXPECT_TRUE(!objs[0]->normalMapHasBeenAssigned());
		}
	}

	const auto loadError = [&box](const std::string& blockTags)
	{
		mvsim::World w;
		try
		{
			w.load_from_XML(
				"<mvsim_world version=\"1.0\"><block name=\"bad_block\"><init_pose>0 0 "
				"0</init_pose>" +
				blockTags + box + "</block></mvsim_world>");
		}
		catch (const std::exception& e)
		{
			return std::string(e.what());
		}
		return std::string();
	};
	for (const auto& [tags, error] : std::vector<std::pair<std::string, std::string>>{
			 {"<texture>" + sides + "</texture><normal_map_top>" + topNormals + "</normal_map_top>",
			  "requires the texture"},
			 {"<texture>" + sides + "</texture><normal_map>/nonexistent/n.png</normal_map>",
			  "not found"}})
	{
		const auto msg = loadError(tags);
		EXPECT_TRUE(msg.find(error) != std::string::npos);
		EXPECT_TRUE(msg.find("bad_block") != std::string::npos);
	}
	std::cout << "Normal maps: assigned to the objects of their textures\n";
}
}  // namespace

int main()
{
	try
	{
		test_textured_blocks();
		test_shared_texture_data();
		test_texture_file_changes();
		test_texture_not_read_unless_rendered();
		test_cap_textures();
		test_normal_maps();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		return 1;
	}
	if (g_failures == 0)
	{
		std::cout << "All block texture tests passed.\n";
		return 0;
	}
	std::cerr << g_failures << " test(s) FAILED.\n";
	return 1;
}
