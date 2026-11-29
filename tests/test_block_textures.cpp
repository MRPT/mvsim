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
// then render black), in meters divided by the meters per texture repeat.
// Untextured blocks keep their models, and all the elements using the same
// texture file share its image data (hence its GPU texture).

#include <mrpt/img/CImage.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CBox.h>
#include <mrpt/viz/CMesh.h>
#include <mrpt/viz/CPolyhedron.h>
#include <mrpt/viz/CSetOfTexturedTriangles.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>

#include <cmath>
#include <exception>
#include <iostream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "test_utils.h"

int g_failures = 0;

namespace
{
using mrpt::math::TVector3Df;

std::string makeTexture(const mrpt::img::TColor& c)
{
	mrpt::img::CImage img(16, 16, mrpt::img::CH_RGB);
	img.filledRectangle({0, 0}, {15, 15}, c);
	const auto file = mrpt::system::getTempFileName() + ".png";
	ASSERT_(img.saveToFile(file));
	return file;
}

// Meters per texture repeat: different along U and V to catch swapped axes.
constexpr float kSizeX = 0.5f;
constexpr float kSizeY = 2.0f;

// Geometries of the textured blocks (each with an untextured twin):
const std::vector<std::pair<std::string, std::string>> kBlocks = {
	{"box", R"(<geometry type="box" lx="1.5" ly="1.0" lz="1.2"/>)"},
	{"cylinder", R"(<geometry type="cylinder" radius="0.4" length="3.0" vertex_count="16"/>)"},
	{"sphere", R"(<geometry type="sphere" radius="0.5" vertex_count="12"/>)"},
	{"ramp", R"(<geometry type="ramp" lx="2.0" ly="1.0" lz="0.5"/>)"},
	{"bump",
	 R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.5" lz="0.2" vertex_count="10"/>)"},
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
					  texTags + kBlocks.at(0).second + R"(</block:class>
  <block name="box_override" class="tex_box"><init_pose>0 -5 0</init_pose>
    <texture_size_x>0.25</texture_size_x><color>#ff0000</color></block>
)";
	int x = 0;
	for (const auto& [name, geom] : kBlocks)
	{
		const std::string pose = mrpt::format("<init_pose>%d 0 0</init_pose>", 5 * x++);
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

/** Checks all the triangles of a textured block. For spheres, the texture
 * scale is only exact along the equator and the meridians: it checks the
 * total range of (u,v) instead. */
void checkBlock(
	mvsim::World& world, const std::string& name, float sizeX, float sizeY,
	const mrpt::img::TColor& color, bool isSphere = false, float sphereRadius = 0)
{
	const auto obj = texturedObjectOf(world, name);
	EXPECT_TRUE(obj != nullptr);
	if (!obj)
	{
		return;
	}
	EXPECT_GT(obj->getTrianglesCount(), 0U);
	int badTangent = 0;
	int badScale = 0;
	int badColor = 0;
	float uMin = 1e9f;
	float uMax = -1e9f;
	float vMin = 1e9f;
	float vMax = -1e9f;
	for (size_t i = 0; i < obj->getTrianglesCount(); i++)
	{
		const auto t = obj->getTriangle(i);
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
		if (isSphere)
		{
			continue;
		}
		TVector3Df gu;
		TVector3Df gv;
		uvGradients(t, gu, gv);
		const float tol = 1e-3f;
		if (std::abs(gu.norm() * sizeX - 1) > tol || std::abs(gv.norm() * sizeY - 1) > tol ||
			std::abs(gu.dot(gv)) > tol * gu.norm() * gv.norm())
		{
			badScale++;
		}
	}
	if (isSphere)
	{
		const float pi = static_cast<float>(M_PI);
		EXPECT_NEAR((uMax - uMin) * sizeX, 2 * pi * sphereRadius, 1e-3);
		EXPECT_NEAR((vMax - vMin) * sizeY, pi * sphereRadius, 1e-3);
	}
	std::cout << name << ": " << obj->getTrianglesCount() << " triangles, " << badTangent
			  << " with a degenerate tangent, " << badScale << " with a wrong texture scale, "
			  << badColor << " vertices with a wrong color\n";
	EXPECT_TRUE(badTangent == 0);
	EXPECT_TRUE(badScale == 0);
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

		// Same physics as the untextured twin:
		const auto& a = blockByName(world, name);
		const std::string plainName = "plain_" + name;
		const auto& b = blockByName(world, plainName);
		EXPECT_TRUE(a.blockShape() == b.blockShape());
		EXPECT_TRUE(a.collisionShape()->getContour() == b.collisionShape()->getContour());
		EXPECT_NEAR(a.collisionShape()->zMin(), b.collisionShape()->zMin(), 0);
		EXPECT_NEAR(a.collisionShape()->zMax(), b.collisionShape()->zMax(), 0);
	}
	// Class parameters overridden by the instance:
	checkBlock(world, "box_override", 0.25f, kSizeY, {0xff, 0x00, 0x00});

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
}  // namespace

int main()
{
	try
	{
		test_textured_blocks();
		test_shared_texture_data();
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
