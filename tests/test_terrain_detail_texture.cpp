/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Detail textures of elevation maps (no GPU needed): XML parsing, and the
// scale from the main texture coordinates to the detail ones, composed with
// the coordinates mrpt::viz::CMesh actually generates, must give one detail
// repeat per requested meters along world X and Y, starting at the terrain
// corner, whatever the main texture mapping. Without MRPT detail maps, the
// tags are ignored with one warning per element and the mesh is unchanged.

#include <mrpt/img/CImage.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CMesh.h>
#include <mrpt/viz/CVisualObject.h>	 // MRPT_VIZ_HAS_DETAIL_MAPS
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/ElevationMap.h>

#include <cmath>
#include <exception>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <string_view>
#include <vector>

#include "test_utils.h"

int g_failures = 0;

namespace
{
std::string makeImage(int w, int h, uint8_t gray)
{
	mrpt::img::CImage img(w, h, mrpt::img::CH_RGB);
	img.filledRectangle({0, 0}, {w - 1, h - 1}, mrpt::img::TColor(gray, gray, gray));
	const auto f = mrpt::system::getTempFileName() + ".png";
	ASSERT_(img.saveToFile(f));
	return f;
}

/** A DEM text file (x y z r g b), away from the origin. */
std::string makeDemFile()
{
	const auto f = mrpt::system::getTempFileName() + ".txt";
	std::ofstream o(f);
	for (int i = 0; i <= 12; i++)
	{
		for (int j = 0; j <= 8; j++)
		{
			o << 1000 + i << " " << 2000 + j << " " << 0.1 * i << " 100 120 80\n";
		}
	}
	return f;
}

struct Case
{
	std::string name;
	std::string tags;  // main texture mapping and terrain data
	double sizeX = 1.0;
	double sizeY = 1.0;
	bool defaultSizes = false;
};

std::string worldXml(const std::vector<Case>& cases, const std::string& detailTex)
{
	std::string xml = "<mvsim_world version=\"1.0\">\n";
	for (const auto& c : cases)
	{
		xml += "<element class=\"elevation_map\">" + c.tags + "<detail_texture>" + detailTex +
			   "</detail_texture>";
		if (!c.defaultSizes)
		{
			xml += mrpt::format(
				"<detail_texture_size_x>%f</detail_texture_size_x>"
				"<detail_texture_size_y>%f</detail_texture_size_y>",
				c.sizeX, c.sizeY);
		}
		xml += "</element>\n";
	}
	return xml + "</mvsim_world>";
}

std::vector<std::shared_ptr<mvsim::ElevationMap>> elevationMaps(mvsim::World& world)
{
	std::vector<std::shared_ptr<mvsim::ElevationMap>> out;
	for (const auto& e : world.getListOfWorldElements())
	{
		if (auto em = std::dynamic_pointer_cast<mvsim::ElevationMap>(e); em)
		{
			out.push_back(em);
		}
	}
	return out;
}

mrpt::viz::CMesh::Ptr meshOf(mvsim::ElevationMap& em)
{
	mrpt::viz::Scene viz;
	mrpt::viz::Scene physical;
	em.guiUpdate(viz, physical);
	return physical.getByClass<mrpt::viz::CMesh>();
}

/** Gradient (d/dx, d/dy) of a value given at the 3 vertices of a triangle. */
mrpt::math::TPoint2D gradientXY(const mrpt::viz::TTriangle& t, const double s[3])
{
	const auto& p0 = t.vertices[0].xyzrgba.pt;
	const auto& p1 = t.vertices[1].xyzrgba.pt;
	const auto& p2 = t.vertices[2].xyzrgba.pt;
	const double a11 = p1.x - p0.x;
	const double a12 = p1.y - p0.y;
	const double a21 = p2.x - p0.x;
	const double a22 = p2.y - p0.y;
	const double det = a11 * a22 - a12 * a21;
	const double b1 = s[1] - s[0];
	const double b2 = s[2] - s[0];
	return {(b1 * a22 - b2 * a12) / det, (a11 * b2 - a21 * b1) / det};
}

/** Checks that the detail texture coordinates (main ones times the scale)
 * advance one repeat per detail size along X (v) and Y (u), and are zero at
 * the terrain corner. */
void checkDetailCoordinates(
	const mvsim::ElevationMap& em, const mrpt::viz::CMesh& mesh, const Case& c)
{
	const auto scale = em.detailUVScale();
	mesh.updateBuffers();
	const auto& tris = mesh.shaderTexturedTrianglesBuffer();
	EXPECT_GT(tris.size(), 0U);
	int bad = 0;
	for (const auto& t : tris)
	{
		double du[3];
		double dv[3];
		for (int k = 0; k < 3; k++)
		{
			du[k] = t.u(k) * scale.x;
			dv[k] = t.v(k) * scale.y;
			// Repeats start at the terrain corner:
			const double x = t.vertices[k].xyzrgba.pt.x - em.meshMinX();
			const double y = t.vertices[k].xyzrgba.pt.y - em.meshMinY();
			if (std::abs(dv[k] - x / c.sizeX) > 1e-3 * (1 + x / c.sizeX) ||
				std::abs(du[k] - y / c.sizeY) > 1e-3 * (1 + y / c.sizeY))
			{
				bad++;
			}
		}
		const auto gu = gradientXY(t, du);
		const auto gv = gradientXY(t, dv);
		if (std::abs(gu.x) > 1e-3 || std::abs(gu.y - 1 / c.sizeY) > 1e-3 / c.sizeY ||
			std::abs(gv.y) > 1e-3 || std::abs(gv.x - 1 / c.sizeX) > 1e-3 / c.sizeX)
		{
			bad++;
		}
	}
	std::cout << "  " << c.name << ": uvScale=(" << scale.x << ", " << scale.y << "), "
			  << tris.size() << " triangles, " << bad << " wrong\n";
	EXPECT_TRUE(bad == 0);
}

const std::string kFlat = "<elevation_data_matrix>[0 0 0; 0 0.5 0; 0 0 1]</elevation_data_matrix>";

void test_uv_scale()
{
	const auto mainTex = makeImage(32, 16, 0x80);
	const auto detailTex = makeImage(16, 8, 0x80);
	const std::vector<Case> cases = {
		{"no main texture", kFlat + "<resolution>10</resolution>", 0.5, 0.25},
		{"default sizes", kFlat + "<resolution>3</resolution>", 1.0, 1.0, true},
		{"texture over the terrain",
		 kFlat +
			 "<resolution>4</resolution><corner_min_x>-3</corner_min_x>"
			 "<corner_min_y>7</corner_min_y><texture_image>" +
			 mainTex + "</texture_image>",
		 0.3, 0.7},
		{"texture extension",
		 kFlat + "<resolution>5</resolution><texture_image>" + mainTex +
			 "</texture_image><texture_extension_x>3</texture_extension_x>"
			 "<texture_extension_y>1.5</texture_extension_y>",
		 0.4, 0.2},
		{"rotated texture",
		 kFlat + "<resolution>5</resolution><texture_image>" + mainTex +
			 "</texture_image><texture_image_rotate>90</texture_image_rotate>"
			 "<texture_extension_x>3</texture_extension_x>"
			 "<texture_extension_y>1.5</texture_extension_y>",
		 0.4, 0.2},
		{"DEM file", "<dem_xyzrgb_file>" + makeDemFile() + "</dem_xyzrgb_file>", 0.25, 0.5},
	};

	mvsim::World world;
	int warnings = 0;
	world.logRegisterCallback(
		[&](std::string_view msg, const mrpt::system::VerbosityLevel level, std::string_view,
			const mrpt::Clock::time_point)
		{
			if (level == mrpt::system::LVL_WARN &&
				msg.find("<detail_texture> is ignored") != std::string_view::npos)
			{
				warnings++;
			}
		});
	world.load_from_XML(worldXml(cases, detailTex));

	const auto ems = elevationMaps(world);
	EXPECT_TRUE(ems.size() == cases.size());
	if (ems.size() != cases.size())
	{
		return;
	}
	std::cout << "Detail texture coordinates:\n";
	for (size_t i = 0; i < cases.size(); i++)
	{
		const auto& em = *ems[i];
		const auto& c = cases[i];
		EXPECT_TRUE(em.detailTexture().image == detailTex);
		EXPECT_TRUE(em.detailTexture().normalMap.empty());
		EXPECT_NEAR(em.detailTexture().sizeX, c.sizeX, 1e-9);
		EXPECT_NEAR(em.detailTexture().sizeY, c.sizeY, 1e-9);

		const auto mesh = meshOf(*ems[i]);
		EXPECT_TRUE(mesh != nullptr);
		if (!mesh)
		{
			continue;
		}
		checkDetailCoordinates(em, *mesh, c);

#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
		EXPECT_TRUE(mesh->hasDetailMap());
		EXPECT_NEAR(mesh->detailMapUVScale().x, em.detailUVScale().x, 1e-6);
		EXPECT_NEAR(mesh->detailMapUVScale().y, em.detailUVScale().y, 1e-6);
		// Rotated 90 degrees, to look upright from above:
		EXPECT_TRUE(mesh->getDetailMapImage().getWidth() == 8);
		EXPECT_TRUE(mesh->getDetailMapImage().getHeight() == 16);
		// Without a main texture, the detail modulates the mesh color, encoded
		// as sRGB as textures are:
		EXPECT_TRUE(mesh->textureImageHasBeenAssigned());
		if (i < 2)
		{
			const auto& img = mesh->getTextureImage();
			EXPECT_TRUE(img.getWidth() == 1 && img.getHeight() == 1);
			// The default mesh color, #a0e0a0 (same in RGB and BGR order):
			const auto srgb = [](double c)
			{ return std::round(255 * (1.055 * std::pow(c / 255, 1 / 2.4) - 0.055)); };
			EXPECT_NEAR(img.at<uint8_t>(0, 0, 0), srgb(0xa0), 0.5);
			EXPECT_NEAR(img.at<uint8_t>(0, 0, 1), srgb(0xe0), 0.5);
			EXPECT_NEAR(img.at<uint8_t>(0, 0, 2), srgb(0xa0), 0.5);
		}
#else
		// Unchanged meshes:
		EXPECT_TRUE(mesh->textureImageHasBeenAssigned() == (i >= 2));
#endif
	}

#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
	std::cout << "With MRPT detail maps: " << warnings << " warnings\n";
	EXPECT_TRUE(warnings == 0);
#else
	std::cout << "Without MRPT detail maps: " << warnings << " warnings for " << cases.size()
			  << " elements\n";
	EXPECT_TRUE(warnings == static_cast<int>(cases.size()));
#endif
}

void test_normal_map_and_errors()
{
	const auto detailTex = makeImage(8, 8, 0x80);
	const auto normalMap = makeImage(8, 8, 0x80);
	const std::string base = "<element class=\"elevation_map\">" + kFlat +
							 "<resolution>2</resolution><detail_texture>" + detailTex +
							 "</detail_texture>";

	{
		mvsim::World world;
		world.load_from_XML(
			"<mvsim_world version=\"1.0\">" + base + "<detail_normal_map>" + normalMap +
			"</detail_normal_map><detail_texture_size_x>0.5</detail_texture_size_x>"
			"</element></mvsim_world>");
		const auto ems = elevationMaps(world);
		EXPECT_TRUE(ems.size() == 1);
		if (ems.size() == 1)
		{
			EXPECT_TRUE(ems[0]->detailTexture().normalMap == normalMap);
			EXPECT_NEAR(ems[0]->detailTexture().sizeX, 0.5, 1e-9);
			EXPECT_NEAR(ems[0]->detailTexture().sizeY, 1.0, 1e-9);
		}
	}

	const auto throws = [](const std::string& xml)
	{
		try
		{
			mvsim::World world;
			world.load_from_XML(xml);
		}
		catch (const std::exception&)
		{
			return true;
		}
		return false;
	};
	EXPECT_TRUE(throws(
		"<mvsim_world version=\"1.0\">" + base +
		"<detail_texture_size_y>0</detail_texture_size_y></element></mvsim_world>"));
	EXPECT_TRUE(throws(
		"<mvsim_world version=\"1.0\"><element class=\"elevation_map\">" + kFlat +
		"<detail_normal_map>" + normalMap + "</detail_normal_map></element></mvsim_world>"));

	// Without detail tags, nothing changes:
	{
		mvsim::World world;
		world.load_from_XML(
			"<mvsim_world version=\"1.0\"><element class=\"elevation_map\">" + kFlat +
			"</element></mvsim_world>");
		const auto ems = elevationMaps(world);
		EXPECT_TRUE(ems.size() == 1);
		if (ems.size() == 1)
		{
			EXPECT_TRUE(ems[0]->detailTexture().image.empty());
			const auto mesh = meshOf(*ems[0]);
			EXPECT_TRUE(mesh && !mesh->textureImageHasBeenAssigned());
#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
			EXPECT_TRUE(mesh && !mesh->hasDetailMap());
#endif
		}
	}
}
}  // namespace

int main()
{
	try
	{
		test_uv_scale();
		test_normal_map_and_errors();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << std::endl;
		return 1;
	}
	if (g_failures)
	{
		std::cerr << g_failures << " failure(s)\n";
		return 1;
	}
	std::cout << "All tests passed.\n";
	return 0;
}
