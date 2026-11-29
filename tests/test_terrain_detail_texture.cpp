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
// corner, whatever the main texture mapping (also negative extensions). With
// MRPT detail maps, sampling the detail image given to the mesh must show the
// source image upright and unmirrored from above, also for normal maps, and
// terrains using the same file share the image data. Without them, the tags
// are ignored with one warning per element and the mesh is unchanged.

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

/** An image whose pixels all differ: (40 i + 10, 60 j + 20, 200) at
 * column i, row j. */
mrpt::img::CImage asymmetricImage(int w, int h)
{
	mrpt::img::CImage img(w, h, mrpt::img::CH_RGB);
	for (int j = 0; j < h; j++)
	{
		for (int i = 0; i < w; i++)
		{
			img.setPixel({i, j}, mrpt::img::TColor(40 * i + 10, 60 * j + 20, 200));
		}
	}
	return img;
}

std::string saveTemp(const mrpt::img::CImage& img)
{
	const auto f = mrpt::system::getTempFileName() + ".png";
	ASSERT_(img.saveToFile(f));
	return f;
}

#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
bool samePixel(
	const mrpt::img::CImage& a, int ua, int va, const mrpt::img::CImage& b, int ub, int vb)
{
	for (int8_t ch = 0; ch < 3; ch++)
	{
		if (a.at<uint8_t>(ua, va, ch) != b.at<uint8_t>(ub, vb, ch))
		{
			return false;
		}
	}
	return true;
}
#endif

/** Whether the normal map `rotated` is `src` rotated 90 degrees clockwise,
 * with its normals (r,g) -> (g, 255-r), then with its rows and/or columns
 * flipped, negating g and/or r respectively. */
bool isRotatedNormalMap(
	const mrpt::img::CImage& src, const mrpt::img::CImage& rotated, bool flipRows, bool flipCols)
{
	const int w = static_cast<int>(src.getWidth());
	const int h = static_cast<int>(src.getHeight());
	if (static_cast<int>(rotated.getWidth()) != h || static_cast<int>(rotated.getHeight()) != w)
	{
		return false;
	}
	for (int j = 0; j < h; j++)
	{
		for (int i = 0; i < w; i++)
		{
			int col = h - 1 - j;
			int row = i;
			int r = src.at<uint8_t>(i, j, 1);
			int g = 255 - src.at<uint8_t>(i, j, 0);
			if (flipRows)
			{
				row = w - 1 - row;
				g = 255 - g;
			}
			if (flipCols)
			{
				col = h - 1 - col;
				r = 255 - r;
			}
			if (rotated.at<uint8_t>(col, row, 0) != r || rotated.at<uint8_t>(col, row, 1) != g ||
				rotated.at<uint8_t>(col, row, 2) != src.at<uint8_t>(i, j, 2))
			{
				return false;
			}
		}
	}
	return true;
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
 * the terrain corner. They decrease along axes with negative texture
 * extensions, for which the detail image must be flipped. */
void checkDetailCoordinates(
	const mvsim::ElevationMap& em, const mrpt::viz::CMesh& mesh, const Case& c)
{
	const auto scale = em.detailUVScale();
	float extX = 0;
	float extY = 0;
	mesh.getMeshTextureExtension(extX, extY);
	const double signV = extX < 0 ? -1.0 : 1.0;
	const double signU = extY < 0 ? -1.0 : 1.0;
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
			if (std::abs(dv[k] - signV * x / c.sizeX) > 1e-3 * (1 + x / c.sizeX) ||
				std::abs(du[k] - signU * y / c.sizeY) > 1e-3 * (1 + y / c.sizeY))
			{
				bad++;
			}
		}
		const auto gu = gradientXY(t, du);
		const auto gv = gradientXY(t, dv);
		if (std::abs(gu.x) > 1e-3 || std::abs(gu.y - signU / c.sizeY) > 1e-3 / c.sizeY ||
			std::abs(gv.y) > 1e-3 || std::abs(gv.x - signV / c.sizeX) > 1e-3 / c.sizeX)
		{
			bad++;
		}
	}
	std::cout << "  " << c.name << ": uvScale=(" << scale.x << ", " << scale.y << "), "
			  << tris.size() << " triangles, " << bad << " wrong\n";
	EXPECT_TRUE(bad == 0);
}

#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
/** Main texture coordinates at a point, interpolated in the mesh triangles. */
bool mainUVAt(const mrpt::viz::CMesh& mesh, double x, double y, double& u, double& v)
{
	for (const auto& t : mesh.shaderTexturedTrianglesBuffer())
	{
		const auto& p0 = t.vertices[0].xyzrgba.pt;
		const auto& p1 = t.vertices[1].xyzrgba.pt;
		const auto& p2 = t.vertices[2].xyzrgba.pt;
		const double det = (p1.x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (p1.y - p0.y);
		const double l1 = ((x - p0.x) * (p2.y - p0.y) - (p2.x - p0.x) * (y - p0.y)) / det;
		const double l2 = ((p1.x - p0.x) * (y - p0.y) - (x - p0.x) * (p1.y - p0.y)) / det;
		const double l0 = 1 - l1 - l2;
		if (l0 < -1e-9 || l1 < -1e-9 || l2 < -1e-9)
		{
			continue;
		}
		u = l0 * t.u(0) + l1 * t.u(1) + l2 * t.u(2);
		v = l0 * t.v(0) + l1 * t.v(1) + l2 * t.v(2);
		return true;
	}
	return false;
}

/** Samples, as the GPU does (nearest pixel, repeating), the detail image
 * given to the mesh at the centers of the source image pixels as placed on
 * the terrain (upright seen from above: columns along +X, rows along -Y), in
 * a few repeats. Returns the number of mismatches. */
int checkDetailSampling(
	const mvsim::ElevationMap& em, const mrpt::viz::CMesh& mesh, const Case& c,
	const mrpt::img::CImage& src)
{
	const auto& img = mesh.getDetailMapImage();
	const auto scale = mesh.detailMapUVScale();
	const int w = static_cast<int>(src.getWidth());
	const int h = static_cast<int>(src.getHeight());
	const auto frac = [](double a) { return a - std::floor(a); };
	int bad = 0;
	for (int tile = 0; tile < 2; tile++)
	{
		for (int j = 0; j < h; j++)
		{
			for (int i = 0; i < w; i++)
			{
				const double x = em.meshMinX() + c.sizeX * (tile + (i + 0.5) / w);
				const double y = em.meshMinY() + c.sizeY * (tile + 1 - (j + 0.5) / h);
				double u = 0;
				double v = 0;
				if (!mainUVAt(mesh, x, y, u, v))
				{
					bad++;
					continue;
				}
				const int col = static_cast<int>(frac(u * scale.x) * img.getWidth());
				const int row = static_cast<int>(frac(v * scale.y) * img.getHeight());
				if (!samePixel(img, col, row, src, i, j))
				{
					bad++;
				}
			}
		}
	}
	return bad;
}
#endif

/** Counts the warnings about ignored detail textures. */
void countWarnings(mvsim::World& world, int& warnings)
{
	world.logRegisterCallback(
		[&warnings](
			std::string_view msg, const mrpt::system::VerbosityLevel level, std::string_view,
			const mrpt::Clock::time_point)
		{
			if (level == mrpt::system::LVL_WARN &&
				msg.find("<detail_texture> is ignored") != std::string_view::npos)
			{
				warnings++;
			}
		});
}

const std::string kFlat = "<elevation_data_matrix>[0 0 0; 0 0.5 0; 0 0 1]</elevation_data_matrix>";

void test_uv_scale()
{
	const auto mainTex = makeImage(32, 16, 0x80);
	const auto detailImg = asymmetricImage(4, 3);
	const auto detailTex = saveTemp(detailImg);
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
		{"negative extensions",
		 kFlat + "<resolution>5</resolution><texture_image>" + mainTex +
			 "</texture_image><texture_extension_x>-3</texture_extension_x>"
			 "<texture_extension_y>-1.5</texture_extension_y>",
		 0.4, 0.2},
		{"negative X extension",
		 kFlat + "<resolution>5</resolution><texture_image>" + mainTex +
			 "</texture_image><texture_extension_x>-3</texture_extension_x>"
			 "<texture_extension_y>1.5</texture_extension_y>",
		 0.3, 0.6},
		{"DEM file", "<dem_xyzrgb_file>" + makeDemFile() + "</dem_xyzrgb_file>", 0.25, 0.5},
	};

	int warnings = 0;
	mvsim::World world;
	countWarnings(world, warnings);
	world.load_from_XML(worldXml(cases, detailTex));

	const auto ems = elevationMaps(world);
	EXPECT_TRUE(ems.size() == cases.size());
	if (ems.size() != cases.size())
	{
		return;
	}
	std::cout << "Detail texture coordinates:\n";
	std::vector<mrpt::viz::CMesh::Ptr> meshes;
	for (size_t i = 0; i < cases.size(); i++)
	{
		const auto& em = *ems[i];
		const auto& c = cases[i];
		EXPECT_TRUE(em.detailTexture().image == detailTex);
		EXPECT_TRUE(em.detailTexture().normalMap.empty());
		EXPECT_NEAR(em.detailTexture().sizeX, c.sizeX, 1e-9);
		EXPECT_NEAR(em.detailTexture().sizeY, c.sizeY, 1e-9);

		const auto mesh = meshOf(*ems[i]);
		meshes.push_back(mesh);
		EXPECT_TRUE(mesh != nullptr);
		if (!mesh)
		{
			continue;
		}
		checkDetailCoordinates(em, *mesh, c);

#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
		EXPECT_TRUE(mesh->detailMapHasBeenAssigned());
		EXPECT_NEAR(mesh->detailMapUVScale().x, em.detailUVScale().x, 1e-6);
		EXPECT_NEAR(mesh->detailMapUVScale().y, em.detailUVScale().y, 1e-6);
		const int badSamples = checkDetailSampling(em, *mesh, c, detailImg);
		std::cout << "    detail image sampled on the terrain: " << badSamples << " wrong\n";
		EXPECT_TRUE(badSamples == 0);
		// Rotated 90 degrees clockwise, to look upright from above:
		const auto& rotated = mesh->getDetailMapImage();
		EXPECT_TRUE(rotated.getWidth() == 3 && rotated.getHeight() == 4);
		if (i == 0)
		{
			// The top-left source pixel goes to the top-right corner:
			EXPECT_TRUE(samePixel(rotated, 2, 0, detailImg, 0, 0));
		}
		// Without a main texture, the detail modulates the mesh color, encoded
		// as sRGB as textures are:
		EXPECT_TRUE(mesh->textureImageHasBeenAssigned());
		if (i < 2)
		{
			const auto& img = mesh->getTextureImage();
			EXPECT_TRUE(img.getWidth() == 1 && img.getHeight() == 1);
			// The default mesh color, #a0e0a0 (same in RGB and BGR order):
			const auto srgb = [](double linear)
			{ return std::round(255 * (1.055 * std::pow(linear / 255, 1 / 2.4) - 0.055)); };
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
	// Terrains with the same detail file and orientation share its image
	// data (hence its GPU texture), others do not:
	const auto data = [&](size_t i)
	{ return meshes.at(i) ? meshes.at(i)->getDetailMapImage().ptrLine<uint8_t>(0) : nullptr; };
	EXPECT_TRUE(data(0) != nullptr);
	EXPECT_TRUE(data(0) == data(1));
	EXPECT_TRUE(data(0) == data(7));
	EXPECT_TRUE(data(0) != data(5));
	EXPECT_TRUE(data(5) != data(6));
#else
	std::cout << "Without MRPT detail maps: " << warnings << " warnings for " << cases.size()
			  << " elements\n";
	EXPECT_TRUE(warnings == static_cast<int>(cases.size()));
#endif
}

void test_normal_maps()
{
	const auto mainTex = makeImage(8, 8, 0x80);
	const auto detailTex = makeImage(8, 8, 0x80);
	const auto normalImg = asymmetricImage(4, 3);
	const auto normalMap = saveTemp(normalImg);
	const std::string base =
		"<element class=\"elevation_map\">" + kFlat + "<resolution>2</resolution><detail_texture>" +
		detailTex + "</detail_texture><detail_normal_map>" + normalMap + "</detail_normal_map>";

	mvsim::World world;
	world.load_from_XML(
		"<mvsim_world version=\"1.0\">" + base +
		"<detail_texture_size_x>0.5</detail_texture_size_x></element>" + base + "<texture_image>" +
		mainTex + "</texture_image><normal_map_image>" + normalMap +
		"</normal_map_image><texture_image_rotate>90</texture_image_rotate>"
		"<texture_extension_x>-2</texture_extension_x><texture_extension_y>-3</"
		"texture_extension_y></element></mvsim_world>");
	const auto ems = elevationMaps(world);
	EXPECT_TRUE(ems.size() == 2);
	if (ems.size() != 2)
	{
		return;
	}
	EXPECT_TRUE(ems[0]->detailTexture().normalMap == normalMap);
	EXPECT_NEAR(ems[0]->detailTexture().sizeX, 0.5, 1e-9);
	EXPECT_NEAR(ems[0]->detailTexture().sizeY, 1.0, 1e-9);

	const auto mesh0 = meshOf(*ems[0]);
	const auto mesh1 = meshOf(*ems[1]);
	EXPECT_TRUE(mesh0 && mesh1);
	if (!mesh0 || !mesh1)
	{
		return;
	}
	// The main normal map, rotated with its texture:
	EXPECT_TRUE(isRotatedNormalMap(normalImg, mesh1->getNormalMapImage(), false, false));
#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
	// Detail normal maps, rotated, and mirrored for negative extensions:
	EXPECT_TRUE(mesh0->detailNormalMapHasBeenAssigned());
	EXPECT_TRUE(mesh1->detailNormalMapHasBeenAssigned());
	EXPECT_TRUE(isRotatedNormalMap(normalImg, mesh0->getDetailNormalMapImage(), false, false));
	EXPECT_TRUE(isRotatedNormalMap(normalImg, mesh1->getDetailNormalMapImage(), true, true));
#endif
}

void test_errors()
{
	const auto detailTex = makeImage(8, 8, 0x80);
	const auto normalMap = makeImage(8, 8, 0x80);
	const std::string base = "<element class=\"elevation_map\">" + kFlat +
							 "<resolution>2</resolution><detail_texture>" + detailTex +
							 "</detail_texture>";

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

	// A missing detail file is only read (and fails) with MRPT detail maps:
	const std::string missing =
		"<mvsim_world version=\"1.0\"><element class=\"elevation_map\">" + kFlat +
		"<detail_texture>/nonexistent/detail.png</detail_texture></element></mvsim_world>";
#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
	EXPECT_TRUE(throws(missing));
#else
	{
		int warnings = 0;
		mvsim::World world;
		countWarnings(world, warnings);
		world.load_from_XML(missing);
		EXPECT_TRUE(warnings == 1);
	}
#endif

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
			EXPECT_TRUE(mesh && !mesh->detailMapHasBeenAssigned());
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
		test_normal_maps();
		test_errors();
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
