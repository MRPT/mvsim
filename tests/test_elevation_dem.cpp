/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Elevation maps from DEM text files (x y z r g b): each mesh cell takes the
// elevation and the color (in RGB order) of the closest DEM point.

#include <mrpt/img/CImage.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CMesh.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/ElevationMap.h>

#include <cmath>
#include <exception>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>

#include "test_utils.h"

int g_failures = 0;

namespace
{
constexpr int kNx = 5;	// DEM points along X, 1 m apart
constexpr int kNy = 4;	// DEM points along Y, 1 m apart
constexpr double kOffsetX = 1000;
constexpr double kOffsetY = 2000;

int red(int i) { return 10 + 40 * i; }
int green(int j) { return 20 + 50 * j; }
int blue(int i, int j) { return 250 - 30 * i - 10 * j; }
double elevation(int i, int j) { return 0.5 * i + 0.25 * j; }

std::string makeDemFile()
{
	const auto f = mrpt::system::getTempFileName() + ".txt";
	std::ofstream o(f);
	for (int i = 0; i < kNx; i++)
	{
		for (int j = 0; j < kNy; j++)
		{
			o << kOffsetX + i << " " << kOffsetY + j << " " << elevation(i, j) << " " << red(i)
			  << " " << green(j) << " " << blue(i, j) << "\n";
		}
	}
	return f;
}

void test_dem_colors()
{
	mvsim::World world;
	world.load_from_XML(
		"<mvsim_world version=\"1.0\"><element class=\"elevation_map\"><resolution>0.5</"
		"resolution><dem_xyzrgb_file>" +
		makeDemFile() + "</dem_xyzrgb_file></element></mvsim_world>");

	std::shared_ptr<mvsim::ElevationMap> em;
	for (const auto& e : world.getListOfWorldElements())
	{
		if (auto p = std::dynamic_pointer_cast<mvsim::ElevationMap>(e); p)
		{
			em = p;
		}
	}
	EXPECT_TRUE(em != nullptr);
	if (!em)
	{
		return;
	}
	mrpt::viz::Scene viz;
	mrpt::viz::Scene physical;
	em->guiUpdate(viz, physical);
	const auto mesh = physical.getByClass<mrpt::viz::CMesh>();
	EXPECT_TRUE(mesh != nullptr);
	if (!mesh)
	{
		return;
	}

	// Cells of 0.5 m: rows along X, columns along Y. Their centers are never
	// equidistant to two DEM points.
	const auto& img = mesh->getTextureImage();
	const int rows = static_cast<int>(img.getHeight());
	const int cols = static_cast<int>(img.getWidth());
	EXPECT_TRUE(rows == 2 * (kNx - 1) && cols == 2 * (kNy - 1));
	int bad = 0;
	for (int cx = 0; cx < rows; cx++)
	{
		for (int cy = 0; cy < cols; cy++)
		{
			const int i = static_cast<int>(std::lround((0.5 + cx) * 0.5));
			const int j = static_cast<int>(std::lround((0.5 + cy) * 0.5));
			if (img.at<uint8_t>(cy, cx, 0) != red(i) || img.at<uint8_t>(cy, cx, 1) != green(j) ||
				img.at<uint8_t>(cy, cx, 2) != blue(i, j) ||
				std::abs(em->meshZ()(cx, cy) - elevation(i, j)) > 1e-6)
			{
				bad++;
			}
		}
	}
	std::cout << "DEM cells: " << rows << "x" << cols << ", " << bad << " wrong\n";
	EXPECT_TRUE(bad == 0);
	EXPECT_NEAR(em->meshMinX(), kOffsetX, 1e-9);
	EXPECT_NEAR(em->meshMinY(), kOffsetY, 1e-9);
}
}  // namespace

int main()
{
	try
	{
		test_dem_colors();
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
