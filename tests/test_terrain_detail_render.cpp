/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// A camera looking straight down at a flat elevation map with a detail
// texture whose top-left quadrant is white and the rest black: the white
// quadrants must be seen where predicted from the detail size in meters along
// world X and Y (different, to catch swapped axes), with the image upright
// seen from above, with and without a main texture (also with negative
// extensions); a detail of pixel value 128 keeps the terrain color. Requires
// MRPT detail maps and off-screen OpenGL rendering (otherwise, only the
// warning is checked).

#include <mrpt/img/CImage.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CVisualObject.h>	 // MRPT_VIZ_HAS_DETAIL_MAPS
#include <mvsim/World.h>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <iostream>
#include <mutex>
#include <string>
#include <string_view>
#include <thread>

#include "test_utils.h"

int g_failures = 0;

namespace
{
constexpr int kW = 320;
constexpr int kH = 320;
constexpr double kF = 200.0;
// Camera (world frame) height and position:
constexpr double kCamZ = 2.0;
constexpr double kCamX = 10.0;
constexpr double kCamY = 0.0;
// Detail size (meters per repeat) and terrain corner:
constexpr double kSizeX = 0.4;
constexpr double kSizeY = 0.8;
constexpr double kCornerX = -20.0;
constexpr double kCornerY = -20.0;

std::string makeQuadrantImage()
{
	mrpt::img::CImage img(64, 64, mrpt::img::CH_RGB);
	img.filledRectangle({0, 0}, {63, 63}, mrpt::img::TColor(0, 0, 0));
	img.filledRectangle({0, 0}, {31, 31}, mrpt::img::TColor(0xff, 0xff, 0xff));
	const auto file = mrpt::system::getTempFileName() + ".png";
	ASSERT_(img.saveToFile(file));
	return file;
}

std::string worldXml(const std::string& terrainTags)
{
	return mrpt::format(
		R"(
<mvsim_world version="1.0">
  <simul_timestep>0.01</simul_timestep>
  <element class="elevation_map">
    <elevation_data_matrix>[0 0; 0 0]</elevation_data_matrix>
    <resolution>40</resolution>
    <corner_min_x>%f</corner_min_x> <corner_min_y>%f</corner_min_y>
    %s
  </element>
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>0 0 0</init_pose>
    <sensor class="camera" name="cam">
      <!-- Looking down: image right is world -Y, image down is world -X -->
      <pose_3d>%f %f %f -90.0 0.0 180.0</pose_3d>
      <sensor_period>0.05</sensor_period>
      <ncols>%d</ncols> <nrows>%d</nrows>
      <cx>%f</cx> <cy>%f</cy> <fx>%f</fx> <fy>%f</fy>
      <clip_min>0.1</clip_min> <clip_max>100</clip_max>
      <preview_win_visible>false</preview_win_visible>
    </sensor>
  </vehicle>
</mvsim_world>
)",
		kCornerX, kCornerY, terrainTags.c_str(), kCamX, kCamY, kCamZ, kW, kH, kW / 2.0, kH / 2.0,
		kF, kF);
}

std::string detailTags(const std::string& detail)
{
	return mrpt::format(
		"<detail_texture>%s</detail_texture><detail_texture_size_x>%f</detail_texture_size_x>"
		"<detail_texture_size_y>%f</detail_texture_size_y>",
		detail.c_str(), kSizeX, kSizeY);
}

#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
std::string makeGrayImage()
{
	mrpt::img::CImage img(16, 16, mrpt::img::CH_RGB);
	img.filledRectangle({0, 0}, {15, 15}, mrpt::img::TColor(0x80, 0x80, 0x80));
	const auto file = mrpt::system::getTempFileName() + ".png";
	ASSERT_(img.saveToFile(file));
	return file;
}

mrpt::obs::CObservationImage::Ptr getImage(const std::string& xml)
{
	mvsim::World world;
	world.headless(true);
	world.load_from_XML(xml, ".");

	std::mutex obsMtx;
	mrpt::obs::CObservationImage::Ptr img;
	world.registerCallbackOnObservation(
		[&](const mvsim::Simulable&, const mrpt::obs::CObservation::Ptr& o)
		{
			if (auto i = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o); i)
			{
				std::lock_guard<std::mutex> lck(obsMtx);
				img = i;
			}
		});

	std::atomic_bool stop = false;
	std::thread th(
		[&]()
		{
			try
			{
				while (!stop && !world.simulator_must_close())
				{
					world.internalGraphicsLoopTasksForSimulation();
					std::this_thread::sleep_for(std::chrono::milliseconds(2));
				}
				world.internalFreeOpenGLResourcesForSimulation();
			}
			catch (const std::exception& e)
			{
				std::cerr << e.what() << std::endl;
			}
		});
	for (int i = 0; i < 30 && !world.simulator_must_close(); i++)
	{
		world.run_simulation(0.01);
		std::lock_guard<std::mutex> lck(obsMtx);
		if (img)
		{
			break;
		}
	}
	stop = true;
	th.join();
	std::lock_guard<std::mutex> lck(obsMtx);
	return img;
}

int grayAt(const mrpt::img::CImage& im, int u, int v)
{
	return (im.at<uint8_t>(u, v, 0) + im.at<uint8_t>(u, v, 1) + im.at<uint8_t>(u, v, 2)) / 3;
}

double meanGray(const mrpt::img::CImage& im)
{
	double sum = 0;
	for (int v = 0; v < kH; v++)
	{
		for (int u = 0; u < kW; u++)
		{
			sum += grayAt(im, u, v);
		}
	}
	return sum / (kW * kH);
}

/** Mean distance in pixels between the rising edges (dark to bright) along a
 * line of the image, or 0 if there are less than two. */
double meanEdgeSpacing(const mrpt::img::CImage& im, bool alongRows, int line, int threshold)
{
	const int n = alongRows ? kW : kH;
	int first = -1;
	int last = -1;
	int count = 0;
	for (int i = 1; i < n; i++)
	{
		const int g0 = alongRows ? grayAt(im, i - 1, line) : grayAt(im, line, i - 1);
		const int g1 = alongRows ? grayAt(im, i, line) : grayAt(im, line, i);
		if (g0 < threshold && g1 >= threshold)
		{
			if (first < 0)
			{
				first = i;
			}
			last = i;
			count++;
		}
	}
	return count < 2 ? 0.0 : double(last - first) / (count - 1);
}

/** Renders the terrain and compares it with the predicted quadrants. */
void checkRender(const std::string& label, const std::string& terrainTags)
{
	const auto obs = getImage(worldXml(terrainTags));
	EXPECT_TRUE(obs != nullptr);
	if (!obs)
	{
		return;
	}
	const auto& im = obs->image;
	int minV = 255;
	int maxV = 0;
	for (int v = 0; v < kH; v++)
	{
		for (int u = 0; u < kW; u++)
		{
			minV = std::min(minV, grayAt(im, u, v));
			maxV = std::max(maxV, grayAt(im, u, v));
		}
	}
	const int threshold = (minV + maxV) / 2;

	// Pixel coordinates of a world point on the terrain:
	const auto pixelU = [](double y) { return 0.5 * kW + kF * (kCamY - y) / kCamZ; };
	const auto pixelV = [](double x) { return 0.5 * kH + kF * (kCamX - x) / kCamZ; };

	// The quadrant seen at the center of each predicted quadrant cell:
	int samples = 0;
	int wrong = 0;
	const double qx = 0.5 * kSizeX;
	const double qy = 0.5 * kSizeY;
	for (double x = kCornerX + 0.5 * qx; x < 30; x += qx)
	{
		for (double y = kCornerY + 0.5 * qy; y < 20; y += qy)
		{
			const double u = pixelU(y);
			const double v = pixelV(x);
			if (u < 10 || v < 10 || u > kW - 10 || v > kH - 10)
			{
				continue;
			}
			// Upright from above: the image left half is towards -X, its top
			// half towards +Y:
			const double fx = std::fmod(x - kCornerX, kSizeX) / kSizeX;
			const double fy = std::fmod(y - kCornerY, kSizeY) / kSizeY;
			const bool white = fx < 0.5 && fy > 0.5;
			const bool seenWhite = grayAt(im, int(u), int(v)) >= threshold;
			samples++;
			if (white != seenWhite)
			{
				wrong++;
			}
		}
	}
	// Period on screen, along lines through white quadrants (x=10.1, y=-0.2):
	// X runs along image columns, Y along rows.
	const double periodV = meanEdgeSpacing(im, false, int(pixelU(-0.2)), threshold);
	const double periodU = meanEdgeSpacing(im, true, int(pixelV(10.1)), threshold);
	const double expectedV = kF * kSizeX / kCamZ;
	const double expectedU = kF * kSizeY / kCamZ;
	std::cout << label << ": gray min=" << minV << " max=" << maxV << ", " << wrong << "/"
			  << samples << " samples wrong, period (u,v)=(" << periodU << ", " << periodV
			  << ") px, expected (" << expectedU << ", " << expectedV << ")\n";
	EXPECT_GT(maxV - minV, 100);
	EXPECT_GT(samples, 100);
	EXPECT_TRUE(wrong <= samples / 50);
	EXPECT_NEAR(periodU, expectedU, 0.03 * expectedU);
	EXPECT_NEAR(periodV, expectedV, 0.03 * expectedV);
}
#endif
}  // namespace

int main()
{
	try
	{
		const auto detail = makeQuadrantImage();
#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
		// The plain terrain decides whether OpenGL rendering is available:
		const auto plain = getImage(worldXml("<mesh_color>#808080</mesh_color>"));
		if (!plain)
		{
			std::cout << "[SKIPPED] No OpenGL rendering available.\n";
			return 0;
		}
		// A detail of pixel value 128 keeps the terrain color:
		const auto gray =
			getImage(worldXml("<mesh_color>#808080</mesh_color>" + detailTags(makeGrayImage())));
		EXPECT_TRUE(gray != nullptr);
		if (gray)
		{
			const double m0 = meanGray(plain->image);
			const double m1 = meanGray(gray->image);
			std::cout << "Mean gray level without detail: " << m0
					  << ", with a detail of value 128: " << m1 << "\n";
			EXPECT_NEAR(m0, m1, 3.0);
		}
		// Detail over the mesh color, and over a main texture with an extension
		// and rotation (they must not change the detail):
		checkRender("No main texture", "<mesh_color>#808080</mesh_color>" + detailTags(detail));
		checkRender(
			"Main texture", "<texture_image>" + makeGrayImage() +
								"</texture_image><texture_extension_x>3</texture_extension_x>"
								"<texture_extension_y>5</texture_extension_y>"
								"<texture_image_rotate>90</texture_image_rotate>" +
								detailTags(detail));
		checkRender(
			"Negative texture extensions",
			"<texture_image>" + makeGrayImage() +
				"</texture_image><texture_extension_x>-3</texture_extension_x>"
				"<texture_extension_y>-5</texture_extension_y>" +
				detailTags(detail));
#else
		// Detail textures are ignored, with a warning:
		int warnings = 0;
		mvsim::World world;
		world.headless(true);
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
		world.load_from_XML(worldXml(detailTags(detail)), ".");
		EXPECT_TRUE(warnings == 1);
		std::cout << "[SKIPPED] Rendering needs MRPT detail maps (MRPT_VIZ_HAS_DETAIL_MAPS); "
				  << warnings << " warning\n";
#endif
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
