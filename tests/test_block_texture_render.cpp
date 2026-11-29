/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// A camera looking at the -X face of a box block: with a checkerboard texture
// the face must show both dark and bright pixels (and not be black), while the
// untextured box looks uniform. Requires off-screen OpenGL rendering (skipped
// if not available).

#include <mrpt/img/CImage.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/system/filesystem.h>
#include <mvsim/World.h>

#include <algorithm>
#include <atomic>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "test_utils.h"

int g_failures = 0;

namespace
{
constexpr int kW = 200;
constexpr int kH = 200;
constexpr double kF = 100.0;  // => field of view 90 deg

std::string makeCheckerboard()
{
	mrpt::img::CImage img(64, 64, mrpt::img::CH_RGB);
	for (int v = 0; v < 64; v++)
	{
		for (int u = 0; u < 64; u++)
		{
			const bool white = ((u / 32) + (v / 32)) % 2 == 0;
			const uint8_t c = white ? 0xff : 0x00;
			img.setPixel({u, v}, mrpt::img::TColor(c, c, c));
		}
	}
	const auto file = mrpt::system::getTempFileName() + ".png";
	ASSERT_(img.saveToFile(file));
	return file;
}

std::string worldXml(const std::string& texture)
{
	const std::string texTags = texture.empty() ? std::string("<color>#ffffff</color>")
												: "<texture>" + texture +
													  "</texture><texture_size_x>0.5</texture_"
													  "size_x><texture_size_y>0.5</texture_size_y>";
	return mrpt::format(
		R"(
<mvsim_world version="1.0">
  <simul_timestep>0.01</simul_timestep>
  <block name="box">
    <init_pose>3 -1 0</init_pose>
    <static>true</static>
    %s
    <geometry type="box" lx="2" ly="2" lz="2"/>
  </block>
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>0 0 0</init_pose>
    <sensor class="camera" name="cam">
      <pose_3d>0 0 1.0 -90.0 0.0 -90.0</pose_3d>
      <sensor_period>0.05</sensor_period>
      <ncols>%d</ncols> <nrows>%d</nrows>
      <cx>%f</cx> <cy>%f</cy> <fx>%f</fx> <fy>%f</fy>
      <clip_min>0.1</clip_min> <clip_max>100</clip_max>
      <preview_win_visible>false</preview_win_visible>
    </sensor>
  </vehicle>
</mvsim_world>
)",
		texTags.c_str(), kW, kH, kW / 2.0, kH / 2.0, kF, kF);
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

/** Min, max and mean gray level in a window at the image center, where the
 * box face is seen (it covers about +-33 pixels). */
void faceStats(const mrpt::img::CImage& im, int& minV, int& maxV, double& mean)
{
	minV = 255;
	maxV = 0;
	mean = 0;
	int n = 0;
	for (int v = kH / 2 - 20; v < kH / 2 + 20; v++)
	{
		for (int u = kW / 2 - 20; u < kW / 2 + 20; u++)
		{
			const int g =
				(im.at<uint8_t>(u, v, 0) + im.at<uint8_t>(u, v, 1) + im.at<uint8_t>(u, v, 2)) / 3;
			minV = std::min(minV, g);
			maxV = std::max(maxV, g);
			mean += g;
			n++;
		}
	}
	mean /= n;
}
}  // namespace

int main()
{
	try
	{
		// The untextured box decides whether OpenGL rendering is available:
		const auto plain = getImage(worldXml(""));
		if (!plain)
		{
			std::cout << "[SKIPPED] No OpenGL rendering available.\n";
			return 0;
		}
		int minV = 0;
		int maxV = 0;
		double mean = 0;
		faceStats(plain->image, minV, maxV, mean);
		std::cout << "Untextured face: gray min=" << minV << " max=" << maxV << " mean=" << mean
				  << "\n";
		EXPECT_LT(maxV - minV, 20);
		EXPECT_GT(mean, 30);

		const auto textured = getImage(worldXml(makeCheckerboard()));
		EXPECT_TRUE(textured != nullptr);
		if (textured)
		{
			faceStats(textured->image, minV, maxV, mean);
			std::cout << "Textured face: gray min=" << minV << " max=" << maxV << " mean=" << mean
					  << "\n";
			EXPECT_GT(maxV - minV, 100);
			EXPECT_GT(mean, 30);
		}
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
