/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Cameras looking at an asymmetric texture (red top-left and blue top-right
// corners) on both faces of a wall and on a floor seen from above: the
// corners must be seen where they are in the image (upright, not mirrored).
// Also checks the documented orientation of elevation map textures. Requires
// off-screen OpenGL rendering (skipped if not available).

#include <mrpt/img/CImage.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/system/filesystem.h>
#include <mvsim/World.h>

#include <atomic>
#include <cmath>
#include <iostream>
#include <map>
#include <mutex>
#include <string>
#include <thread>

#include "test_utils.h"

int g_failures = 0;

namespace
{
using mrpt::math::TPoint3D;
using mrpt::math::TVector3D;

constexpr int kW = 200;
constexpr int kH = 200;
constexpr double kF = 100.0;  // => field of view 90 deg

const mrpt::img::TColor kRed(255, 0, 0);
const mrpt::img::TColor kBlue(0, 0, 255);

/** White image with a black "F", a red top-left and a blue top-right corner
 * (a quarter of the image size each). */
std::string makeTexture()
{
	mrpt::img::CImage img(64, 64, mrpt::img::CH_RGB);
	img.filledRectangle({0, 0}, {63, 63}, mrpt::img::TColor(255, 255, 255));
	img.filledRectangle({0, 0}, {15, 15}, kRed);
	img.filledRectangle({48, 0}, {63, 15}, kBlue);
	img.filledRectangle({22, 15}, {29, 50}, mrpt::img::TColor(0, 0, 0));
	img.filledRectangle({22, 15}, {45, 21}, mrpt::img::TColor(0, 0, 0));
	img.filledRectangle({22, 30}, {40, 35}, mrpt::img::TColor(0, 0, 0));
	const auto file = mrpt::system::getTempFileName() + ".png";
	ASSERT_(img.saveToFile(file));
	return file;
}

/** A vehicle carrying a camera with the given pose (in the vehicle frame) */
std::string cameraVehicle(const std::string& name, const std::string& initPose, const char* pose3d)
{
	return mrpt::format(
		R"(
  <vehicle name="%s">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>%s</init_pose>
    <sensor class="camera" name="cam">
      <pose_3d>%s</pose_3d>
      <sensor_period>0.05</sensor_period>
      <ncols>%d</ncols> <nrows>%d</nrows>
      <cx>%f</cx> <cy>%f</cy> <fx>%f</fx> <fy>%f</fy>
      <clip_min>0.1</clip_min> <clip_max>100</clip_max>
      <preview_win_visible>false</preview_win_visible>
    </sensor>
  </vehicle>)",
		name.c_str(), initPose.c_str(), pose3d, kW, kH, kW / 2.0, kH / 2.0, kF, kF);
}

// A wall from (3,-1.5) to (3,1.5) seen from both sides, a floor and an
// elevation map seen from above (cameras 6 m behind their vehicles), all
// 3x3 m and covered once by the texture:
std::string worldXml(const std::string& tex)
{
	std::string xml = R"(<mvsim_world version="1.0">
  <simul_timestep>0.01</simul_timestep>)";
	xml += mrpt::format(
		R"(
  <element class="vertical_plane">
    <x0>3</x0> <y0>-1.5</y0> <x1>3</x1> <y1>1.5</y1> <z>0</z> <height>3</height>
    <thickness>0.2</thickness>
    <texture>%s</texture> <texture_size_x>3</texture_size_x> <texture_size_y>3</texture_size_y>
  </element>
  <element class="horizontal_plane">
    <x_min>10</x_min> <y_min>-1.5</y_min> <x_max>13</x_max> <y_max>1.5</y_max> <z>0.01</z>
    <texture>%s</texture> <texture_size_x>3</texture_size_x> <texture_size_y>3</texture_size_y>
  </element>
  <element class="elevation_map">
    <elevation_data_matrix>[0 0 0 0; 0 0 0 0; 0 0 0 0; 0 0 0 0]</elevation_data_matrix>
    <resolution>1.0</resolution> <corner_min_x>20</corner_min_x> <corner_min_y>-1.5</corner_min_y>
    <texture_image>%s</texture_image>
  </element>)",
		tex.c_str(), tex.c_str(), tex.c_str());
	xml += cameraVehicle("wall_left", "0 0 0", "0 0 1.5 -90 0 -90");
	xml += cameraVehicle("wall_right", "6 0 180", "0 0 1.5 -90 0 -90");
	xml += cameraVehicle("floor", "11.5 6 90", "-6 0 3 -90 0 180");
	xml += cameraVehicle("elevation_map", "21.5 6 90", "-6 0 3 -90 0 180");
	xml += "\n</mvsim_world>\n";
	return xml;
}

/** The last image of each camera, by vehicle name */
std::map<std::string, mrpt::img::CImage> getImages(const std::string& xml)
{
	mvsim::World world;
	world.headless(true);
	world.load_from_XML(xml, ".");

	std::mutex obsMtx;
	std::map<std::string, mrpt::img::CImage> images;
	world.registerCallbackOnObservation(
		[&](const mvsim::Simulable& veh, const mrpt::obs::CObservation::Ptr& o)
		{
			if (auto i = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o); i)
			{
				std::lock_guard<std::mutex> lck(obsMtx);
				images[veh.getName()] = i->image;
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
	for (int i = 0; i < 60 && !world.simulator_must_close(); i++)
	{
		world.run_simulation(0.01);
		std::lock_guard<std::mutex> lck(obsMtx);
		if (images.size() == 4)
		{
			break;
		}
	}
	stop = true;
	th.join();
	std::lock_guard<std::mutex> lck(obsMtx);
	return images;
}

/** A pinhole camera at `center` with image axes `right` and `down` (unit) */
struct Camera
{
	TPoint3D center;
	TVector3D right;
	TVector3D down;
};

enum class Mark
{
	Red,
	Blue,
	Other
};

Mark markAt(const mrpt::img::CImage& im, const Camera& cam, const TPoint3D& p)
{
	const TVector3D d = p - cam.center;
	const TVector3D fwd = cam.right.cross(cam.down);
	const double depth = d.dot(fwd);
	const int u = static_cast<int>(std::lround(kW / 2.0 + kF * d.dot(cam.right) / depth));
	const int v = static_cast<int>(std::lround(kH / 2.0 + kF * d.dot(cam.down) / depth));
	ASSERT_(u >= 0 && u < kW && v >= 0 && v < kH);
	const int r = im.at<uint8_t>(u, v, 0);
	const int g = im.at<uint8_t>(u, v, 1);
	const int b = im.at<uint8_t>(u, v, 2);
	if (r > 60 && r > 2 * g && r > 2 * b)
	{
		return Mark::Red;
	}
	if (b > 60 && b > 2 * g && b > 2 * r)
	{
		return Mark::Blue;
	}
	return Mark::Other;
}

/** Checks the marks seen at the centers of the image corners (a quarter of
 * the image size each), given the points of the surface where the image
 * corners are placed. */
void checkCorners(
	const std::string& name, const mrpt::img::CImage& im, const Camera& cam,
	const TPoint3D& imgTopLeft, const TPoint3D& imgTopRight, const TPoint3D& imgBottomLeft)
{
	const TVector3D alongRight = imgTopRight - imgTopLeft;
	const TVector3D alongDown = imgBottomLeft - imgTopLeft;
	const auto at = [&](double fr, double fd)
	{ return markAt(im, cam, imgTopLeft + alongRight * fr + alongDown * fd); };
	const Mark tl = at(0.125, 0.125);
	const Mark tr = at(0.875, 0.125);
	const Mark bl = at(0.125, 0.875);
	const Mark br = at(0.875, 0.875);
	std::cout << name << ": corner marks (0=red, 1=blue, 2=other) TL=" << static_cast<int>(tl)
			  << " TR=" << static_cast<int>(tr) << " BL=" << static_cast<int>(bl)
			  << " BR=" << static_cast<int>(br) << "\n";
	EXPECT_TRUE(tl == Mark::Red);
	EXPECT_TRUE(tr == Mark::Blue);
	EXPECT_TRUE(bl == Mark::Other);
	EXPECT_TRUE(br == Mark::Other);
}
}  // namespace

int main()
{
	try
	{
		const auto images = getImages(worldXml(makeTexture()));
		if (images.empty())
		{
			std::cout << "[SKIPPED] No OpenGL rendering available.\n";
			return 0;
		}
		EXPECT_TRUE(images.size() == 4);
		if (images.size() != 4)
		{
			return 1;
		}
		const TVector3D x(1, 0, 0);
		const TVector3D y(0, 1, 0);
		const TVector3D z(0, 0, 1);

		// The wall faces at x=2.9 (seen from -X) and x=3.1 (seen from +X):
		checkCorners(
			"wall seen from -X", images.at("wall_left"), {{0, 0, 1.5}, -y, -z}, {2.9, 1.5, 3},
			{2.9, -1.5, 3}, {2.9, 1.5, 0});
		checkCorners(
			"wall seen from +X", images.at("wall_right"), {{6, 0, 1.5}, y, -z}, {3.1, -1.5, 3},
			{3.1, 1.5, 3}, {3.1, -1.5, 0});

		// Floor seen from above: image top towards +Y, its right towards +X:
		checkCorners(
			"floor from above", images.at("floor"), {{11.5, 0, 3}, x, -y}, {10, 1.5, 0.01},
			{13, 1.5, 0.01}, {10, -1.5, 0.01});

		// Elevation map seen from above: image top towards -X, its right
		// towards +Y (rotated 90 deg counterclockwise):
		checkCorners(
			"elevation map from above", images.at("elevation_map"), {{21.5, 0, 3}, x, -y},
			{20, -1.5, 0}, {20, 1.5, 0}, {23, -1.5, 0});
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
