/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Cameras looking at an asymmetric texture (red top-left and blue top-right
// corners) on both faces of a wall and on a floor seen from above: the
// corners must be seen where they are in the image (upright, not mirrored),
// and mirrored on walls with FRONT culling, which shows their far side. A
// normal map must tilt the surfaces towards the image top and right. Also
// checks the documented orientation of elevation map textures. Requires
// off-screen OpenGL rendering (skipped if not available).

#include <mrpt/core/bits_math.h>
#include <mrpt/img/CImage.h>
#include <mrpt/img/TColor.h>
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
#include <utility>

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

/** Plain white texture, and a normal map with its quadrants tilted towards
 * the image top (top-left), right (top-right), left (bottom-left) and bottom
 * (bottom-right). OpenGL convention: red rightwards, green upwards. */
std::pair<std::string, std::string> makeNormalMapTextures()
{
	mrpt::img::CImage white(64, 64, mrpt::img::CH_RGB);
	white.filledRectangle({0, 0}, {63, 63}, mrpt::img::TColor(255, 255, 255));
	mrpt::img::CImage normals(64, 64, mrpt::img::CH_RGB);
	normals.filledRectangle({0, 0}, {31, 31}, mrpt::img::TColor(128, 218, 200));
	normals.filledRectangle({32, 0}, {63, 31}, mrpt::img::TColor(218, 128, 200));
	normals.filledRectangle({0, 32}, {31, 63}, mrpt::img::TColor(38, 128, 200));
	normals.filledRectangle({32, 32}, {63, 63}, mrpt::img::TColor(128, 38, 200));
	const auto base = mrpt::system::getTempFileName();
	ASSERT_(white.saveToFile(base + "_white.png"));
	ASSERT_(normals.saveToFile(base + "_normals.png"));
	return {base + "_white.png", base + "_normals.png"};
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
// 3x3 m and covered once by the texture. Optional extra tags for the world,
// the wall and the floor:
std::string worldXml(
	const std::string& tex, const std::string& worldTags = {}, const std::string& wallTags = {},
	const std::string& floorTags = {})
{
	std::string xml = R"(<mvsim_world version="1.0">
  <simul_timestep>0.01</simul_timestep>)" +
					  worldTags;
	xml += mrpt::format(
		R"(
  <element class="vertical_plane">
    <x0>3</x0> <y0>-1.5</y0> <x1>3</x1> <y1>1.5</y1> <z>0</z> <height>3</height>
    <thickness>0.2</thickness> %s
    <texture>%s</texture> <texture_size_x>3</texture_size_x> <texture_size_y>3</texture_size_y>
  </element>
  <element class="horizontal_plane">
    <x_min>10</x_min> <y_min>-1.5</y_min> <x_max>13</x_max> <y_max>1.5</y_max> <z>0.01</z> %s
    <texture>%s</texture> <texture_size_x>3</texture_size_x> <texture_size_y>3</texture_size_y>
  </element>
  <element class="elevation_map">
    <elevation_data_matrix>[0 0 0 0; 0 0 0 0; 0 0 0 0; 0 0 0 0]</elevation_data_matrix>
    <resolution>1.0</resolution> <corner_min_x>20</corner_min_x> <corner_min_y>-1.5</corner_min_y>
    <texture_image>%s</texture_image>
  </element>)",
		wallTags.c_str(), tex.c_str(), floorTags.c_str(), tex.c_str(), tex.c_str());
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

/** Where a camera sees the image placed on a surface, given the points of
 * the surface at the image corners. */
struct View
{
	std::string name;
	std::string vehicle;
	Camera cam;
	TPoint3D imgTopLeft;
	TPoint3D imgTopRight;
	TPoint3D imgBottomLeft;

	/** Point of the surface at a fraction of the image width and height */
	TPoint3D at(double fr, double fd) const
	{
		return imgTopLeft + (imgTopRight - imgTopLeft) * fr + (imgBottomLeft - imgTopLeft) * fd;
	}
};

const TVector3D kX(1, 0, 0);
const TVector3D kY(0, 1, 0);
const TVector3D kZ(0, 0, 1);

// The wall faces at x=2.9 (seen from -X) and x=3.1 (seen from +X), the floor
// seen from above (image top towards +Y, its right towards +X), and the
// elevation map (image top towards -X, its right towards +Y: rotated 90 deg
// counterclockwise):
const View kWallFromMinusX = {"wall seen from -X", "wall_left",	   {{0, 0, 1.5}, -kY, -kZ},
							  {2.9, 1.5, 3},	   {2.9, -1.5, 3}, {2.9, 1.5, 0}};
const View kWallFromPlusX = {"wall seen from +X", "wall_right",	 {{6, 0, 1.5}, kY, -kZ},
							 {3.1, -1.5, 3},	  {3.1, 1.5, 3}, {3.1, -1.5, 0}};
const View kFloor = {"floor from above", "floor",		  {{11.5, 0, 3}, kX, -kY},
					 {10, 1.5, 0.01},	 {13, 1.5, 0.01}, {10, -1.5, 0.01}};
const View kElevationMap = {
	"elevation map from above",
	"elevation_map",
	{{21.5, 0, 3}, kX, -kY},
	{20, -1.5, 0},
	{20, 1.5, 0},
	{23, -1.5, 0}};

/** Mean RGB of the 3x3 pixels where a camera sees a point */
mrpt::img::TColorf colorAt(const mrpt::img::CImage& im, const Camera& cam, const TPoint3D& p)
{
	const TVector3D d = p - cam.center;
	const TVector3D fwd = cam.right.cross(cam.down);
	const double depth = d.dot(fwd);
	const int u = static_cast<int>(std::lround(kW / 2.0 + kF * d.dot(cam.right) / depth));
	const int v = static_cast<int>(std::lround(kH / 2.0 + kF * d.dot(cam.down) / depth));
	ASSERT_(u >= 1 && u < kW - 1 && v >= 1 && v < kH - 1);
	mrpt::img::TColorf c(0, 0, 0);
	for (int dv = -1; dv <= 1; dv++)
	{
		for (int du = -1; du <= 1; du++)
		{
			c.R += im.at<uint8_t>(u + du, v + dv, 0) / 9.0f;
			c.G += im.at<uint8_t>(u + du, v + dv, 1) / 9.0f;
			c.B += im.at<uint8_t>(u + du, v + dv, 2) / 9.0f;
		}
	}
	return c;
}

enum class Mark
{
	Red,
	Blue,
	Other
};

Mark markAt(const mrpt::img::CImage& im, const Camera& cam, const TPoint3D& p)
{
	const auto c = colorAt(im, cam, p);
	if (c.R > 60 && c.R > 2 * c.G && c.R > 2 * c.B)
	{
		return Mark::Red;
	}
	if (c.B > 60 && c.B > 2 * c.G && c.B > 2 * c.R)
	{
		return Mark::Blue;
	}
	return Mark::Other;
}

/** Checks the marks seen at the centers of the image corners (a quarter of
 * the image size each): red top-left and blue top-right, or swapped if the
 * image is seen mirrored. */
void checkCorners(
	const View& view, const std::map<std::string, mrpt::img::CImage>& images, bool mirrored = false)
{
	const auto& im = images.at(view.vehicle);
	const Mark tl = markAt(im, view.cam, view.at(0.125, 0.125));
	const Mark tr = markAt(im, view.cam, view.at(0.875, 0.125));
	const Mark bl = markAt(im, view.cam, view.at(0.125, 0.875));
	const Mark br = markAt(im, view.cam, view.at(0.875, 0.875));
	std::cout << view.name << (mirrored ? " (mirrored)" : "")
			  << ": corner marks (0=red, 1=blue, 2=other) TL=" << static_cast<int>(tl)
			  << " TR=" << static_cast<int>(tr) << " BL=" << static_cast<int>(bl)
			  << " BR=" << static_cast<int>(br) << "\n";
	EXPECT_TRUE(tl == (mirrored ? Mark::Blue : Mark::Red));
	EXPECT_TRUE(tr == (mirrored ? Mark::Red : Mark::Blue));
	EXPECT_TRUE(bl == Mark::Other);
	EXPECT_TRUE(br == Mark::Other);
}

/** Checks that the normal map quadrants tilted towards the light (towards the
 * image top, right, left or bottom, as made by makeNormalMapTextures()) are
 * brighter than those tilted away from it. */
void checkRelief(
	const View& view, const std::map<std::string, mrpt::img::CImage>& images,
	const TVector3D& toLight)
{
	const auto& im = images.at(view.vehicle);
	const auto gray = [&](double fr, double fd)
	{
		const auto c = colorAt(im, view.cam, view.at(fr, fd));
		return (c.R + c.G + c.B) / 3;
	};
	const double up = gray(0.25, 0.25);
	const double right = gray(0.75, 0.25);
	const double left = gray(0.25, 0.75);
	const double down = gray(0.75, 0.75);
	std::cout << view.name << ": relief gray levels up=" << up << " down=" << down
			  << " right=" << right << " left=" << left << "\n";
	const auto brighterTowards = [&](double a, double b, const TVector3D& dirA)
	{
		const double towardsLight = dirA.unitarize().dot(toLight);
		if (towardsLight > 0.1)
		{
			EXPECT_GT(a - b, 20);
		}
		else if (towardsLight < -0.1)
		{
			EXPECT_GT(b - a, 20);
		}
	};
	brighterTowards(up, down, view.imgTopLeft - view.imgBottomLeft);
	brighterTowards(right, left, view.imgTopRight - view.imgTopLeft);
}
}  // namespace

int main()
{
	try
	{
		const std::string tex = makeTexture();
		// Default culling (BACK):
		const auto images = getImages(worldXml(tex));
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
		for (const auto& view : {kWallFromMinusX, kWallFromPlusX, kFloor, kElevationMap})
		{
			checkCorners(view, images);
		}

		// FRONT culling shows the far side of the wall, mirrored:
		const auto front = getImages(worldXml(tex, {}, "<cull_face>FRONT</cull_face>"));
		EXPECT_TRUE(front.size() == 4);
		checkCorners(kWallFromMinusX, front, true);
		checkCorners(kWallFromPlusX, front, true);

		// Normal map relief, without shadows, lit from azimuth 60 deg and
		// elevation 45 deg, so tilts along both image axes change the lighting
		// of the floor:
		const auto [white, normals] = makeNormalMapTextures();
		const std::string normalMapTag = "<normal_map>" + normals + "</normal_map>";
		const auto relief = getImages(worldXml(
			white,
			"<lights><enable_shadows>false</enable_shadows><light_azimuth_deg>60</"
			"light_azimuth_deg><light_elevation_deg>45</light_elevation_deg></lights>",
			normalMapTag, normalMapTag));
		EXPECT_TRUE(relief.size() == 4);
		const double az = mrpt::DEG2RAD(60.0);
		const double el = mrpt::DEG2RAD(45.0);
		const TVector3D toLight(
			std::cos(az) * std::cos(el), std::sin(az) * std::cos(el), std::sin(el));
		for (const auto& view : {kWallFromMinusX, kWallFromPlusX, kFloor})
		{
			checkRelief(view, relief, toLight);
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
