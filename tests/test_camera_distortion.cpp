/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Camera image options. With plumb_bob lens distortion, objects must appear
// where the distorted pinhole model projects them. Also pixel noise, and high
// dynamic range images. Requires off-screen OpenGL rendering (skipped if not
// available).

#include <mrpt/img/camera_geometry.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/version.h>
#include <mvsim/Sensors/CameraSensor.h>
#include <mvsim/World.h>

#include <atomic>
#include <cmath>
#include <exception>
#include <iostream>
#include <mutex>
#include <string>
#include <thread>

#include "test_utils.h"

int g_failures = 0;

namespace
{
// Camera 2 m above the ground at x=3, looking down; a red square on the
// ground near a corner of the image.
std::string worldXml(const std::string& distortion, const std::string& lights = "")
{
	return R"(
<mvsim_world version="1.0">
  <simul_timestep>0.01</simul_timestep>
  <lights>)" +
		   lights + R"(</lights>
  <element class="horizontal_plane">
    <cutout>-20 -20 20 20</cutout>
    <color>#808080</color>
  </element>
  <block name="mark">
    <static>true</static> <zmin>0</zmin> <zmax>0.002</zmax>
    <color>#ff0000</color>
    <shape><pt>-0.08 -0.08</pt><pt>0.08 -0.08</pt><pt>0.08 0.08</pt><pt>-0.08 0.08</pt></shape>
    <init_pose>2.4 -1.0 0</init_pose>
  </block>
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>0 0 0</init_pose>
    <sensor class="camera" name="cam">
      <pose_3d>3.0 0.0 2.0 -90.0 0.0 180.0</pose_3d>
      <sensor_period>0.05</sensor_period>
      <ncols>160</ncols> <nrows>120</nrows>
      <cx>80</cx> <cy>60</cy> <fx>80</fx> <fy>80</fy>
      <clip_min>0.01</clip_min> <clip_max>100</clip_max>
      <preview_win_visible>false</preview_win_visible>
      )" + distortion +
		   R"(
    </sensor>
  </vehicle>
</mvsim_world>
)";
}

[[maybe_unused]] mrpt::obs::CObservationImage::Ptr getImage(const std::string& xml)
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
	std::exception_ptr renderError;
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
			catch (...)
			{
				renderError = std::current_exception();
				stop = true;
			}
		});
	for (int i = 0; i < 30 && !stop && !world.simulator_must_close(); i++)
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
	if (renderError)
	{
		std::rethrow_exception(renderError);
	}
	std::lock_guard<std::mutex> lck(obsMtx);
	return img;
}

/** Centroid of the red pixels */
[[maybe_unused]] std::optional<mrpt::img::TPixelCoordf> redCentroid(const mrpt::img::CImage& im)
{
	double su = 0;
	double sv = 0;
	size_t n = 0;
	for (int v = 0; v < static_cast<int>(im.getHeight()); v++)
	{
		for (int u = 0; u < static_cast<int>(im.getWidth()); u++)
		{
			const int r = im.at<uint8_t>(u, v, 0);
			const int g = im.at<uint8_t>(u, v, 1);
			const int b = im.at<uint8_t>(u, v, 2);
			if (r > g + 80 && r > b + 80)
			{
				su += u;
				sv += v;
				n++;
			}
		}
	}
	if (n == 0)
	{
		return {};
	}
	return mrpt::img::TPixelCoordf(static_cast<float>(su / n), static_cast<float>(sv / n));
}
/** Whether loading the world with these camera options throws an error
 * containing `msg` */
bool loadFails(const std::string& cameraOptions, const std::string& msg)
{
	try
	{
		mvsim::World w;
		w.headless(true);
		w.load_from_XML(worldXml(cameraOptions));
	}
	catch (const std::exception& e)
	{
		return std::string(e.what()).find(msg) != std::string::npos;
	}
	return false;
}

/** Mean green level around the image center, where there is only ground */
[[maybe_unused]] double groundLevel(const mrpt::obs::CObservationImage::Ptr& obs)
{
	if (!obs)
	{
		return -1;
	}
	double sum = 0;
	for (int v = 50; v < 70; v++)
	{
		for (int u = 70; u < 90; u++)
		{
			sum += obs->image.at<uint8_t>(u, v, 1);
		}
	}
	return sum / 400;
}

[[maybe_unused]] double srgbDecode(double level)
{
	const double c = level / 255.0;
	return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
}

[[maybe_unused]] void test_hdr_images()
{
	if (!mvsim::CameraHDROptions::supported())
	{
		std::cout << "[SKIPPED] HDR images need a newer MRPT version\n";
		return;
	}
	// The ground is brighter than white:
	const std::string sun = "<light_diffuse>8</light_diffuse>";
	EXPECT_NEAR(groundLevel(getImage(worldXml("", sun))), 255, 0.1);

	// Automatic exposure: the average becomes the key, 0.24, and then goes
	// through the filmic curve.
	const double autoLevel = groundLevel(getImage(worldXml("<hdr>true</hdr>", sun)));
	EXPECT_NEAR(srgbDecode(autoLevel), 1 - std::exp(-1.25 * 0.24), 0.02);

	// Manual exposure: one stop is twice the light.
	const std::string manual =
		"<hdr>true</hdr><hdr_auto_exposure>false</hdr_auto_exposure>"
		"<hdr_tone_curve>clip</hdr_tone_curve><hdr_glow>0</hdr_glow>";
	const auto withEV = [&](const std::string& ev)
	{
		return groundLevel(
			getImage(worldXml(manual + "<hdr_exposure_ev>" + ev + "</hdr_exposure_ev>", sun)));
	};
	const double e4 = withEV("-4");
	const double e5 = withEV("-5");
	std::cout << "HDR ground levels: automatic: " << autoLevel << ", -4 EV: " << e4
			  << ", -5 EV: " << e5 << "\n";
	EXPECT_GT(e5, 10);
	EXPECT_NEAR(srgbDecode(e4) / srgbDecode(e5), 2.0, 0.05);
}

/** Number of pixels that are a mix of the red square and the ground */
[[maybe_unused]] int countMixedPixels(const mrpt::obs::CObservationImage::Ptr& obs)
{
	int n = 0;
	for (int v = 0; obs && v < static_cast<int>(obs->image.getHeight()); v++)
	{
		for (int u = 0; u < static_cast<int>(obs->image.getWidth()); u++)
		{
			// Red over green: 1 for the ground, and much more for the square
			const double r = srgbDecode(obs->image.at<uint8_t>(u, v, 0));
			const double g = srgbDecode(obs->image.at<uint8_t>(u, v, 1));
			n += (r > 1.2 * g && g > 0.1 * r) ? 1 : 0;
		}
	}
	return obs ? n : -1;
}

[[maybe_unused]] void test_antialiasing()
{
	if (!mvsim::CameraDistortionOptions::antialiasingSupported())
	{
		std::cout << "[SKIPPED] Antialiasing needs a newer MRPT version\n";
		return;
	}
	const int none =
		countMixedPixels(getImage(worldXml("<antialiasing_samples>1</antialiasing_samples>")));
	const int smooth =
		countMixedPixels(getImage(worldXml("<antialiasing_samples>4</antialiasing_samples>")));
	const int byDefault = countMixedPixels(getImage(worldXml("")));
	std::cout << "Pixels at edges: " << smooth << " with antialiasing, " << none << " without\n";
	EXPECT_TRUE(none == 0);
	EXPECT_GT(smooth, 5);
	EXPECT_TRUE(byDefault == smooth);
}

void test_shadow_distance()
{
	mvsim::World world;
	world.headless(true);

	// An invalid distance is rejected, and forgotten:
	bool failed = false;
	try
	{
		world.load_from_XML(
			worldXml(
				"",
				"<shadow_max_distance>-1</shadow_max_distance>"
				"<sensor_shadow_max_distance>-1</sensor_shadow_max_distance>"),
			".");
	}
	catch (const std::exception&)
	{
		failed = true;
	}
	EXPECT_TRUE(failed);
	EXPECT_NEAR(world.sensor_shadow_max_distance(), 0, 1e-6);

	world.load_from_XML(
		worldXml("", "<sensor_shadow_max_distance>15</sensor_shadow_max_distance>"), ".");

	// The settings for camera sensors are temporary:
	auto scene = mrpt::viz::Scene::Create();
	auto& lp = scene->getViewport()->lightParameters();
	lp.shadow_max_distance = 50;
	{
		mvsim::ViewportShadowSettingsGuard guard(*scene->getViewport());
		guard.useCameraSensorSettings(world);
		EXPECT_NEAR(lp.shadow_max_distance, 15, 1e-6);
	}
	EXPECT_NEAR(lp.shadow_max_distance, 50, 1e-6);
}
}  // namespace

int main()
{
	// Invalid values are rejected:
	EXPECT_TRUE(loadFails("<distortion_model>fisheye</distortion_model>", "must be 'none'"));
	EXPECT_TRUE(loadFails("<k1>nan</k1>", "must be finite"));
	EXPECT_TRUE(loadFails("<image_noise_std>inf</image_noise_std>", "non-negative"));
	EXPECT_TRUE(loadFails("<image_noise_std>-1</image_noise_std>", "non-negative"));
	EXPECT_TRUE(loadFails("<hdr_auto_key>0</hdr_auto_key>", "positive"));
	EXPECT_TRUE(loadFails("<hdr_auto_min_ev>6</hdr_auto_min_ev>", "increasing order"));
	EXPECT_TRUE(loadFails("<hdr_glow>1.1</hdr_glow>", "between 0 and 1"));
	EXPECT_TRUE(loadFails("<hdr_tone_curve>aces</hdr_tone_curve>", "'filmic' or 'clip'"));
	EXPECT_TRUE(loadFails("<antialiasing_samples>-1</antialiasing_samples>", "between 0 and 64"));

	try
	{
		test_shadow_distance();

		const std::string distortion = R"(
      <distortion_model>plumb_bob</distortion_model>
      <k1>-0.3</k1> <k2>0.05</k2> <p1>0.002</p1> <p2>-0.001</p2>)";

		// Skip only if off-screen rendering is not available at all:
		try
		{
			mrpt::opengl::CFBORender probe(16, 16);
		}
		catch (const std::exception& e)
		{
			std::cout << "[SKIPPED] No OpenGL rendering available: " << e.what() << "\n";
			return g_failures ? 1 : 0;
		}

		const auto obs = getImage(worldXml(distortion));
		EXPECT_TRUE(obs != nullptr);
		if (!obs)
		{
			return 1;
		}
		EXPECT_TRUE(obs->image.getWidth() == 160U && obs->image.getHeight() == 120U);
		EXPECT_TRUE(obs->cameraParams.distortion == mrpt::img::DistortionModel::plumb_bob);

		// Top face center of the mark, in the camera frame (+X right = -y
		// world, +Y down = -x world, +Z = down):
		const mrpt::math::TPoint3D ptCam(1.0, 0.6, 2.0 - 0.002);
		mrpt::img::TPixelCoordf expected;
		mrpt::img::camera_geometry::projectPoint_with_distortion(
			ptCam, obs->cameraParams, expected);
		auto ideal = obs->cameraParams;
		ideal.distortion = mrpt::img::DistortionModel::none;
		mrpt::img::TPixelCoordf expectedNoDist;
		mrpt::img::camera_geometry::projectPoint_with_distortion(ptCam, ideal, expectedNoDist);

		const auto c = redCentroid(obs->image);
		EXPECT_TRUE(c.has_value());
		if (c)
		{
			std::cout << "Red mark at (" << c->x << "," << c->y << "), expected (" << expected.x
					  << "," << expected.y << "), without distortion (" << expectedNoDist.x << ","
					  << expectedNoDist.y << ")\n";
			// Within half a pixel: the image follows the camera_info pixel convention
			EXPECT_NEAR(c->x, expected.x, 0.5);
			EXPECT_NEAR(c->y, expected.y, 0.5);
			// The test is only meaningful if distortion moves it clearly:
			EXPECT_GT(
				std::hypot(expected.x - expectedNoDist.x, expected.y - expectedNoDist.y), 3.0);
		}

		// Image noise:
		const auto noisy = getImage(worldXml("<image_noise_std>10</image_noise_std>"));
		const auto clean = getImage(worldXml(""));
		EXPECT_TRUE(noisy && clean);
		if (noisy && clean)
		{
			double sumSq = 0;
			const int u0 = 10;
			for (int v = 10; v < 30; v++)
			{
				for (int u = u0; u < u0 + 20; u++)
				{
					const double d = static_cast<double>(noisy->image.at<uint8_t>(u, v, 1)) -
									 clean->image.at<uint8_t>(u, v, 1);
					sumSq += d * d;
				}
			}
			const double stdDev = std::sqrt(sumSq / 400.0);
			std::cout << "Noise std: " << stdDev << " (expected ~10)\n";
			EXPECT_NEAR(stdDev, 10.0, 2.0);
		}

		test_hdr_images();
		test_antialiasing();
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
