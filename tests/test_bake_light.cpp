/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/viz/TLightParameters.h>

#include <iostream>

#include "test_utils.h"

#if !defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
int main()
{
	std::cout << "[SKIPPED] Precomputed light needs a newer MRPT version\n";
	return 0;
}
#else

#include <mrpt/obs/CObservationImage.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CBox.h>
#include <mrpt/viz/CTexturedPlane.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>

#include <array>
#include <atomic>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "../mvsim-bake-light/LightBaker.h"

using mrpt::math::TPoint3D;
using mrpt::math::TPoint3Df;
using mrpt::math::TVector3Df;
using mrpt::viz::CIrradianceVolume;
using mrpt::viz::TLight;

int g_failures = 0;

namespace
{
mrpt::viz::CBox::Ptr addBox(
	mrpt::viz::Scene& scene, const TPoint3D& a, const TPoint3D& b, uint8_t gray)
{
	auto box = mrpt::viz::CBox::Create(a, b);
	box->setColor_u8(gray, gray, gray);
	box->enableBoxBorder(false);
	scene.insert(box);
	return box;
}

/** Six boxes around the inner volume (0,0,0)-(4,3,2.5), or five without the
 * ceiling. */
void addRoom(mrpt::viz::Scene& scene, uint8_t gray, bool ceiling, float emitted = 0)
{
	const double t = 0.2;
	std::vector<mrpt::viz::CBox::Ptr> walls = {
		addBox(scene, {-t, -t, -t}, {4 + t, 3 + t, 0}, gray),
		addBox(scene, {-t, -t, 0}, {0, 3 + t, 2.5}, gray),
		addBox(scene, {4, -t, 0}, {4 + t, 3 + t, 2.5}, gray),
		addBox(scene, {0, -t, 0}, {4, 0, 2.5}, gray),
		addBox(scene, {0, 3, 0}, {4, 3 + t, 2.5}, gray)};
	if (ceiling)
	{
		walls.push_back(addBox(scene, {-t, -t, 2.5}, {4 + t, 3 + t, 2.5 + t}, gray));
	}
	for (auto& w : walls)
	{
		w->materialEmissive({emitted, emitted, emitted});
	}
}

mvsim_bake_light::BakeOptions defaultOptions()
{
	mvsim_bake_light::BakeOptions o;
	o.bounds = mrpt::math::TBoundingBox({0, 0, 0}, {4, 3, 2.5});
	o.step = 0.25f;
	o.rays = 512;
	return o;
}

mrpt::viz::Scene::Ptr emptyScene()
{
	auto scene = mrpt::viz::Scene::Create();
	scene->getViewport()->lightParameters().lights.clear();
	return scene;
}

float lightAt(const CIrradianceVolume& v, const TPoint3Df& p, const TVector3Df& normal)
{
	const auto l = v.lightAt(p, normal);
	EXPECT_TRUE(l.has_value());
	return l ? l->G : -1.0f;
}

void test_open_sky()
{
	const auto scene = emptyScene();
	addBox(*scene, {-50, -50, -1}, {50, 50, 0}, 0);	 // A black ground
	auto o = defaultOptions();
	o.skyZenith = o.skyHorizon = {0.2f, 0.5f, 0.8f};
	const auto v = mvsim_bake_light::bake(*scene->getViewport(), o);

	const TPoint3Df p(2.0f, 1.5f, 1.0f);
	const auto up = v->lightAt(p, {0, 0, 1});
	EXPECT_TRUE(up.has_value());
	if (up)
	{
		EXPECT_NEAR(up->R, 0.2, 0.01);
		EXPECT_NEAR(up->G, 0.5, 0.02);
		EXPECT_NEAR(up->B, 0.8, 0.03);
	}
	// A wall sees half of the sky:
	EXPECT_NEAR(lightAt(*v, p, {1, 0, 0}), 0.25, 0.02);
}

void test_closed_room()
{
	// If all the surfaces of a closed room emit L and reflect a fraction k, the
	// light is L/(1-k) everywhere:
	const auto scene = emptyScene();
	const uint8_t gray = 128;
	const double k = gray / 255.0;
	addRoom(*scene, gray, true, 0.1f);
	auto o = defaultOptions();
	o.bounces = 10;
	o.rays = o.maxRays = 4096;
	o.skyZenith = o.skyHorizon = {10.0f, 10.0f, 10.0f};	 // Out of the room
	const auto v = mvsim_bake_light::bake(*scene->getViewport(), o);
	const double expected = 0.1 / (1 - k);
	for (const auto& [p, n] : std::vector<std::pair<TPoint3Df, TVector3Df>>{
			 {{2.0f, 1.5f, 0.0f}, {0, 0, 1}},
			 {{2.0f, 1.5f, 2.5f}, {0, 0, -1}},
			 {{0.0f, 0.1f, 0.1f}, {1, 0, 0}},
			 {{3.9f, 3.0f, 2.4f}, {0, -1, 0}}})
	{
		EXPECT_NEAR(lightAt(*v, p, n), expected, 0.01 * expected);
	}
}

void test_sun_reflections()
{
	// The sun, vertical, on a white floor. Its direct light is not in the volume,
	// only the one that comes back from the floor.
	const auto scene = emptyScene();
	addBox(*scene, {-200, -200, -1}, {200, 200, 0}, 128);
	scene->getViewport()->lightParameters().lights = {
		TLight::Directional({0, 0, -1}, {1.0f, 1.0f, 1.0f}, 3.0f)};
	auto o = defaultOptions();
	o.skyZenith = o.skyHorizon = {0, 0, 0};
	const auto v = mvsim_bake_light::bake(*scene->getViewport(), o);
	const TPoint3Df p(2.0f, 1.5f, 1.0f);
	const double fromFloor = 3.0 * 128 / 255.0;
	EXPECT_NEAR(lightAt(*v, p, {0, 0, -1}), fromFloor, 0.03 * fromFloor);
	EXPECT_NEAR(lightAt(*v, p, {1, 0, 0}), 0.5 * fromFloor, 0.03 * fromFloor);
	EXPECT_NEAR(lightAt(*v, p, {0, 0, 1}), 0, 0.03);
}

void test_walls()
{
	// A bright room next to a dark one, with a thin wall between them:
	const auto scene = emptyScene();
	addRoom(*scene, 200, true);
	addBox(*scene, {2.0, 0, 0}, {2.05, 3, 2.5}, 200);
	scene->getViewport()->lightParameters().lights = {TLight::PointLight({1.0f, 1.5f, 1.2f})};
	const auto v = mvsim_bake_light::bake(*scene->getViewport(), defaultOptions());
	float darkest = 1000;
	float brightest = 0;
	for (float y = 0.2f; y < 2.9f; y += 0.1f)
	{
		for (float z = 0.2f; z < 2.4f; z += 0.1f)
		{
			darkest = std::min(darkest, lightAt(*v, {2.0f, y, z}, {-1, 0, 0}));
			brightest = std::max(brightest, lightAt(*v, {2.05f, y, z}, {1, 0, 0}));
		}
	}
	std::cout << "Both sides of a wall: " << darkest << " or more, and " << brightest
			  << " or less\n";
	EXPECT_GT(darkest, 0.05);
	EXPECT_NEAR(brightest, 0, 1e-3);
}

void test_lamp_models()
{
	// A model around a light, which does not cast shadows, does not hide it:
	std::array<float, 2> light{};
	for (const bool castShadows : {false, true})
	{
		const auto scene = emptyScene();
		addRoom(*scene, 128, true);
		addBox(*scene, {1.9, 1.4, 1.9}, {2.1, 1.6, 2.1}, 200)->castShadows(castShadows);
		scene->getViewport()->lightParameters().lights = {TLight::PointLight({2.0f, 1.5f, 2.0f})};
		auto o = defaultOptions();
		o.skyZenith = o.skyHorizon = {0, 0, 0};
		const auto v = mvsim_bake_light::bake(*scene->getViewport(), o);
		light[castShadows ? 1 : 0] = lightAt(*v, {2.0f, 1.5f, 0.0f}, {0, 0, 1});
	}
	std::cout << "Lamp model without and with shadows: " << light[0] << ", " << light[1] << "\n";
	EXPECT_GT(light[0], 0.05);
	EXPECT_NEAR(light[1], 0, 1e-3);
}

void test_opaque_textures()
{
	// The alpha channel of a texture is ignored in opaque objects:
	const auto scene = emptyScene();
	mrpt::img::CImage texture(8, 8, mrpt::img::CH_RGBA);
	texture.filledRectangle({0, 0}, {7, 7}, mrpt::img::TColor(100, 100, 100, 20));
	auto roof = mrpt::viz::CTexturedPlane::Create(-50, 50, -50, 50);
	roof->setLocation(0, 0, 3);
	roof->assignImage(texture);
	roof->setAlphaMode(mrpt::viz::TAlphaMode::Opaque);
	roof->enableLighting(true);
	scene->insert(roof);
	auto o = defaultOptions();
	o.skyZenith = o.skyHorizon = {1, 1, 1};
	const auto v = mvsim_bake_light::bake(*scene->getViewport(), o);
	EXPECT_LT(lightAt(*v, {2.0f, 1.5f, 1.0f}, {0, 0, 1}), 0.4);
}

void test_invalid_grids()
{
	const auto scene = emptyScene();
	addRoom(*scene, 200, false);
	for (const float step : {1e-30f, 1e-3f})
	{
		auto o = defaultOptions();
		o.step = step;
		std::string error;
		try
		{
			mvsim_bake_light::bake(*scene->getViewport(), o);
		}
		catch (const std::exception& e)
		{
			error = e.what();
		}
		EXPECT_TRUE(error.find("Too many probes") != std::string::npos);
	}
}

void test_solids()
{
	const auto scene = emptyScene();
	addBox(*scene, {1, 1, 0.5}, {3, 2, 1.5}, 200);
	const auto v = mvsim_bake_light::bake(*scene->getViewport(), defaultOptions());
	int numWrong = 0;
	const auto& [nx, ny, nz] = v->size();
	for (size_t iz = 0; iz < nz; iz++)
	{
		for (size_t iy = 0; iy < ny; iy++)
		{
			for (size_t ix = 0; ix < nx; ix++)
			{
				const auto p = v->probePosition(ix, iy, iz);
				const bool inside =
					p.x > 1 && p.x < 3 && p.y > 1 && p.y < 2 && p.z > 0.5f && p.z < 1.5f;
				numWrong += v->probe(ix, iy, iz).valid == inside ? 1 : 0;
			}
		}
	}
	EXPECT_TRUE(numWrong == 0);
}

void test_threads()
{
	const auto scene = emptyScene();
	addRoom(*scene, 200, false);
	auto o = defaultOptions();
	o.rays = 64;
	o.threads = 1;
	const auto a = mvsim_bake_light::bake(*scene->getViewport(), o);
	o.threads = 7;
	const auto b = mvsim_bake_light::bake(*scene->getViewport(), o);
	bool same = a->size() == b->size();
	for (size_t i = 0; same && i < a->probes().size(); i++)
	{
		same = a->probes()[i].light == b->probes()[i].light;
	}
	EXPECT_TRUE(same);
}

/** A room with a camera, lit by the sun through a window in its ceiling */
std::string writeWorld(const std::string& path, const std::string& volumeFile, double sun)
{
	std::ofstream f(path);
	f << R"(<mvsim_world version="1.0">
  <lights>
    <light_azimuth_deg>30</light_azimuth_deg><light_elevation_deg>60</light_elevation_deg>
    <light_ambient>0.1</light_ambient><light_diffuse>)"
	  << sun << R"(</light_diffuse>
    <irradiance_volume>)"
	  << volumeFile << R"(</irradiance_volume>
  </lights>
  <element class="horizontal_plane"><x_min>-3</x_min><x_max>5</x_max><y_min>-3</y_min><y_max>3</y_max><z>0</z><color>#c0c0c0</color></element>
  <block name="ceiling"><static>true</static><skip_elevation_adjust/><color>#c0c0c0</color><zmin>2.5</zmin><zmax>2.6</zmax>
    <shape><pt>-3 -3</pt><pt>2 -3</pt><pt>2 3</pt><pt>-3 3</pt></shape><init_pose>0 0 0</init_pose></block>
  <block name="front"><static>true</static><color>#c0c0c0</color><zmin>0</zmin><zmax>2.5</zmax>
    <shape><pt>4.9 -3</pt><pt>5 -3</pt><pt>5 3</pt><pt>4.9 3</pt></shape><init_pose>0 0 0</init_pose></block>
  <block name="left"><static>true</static><color>#c0c0c0</color><zmin>0</zmin><zmax>2.5</zmax>
    <shape><pt>-3 2.9</pt><pt>5 2.9</pt><pt>5 3</pt><pt>-3 3</pt></shape><init_pose>0 0 0</init_pose></block>
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>-2 0 0</init_pose>
    <sensor class="camera" name="cam">
      <pose_3d>0.4 0 1.2 -90 0 -90</pose_3d><sensor_period>0.05</sensor_period>
      <ncols>320</ncols><nrows>240</nrows><cx>160</cx><cy>120</cy><fx>150</fx><fy>150</fy>
    </sensor>
  </vehicle>
</mvsim_world>
)";
	return path;
}

mrpt::img::CImage cameraImage(const std::string& worldFile, std::string* warnings = nullptr)
{
	mvsim::World world;
	world.headless(true);
	world.setMinLoggingLevel(mrpt::system::LVL_WARN);
	std::string log;
	world.logRegisterCallback([&](std::string_view msg, const mrpt::system::VerbosityLevel,
								  std::string_view, const mrpt::Clock::time_point) { log += msg; });
	world.load_from_XML_file(worldFile);

	std::mutex mtx;
	mrpt::obs::CObservationImage::Ptr image;
	world.registerCallbackOnObservation(
		[&](const mvsim::Simulable&, const mrpt::obs::CObservation::Ptr& o)
		{
			if (auto i = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o); i)
			{
				const std::lock_guard<std::mutex> lck(mtx);
				image = i;
			}
		});
	std::atomic_bool stop = false;
	std::thread renderer(
		[&]
		{
			while (!stop && !world.simulator_must_close())
			{
				world.internalGraphicsLoopTasksForSimulation();
				std::this_thread::sleep_for(std::chrono::milliseconds(2));
			}
			world.internalFreeOpenGLResourcesForSimulation();
		});
	for (int i = 0; i < 30 && !image; i++)
	{
		world.run_simulation(0.01);
	}
	stop = true;
	renderer.join();
	if (warnings)
	{
		*warnings = log;
	}
	EXPECT_TRUE(image);
	return image ? image->image.makeDeepCopy() : mrpt::img::CImage();
}

double meanLevel(const mrpt::img::CImage& im, int u0, int v0, int size)
{
	double sum = 0;
	for (int v = v0; v < v0 + size; v++)
	{
		for (int u = u0; u < u0 + size; u++)
		{
			sum += im.at<uint8_t>(u, v, 1);
		}
	}
	return sum / (size * size);
}

/** Volumes in worlds with large coordinates */
void test_render_offset()
{
	const std::string base = mrpt::system::getTempFileName();
	const std::string file = base + ".light";
	const std::string xml = writeWorld(base + ".world.xml", file, 3);
	const std::string xmlUri = writeWorld(base + "_uri.world.xml", "file://" + file, 3);
	CIrradianceVolume volume;
	volume.setGrid({2, 3, 4}, {1.23f, 4.56f, 0.06f}, 0.15f);
	const mrpt::math::TVector3D offset(-1234567.3, -4412345.7, 0);
	for (const double moved : {0.0, 10.0})
	{
		mvsim::World a;
		a.headless(true);
		a.worldRenderOffsetPropose(offset);
		a.load_from_XML_file(xml);
		a.saveIrradianceVolume(volume, file);
		mvsim::World b;
		b.headless(true);
		b.worldRenderOffsetPropose(offset + mrpt::math::TVector3D(moved, 0, 0));
		b.load_from_XML_file(xmlUri);
		const auto loaded = b.irradianceVolume();
		EXPECT_TRUE(loaded != nullptr);
		if (loaded)
		{
			EXPECT_NEAR(loaded->origin().x, 1.23 + moved, 1e-4);
			EXPECT_NEAR(loaded->origin().y, 4.56, 1e-4);
		}
	}
	mrpt::system::deleteFile(file);
	mrpt::system::deleteFile(xml);
	mrpt::system::deleteFile(xmlUri);
}

/** Relative paths are those of the file with the tag, also in included files */
void test_included_file()
{
	const std::string dir = mrpt::system::getTempFileName() + "_dir";
	EXPECT_TRUE(mrpt::system::createDirectory(dir));
	EXPECT_TRUE(mrpt::system::createDirectory(dir + "/sub"));
	const std::string included = dir + "/sub/room.world.xml";
	(void)writeWorld(included, "room.light", 3);
	const std::string xml = dir + "/main.world.xml";
	{
		std::ofstream f(xml);
		f << R"(<mvsim_world version="1.0"><include file="sub/room.world.xml" /></mvsim_world>)";
	}
	CIrradianceVolume volume;
	volume.setGrid({2, 3, 4}, {1.0f, 2.0f, 0.0f}, 0.5f);
	mvsim::World w;
	w.headless(true);
	w.load_from_XML_file(xml);
	const std::string file = w.irradianceVolumeFile();
	EXPECT_TRUE(mrpt::system::pathJoin({dir, "sub", "room.light"}) == file);
	w.saveIrradianceVolume(volume, file);
	EXPECT_TRUE(w.irradianceVolume() != nullptr);
	for (const auto& f : {file, xml, included})
	{
		mrpt::system::deleteFile(f);
	}
}

/** Without network, the world has no precomputed light, but it works */
void test_missing_remote_file()
{
	const std::string url = "http://127.0.0.1:1/missing_test_volume.light";
	const std::string xml = writeWorld(mrpt::system::getTempFileName() + ".world.xml", url, 3);
	mvsim::World w;
	w.headless(true);
	w.load_from_XML_file(xml);
	EXPECT_TRUE(w.irradianceVolumeFile() == url);
	EXPECT_TRUE(w.irradianceVolume() == nullptr);

	const std::string log = xml + ".log";
	const std::string cmd =
		std::string("\"") + MVSIM_BAKE_LIGHT_EXE_PATH + "\" \"" + xml + "\" > \"" + log + "\" 2>&1";
	EXPECT_TRUE(std::system(cmd.c_str()) != 0);
	std::stringstream output;
	output << std::ifstream(log).rdbuf();
	EXPECT_TRUE(output.str().find("use --output to create a new file") != std::string::npos);
	mrpt::system::deleteFile(log);
	mrpt::system::deleteFile(xml);
}

void test_tool()
{
	const std::string base = mrpt::system::getTempFileName();
	const std::string volume = base + ".light";
	const std::string plain = writeWorld(base + "_a.world.xml", "", 3);
	const std::string baked = writeWorld(base + "_b.world.xml", volume, 3);
	const std::string otherSun = writeWorld(base + "_c.world.xml", volume, 2);

	const std::string cmd = std::string("\"") + MVSIM_BAKE_LIGHT_EXE_PATH + "\" \"" + baked +
							"\" --step 0.25 --rays 256 > /dev/null 2>&1";
	EXPECT_TRUE(std::system(cmd.c_str()) == 0);
	CIrradianceVolume v;
	EXPECT_TRUE(v.loadFromFile(volume) && !v.empty());

	// Skip only if off-screen rendering is not available at all:
	bool canRender = true;
	try
	{
		mrpt::opengl::CFBORender probe(16, 16);
	}
	catch (const std::exception& e)
	{
		std::cout << "[SKIPPED] No OpenGL rendering available: " << e.what() << "\n";
		canRender = false;
	}
	if (canRender)
	{
		const auto a = cameraImage(plain);
		std::string warnings;
		const auto b = cameraImage(baked, &warnings);
		EXPECT_TRUE(warnings.find("mvsim-bake-light") == std::string::npos);
		// The side wall: flat without the volume, lighter next to the window with it
		const double farA = meanLevel(a, 20, 100, 10);
		const double nearA = meanLevel(a, 95, 100, 10);
		const double farB = meanLevel(b, 20, 100, 10);
		const double nearB = meanLevel(b, 95, 100, 10);
		std::cout << "Side wall, far from the window and near it: " << farA << ", " << nearA
				  << ". With precomputed light: " << farB << ", " << nearB << "\n";
		EXPECT_NEAR(farA, nearA, 2);
		EXPECT_GT(nearB, farB + 10);

		(void)cameraImage(otherSun, &warnings);
		EXPECT_TRUE(warnings.find("run mvsim-bake-light again") != std::string::npos);
	}

	for (const auto& f : {volume, plain, baked, otherSun})
	{
		mrpt::system::deleteFile(f);
	}
}
}  // namespace

int main()
{
	try
	{
		test_open_sky();
		test_closed_room();
		test_sun_reflections();
		test_walls();
		test_lamp_models();
		test_opaque_textures();
		test_invalid_grids();
		test_solids();
		test_threads();
		test_render_offset();
		test_included_file();
		test_missing_remote_file();
		test_tool();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		return 1;
	}
	if (g_failures)
	{
		std::cerr << g_failures << " failures\n";
		return 1;
	}
	std::cout << "All tests passed\n";
	return 0;
}
#endif
