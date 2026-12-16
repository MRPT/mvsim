/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// 3D LiDAR render modes: in a closed box room, every point of the "cylinder"
// and "cubemap" modes must lie at the analytic range of its ray, and a dome
// LiDAR (rays up to the zenith, cubemap only) must see the whole ceiling.
// Requires off-screen OpenGL rendering (skipped if not available).

#include <mrpt/core/bits_math.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/opengl/CFBORender.h>
#include <mvsim/World.h>

#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <exception>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <string>
#include <string_view>
#include <thread>
#include <tuple>
#include <utility>
#include <vector>

#include "test_utils.h"

int g_failures = 0;

namespace
{
// Room interior: x, y in [-H, H], floor z=0, ceiling z=C. Lidar at z=Z,
// turned YAW so that the walls are not parallel to any render image plane.
constexpr double H = 4.0;
constexpr double C = 3.0;
constexpr double Z = 1.0;
constexpr double YAW = 20.0;  // [deg]

std::string worldXml(const std::string& lidarOptions)
{
	std::ostringstream ss;
	ss << R"(
<mvsim_world version="1.0">
  <simul_timestep>0.01</simul_timestep>
  <block:class name="slab">
    <static>true</static> <intangible>true</intangible> <color>#a0a0a0</color>
  </block:class>
)";
	// Four walls, 0.2 m thick, outside the room interior:
	const double T = H + 0.2;
	const std::vector<std::array<double, 4>> walls = {
		{H, -T, T, T}, {-T, -T, -H, T}, {-T, H, T, T}, {-T, -T, T, -H}};
	for (size_t i = 0; i < walls.size(); i++)
	{
		const auto& w = walls[i];
		ss << "<block class='slab' name='wall" << i << "'><zmin>0</zmin><zmax>" << C + 0.2
		   << "</zmax><shape><pt>" << w[0] << " " << w[1] << "</pt><pt>" << w[2] << " " << w[1]
		   << "</pt><pt>" << w[2] << " " << w[3] << "</pt><pt>" << w[0] << " " << w[3]
		   << "</pt></shape><init_pose>0 0 0</init_pose></block>\n";
	}
	// Floor and ceiling slabs:
	for (const auto& [name, z0, z1] : std::vector<std::tuple<std::string, double, double>>{
			 {"floor", -0.2, 0.0}, {"ceiling", C, C + 0.2}})
	{
		ss << "<block class='slab' name='" << name << "'><zmin>" << z0 << "</zmin><zmax>" << z1
		   << "</zmax><shape><pt>" << -T << " " << -T << "</pt><pt>" << T << " " << -T
		   << "</pt><pt>" << T << " " << T << "</pt><pt>" << -T << " " << T
		   << "</pt></shape><init_pose>0 0 0</init_pose></block>\n";
	}
	ss << R"(
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>0 0 )"
	   << YAW << R"(</init_pose>
    <sensor class="lidar3d" name="lidar">
      <pose_3d>0 0 )"
	   << Z << R"( 0 0 0</pose_3d>
      <sensor_period>0.05</sensor_period>
      <range_std_noise>0</range_std_noise>
      <generate_intensity>false</generate_intensity>
      <min_range>0.2</min_range> <max_range>50</max_range>
      )"
	   << lidarOptions << R"(
    </sensor>
  </vehicle>
</mvsim_world>
)";
	return ss.str();
}

// The first scan of the lidar in a world (nullptr if none). Errors logged by the world (e.g. from
// the render thread) are appended to `errors`, if given.
mrpt::obs::CObservationPointCloud::Ptr getObservation(
	const std::string& xml, std::string* errors = nullptr)
{
	std::mutex errorsMtx;
	mvsim::World world;
	world.headless(true);
	if (errors)
	{
		world.logRegisterCallback(
			[&](std::string_view msg, const mrpt::system::VerbosityLevel level, std::string_view,
				const mrpt::Clock::time_point)
			{
				if (level == mrpt::system::LVL_ERROR)
				{
					std::lock_guard<std::mutex> lck(errorsMtx);
					errors->append(msg);
				}
			});
	}
	world.load_from_XML(xml, ".");

	std::mutex obsMtx;
	mrpt::obs::CObservationPointCloud::Ptr obs;
	world.registerCallbackOnObservation(
		[&](const mvsim::Simulable&, const mrpt::obs::CObservation::Ptr& o)
		{
			if (auto p = std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(o); p)
			{
				std::lock_guard<std::mutex> lck(obsMtx);
				obs = p;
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
		if (obs)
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
	return obs;
}

// Range from the lidar to the room along a unit direction:
double roomRange(double dx, double dy, double dz)
{
	double t = std::numeric_limits<double>::infinity();
	for (const auto& [d, wall] : std::vector<std::pair<double, double>>{{dx, H}, {dy, H}})
	{
		if (std::abs(d) > 1e-9)
		{
			t = std::min(t, wall / std::abs(d));
		}
	}
	if (dz > 1e-9)
	{
		t = std::min(t, (C - Z) / dz);
	}
	else if (dz < -1e-9)
	{
		t = std::min(t, Z / -dz);
	}
	return t;
}

struct Stats
{
	size_t n = 0;
	double median = 0;	//!< range errors [m]
	double p99 = 0;
	double maxElevationError = 0;  //!< vs the ring angle [deg]
	double maxElevation = -90;	//!< of all points [deg]
};

Stats checkAgainstRoom(
	const mrpt::obs::CObservationPointCloud& obs, const std::vector<double>& ringAnglesDeg)
{
	const auto* pts = dynamic_cast<const mrpt::maps::CGenericPointsMap*>(obs.pointcloud.get());
	ASSERT_(pts);
	const auto* rings =
		pts->getPointsBufferRef_uint16_field(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID);
	ASSERT_(rings);

	Stats s;
	std::vector<double> errs;
	int worst = 0;

	for (size_t i = 0; i < pts->size(); i++)
	{
		float x = 0;
		float y = 0;
		float z = 0;
		pts->getPoint(i, x, y, z);
		const double r = std::sqrt(x * x + y * y + z * z);
		const double el = std::asin(z / r);
		const double ringEl = mrpt::DEG2RAD(ringAnglesDeg.at((*rings)[i]));
		s.maxElevationError = std::max(s.maxElevationError, std::abs(mrpt::RAD2DEG(el - ringEl)));
		s.maxElevation = std::max(s.maxElevation, mrpt::RAD2DEG(el));
		// The ideal ray of this point: its own azimuth, its ring elevation
		const double az = std::atan2(y, x) + mrpt::DEG2RAD(YAW);
		const double e = std::abs(
			r - roomRange(
					std::cos(ringEl) * std::cos(az), std::cos(ringEl) * std::sin(az),
					std::sin(ringEl)));
		errs.push_back(e);
		if (e > 0.05 && worst++ < 5)
		{
			std::cout << "  ring " << (*rings)[i] << " (" << ringAnglesDeg.at((*rings)[i])
					  << " deg), azimuth " << mrpt::RAD2DEG(az) << " deg: range " << r
					  << " m, error " << e << " m\n";
		}
	}
	s.n = errs.size();
	if (!errs.empty())
	{
		std::sort(errs.begin(), errs.end());
		s.median = errs[errs.size() / 2];
		s.p99 = errs[std::min(errs.size() - 1, errs.size() * 99 / 100)];
	}
	return s;
}

std::string anglesStr(const std::vector<double>& a)
{
	std::ostringstream ss;
	for (const double v : a)
	{
		ss << v << " ";
	}
	return ss.str();
}
}  // namespace

int main()
{
	try
	{
		// Skip only if off-screen rendering is not available at all:
		try
		{
			mrpt::opengl::CFBORender probe(16, 16);
		}
		catch (const std::exception& e)
		{
			std::cout << "[SKIPPED] No OpenGL rendering available: " << e.what() << "\n";
			return 0;
		}

		constexpr int nHorz = 360;

		// 1) A +-30 deg lidar and an all-downward one (clear of the robot body), both modes: all
		// rays hit the room
		std::vector<double> ring30;
		std::vector<double> ringDown;
		for (int i = 0; i < 16; i++)
		{
			ring30.push_back(-30.0 + 4.0 * i);
			ringDown.push_back(-44.0 + 2.0 * i);
		}
		for (const auto& rings : {ring30, ringDown})
		{
			for (const std::string mode : {"cylinder", "cubemap"})
			{
				const auto obs = getObservation(worldXml(
					"<render_mode>" + mode + "</render_mode><vert_nrays>16</vert_nrays>" +
					"<vertical_ray_angles>" + anglesStr(rings) + "</vertical_ray_angles>" +
					"<horz_nrays>" + std::to_string(nHorz) + "</horz_nrays>"));
				EXPECT_TRUE(obs != nullptr);
				if (!obs)
				{
					continue;
				}
				const auto s = checkAgainstRoom(*obs, rings);
				std::cout << mode << ", rings from " << rings.front() << " deg: " << s.n
						  << " points, range error median " << s.median << " m, p99 " << s.p99
						  << " m, max elevation error " << s.maxElevationError << " deg\n";
				EXPECT_TRUE(s.n == rings.size() * nHorz);
				EXPECT_LT(s.median, 0.002);
				// The largest errors: the floor seen at grazing angles next to the walls
				EXPECT_LT(s.p99, 0.08);
				EXPECT_LT(s.maxElevationError, 0.01);
			}
		}

		// 2) A dome lidar, up to 1 deg from the zenith (cubemap only)
		std::vector<double> dome;
		for (int i = 0; i < 45; i++)
		{
			dome.push_back(1.0 + 2.0 * i);
		}
		const auto obs = getObservation(worldXml(
			"<render_mode>cubemap</render_mode><vert_nrays>45</vert_nrays>"
			"<vertical_ray_angles>" +
			anglesStr(dome) + "</vertical_ray_angles><horz_nrays>" + std::to_string(nHorz) +
			"</horz_nrays>"));
		EXPECT_TRUE(obs != nullptr);
		if (obs)
		{
			const auto s = checkAgainstRoom(*obs, dome);
			std::cout << "dome: " << s.n << " points, range error median " << s.median << " m, p99 "
					  << s.p99 << " m, max elevation error " << s.maxElevationError
					  << " deg, highest point " << s.maxElevation << " deg\n";
			EXPECT_TRUE(s.n == dome.size() * nHorz);
			EXPECT_LT(s.median, 0.002);
			EXPECT_LT(s.p99, 0.01);
			EXPECT_LT(s.maxElevationError, 0.01);
			EXPECT_GT(s.maxElevation, 88.5);
		}

		// 3) Render limits: the cylinder mode refuses rays close to the zenith, and the cubemap
		// mode too large faces (rings too close). The world loads (it may be used for offline ray
		// tracing only), but its first scan fails.
		for (const auto& [lidarOptions, expectedError] :
			 std::vector<std::pair<std::string, std::string>>{
				 {"<vert_nrays>45</vert_nrays><vertical_ray_angles>" + anglesStr(dome) +
					  "</vertical_ray_angles><horz_nrays>360</horz_nrays>",
				  "need <render_mode>cubemap</render_mode>"},
				 {"<render_mode>cubemap</render_mode><vert_nrays>2</vert_nrays>"
				  "<vertical_ray_angles>0 0.01</vertical_ray_angles><horz_nrays>180</horz_nrays>",
				  "cubemap faces of"}})
		{
			std::string errors;
			const auto refusedObs = getObservation(worldXml(lidarOptions), &errors);
			EXPECT_TRUE(refusedObs == nullptr);
			EXPECT_TRUE(errors.find(expectedError) != std::string::npos);
		}
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		return 1;
	}
	if (g_failures != 0)
	{
		std::cerr << g_failures << " failure(s)\n";
		return 1;
	}
	std::cout << "All tests passed.\n";
	return 0;
}
