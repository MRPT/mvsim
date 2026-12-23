/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Terrain steps higher than a wheel can climb block a vehicle, also on a
// ramp, but a long vehicle driving up a uniform ramp must not be stopped or
// pushed aside: its chassis corners are high above the mean wheel height, but
// not above the ground plane under them. Walls taller than the chassis also
// block it. A two-wheel robot crossing a ramp follows its height. A vehicle
// below the terrain surface (e.g. created at z=0 on higher ground) goes back
// onto it.

#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>

#include <algorithm>
#include <cmath>
#include <iostream>
#include <string>

#include "test_utils.h"

int g_failures = 0;

namespace
{
// Terrain: 1 m cells at height `base`, rising along +x by `slope` per meter
// for x > 0; plus a vertical wall of `wallHeight` meters at x >= wallX.
std::string terrainMatrix(double slope, double wallX, double wallHeight, double base = 0)
{
	std::string matrix;
	const int nx = 80;
	const int ny = 20;
	for (int i = 0; i < nx; i++)
	{
		const double x = i - 20.0;
		double z = base + (x > 0 ? slope * x : 0.0);
		if (x >= wallX)
		{
			z += wallHeight;
		}
		for (int j = 0; j < ny; j++)
		{
			matrix += std::to_string(z) + (j + 1 < ny ? " " : "");
		}
		matrix += (i + 1 < nx ? ";" : "");
	}
	return matrix;
}

struct Result
{
	double x = 0;
	double y = 0;
	double z = 0;
	double yawDeg = 0;
};

// A long vehicle (chassis corners 2.7 m ahead and behind its origin):
const char* LONG_VEHICLE = R"(
    <dynamics class="differential_4_wheels">
      <lf_wheel pos="1.7  0.9" mass="6.0" width="0.3" diameter="0.84" />
      <rf_wheel pos="1.7 -0.9" mass="6.0" width="0.3" diameter="0.84" />
      <lr_wheel pos="-1.7  0.9" mass="6.0" width="0.3" diameter="0.84" />
      <rr_wheel pos="-1.7 -0.9" mass="6.0" width="0.3" diameter="0.84" />
      <chassis mass="1500.0" zmin="0.4" zmax="1.8">
        <shape>
          <pt>-2.7  1.0</pt>
          <pt> 2.7  1.0</pt>
          <pt> 2.7 -1.0</pt>
          <pt>-2.7 -1.0</pt>
        </shape>
      </chassis>
      <controller class="twist_ideal" />
    </dynamics>
)";

// A small robot with two wheels only:
const char* TWO_WHEELS = R"(
    <dynamics class="differential">
      <l_wheel pos="0.0  0.25" mass="4.0" width="0.10" diameter="0.40" />
      <r_wheel pos="0.0 -0.25" mass="4.0" width="0.10" diameter="0.40" />
      <chassis mass="15.0" zmin="0.05" zmax="0.6">
        <shape>
          <pt>-0.3  0.3</pt>
          <pt> 0.3  0.3</pt>
          <pt> 0.3 -0.3</pt>
          <pt>-0.3 -0.3</pt>
        </shape>
      </chassis>
      <controller class="twist_ideal" />
    </dynamics>
)";

// Drives the vehicle forward at `speed` by an ideal controller for `duration`
// seconds.
Result drive(
	const std::string& matrix, double duration, const std::string& initPose,
	const std::string& dynamics = LONG_VEHICLE, double speed = 2.0)
{
	const std::string worldXml = R"(
<mvsim_world version="1.0">
  <simul_timestep>0.005</simul_timestep>
  <element class="elevation_map">
    <resolution>1.0</resolution>
    <elevation_data_matrix>[)" + matrix +
								 R"(]</elevation_data_matrix>
    <corner_min_x>-20</corner_min_x>
    <corner_min_y>-10</corner_min_y>
  </element>
  <vehicle name="veh">
    )" + dynamics + initPose + R"(


  </vehicle>
</mvsim_world>
)";

	mvsim::World world;
	world.headless(true);
	world.load_from_XML(worldXml, ".");
	auto& veh = *world.getListOfVehicles().begin()->second;

	veh.getControllerInterface()->setTwistCommand({speed, 0, 0});
	world.run_simulation(duration);

	const auto p = veh.getPose();
	return {p.x, p.y, p.z, p.yaw * 180.0 / M_PI};
}
}  // namespace

int main()
{
	// Uniform 15 deg ramp: the vehicle climbs it, straight.
	const std::string above = "<init_pose3d>-10 0 5 0 0 0</init_pose3d>";
	const Result ramp = drive(terrainMatrix(std::tan(15.0 * M_PI / 180.0), 1e3, 0.0), 12.0, above);
	std::printf("ramp: x=%.2f y=%.3f yaw=%.2f deg\n", ramp.x, ramp.y, ramp.yawDeg);
	EXPECT_GT(ramp.x, 10.0);
	EXPECT_LT(std::abs(ramp.y), 0.05);
	EXPECT_LT(std::abs(ramp.yawDeg), 0.5);

	// A 1.5 m wall on flat ground at x=5 still stops it (front at x=+2.7):
	const Result wall = drive(terrainMatrix(0.0, 5.0, 1.5), 12.0, above);
	std::printf("wall: x=%.2f y=%.3f yaw=%.2f deg\n", wall.x, wall.y, wall.yawDeg);
	EXPECT_LT(wall.x, 5.0 - 2.7 + 0.5);
	EXPECT_GT(wall.x, 0.0);

	// A 0.65 m step halfway up a 20 deg ramp (limit: 0.55 x 0.84 m) stops it too:
	const Result rampStep =
		drive(terrainMatrix(std::tan(20.0 * M_PI / 180.0), 8.0, 0.65), 15.0, above);
	std::printf("ramp step: x=%.2f y=%.3f\n", rampStep.x, rampStep.y);
	EXPECT_LT(rampStep.x, 8.0 - 2.7 + 0.5);
	EXPECT_GT(rampStep.x, 3.0);
	EXPECT_LT(std::abs(rampStep.y), 0.1);

	// A 3 m wall, above the chassis, also stops it:
	const Result tallWall = drive(terrainMatrix(0.0, 5.0, 3.0), 12.0, above);
	std::printf("tall wall: x=%.2f\n", tallWall.x);
	EXPECT_LT(tallWall.x, 5.0 - 2.7 + 0.5);

	// A two-wheel robot crossing a 5.7 deg ramp at 45 deg: no invisible wall,
	// and it follows the terrain height:
	const Result twoWheels = drive(
		terrainMatrix(0.1, 1e3, 0.0), 12.0, "<init_pose3d>-5 -5 3 45 0 0</init_pose3d>", TWO_WHEELS,
		1.0);
	std::printf("two wheels: x=%.2f y=%.2f z=%.3f\n", twoWheels.x, twoWheels.y, twoWheels.z);
	EXPECT_GT(twoWheels.x, 2.0);
	EXPECT_NEAR(twoWheels.z, 0.1 * std::max(twoWheels.x, 0.0), 0.05);

	// Created at z=0 under terrain at z=3: it stands on the terrain, and drives.
	const Result sunk =
		drive(terrainMatrix(0.0, 1e3, 0.0, 3.0), 2.0, "<init_pose>-10 0 0</init_pose>");
	std::printf("sunk: x=%.2f z=%.3f\n", sunk.x, sunk.z);
	EXPECT_NEAR(sunk.z, 3.0, 0.01);
	EXPECT_GT(sunk.x, -7.0);

	// The same, not placed on the terrain at load time: the simulation does it.
	const Result sunkStep = drive(
		terrainMatrix(0.0, 1e3, 0.0, 3.0), 2.0,
		"<init_pose>-10 0 0</init_pose><skip_elevation_adjust />");
	std::printf("sunk (in simulation): x=%.2f z=%.3f\n", sunkStep.x, sunkStep.z);
	EXPECT_NEAR(sunkStep.z, 3.0, 0.01);
	EXPECT_GT(sunkStep.x, -7.0);

	if (g_failures)
	{
		std::cerr << "test_slope_obstacles: " << g_failures << " failure(s)\n";
		return 1;
	}
	std::cout << "test_slope_obstacles: all passed\n";
	return 0;
}
