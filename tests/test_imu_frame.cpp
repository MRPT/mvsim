/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// IMU readings are in the frame of the sensor, as mounted on the vehicle, and
// periodic sensors keep their mean rate when the simulation advances in steps
// that are not a divisor of their period.

#include <mrpt/obs/CObservationIMU.h>
#include <mrpt/poses/CPose3D.h>
#include <mvsim/ControllerBase.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>

#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <string>

#include "test_utils.h"

int g_failures = 0;

namespace
{
constexpr double G = 9.81;

// Three noiseless IMUs on a vehicle: "level" with the vehicle axes, "tilted"
// with an arbitrary rotation, "upside_down" rolled 180 deg.
std::string worldXml()
{
	return R"(
<mvsim_world version="1.0">
  <simul_timestep>0.005</simul_timestep>
  <gravity>)" +
		   std::to_string(G) +
		   R"(</gravity>
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
      <controller class="twist_ideal" />
    </dynamics>
    <init_pose>0 0 0</init_pose>
    <sensor class="imu" name="level">
      <pose_3d>0 0 0.3 0 0 0</pose_3d>
      <sensor_period>0.005</sensor_period>
      <angular_velocity_white_noise_std_noise>0</angular_velocity_white_noise_std_noise>
      <linear_acceleration_white_noise_std_noise>0</linear_acceleration_white_noise_std_noise>
    </sensor>
    <sensor class="imu" name="tilted">
      <pose_3d>0 0 0.3 30 20 150</pose_3d>
      <sensor_period>0.05</sensor_period>
      <angular_velocity_white_noise_std_noise>0</angular_velocity_white_noise_std_noise>
      <linear_acceleration_white_noise_std_noise>0</linear_acceleration_white_noise_std_noise>
    </sensor>
    <sensor class="imu" name="upside_down">
      <pose_3d>0 0 0.3 0 0 180</pose_3d>
      <sensor_period>0.05</sensor_period>
      <angular_velocity_white_noise_std_noise>0</angular_velocity_white_noise_std_noise>
      <linear_acceleration_white_noise_std_noise>0</linear_acceleration_white_noise_std_noise>
    </sensor>
  </vehicle>
</mvsim_world>
)";
}

struct Run
{
	std::map<std::string, int> count;
	std::map<std::string, mrpt::obs::CObservationIMU::Ptr> last;
};

// Runs `T` seconds of simulation in calls of `step` seconds
Run run(double W, double T, double step)
{
	mvsim::World world;
	world.headless(true);
	world.load_from_XML(worldXml(), ".");
	// Turning in place at W rad/s:
	world.getListOfVehicles().begin()->second->getControllerInterface()->setTwistCommand({0, 0, W});
	Run r;
	world.registerCallbackOnObservation(
		[&](const mvsim::Simulable&, const mrpt::obs::CObservation::Ptr& o)
		{
			if (auto imu = std::dynamic_pointer_cast<mrpt::obs::CObservationIMU>(o); imu)
			{
				r.count[imu->sensorLabel]++;
				r.last[imu->sensorLabel] = imu;
			}
		});
	for (double t = 0; t < T - 1e-9; t += step)
	{
		world.run_simulation(step);
	}
	return r;
}

// Expected readings: specific force and angular velocity, in sensor axes
void checkImu(
	const Run& r, const std::string& name, const mrpt::math::TVector3D& acc,
	const mrpt::math::TVector3D& gyr, double tol)
{
	EXPECT_TRUE(r.last.count(name) == 1);
	if (r.last.count(name) == 0)
	{
		return;
	}
	const auto& o = *r.last.at(name);
	using namespace mrpt::obs;
	std::cout << name << ": acc (" << o.get(IMU_X_ACC) << " " << o.get(IMU_Y_ACC) << " "
			  << o.get(IMU_Z_ACC) << "), expected (" << acc.x << " " << acc.y << " " << acc.z
			  << "); gyro (" << o.get(IMU_WX) << " " << o.get(IMU_WY) << " " << o.get(IMU_WZ)
			  << "), expected (" << gyr.x << " " << gyr.y << " " << gyr.z << ")\n";
	EXPECT_NEAR(o.get(IMU_X_ACC), acc.x, tol);
	EXPECT_NEAR(o.get(IMU_Y_ACC), acc.y, tol);
	EXPECT_NEAR(o.get(IMU_Z_ACC), acc.z, tol);
	EXPECT_NEAR(o.get(IMU_WX), gyr.x, 1e-3);
	EXPECT_NEAR(o.get(IMU_WY), gyr.y, 1e-3);
	EXPECT_NEAR(o.get(IMU_WZ), gyr.z, 1e-3);
}
}  // namespace

int main()
{
	try
	{
		const mrpt::poses::CPose3D tilted(
			0, 0, 0.3, mrpt::DEG2RAD(30.0), mrpt::DEG2RAD(20.0), mrpt::DEG2RAD(150.0));

		// At rest, and turning in place (the IMUs on the axis: no centripetal term)
		for (const double W : {0.0, 0.5})
		{
			const auto r = run(W, 2.0, 0.005);
			checkImu(r, "level", {0, 0, G}, {0, 0, W}, 1e-3);
			checkImu(
				r, "tilted", tilted.inverseRotateVector({0, 0, G}),
				tilted.inverseRotateVector({0, 0, W}), 1e-3);
			checkImu(r, "upside_down", {0, 0, -G}, {0, 0, -W}, 1e-3);
		}

		// Rates: 10 s in calls of 13 ms (time steps of 5, 5 and 3 ms)
		const auto r = run(0.0, 10.0, 0.013);
		std::cout << "samples in 10 s: level " << r.count.at("level") << ", tilted "
				  << r.count.at("tilted") << "\n";
		EXPECT_NEAR(r.count.at("level"), 2000, 3);
		EXPECT_NEAR(r.count.at("tilted"), 200, 1);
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
