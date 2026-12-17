/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Mecanum vehicles (wheels with rollers): kinematics, holonomic motion with
// the twist_pid, twist_ideal and ros2_control (joint commands) controllers,
// odometry, free rolling, and traction limits.

#include <mrpt/math/TTwist2D.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/VehicleDynamics/VehicleMecanum.h>
#include <mvsim/WheelJointsInterface.h>
#include <mvsim/World.h>

#include <cmath>
#include <iostream>
#include <string>

#include "test_utils.h"

int g_failures = 0;

namespace
{
// A small mecanum robot: lx = ly = 0.15 m, wheel radius 0.05 m, 4.4 kg.
constexpr double kL = 0.30;	 // lx + ly
constexpr double kR = 0.05;

const char* kMecanum = R"(
	<dynamics class="mecanum">
		<fl_wheel pos=" 0.15  0.15" mass="0.25" width="0.04" diameter="0.10" />
		<fr_wheel pos=" 0.15 -0.15" mass="0.25" width="0.04" diameter="0.10" />
		<rl_wheel pos="-0.15  0.15" mass="0.25" width="0.04" diameter="0.10" />
		<rr_wheel pos="-0.15 -0.15" mass="0.25" width="0.04" diameter="0.10" />
		<chassis mass="3.4" zmin="0.03" zmax="0.15">
			<shape> <pt>-0.2 -0.17</pt> <pt>0.2 -0.17</pt> <pt>0.2 0.17</pt> <pt>-0.2 0.17</pt> </shape>
		</chassis>
		CONTROLLER
	</dynamics>
	<friction class="default"> <mu>0.8</mu> <C_damping>0.01</C_damping> </friction>
)";

const char* kPID =
	"<controller class=\"twist_pid\"> <KP>5</KP> <KI>50</KI> <max_torque>2.0</max_torque> "
	"</controller>";

struct Sim
{
	mvsim::World world;
	mvsim::VehicleBase::Ptr veh;
	double dt;

	Sim(const std::string& controller, double timestep = 2e-3, const std::string& initVel = "0 0 0",
		const std::string& dynamics = kMecanum)
		: dt(timestep)
	{
		std::string dyn = dynamics;
		dyn.replace(dyn.find("CONTROLLER"), 10, controller);

		world.headless(true);
		world.setMinLoggingLevel(mrpt::system::LVL_WARN);
		world.set_simul_timestep(dt);
		world.internal_initialize();

		const std::string xml = "<vehicle name=\"veh\">" + dyn +
								"<init_pose>0 0 0</init_pose><init_vel>" + initVel +
								"</init_vel></vehicle>";
		veh = mvsim::VehicleBase::factory(&world, xml);
		world.insert_vehicle(veh);
	}

	void run(double seconds)
	{
		const int n = static_cast<int>(std::round(seconds / dt));
		for (int i = 0; i < n; i++)
		{
			world.run_simulation(dt);
		}
	}
	void run(double seconds, const mrpt::math::TTwist2D& cmd)
	{
		EXPECT_TRUE(veh->getControllerInterface()->setTwistCommand(cmd));
		run(seconds);
	}

	mvsim::DynamicsMecanum& mecanum() { return dynamic_cast<mvsim::DynamicsMecanum&>(*veh); }
};

void test_kinematics()
{
	std::cout << "[TEST] mecanum: inverse/forward kinematics\n";
	Sim s(kPID);
	auto& m = s.mecanum();

	const mrpt::math::TTwist2D t(0.3, -0.2, 0.7);
	const auto w = m.wheelSpeedsForTwist(t);
	// As in ROS mecanum_drive_controller (FL, FR, RL, RR):
	EXPECT_NEAR(w[0] * kR, t.vx - t.vy - kL * t.omega, 1e-9);
	EXPECT_NEAR(w[1] * kR, t.vx + t.vy + kL * t.omega, 1e-9);
	EXPECT_NEAR(w[2] * kR, t.vx + t.vy - kL * t.omega, 1e-9);
	EXPECT_NEAR(w[3] * kR, t.vx - t.vy + kL * t.omega, 1e-9);

	const auto t2 = m.twistFromWheelSpeeds(w);
	EXPECT_NEAR(t2.vx, t.vx, 1e-9);
	EXPECT_NEAR(t2.vy, t.vy, 1e-9);
	EXPECT_NEAR(t2.omega, t.omega, 1e-9);
}

// The PID controller must reach the commanded twist in any direction, and
// the wheel odometry must match the actual motion (no slip at low accel.).
void test_twist_pid(const mrpt::math::TTwist2D& cmd)
{
	std::cout << "[TEST] mecanum twist_pid: cmd=" << cmd.asString() << "\n";
	Sim s(kPID);
	s.run(3.0, cmd);

	const auto v = s.veh->getRefVelocityLocal();
	EXPECT_NEAR(v.vx, cmd.vx, 0.01);
	EXPECT_NEAR(v.vy, cmd.vy, 0.01);
	EXPECT_NEAR(v.omega, cmd.omega, 0.02);

	const auto odo = s.veh->getVelocityLocalOdoEstimate();
	EXPECT_NEAR(odo.vx, v.vx, 0.01);
	EXPECT_NEAR(odo.vy, v.vy, 0.01);
	EXPECT_NEAR(odo.omega, v.omega, 0.02);

	// Pure translations must not rotate the vehicle:
	if (cmd.omega == 0)
	{
		EXPECT_NEAR(s.veh->getPose().yaw, 0.0, mrpt::DEG2RAD(1.0));
	}

	// Stop:
	s.run(1.5, {0, 0, 0});
	const auto v2 = s.veh->getRefVelocityLocal();
	EXPECT_NEAR(std::hypot(v2.vx, v2.vy), 0.0, 0.005);
	EXPECT_NEAR(v2.omega, 0.0, 0.01);
}

// Sideways motion: the robot must move ~0.6 m to the left in 2 s at 0.3 m/s.
void test_sideways_distance()
{
	std::cout << "[TEST] mecanum twist_pid: sideways distance\n";
	Sim s(kPID);
	s.run(2.0, {0, 0.3, 0});
	s.run(1.0, {0, 0, 0});
	const auto p = s.veh->getPose();
	EXPECT_NEAR(p.x, 0.0, 0.02);
	EXPECT_NEAR(p.y, 0.6, 0.05);
	EXPECT_NEAR(p.yaw, 0.0, mrpt::DEG2RAD(1.0));
}

void test_twist_ideal()
{
	std::cout << "[TEST] mecanum twist_ideal: lateral + rotation\n";
	Sim s("<controller class=\"twist_ideal\" />");
	const mrpt::math::TTwist2D cmd(0.0, 0.5, 0.0);
	s.run(1.0, cmd);
	const auto p = s.veh->getPose();
	EXPECT_NEAR(p.x, 0.0, 1e-3);
	EXPECT_NEAR(p.y, 0.5, 0.01);
	// The wheels spin as the kinematics say:
	const auto odo = s.veh->getVelocityLocalOdoEstimate();
	EXPECT_NEAR(odo.vy, 0.5, 0.01);
	EXPECT_NEAR(odo.vx, 0.0, 0.01);
}

// Without motor torques, the wheels spin freely: a mecanum vehicle pushed
// sideways keeps rolling (unlike a conventional one, which stops at once).
void test_free_rolling()
{
	std::cout << "[TEST] mecanum: free rolling sideways\n";
	// (no bearing damping: 0.01 N.m.s/rad would be large for these wheels)
	std::string dyn = kMecanum;
	dyn.replace(dyn.find("<C_damping>0.01</C_damping>"), 27, "<C_damping>0</C_damping>");
	Sim s("<controller class=\"raw\" />", 2e-3, "0 0.5 0", dyn);
	s.run(1.0);
	const auto v = s.veh->getRefVelocityLocal();
	EXPECT_GT(v.vy, 0.35);
	EXPECT_NEAR(v.vx, 0.0, 0.02);
	EXPECT_NEAR(v.omega, 0.0, 0.05);
}

// Equal torques on all wheels: forward; FL/RR backwards and FR/RL forwards:
// to the left; left wheels backwards and right ones forwards: turn left.
void test_raw_torques()
{
	std::cout << "[TEST] mecanum raw torques: directions\n";
	const auto run = [](double fl, double fr, double rl, double rr)
	{
		// mvsim convention: negative torques move the vehicle forwards
		const std::string ctrl = mrpt::format(
			"<controller class=\"raw\"> <T_fl>%f</T_fl> <T_fr>%f</T_fr> "
			"<T_rl>%f</T_rl> <T_rr>%f</T_rr> </controller>",
			-fl, -fr, -rl, -rr);
		Sim s(ctrl);
		s.run(0.5);
		return s.veh->getRefVelocityLocal();
	};
	const double T = 0.05;
	auto v = run(T, T, T, T);
	EXPECT_GT(v.vx, 0.1);
	EXPECT_NEAR(v.vy, 0.0, 0.01);
	EXPECT_NEAR(v.omega, 0.0, 0.02);

	v = run(-T, T, T, -T);
	EXPECT_GT(v.vy, 0.1);
	EXPECT_NEAR(v.vx, 0.0, 0.01);
	EXPECT_NEAR(v.omega, 0.0, 0.02);

	v = run(-T, T, -T, T);
	EXPECT_GT(v.omega, 0.2);
	EXPECT_NEAR(v.vx, 0.0, 0.01);
	EXPECT_NEAR(v.vy, 0.0, 0.01);
}

// Joint velocity commands (as from ros2_control mecanum_drive_controller):
void test_joint_commands()
{
	std::cout << "[TEST] mecanum ros2_control: joint velocity commands\n";
	Sim s(
		"<controller class=\"ros2_control\"> <command_interface>velocity</command_interface>"
		"<KP>5</KP> <KI>50</KI> <max_torque>2.0</max_torque> </controller>");
	auto* joints = s.veh->getControllerInterface()->wheelJointsInterface();
	EXPECT_TRUE(joints != nullptr);
	if (!joints)
	{
		return;
	}
	EXPECT_TRUE(s.veh->getWheelInfo(0).joint_name == "fl_wheel_joint");
	EXPECT_TRUE(s.veh->getWheelInfo(3).joint_name == "rr_wheel_joint");

	const mrpt::math::TTwist2D cmd(0.2, 0.2, 0.0);	// diagonal
	const auto w = s.mecanum().wheelSpeedsForTwist(cmd);
	joints->setCommands({w[0], w[1], w[2], w[3]});
	s.run(2.0);

	const auto v = s.veh->getRefVelocityLocal();
	EXPECT_NEAR(v.vx, cmd.vx, 0.01);
	EXPECT_NEAR(v.vy, cmd.vy, 0.01);
	EXPECT_NEAR(v.omega, 0.0, 0.02);
	// Diagonal motion only needs FR and RL wheels:
	const auto states = joints->getStates();
	EXPECT_NEAR(states.at(0).velocity, 0.0, 0.1);
	EXPECT_NEAR(states.at(1).velocity, 2 * 0.2 / kR, 0.1);
}

// Traction limit: a very stiff and strong controller on low friction must
// not make the vehicle unstable, and the acceleration is bounded by mu*g.
void test_traction_limit()
{
	std::cout << "[TEST] mecanum: traction limit on low friction\n";
	std::string dyn = kMecanum;
	dyn.replace(dyn.find("<mu>0.8</mu>"), 12, "<mu>0.1</mu>");
	Sim s(
		"<controller class=\"twist_pid\"> <KP>50</KP> <KI>500</KI> <max_torque>20</max_torque> "
		"</controller>",
		2e-3, "0 0 0", dyn);
	s.run(0.2, {0, 1.0, 0});
	const auto v = s.veh->getRefVelocityLocal();
	// Max lateral accel with 45 deg rollers ~ mu*g/sqrt(2) along y... and
	// never more than mu*g:
	EXPECT_GT(0.1 * 9.81 * 0.2 + 0.02, std::hypot(v.vx, v.vy));
	EXPECT_GT(v.vy, 0.02);
	s.run(3.0, {0, 1.0, 0});
	const auto v2 = s.veh->getRefVelocityLocal();
	EXPECT_NEAR(v2.vy, 1.0, 0.05);
	EXPECT_NEAR(v2.omega, 0.0, 0.05);
}

}  // namespace

int main()
{
	try
	{
		test_kinematics();
		test_twist_pid({0.3, 0, 0});
		test_twist_pid({0, 0.3, 0});
		test_twist_pid({0, -0.3, 0});
		test_twist_pid({0, 0, 1.0});
		test_twist_pid({0.2, -0.2, 0.5});
		test_sideways_distance();
		test_twist_ideal();
		test_free_rolling();
		test_raw_torques();
		test_joint_commands();
		test_traction_limit();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		return 1;
	}

	if (g_failures == 0)
	{
		std::printf("\nAll mecanum tests passed.\n");
	}
	else
	{
		std::fprintf(stderr, "\n%d test(s) FAILED.\n", g_failures);
	}
	return g_failures == 0 ? 0 : 1;
}
