/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Mecanum vehicles (wheels with rollers): kinematics, holonomic motion with
// the twist_pid, twist_ideal and ros2_control (joint commands) controllers,
// odometry, free rolling, traction limits, omni wheels, slopes, passivity of
// the roller damping, resets, and invalid configurations.

#include <mrpt/math/TTwist2D.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/VehicleDynamics/VehicleMecanum.h>
#include <mvsim/WheelJointsInterface.h>
#include <mvsim/World.h>

#include <cmath>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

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

// A ramp rising along +x everywhere, with slope atan(heightStep):
std::string rampWorld(double heightStep)
{
	std::string matrix;
	const int n = 40;
	for (int i = 0; i < n; i++)
	{
		for (int j = 0; j < n; j++)
		{
			matrix += std::to_string(heightStep * (i - n / 2)) + (j + 1 < n ? " " : "");
		}
		matrix += (i + 1 < n ? ";" : "");
	}
	return "<element class=\"elevation_map\"><resolution>1.0</resolution>"
		   "<elevation_data_matrix>[" +
		   matrix +
		   "]</elevation_data_matrix><corner_min_x>-20</corner_min_x>"
		   "<corner_min_y>-20</corner_min_y></element>";
}

std::string replaced(std::string s, const std::string& from, const std::string& to)
{
	const auto pos = s.find(from);
	EXPECT_TRUE(pos != std::string::npos);
	if (pos != std::string::npos)
	{
		s.replace(pos, from.size(), to);
	}
	return s;
}

struct Sim
{
	mvsim::World world;
	mvsim::VehicleBase::Ptr veh;
	double dt;

	Sim(const std::string& controller, double timestep = 2e-3, const std::string& initVel = "0 0 0",
		const std::string& dynamics = kMecanum, const std::string& worldElements = "",
		const std::string& initPose = "0 0 0")
		: dt(timestep)
	{
		std::string dyn = dynamics;
		dyn.replace(dyn.find("CONTROLLER"), 10, controller);

		world.headless(true);
		world.setMinLoggingLevel(mrpt::system::LVL_WARN);
		world.load_from_XML(
			"<mvsim_world version=\"1.0\"><simul_timestep>" + std::to_string(dt) +
			"</simul_timestep>" + worldElements + "<vehicle name=\"veh\">" + dyn + "<init_pose>" +
			initPose + "</init_pose><init_vel>" + initVel + "</init_vel></vehicle></mvsim_world>");
		veh = world.getListOfVehicles().begin()->second;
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

	// Of the chassis and the wheel spins [J]
	double kineticEnergy()
	{
		const b2Body* b = veh->getBox2DChassisBody();
		const double M = b->GetMass();
		const b2Vec2 lc = b->GetLocalCenter();
		const double Icom = b->GetInertia() - M * (lc.x * lc.x + lc.y * lc.y);
		const b2Vec2 v = b->GetLinearVelocity();
		const double w = b->GetAngularVelocity();
		double ke = 0.5 * M * (v.x * v.x + v.y * v.y) + 0.5 * Icom * w * w;
		for (size_t i = 0; i < veh->getNumWheels(); i++)
		{
			const auto& wh = veh->getWheelInfo(i);
			ke += 0.5 * wh.Iyy * wh.getW() * wh.getW();
		}
		return ke;
	}
};

bool loadFails(const std::string& controller, const std::string& dynamics)
{
	try
	{
		Sim s(controller, 2e-3, "0 0 0", dynamics);
	}
	catch (const std::exception&)
	{
		return true;
	}
	return false;
}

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
	std::cout << "[TEST] mecanum twist_ideal: lateral\n";
	{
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

	std::cout << "[TEST] mecanum twist_ideal: lateral + rotation\n";
	{
		Sim s("<controller class=\"twist_ideal\" />");
		const mrpt::math::TTwist2D cmd(0.0, 0.5, 0.5);
		s.run(1.0, cmd);
		// Along a circle of radius vy/omega = 1 m, 0.5 rad:
		const auto p = s.veh->getPose();
		EXPECT_NEAR(p.yaw, 0.5, 0.01);
		EXPECT_NEAR(std::hypot(p.x, p.y), 2 * std::sin(0.25), 0.01);
		const auto odo = s.veh->getVelocityLocalOdoEstimate();
		EXPECT_NEAR(odo.vx, 0.0, 0.01);
		EXPECT_NEAR(odo.vy, 0.5, 0.01);
		EXPECT_NEAR(odo.omega, 0.5, 0.01);
	}
}

// The default time step (5 ms) and a coarse one also track the command:
void test_time_steps()
{
	for (const double dt : {5e-3, 20e-3})
	{
		std::cout << "[TEST] mecanum twist_pid: dt=" << dt << "\n";
		Sim s(kPID, dt);
		const mrpt::math::TTwist2D cmd(0.2, -0.2, 0.5);
		s.run(3.0, cmd);
		const auto v = s.veh->getRefVelocityLocal();
		EXPECT_NEAR(v.vx, cmd.vx, 0.01);
		EXPECT_NEAR(v.vy, cmd.vy, 0.01);
		EXPECT_NEAR(v.omega, cmd.omega, 0.02);
		s.run(1.5, {0, 0, 0});
		const auto v2 = s.veh->getRefVelocityLocal();
		EXPECT_NEAR(std::hypot(v2.vx, v2.vy), 0.0, 0.005);
		EXPECT_NEAR(v2.omega, 0.0, 0.01);
	}
}

// Omni wheels (90 deg rollers) on wheels yawed +-45 deg ("X-drive"), and an
// asymmetric mecanum layout: holonomic too.
void test_other_layouts()
{
	const std::string xDrive = replaced(
		replaced(
			replaced(
				replaced(
					kMecanum, "<fl_wheel pos=\" 0.15  0.15\"",
					"<fl_wheel roller_angle_deg=\"90\" pos=\" 0.15  0.15 -45\""),
				"<fr_wheel pos=\" 0.15 -0.15\"",
				"<fr_wheel roller_angle_deg=\"90\" pos=\" 0.15 -0.15 45\""),
			"<rl_wheel pos=\"-0.15  0.15\"",
			"<rl_wheel roller_angle_deg=\"90\" pos=\"-0.15  0.15 45\""),
		"<rr_wheel pos=\"-0.15 -0.15\"",
		"<rr_wheel roller_angle_deg=\"90\" pos=\"-0.15 -0.15 -45\"");
	const std::string asymmetric = replaced(
		replaced(kMecanum, "<rl_wheel pos=\"-0.15  0.15\"", "<rl_wheel pos=\"-0.25  0.12\""),
		"<rr_wheel pos=\"-0.15 -0.15\"", "<rr_wheel pos=\"-0.25 -0.12\"");

	for (const auto& [name, dyn] :
		 {std::make_pair("X-drive omni", xDrive), std::make_pair("asymmetric", asymmetric)})
	{
		for (const auto& cmd :
			 {mrpt::math::TTwist2D(0.3, 0, 0), mrpt::math::TTwist2D(0, 0.3, 0),
			  mrpt::math::TTwist2D(0.1, -0.2, 0.6)})
		{
			std::cout << "[TEST] mecanum " << name << ": cmd=" << cmd.asString() << "\n";
			Sim s(kPID, 2e-3, "0 0 0", dyn);
			s.run(3.0, cmd);
			const auto v = s.veh->getRefVelocityLocal();
			EXPECT_NEAR(v.vx, cmd.vx, 0.01);
			EXPECT_NEAR(v.vy, cmd.vy, 0.01);
			EXPECT_NEAR(v.omega, cmd.omega, 0.02);
			const auto odo = s.veh->getVelocityLocalOdoEstimate();
			EXPECT_NEAR(odo.vx, v.vx, 0.01);
			EXPECT_NEAR(odo.vy, v.vy, 0.01);
			EXPECT_NEAR(odo.omega, v.omega, 0.02);
		}
	}
}

// Wrong configurations must fail when loading the vehicle:
void test_invalid_configs()
{
	std::cout << "[TEST] mecanum: invalid configurations\n";
	// Omni wheels without yaw: no lateral motion
	std::string omni = kMecanum;
	for (const char* w : {"<fl_wheel ", "<fr_wheel ", "<rl_wheel ", "<rr_wheel "})
	{
		omni = replaced(omni, w, std::string(w) + "roller_angle_deg=\"90\" ");
	}
	EXPECT_TRUE(loadFails(kPID, omni));
	// Rollers in the wheel plane:
	EXPECT_TRUE(
		loadFails(kPID, replaced(kMecanum, "<fl_wheel ", "<fl_wheel roller_angle_deg=\"180\" ")));
	EXPECT_TRUE(
		loadFails(kPID, replaced(kMecanum, "<fl_wheel ", "<fl_wheel roller_damping=\"-1\" ")));
	// Friction models without support for rollers:
	EXPECT_TRUE(loadFails(
		kPID, replaced(kMecanum, "<friction class=\"default\">", "<friction class=\"ellipse\">")));
	EXPECT_TRUE(loadFails(
		kPID,
		replaced(kMecanum, "<friction class=\"default\">", "<friction class=\"wardiagnemma\">")));
	EXPECT_FALSE(loadFails(kPID, kMecanum));
}

// Resetting the vehicle with a velocity spins its wheels as the kinematics
// say, so the contact finds no slip:
void test_reset_with_velocity()
{
	std::cout << "[TEST] mecanum: reset with a velocity\n";
	Sim s(kPID);
	s.run(0.2);
	const mrpt::math::TTwist2D vel(0.1, 0.5, 0.3);
	s.veh->setPoseAndVelocity(mrpt::math::TPose3D(1, 2, 0, 0, 0, 0), vel);
	const auto w = s.mecanum().wheelSpeedsForTwist(vel);
	for (size_t i = 0; i < 4; i++)
	{
		EXPECT_NEAR(s.veh->getWheelInfo(i).getW(), w[i], 1e-9);
	}
	const auto odo = s.veh->getVelocityLocalOdoEstimate();
	EXPECT_NEAR(odo.vx, vel.vx, 1e-9);
	EXPECT_NEAR(odo.vy, vel.vy, 1e-9);
	EXPECT_NEAR(odo.omega, vel.omega, 1e-9);
}

// The roller damping only dissipates energy: without motor torques, the
// kinetic energy never grows, even with a strong damping and a large time step.
void test_roller_damping_passive()
{
	std::cout << "[TEST] mecanum: roller damping is passive\n";
	std::string dyn = replaced(
		kMecanum, "<chassis mass=\"3.4\"",
		"<chassis linear_damping=\"0\" angular_damping=\"0\" mass=\"3.4\"");
	dyn = replaced(dyn, "<C_damping>0.01</C_damping>", "<C_damping>0.2</C_damping>");
	for (const char* w : {"<fl_wheel ", "<fr_wheel ", "<rl_wheel ", "<rr_wheel "})
	{
		dyn = replaced(dyn, w, std::string(w) + "roller_damping=\"100\" ");
	}
	for (const double dt : {0.01, 0.04})
	{
		for (size_t wheel = 0; wheel < 2; wheel++)
		{
			Sim s("<controller class=\"raw\" />", dt, "0 0 0", dyn);
			s.veh->getWheelInfo(wheel).setW(1.0);
			double prev = s.kineticEnergy();
			bool grows = false;
			for (int i = 0; i < 50; i++)
			{
				s.world.run_simulation(dt);
				const double ke = s.kineticEnergy();
				if (ke > prev * 1.001 + 1e-12)
				{
					grows = true;
				}
				prev = ke;
			}
			EXPECT_FALSE(grows);
		}
	}
}

// Stopped on a 10 deg slope, the vehicle holds still, as vehicles with
// conventional wheels do: facing up or sideways with the PID controller, and
// also parked, without motor torques.
void test_slope_hold()
{
	struct Case
	{
		const char* name;
		std::string controller;
		double yawDeg;
		bool climbFirst;
	};
	const std::vector<Case> cases = {
		{"twist_pid, facing up", kPID, 0, true},
		{"twist_pid, sideways", kPID, 90, true},
		{"raw, parked", "<controller class=\"raw\" />", 0, false},
	};
	for (const auto& c : cases)
	{
		std::cout << "[TEST] mecanum: holds still on a slope, " << c.name << "\n";
		Sim s(
			c.controller, 2e-3, "0 0 0", kMecanum, rampWorld(0.176),
			mrpt::format("-1 0 %f", c.yawDeg));
		if (c.climbFirst)
		{
			const double yaw = mrpt::DEG2RAD(c.yawDeg);
			s.run(2.0, {0.3 * std::cos(yaw), -0.3 * std::sin(yaw), 0});
			s.run(2.0, {0, 0, 0});
			// It climbed:
			EXPECT_GT(s.veh->getPose().x, -0.6);
		}
		else
		{
			s.run(2.0);
		}
		const auto p0 = s.veh->getPose();
		s.run(5.0);
		const auto p1 = s.veh->getPose();
		EXPECT_NEAR(std::hypot(p1.x - p0.x, p1.y - p0.y), 0.0, 0.005);
	}
}

// Slope feedforward: moving sideways up a slope with a P-only controller, the
// speed error is much smaller with it.
void test_slope_feedforward()
{
	std::cout << "[TEST] mecanum twist_pid: slope feedforward\n";
	const std::string dyn =
		replaced(kMecanum, "<C_damping>0.01</C_damping>", "<C_damping>0</C_damping>");
	double err[2] = {0, 0};
	for (const int ff : {0, 1})
	{
		const std::string ctrl = mrpt::format(
			"<controller class=\"twist_pid\"> <KP>5</KP> <KI>0</KI> <max_torque>5</max_torque> "
			"<enable_feedforward>%s</enable_feedforward> </controller>",
			ff ? "true" : "false");
		// With yaw=90 deg, -y points uphill:
		Sim s(ctrl, 2e-3, "0 0 0", dyn, rampWorld(0.176), "-1 0 90");
		s.run(2.0, {0, -0.3, 0});
		const auto v = s.veh->getRefVelocityLocal();
		err[ff] = std::abs(v.vy + 0.3);
		EXPECT_NEAR(v.vx, 0.0, 0.01);
		EXPECT_NEAR(v.omega, 0.0, 0.02);
	}
	EXPECT_GT(err[0], 0.01);
	EXPECT_LT(err[1], 0.2 * err[0]);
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
	// Max lateral accel with 45 deg rollers: mu*g/sqrt(2)
	const double maxV = 0.1 * 9.81 / std::sqrt(2.0) * 0.2;
	EXPECT_LT(std::hypot(v.vx, v.vy), maxV + 0.005);
	EXPECT_GT(v.vy, 0.9 * maxV);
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
		test_time_steps();
		test_free_rolling();
		test_raw_torques();
		test_joint_commands();
		test_traction_limit();
		test_other_layouts();
		test_invalid_configs();
		test_reset_with_velocity();
		test_roller_damping_passive();
		test_slope_hold();
		test_slope_feedforward();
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
