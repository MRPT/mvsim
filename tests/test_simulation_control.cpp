/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Simulation control from outside: pausing and stepping the simulation,
// setting the full state (pose and velocity) of objects, and every ZMQ
// service of the World, called through an in-process server and client.

#include <mrpt/core/lock_helper.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <iostream>
#include <memory>
#include <string>
#include <thread>

#include "test_utils.h"

#if MVSIM_HAS_ZMQ && MVSIM_HAS_PROTOBUF
#include <mvsim/Comms/Client.h>
#include <mvsim/Comms/Server.h>
#include <mvsim/mvsim-msgs/SrvGetAllPoses.pb.h>
#include <mvsim/mvsim-msgs/SrvGetAllPosesAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvGetLightState.pb.h>
#include <mvsim/mvsim-msgs/SrvGetLightStateAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvGetPose.pb.h>
#include <mvsim/mvsim-msgs/SrvGetPoseAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvGetSimulationState.pb.h>
#include <mvsim/mvsim-msgs/SrvGetSimulationStateAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvGetVideoRecordingStatus.pb.h>
#include <mvsim/mvsim-msgs/SrvGetVideoRecordingStatusAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvInsertEntities.pb.h>
#include <mvsim/mvsim-msgs/SrvInsertEntitiesAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvRemoveEntities.pb.h>
#include <mvsim/mvsim-msgs/SrvRemoveEntitiesAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvRemoveObjects.pb.h>
#include <mvsim/mvsim-msgs/SrvRemoveObjectsAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvSetControllerTwist.pb.h>
#include <mvsim/mvsim-msgs/SrvSetControllerTwistAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvSetLightState.pb.h>
#include <mvsim/mvsim-msgs/SrvSetLightStateAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvSetPose.pb.h>
#include <mvsim/mvsim-msgs/SrvSetPoseAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvSetPoseTwist.pb.h>
#include <mvsim/mvsim-msgs/SrvSetPoseTwistAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvSetSimulationState.pb.h>
#include <mvsim/mvsim-msgs/SrvSetSimulationStateAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvShutdown.pb.h>
#include <mvsim/mvsim-msgs/SrvShutdownAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvSpawnObjects.pb.h>
#include <mvsim/mvsim-msgs/SrvSpawnObjectsAnswer.pb.h>
#include <mvsim/mvsim-msgs/SrvStepSimulation.pb.h>
#include <mvsim/mvsim-msgs/SrvStepSimulationAnswer.pb.h>

#include <random>
#endif

int g_failures = 0;

namespace
{
constexpr double kTimestep = 0.005;	 // [s]
constexpr double kWheelRadius = 0.10;  // [m]

std::string blockXml(const std::string& name, double x, double y)
{
	return "<block name=\"" + name +
		   "\"><mass>2</mass><zmin>0</zmin><zmax>0.5</zmax>"
		   "<shape><pt>-0.25 -0.25</pt><pt>0.25 -0.25</pt><pt>0.25 0.25</pt><pt>-0.25 0.25</pt>"
		   "</shape><init_pose>" +
		   std::to_string(x) + " " + std::to_string(y) + " 0</init_pose></block>";
}

std::string worldXml(const std::string& extra = {})
{
	return R"(<mvsim_world version="1.0">
  <simul_timestep>0.005</simul_timestep>
  <element class="horizontal_plane">
    <cutout>-50 -50 50 50</cutout>
  </element>
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
      <controller class="twist_pid" />
    </dynamics>
    <init_pose>0 0 0</init_pose>
    <light_group name="beacon">
      <point_light> <position>0 0 0.8</position> </point_light>
    </light_group>
  </vehicle>
)" + blockXml("box1", 10, 10) +
		   extra + "</mvsim_world>";
}

mvsim::VehicleBase& vehicle(mvsim::World& w) { return *w.getListOfVehicles().find("r1")->second; }

void drive(mvsim::World& w, double vx, double seconds)
{
	auto& v = vehicle(w);
	for (int i = 0; i < static_cast<int>(seconds / kTimestep); i++)
	{
		v.getControllerInterface()->setTwistCommand({vx, 0, 0});
		w.run_simulation(kTimestep);
	}
}

bool setState(
	mvsim::World& w, const std::string& name, const mrpt::math::TPose3D& p,
	const std::optional<mrpt::math::TTwist2D>& dq)
{
	auto lck = mrpt::lockHelper(w.getListOfSimulableObjectsMtx());
	return w.setObjectState(name, p, dq);
}

std::optional<mvsim::World::ObjectGroundTruth> groundTruth(
	const mvsim::World& w, const std::string& name)
{
	for (const auto& o : w.getGroundTruthSnapshot().objects)
	{
		if (o.name == name)
		{
			return o;
		}
	}
	return std::nullopt;
}

// ---------------------------------------------------------------------------
// Pause and step
// ---------------------------------------------------------------------------
void testPauseAndSteps()
{
	std::cout << "testPauseAndSteps\n";
	mvsim::World w;
	w.load_from_XML(worldXml());
	EXPECT_FALSE(w.isPaused());
	w.run_simulation(0.1);

	// Paused: the time does not advance...
	w.setPaused(true);
	const double t0 = w.get_simul_time();
	w.run_simulation(0.5);
	EXPECT_NEAR(w.get_simul_time(), t0, 1e-12);

	// ...but tasks still run:
	bool taskRan = false;
	auto fut = w.runInSimulationThread([&taskRan]() { taskRan = true; });
	w.run_simulation(0.1);
	EXPECT_TRUE(taskRan);
	EXPECT_NEAR(w.get_simul_time(), t0, 1e-12);

	// Steps, while paused:
	w.runSimulationSteps(7);
	EXPECT_NEAR(w.get_simul_time(), t0 + 7 * kTimestep, 1e-9);
	EXPECT_TRUE(w.isPaused());

	// Resumed:
	w.setPaused(false);
	const double t1 = w.get_simul_time();
	w.run_simulation(0.1);
	EXPECT_NEAR(w.get_simul_time(), t1 + 0.1, 1e-6);

	// A pause takes effect right after the current step:
	int steps = 0;
	const auto id = w.addPostStepCallback(
		[&](double)
		{
			if (++steps == 3)
			{
				w.setPaused(true);
			}
		});
	const double t2 = w.get_simul_time();
	w.run_simulation(1.0);
	EXPECT_TRUE(steps == 3);
	EXPECT_NEAR(w.get_simul_time(), t2 + 3 * kTimestep, 1e-9);
	w.removePostStepCallback(id);
}

void testStartPaused()
{
	std::cout << "testStartPaused\n";
	mvsim::World w;
	w.load_from_XML(worldXml("<start_paused>true</start_paused>"));
	EXPECT_TRUE(w.isPaused());
	w.run_simulation(0.2);
	EXPECT_NEAR(w.get_simul_time(), 0.0, 1e-12);
	EXPECT_TRUE(w.has_simul_timestamp());  // e.g. for the ROS /clock

	// The services see the objects before the first step:
	const auto gtBox = groundTruth(w, "box1");
	EXPECT_TRUE(gtBox.has_value());
	if (gtBox)
	{
		EXPECT_NEAR(gtBox->pose.x, 10, 1e-6);
	}

	// Also those inserted while paused:
	auto fut =
		w.runInSimulationThread([&w]() { w.insertEntitiesFromXML(blockXml("box9", -2, 3)); });
	w.run_simulation(0.1);
	fut.get();
	const auto gtBox9 = groundTruth(w, "box9");
	EXPECT_TRUE(gtBox9.has_value());
	if (gtBox9)
	{
		EXPECT_NEAR(gtBox9->pose.y, 3, 1e-6);
	}
	EXPECT_NEAR(w.get_simul_time(), 0.0, 1e-12);

	// Steps before the first run_simulation() call also give valid timestamps:
	mvsim::World w2;
	w2.load_from_XML(worldXml("<start_paused>true</start_paused>"));
	EXPECT_TRUE(w2.runSimulationSteps(2) == 2U);
	EXPECT_NEAR(w2.get_simul_time(), 2 * kTimestep, 1e-9);
	EXPECT_TRUE(w2.has_simul_timestamp());

	// A world without the tag does not resume a paused simulation:
	mvsim::World w3;
	w3.setPaused(true);
	w3.load_from_XML(worldXml());
	EXPECT_TRUE(w3.isPaused());
}

// ---------------------------------------------------------------------------
// Pose and velocity
// ---------------------------------------------------------------------------
void testResetVehicleState()
{
	std::cout << "testResetVehicleState\n";
	mvsim::World w;
	w.load_from_XML(worldXml());
	auto& veh = vehicle(w);

	drive(w, 1.0, 2.0);
	EXPECT_GT(veh.getRefVelocityLocal().vx, 0.8);

	// Stop it at a new pose:
	veh.getControllerInterface()->setTwistCommand({0, 0, 0});
	const auto odo0 = veh.getOdometry();
	const mrpt::math::TPose3D target(5, 3, 0, M_PI / 2, 0, 0);
	EXPECT_TRUE(setState(w, "r1", target, mrpt::math::TTwist2D(0, 0, 0)));
	for (size_t i = 0; i < veh.getNumWheels(); i++)
	{
		EXPECT_NEAR(veh.getWheelInfo(i).getW(), 0, 1e-12);
	}

	// Seen at once by the services and the ground truth:
	const auto gt = groundTruth(w, "r1");
	EXPECT_TRUE(gt.has_value());
	EXPECT_NEAR(gt->pose.x, 5, 1e-9);
	EXPECT_NEAR(gt->pose.y, 3, 1e-9);
	EXPECT_NEAR(gt->twist.vx, 0, 1e-6);

	w.run_simulation(2.0);
	const auto p = veh.getPose();
	EXPECT_NEAR(p.x, 5, 0.01);
	EXPECT_NEAR(p.y, 3, 0.01);
	EXPECT_NEAR(p.yaw, M_PI / 2, 0.01);
	EXPECT_NEAR(veh.getRefVelocityLocal().vx, 0, 0.01);

	// The jump is not in the odometry:
	const auto dOdo = veh.getOdometry() - odo0;
	EXPECT_LT(dOdo.norm(), 0.01);

	// setPose() alone keeps the velocity, so the vehicle goes on moving:
	drive(w, 1.0, 2.0);
	veh.getControllerInterface()->setTwistCommand({0, 0, 0});
	const mrpt::math::TPose3D target2(-5, -5, 0, veh.getPose().yaw, 0, 0);
	EXPECT_TRUE(setState(w, "r1", target2, std::nullopt));
	w.run_simulation(2.0);
	EXPECT_GT(std::hypot(veh.getPose().x - target2.x, veh.getPose().y - target2.y), 0.02);
}

void testSetMovingState()
{
	std::cout << "testSetMovingState\n";
	mvsim::World w;
	w.load_from_XML(worldXml());
	auto& veh = vehicle(w);
	drive(w, 0.5, 1.0);

	// Moving along +Y at 1 m/s, from a heading other than the former one:
	EXPECT_TRUE(setState(w, "r1", {0, 0, 0, M_PI / 2, 0, 0}, mrpt::math::TTwist2D(1, 0, 0)));
	for (size_t i = 0; i < veh.getNumWheels(); i++)
	{
		EXPECT_NEAR(veh.getWheelInfo(i).getW(), 1.0 / kWheelRadius, 1e-9);
	}
	const auto gt = groundTruth(w, "r1");
	EXPECT_NEAR(gt->twist.vx, 1.0, 1e-6);
	EXPECT_NEAR(gt->twist.vy, 0.0, 1e-6);

	// No acceleration spike in the first step:
	veh.getControllerInterface()->setTwistCommand({1, 0, 0});
	w.run_simulation(kTimestep);
	const auto acc = veh.getLinearAcceleration();
	EXPECT_LT(std::hypot(acc.x, acc.y), 1.0);

	w.run_simulation(1.0 - kTimestep);
	const auto p = veh.getPose();
	EXPECT_NEAR(p.x, 0, 0.03);
	EXPECT_NEAR(p.y, 1.0, 0.05);

	// A spinning vehicle:
	veh.getControllerInterface()->setTwistCommand({0, 0, 1.0});
	EXPECT_TRUE(setState(w, "r1", {0, 0, 0, 0, 0, 0}, mrpt::math::TTwist2D(0, 0, 1.0)));
	// (the left wheel, at y=+0.3, rolls backwards)
	EXPECT_NEAR(veh.getWheelInfo(0).getW(), -0.3 / kWheelRadius, 1e-9);
	EXPECT_NEAR(veh.getWheelInfo(1).getW(), 0.3 / kWheelRadius, 1e-9);
	w.run_simulation(0.5);
	EXPECT_NEAR(veh.getPose().yaw, 0.5, 0.05);

	// A dynamic block:
	EXPECT_TRUE(setState(w, "box1", {10, 0, 0, M_PI, 0, 0}, mrpt::math::TTwist2D(0.5, 0, 0)));
	w.run_simulation(kTimestep);
	auto& box = *w.getListOfBlocks().find("box1")->second;
	EXPECT_GT(box.getRefVelocityLocal().vx, 0.4);
	EXPECT_LT(box.getPose().x, 10.0);  // heading 180 deg: moving towards -X

	// A block without a Box2D body reports the velocity it was given, in its own
	// frame, also with a heading:
	{
		mvsim::World w2;
		w2.load_from_XML(worldXml(
			"<block name=\"ghost\"><intangible>true</intangible><zmin>0</zmin><zmax>0.5</zmax>"
			"<shape><pt>-0.25 -0.25</pt><pt>0.25 -0.25</pt><pt>0.25 0.25</pt>"
			"<pt>-0.25 0.25</pt></shape><init_pose>5 5 90</init_pose>"
			"<init_vel>0.7 0 0</init_vel></block>"));
		auto& ghost = *w2.getListOfBlocks().find("ghost")->second;
		EXPECT_NEAR(ghost.getRefVelocityLocal().vx, 0.7, 1e-9);
		EXPECT_NEAR(ghost.getRefVelocityGlobal().vy, 0.7, 1e-9);

		EXPECT_TRUE(setState(w2, "ghost", {5, 5, 0, M_PI, 0, 0}, mrpt::math::TTwist2D(0.3, 0, 0)));
		EXPECT_NEAR(ghost.getRefVelocityLocal().vx, 0.3, 1e-9);
		EXPECT_NEAR(ghost.getRefVelocityGlobal().vx, -0.3, 1e-9);
	}

	EXPECT_FALSE(setState(w, "no_such_object", {0, 0, 0, 0, 0, 0}, std::nullopt));
}

#if MVSIM_HAS_ZMQ && MVSIM_HAS_PROTOBUF
// ---------------------------------------------------------------------------
// ZMQ services
// ---------------------------------------------------------------------------
std::unique_ptr<mvsim::Server> startServer(unsigned int& port)
{
	// A port of our own, so as not to talk to another MVSim (e.g. other tests):
	std::random_device rd;
	for (int attempt = 0; attempt < 50; attempt++)
	{
		port = 24000 + rd() % 4000;
		auto s = std::make_unique<mvsim::Server>();
		s->listenningPort(port);
		try
		{
			s->start();
			return s;
		}
		catch (const std::exception&)
		{
		}
	}
	THROW_EXCEPTION("Could not start the server");
}

template <typename ANSWER, typename REQUEST>
ANSWER call(mvsim::Client& c, const std::string& service, const REQUEST& req)
{
	ANSWER ans;
	c.callService(service, req, ans);
	return ans;
}

mvsim_msgs::SrvGetPoseAnswer getPose(mvsim::Client& c, const std::string& name)
{
	mvsim_msgs::SrvGetPose req;
	req.set_objectid(name);
	return call<mvsim_msgs::SrvGetPoseAnswer>(c, "get_pose", req);
}

double simulTime(mvsim::Client& c)
{
	return call<mvsim_msgs::SrvGetSimulationStateAnswer>(
			   c, "get_simulation_state", mvsim_msgs::SrvGetSimulationState())
		.simultime();
}

void setPoseMsg(mvsim_msgs::Pose& p, double x, double y, double yaw)
{
	p.set_x(x);
	p.set_y(y);
	p.set_z(0);
	p.set_yaw(yaw);
	p.set_pitch(0);
	p.set_roll(0);
}

void setTwistMsg(mvsim_msgs::Twist& t, double vx, double wz)
{
	t.set_vx(vx);
	t.set_vy(0);
	t.set_vz(0);
	t.set_wx(0);
	t.set_wy(0);
	t.set_wz(wz);
}

void testServices()
{
	std::cout << "testServices\n";
	unsigned int port = 0;
	auto server = startServer(port);

	mvsim::World w;
	w.load_from_XML(worldXml());
	w.commsClient().serverPort(port);
	w.connectToServer();

	// The simulation thread, as in "mvsim launch" (real time):
	std::atomic_bool done = false;
	std::thread simThread(
		[&]()
		{
			double tStart = mrpt::Clock::nowDouble();
			while (!done && !w.simulator_must_close())
			{
				const double tWall = mrpt::Clock::nowDouble() - tStart;
				if (w.isPaused())
				{
					w.run_simulation(kTimestep);
					// Go on from the current time when resumed:
					tStart = mrpt::Clock::nowDouble() - w.get_simul_time();
				}
				else if (tWall > w.get_simul_time() + kTimestep)
				{
					w.run_simulation(kTimestep);
				}
				std::this_thread::sleep_for(std::chrono::milliseconds(1));
			}
		});

	mvsim::Client c("test_simulation_control");
	c.serverPort(port);
	c.connect();

	try
	{
		// --- get_simulation_state ---
		{
			const auto st = call<mvsim_msgs::SrvGetSimulationStateAnswer>(
				c, "get_simulation_state", mvsim_msgs::SrvGetSimulationState());
			EXPECT_TRUE(st.success());
			EXPECT_FALSE(st.paused());
			EXPECT_NEAR(st.timestep(), kTimestep, 1e-12);
		}

		// --- step_simulation fails while running ---
		{
			const auto a = call<mvsim_msgs::SrvStepSimulationAnswer>(
				c, "step_simulation", mvsim_msgs::SrvStepSimulation());
			EXPECT_FALSE(a.success());
		}

		// --- set_simulation_state: pause ---
		double tPaused = 0;
		{
			mvsim_msgs::SrvSetSimulationState req;
			req.set_paused(true);
			const auto a =
				call<mvsim_msgs::SrvSetSimulationStateAnswer>(c, "set_simulation_state", req);
			EXPECT_TRUE(a.success());
			tPaused = a.simultime();
			std::this_thread::sleep_for(std::chrono::milliseconds(100));
			EXPECT_NEAR(simulTime(c), tPaused, 1e-12);
			const auto st = call<mvsim_msgs::SrvGetSimulationStateAnswer>(
				c, "get_simulation_state", mvsim_msgs::SrvGetSimulationState());
			EXPECT_TRUE(st.paused());
		}

		// --- step_simulation ---
		{
			mvsim_msgs::SrvStepSimulation req;
			req.set_steps(7);
			const auto a = call<mvsim_msgs::SrvStepSimulationAnswer>(c, "step_simulation", req);
			EXPECT_TRUE(a.success());
			EXPECT_NEAR(a.simultime(), tPaused + 7 * kTimestep, 1e-9);

			// default: one step
			const auto a1 = call<mvsim_msgs::SrvStepSimulationAnswer>(
				c, "step_simulation", mvsim_msgs::SrvStepSimulation());
			EXPECT_TRUE(a1.success());
			EXPECT_NEAR(a1.simultime(), tPaused + 8 * kTimestep, 1e-9);
		}

		// --- set_pose_twist, seen at once by get_pose and get_all_poses ---
		{
			mvsim_msgs::SrvSetPoseTwist req;
			req.set_objectid("r1");
			setPoseMsg(*req.mutable_pose(), 2.0, 1.0, M_PI / 2);
			setTwistMsg(*req.mutable_twist(), 0.5, 0.1);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvSetPoseTwistAnswer>(c, "set_pose_twist", req).success());

			const auto p = getPose(c, "r1");
			EXPECT_TRUE(p.success());
			EXPECT_NEAR(p.pose().x(), 2.0, 1e-9);
			EXPECT_NEAR(p.pose().y(), 1.0, 1e-9);
			EXPECT_NEAR(p.pose().yaw(), M_PI / 2, 1e-9);
			EXPECT_NEAR(p.twist().vx(), 0.5, 1e-6);
			EXPECT_NEAR(p.twist().wz(), 0.1, 1e-6);

			mvsim_msgs::SrvGetAllPoses reqAll;
			reqAll.set_prefix("r");
			const auto all = call<mvsim_msgs::SrvGetAllPosesAnswer>(c, "get_all_poses", reqAll);
			EXPECT_TRUE(all.success());
			EXPECT_TRUE(all.objects_size() == 1);
			EXPECT_NEAR(all.objects(0).pose().x(), 2.0, 1e-9);

			// Stopped, for the next checks:
			setTwistMsg(*req.mutable_twist(), 0, 0);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvSetPoseTwistAnswer>(c, "set_pose_twist", req).success());

			req.set_objectid("no_such_object");
			const auto bad = call<mvsim_msgs::SrvSetPoseTwistAnswer>(c, "set_pose_twist", req);
			EXPECT_FALSE(bad.success());
			EXPECT_TRUE(bad.has_errormessage());
		}

		// --- set_controller_twist, then steps: the vehicle moves ---
		{
			mvsim_msgs::SrvSetControllerTwist req;
			req.set_objectid("r1");
			setTwistMsg(*req.mutable_twistsetpoint(), 1.0, 0);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvSetControllerTwistAnswer>(c, "set_controller_twist", req)
					.success());

			mvsim_msgs::SrvStepSimulation step;
			step.set_steps(200);  // 1 s
			EXPECT_TRUE(
				call<mvsim_msgs::SrvStepSimulationAnswer>(c, "step_simulation", step).success());
			const auto p = getPose(c, "r1");
			EXPECT_GT(p.pose().y(), 1.5);  // heading +Y
			EXPECT_NEAR(p.pose().x(), 2.0, 0.05);

			setTwistMsg(*req.mutable_twistsetpoint(), 0, 0);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvSetControllerTwistAnswer>(c, "set_controller_twist", req)
					.success());

			req.set_objectid("box1");  // not a vehicle
			EXPECT_FALSE(
				call<mvsim_msgs::SrvSetControllerTwistAnswer>(c, "set_controller_twist", req)
					.success());
		}

		// --- set_pose (absolute and relative), seen at once by get_pose ---
		{
			mvsim_msgs::SrvSetPose req;
			req.set_objectid("box1");
			setPoseMsg(*req.mutable_pose(), 7.0, 8.0, 0);
			EXPECT_TRUE(call<mvsim_msgs::SrvSetPoseAnswer>(c, "set_pose", req).success());
			EXPECT_NEAR(getPose(c, "box1").pose().x(), 7.0, 1e-9);

			setPoseMsg(*req.mutable_pose(), 1.0, 0, 0);
			req.set_relativeincrement(true);
			const auto a = call<mvsim_msgs::SrvSetPoseAnswer>(c, "set_pose", req);
			EXPECT_TRUE(a.success());
			EXPECT_NEAR(a.objectglobalpose().x(), 8.0, 1e-9);
			EXPECT_NEAR(getPose(c, "box1").pose().x(), 8.0, 1e-9);

			EXPECT_FALSE(getPose(c, "no_such_object").success());
		}

		// --- collision flag of get_pose: reported once, cleared by a new state ---
		{
			mvsim_msgs::SrvSetPoseTwist req;
			req.set_objectid("r1");
			setPoseMsg(*req.mutable_pose(), 8.0, 8.0, 0);  // on box1
			setTwistMsg(*req.mutable_twist(), 0, 0);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvSetPoseTwistAnswer>(c, "set_pose_twist", req).success());
			EXPECT_FALSE(getPose(c, "r1").objectisincollision());  // no step yet

			mvsim_msgs::SrvStepSimulation step;
			EXPECT_TRUE(
				call<mvsim_msgs::SrvStepSimulationAnswer>(c, "step_simulation", step).success());
			EXPECT_TRUE(getPose(c, "r1").objectisincollision());
			EXPECT_FALSE(getPose(c, "r1").objectisincollision());  // already reported

			// Still on box1: a new collision, not read before moving to a free pose
			EXPECT_TRUE(
				call<mvsim_msgs::SrvStepSimulationAnswer>(c, "step_simulation", step).success());
			EXPECT_TRUE(vehicle(w).hadCollision());
			setPoseMsg(*req.mutable_pose(), -6.0, 5.0, 0);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvSetPoseTwistAnswer>(c, "set_pose_twist", req).success());
			EXPECT_FALSE(getPose(c, "r1").objectisincollision());

			step.set_steps(10);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvStepSimulationAnswer>(c, "step_simulation", step).success());
			EXPECT_FALSE(getPose(c, "r1").objectisincollision());
		}

		// --- lights ---
		{
			mvsim_msgs::SrvSetLightState req;
			req.set_objectid("r1");
			req.set_lightgroup("beacon");
			req.set_on(false);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvSetLightStateAnswer>(c, "set_light_state", req).success());

			mvsim_msgs::SrvGetLightState get;
			get.set_objectid("r1");
			get.set_lightgroup("beacon");
			const auto a = call<mvsim_msgs::SrvGetLightStateAnswer>(c, "get_light_state", get);
			EXPECT_TRUE(a.success());
			EXPECT_FALSE(a.on());

			get.set_lightgroup("no_such_group");
			EXPECT_FALSE(
				call<mvsim_msgs::SrvGetLightStateAnswer>(c, "get_light_state", get).success());
		}

		// --- runtime objects: spawn, move (also with set_pose_twist), remove ---
		{
			mvsim_msgs::SrvSpawnObjects req;
			auto* o = req.add_objects();
			o->set_name("marker1");
			setPoseMsg(*o->mutable_pose(), 1, 2, 0);
			EXPECT_TRUE(call<mvsim_msgs::SrvSpawnObjectsAnswer>(c, "spawn_objects", req).success());
			EXPECT_NEAR(getPose(c, "marker1").pose().y(), 2.0, 1e-9);

			mvsim_msgs::SrvSetPoseTwist mv;
			mv.set_objectid("marker1");
			setPoseMsg(*mv.mutable_pose(), 3, 4, 0);
			setTwistMsg(*mv.mutable_twist(), 0, 0);
			EXPECT_TRUE(call<mvsim_msgs::SrvSetPoseTwistAnswer>(c, "set_pose_twist", mv).success());
			EXPECT_NEAR(getPose(c, "marker1").pose().x(), 3.0, 1e-9);

			mvsim_msgs::SrvRemoveObjects rm;
			rm.add_names("marker1");
			const auto a = call<mvsim_msgs::SrvRemoveObjectsAnswer>(c, "remove_objects", rm);
			EXPECT_TRUE(a.success());
			EXPECT_TRUE(a.numremoved() == 1U);
			EXPECT_FALSE(getPose(c, "marker1").success());
		}

		// --- entities: insert and remove, also while paused ---
		{
			mvsim_msgs::SrvInsertEntities req;
			req.set_xml(blockXml("box2", -3, -3));
			const auto a = call<mvsim_msgs::SrvInsertEntitiesAnswer>(c, "insert_entities", req);
			EXPECT_TRUE(a.success());
			EXPECT_TRUE(a.names_size() == 1);

			EXPECT_NEAR(getPose(c, "box2").pose().x(), -3.0, 1e-6);	 // before any step

			mvsim_msgs::SrvStepSimulation step;
			EXPECT_TRUE(
				call<mvsim_msgs::SrvStepSimulationAnswer>(c, "step_simulation", step).success());
			EXPECT_NEAR(getPose(c, "box2").pose().x(), -3.0, 1e-3);

			mvsim_msgs::SrvRemoveEntities rm;
			rm.add_names("box2");
			EXPECT_TRUE(
				call<mvsim_msgs::SrvRemoveEntitiesAnswer>(c, "remove_entities", rm).success());
			rm.add_names("no_such_entity");
			EXPECT_FALSE(
				call<mvsim_msgs::SrvRemoveEntitiesAnswer>(c, "remove_entities", rm).success());
		}

		// --- video recording status ---
		{
			const auto a = call<mvsim_msgs::SrvGetVideoRecordingStatusAnswer>(
				c, "get_video_recording_status", mvsim_msgs::SrvGetVideoRecordingStatus());
			EXPECT_FALSE(a.recording());
		}

		// --- set_simulation_state: resume ---
		{
			EXPECT_NEAR(simulTime(c), tPaused + 221 * kTimestep, 1e-9);

			mvsim_msgs::SrvSetSimulationState req;
			req.set_paused(false);
			EXPECT_TRUE(
				call<mvsim_msgs::SrvSetSimulationStateAnswer>(c, "set_simulation_state", req)
					.success());
			std::this_thread::sleep_for(std::chrono::milliseconds(200));
			EXPECT_GT(simulTime(c), tPaused + 222 * kTimestep);

			// No field: no change
			EXPECT_TRUE(call<mvsim_msgs::SrvSetSimulationStateAnswer>(
							c, "set_simulation_state", mvsim_msgs::SrvSetSimulationState())
							.success());
			EXPECT_FALSE(w.isPaused());
		}

		// --- shutdown ---
		{
			const auto a =
				call<mvsim_msgs::SrvShutdownAnswer>(c, "shutdown", mvsim_msgs::SrvShutdown());
			EXPECT_TRUE(a.accepted());
			EXPECT_TRUE(w.simulator_must_close());
		}
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		++g_failures;
	}

	done = true;
	simThread.join();
	// (the clients are destroyed before the server)
}
#endif

}  // namespace

int main()
{
	try
	{
		testPauseAndSteps();
		testStartPaused();
		testResetVehicleState();
		testSetMovingState();
#if MVSIM_HAS_ZMQ && MVSIM_HAS_PROTOBUF
		testServices();
#endif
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
