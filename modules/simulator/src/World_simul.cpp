/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */
#include <mrpt/core/lock_helper.h>
#include <mrpt/math/TTwist2D.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CSinCosLookUpTableFor2DScans.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/poses/CPose3DQuat.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/tfest.h>	 // least-squares methods
#include <mrpt/tfest/TMatchingPair.h>
#include <mrpt/version.h>
#include <mvsim/World.h>

#include <algorithm>
#include <cmath>

using namespace mvsim;
using namespace std;

/** Runs the simulation for a given time interval (in seconds) */
void World::run_simulation(double dt)
{
	ASSERT_(initialized_);

	internalRunSimulationThreadTasks();

	const double t0 = mrpt::Clock::nowDouble();
	const bool paused = isPaused();

	// Define start of simulation time (also if paused, for the timestamps):
	if (!simul_start_wallclock_time_.has_value())
	{
		simul_start_wallclock_time_ = t0 - (paused ? get_simul_time() : dt);
	}

	// While paused, only runSimulationSteps() advances the time:
	if (paused)
	{
		// Do not measure across the pause:
		lastRunSimulWallclock_.reset();
		auto lckPerf = mrpt::lockHelper(perfStatsMtx_);
		perfStatsCurrent_ = {};
		perfWindowStartSim_.reset();
		perfWindowStartWall_.reset();
		return;
	}

	const auto prevRunStart = lastRunSimulWallclock_;
	runSimulStartWallclock_ = t0;

	timlogger_.registerUserMeasure("run_simulation.dt", dt);

	// Track the achieved real-time factor: simulated time advanced (dt) per
	// wall-clock second elapsed between successive run_simulation() calls,
	// exponentially smoothed. Dips below 1.0 when the machine cannot keep up.
	if (lastRunSimulWallclock_.has_value())
	{
		const double wallGap = t0 - lastRunSimulWallclock_.value();
		if (wallGap > 1e-6)
		{
			const double instFactor = dt / wallGap;
			const double alpha = 0.1;  // EMA smoothing factor
			achievedRealtimeFactor_ =
				(1.0 - alpha) * achievedRealtimeFactor_.load() + alpha * instFactor;
		}
	}
	lastRunSimulWallclock_ = t0;

	const double simulTimestep = get_simul_timestep();

	// sanity checks:
	ASSERT_(dt > 0);
	ASSERT_(simulTimestep > 0);

	// Run in time steps:
	const double start_time = get_simul_time();
	const double end_time = start_time + dt;
	// tolerance for rounding errors summing time steps
	const double timetol = 1e-4;
	while (get_simul_time() < (end_time - timetol))
	{
		// Timestep: always "simul_step" for the sake of repeatibility,
		// except if requested to run a shorter step:
		const double remainingTime = end_time - get_simul_time();
		if (remainingTime <= 0)
		{
			break;
		}

		internal_one_timestep(remainingTime >= simulTimestep ? simulTimestep : remainingTime);

		// IMPORTANT: This must be inside the loop to allow breaking if we are
		// closing the app and simulatedTime is not ticking anymore.
		// A pause also takes effect right after the current step.
		if (simulator_must_close() || isPaused())
		{
			break;
		}
	}

	const double t1 = mrpt::Clock::toDouble(mrpt::Clock::now());

	timlogger_.registerUserMeasure("run_simulation.cpu_dt", t1 - t0);

	// Fraction of wall time spent in here, since the former call started,
	// smoothed with a time constant (calls may be short or very long):
	runSimulStartWallclock_ = 0;
	if (prevRunStart.has_value() && t1 > prevRunStart.value())
	{
		const double interval = t1 - prevRunStart.value();
		const double busy = (t1 - t0) / interval;
		const double alpha = 1.0 - std::exp(-interval / BUSY_FRACTION_TIME_CONSTANT);
		simulBusyFraction_ = (1.0 - alpha) * simulBusyFraction_.load() + alpha * busy;
	}

	// Before the world is ready, the first (slow) frames are not
	// representative:
	if (worldReadyWallclock_ > 0)
	{
		// (a pause may have ended the call earlier)
		updateCpuUsage(get_simul_time() - start_time, t1 - t0);
	}
}

double World::simulation_busy_fraction() const
{
	// A call in progress for long means busy, before it ends and updates the
	// smoothed value:
	const double tStart = runSimulStartWallclock_.load();
	if (tStart > 0 && mrpt::Clock::nowDouble() - tStart > BUSY_FRACTION_TIME_CONSTANT)
	{
		return 1.0;
	}
	return simulBusyFraction_.load();
}

void World::updateCpuUsage(double simulTime, double cpuTime)
{
	// Exponentially-weighted sums, forgetting with this time constant:
	constexpr double timeConstant = 1.0;  // [s]
	const double decay = std::exp(-simulTime / timeConstant);

	cpuUsageSumCpuTime_ = decay * cpuUsageSumCpuTime_ + cpuTime;
	cpuUsageSumSimulTime_ = decay * cpuUsageSumSimulTime_ + simulTime;
	cpuUsage_ = cpuUsageSumCpuTime_ / cpuUsageSumSimulTime_;

	// After the first seconds, turn off the point and spot lights (the most
	// expensive rendering) if the simulation cannot keep up with real time:
	constexpr double checkAfterReady = 5.0;	 // [s]
	if (highCpuUsageChecked_ || mrpt::Clock::nowDouble() - worldReadyWallclock_ < checkAfterReady)
	{
		return;
	}
	highCpuUsageChecked_ = true;

	if (cpuUsage_ <= 1.0 || !lightOptions_.disable_lights_on_high_cpu_usage ||
		lightOptions_.extra_lights.empty())
	{
		return;
	}

	MRPT_LOG_WARN_FMT(
		"CPU usage is %.0f%%, so the simulation is slower than real time: turning off the point "
		"and spot lights. They can be turned on again from the GUI \"Lighting\" panel, or this "
		"check disabled with <disable_lights_on_high_cpu_usage>false</...> in <lights>.",
		cpuUsage_ * 100.0);

	if (headless())
	{
		setPointAndSpotLightsEnabled(false);
	}
	else
	{
		enqueue_task_to_run_in_gui_thread([this]() { setPointAndSpotLightsEnabled(false); });
	}
}

size_t World::runSimulationSteps(size_t numSteps)
{
	ASSERT_(initialized_);

	// Define start of simulation time:
	if (!simul_start_wallclock_time_.has_value())
	{
		simul_start_wallclock_time_ = mrpt::Clock::nowDouble() - get_simul_time();
	}

	const double dt = get_simul_timestep();
	ASSERT_(dt > 0);
	size_t i = 0;
	while (i < numSteps && internal_one_timestep(dt))
	{
		i++;
	}
	return i;
}

bool World::setObjectState(
	const std::string& name, const mrpt::math::TPose3D& pose,
	const std::optional<mrpt::math::TTwist2D>& dqLocal)
{
	const auto it = simulableObjects_.find(name);
	if (it == simulableObjects_.end() || !it->second)
	{
		return false;
	}
	auto& obj = *it->second;
	if (dqLocal)
	{
		obj.setPoseAndVelocity(pose, *dqLocal);
	}
	else
	{
		obj.setPose(pose);
	}
	obj.resetCollisionFlag();

	internalCopyObjectState(name, obj);
	return true;
}

void World::internalCopyObjectState(const std::string& name, const Simulable& obj)
{
	auto lckCopy = mrpt::lockHelper(copy_of_objects_dynstate_mtx_);
	copy_of_objects_dynstate_pose_[name] = obj.getPose();
	copy_of_objects_dynstate_twist_[name] = obj.getRefVelocityLocal();
	if (obj.hadCollision())
	{
		copy_of_objects_had_collision_.insert(name);
	}
	else
	{
		copy_of_objects_had_collision_.erase(name);
	}
}

/** Runs one individual time step */
bool World::internal_one_timestep(double dt)
{
	if (simulator_must_close())
	{
		return false;
	}
	std::lock_guard<std::recursive_mutex> lck(simulationStepRunningMtx_);

	// Start the first performance window right before its first step:
	{
		auto lckPerf = mrpt::lockHelper(perfStatsMtx_);
		if (!perfWindowStartSim_)
		{
			perfWindowStartSim_ = get_simul_time();
			perfWindowStartWall_ = mrpt::Clock::nowDouble();
		}
	}

	timer_iteration_.Tic();
	const double tStepStart = mrpt::Clock::nowDouble();

	TSimulContext context;
	context.world = this;
	context.b2_world = box2d_world_.get();
	context.simul_time = get_simul_time();
	context.dt = dt;

	auto lckListObjs = mrpt::lockHelper(getListOfSimulableObjectsMtx());

	// 1) Vehicles terrain elevation (must run before pre-step so that
	//    friction models can access the slope direction for this timestep)
	{
		mrpt::system::CTimeLoggerEntry tle(timlogger_, "timestep.1.terrain_elevation");
		internal_simul_pre_step_terrain_elevation();
	}
	// 2) Pre-step (controllers + friction)
	{
		mrpt::system::CTimeLoggerEntry tle(timlogger_, "timestep.2.prestep");
		for (auto& e : simulableObjects_)
		{
			if (e.second)
			{
				e.second->simul_pre_timestep(context);
			}
		}
	}

	// 3) Run dynamics
	{
		mrpt::system::CTimeLoggerEntry tle(timlogger_, "timestep.3.dynamics_integrator");

		box2d_world_->Step(dt, b2dVelIters_, b2dPosIters_);

		// Move time forward:
		auto lckSimTim = mrpt::lockHelper(simul_time_mtx_);
		simulTime_ += dt;
	}

	// 4) Save dynamical state and post-step processing:
	// This also makes a copy of all objects dynamical state, so service calls
	// can be answered straight away without waiting for the main simulation
	// mutex:
	{
		mrpt::system::CTimeLoggerEntry tle(timlogger_, "timestep.4.save_dynstate");

		const auto lckPhys = mrpt::lockHelper(physical_objects_mtx());
		const auto lckCopy = mrpt::lockHelper(copy_of_objects_dynstate_mtx_);
		copy_of_objects_dynstate_time_ = simulTime_;

		// Collision flags already reported by get_pose: from now on, only new
		// collisions count:
		for (const auto& sId : reset_collision_flags_)
		{
			if (auto itV = simulableObjects_.find(sId);
				itV != simulableObjects_.end() && itV->second)
			{
				itV->second->resetCollisionFlag();
			}
		}
		reset_collision_flags_.clear();

		// Both maps are sorted by name like simulableObjects_, so the position of
		// each object is the one right after the previous one (hinted inserts):
		auto hintPose = copy_of_objects_dynstate_pose_.begin();
		auto hintTwist = copy_of_objects_dynstate_twist_.begin();

		for (auto& e : simulableObjects_)
		{
			if (!e.second)
			{
				continue;
			}
			// process:
			e.second->simul_post_timestep(context);

			// save our own copy of the kinematic state:
			hintPose = std::next(copy_of_objects_dynstate_pose_.insert_or_assign(
				hintPose, e.first, e.second->getPose()));
			hintTwist = std::next(copy_of_objects_dynstate_twist_.insert_or_assign(
				hintTwist, e.first, e.second->getRefVelocityLocal()));

			if (e.second->hadCollision())
			{
				copy_of_objects_had_collision_.insert(e.first);
			}
			else
			{
				copy_of_objects_had_collision_.erase(e.first);
			}
		}

		// Video frames, under the same lock as the sensors that need OpenGL:
		internalPostSimulStepForVideo();
	}
	lckListObjs.unlock();  // for simulableObjects_

	// 5) Wait for 3D sensors (OpenGL raytrace) to get executed on its thread:
	const double tWaitStart = mrpt::Clock::nowDouble();
	mrpt::system::CTimeLoggerEntry tle4(timlogger_, "timestep.5.wait_3D_sensors");
	if (pending_running_sensors_on_3D_scene())
	{
		// Use a huge timeout here to avoid timing out in build farms / cloud
		// containers:
		for (int i = 0;
			 i < 20000 && pending_running_sensors_on_3D_scene() && !simulator_must_close(); i++)
		{
			std::this_thread::sleep_for(std::chrono::milliseconds(1));
		}

		if (pending_running_sensors_on_3D_scene() && !simulator_must_close())
		{
			MRPT_LOG_WARN(
				"Timeout waiting for async sensors to be simulated in opengl "
				"thread.");
			timlogger_.registerUserMeasure("timestep.timeout_3D_sensors", 1.0);
		}
	}
	tle4.stop();
	const double tWaitEnd = mrpt::Clock::nowDouble();

	// 6) If we have .rawlog generation enabled, process odometry, etc.
	mrpt::system::CTimeLoggerEntry tle5(timlogger_, "timestep.6.post_rawlog");

	internalPostSimulStepForRawlog();
	internalPostSimulStepForTrajectory();

	tle5.stop();

	const double tStepEnd = mrpt::Clock::nowDouble();
	internalUpdatePerformanceStats(
		(tWaitStart - tStepStart) + (tStepEnd - tWaitEnd), tWaitEnd - tWaitStart);

	// 7) User hooks:
	{
		// Held while they run, so removePostStepCallback() returns only once
		// a callback is not running. A copy, since they may add or remove
		// callbacks:
		auto lckCb = mrpt::lockHelper(postStepCallbacksMtx_);
		const auto callbacks = postStepCallbacks_;
		for (const auto& [id, cb] : callbacks)
		{
			if (postStepCallbacks_.count(id) == 0)
			{
				continue;  // removed by a former one
			}
			cb(get_simul_time());
		}
	}

	const double ts = timer_iteration_.Tac();
	timlogger_.registerUserMeasure("timestep", ts);
	if (ts > dt)
	{
		timlogger_.registerUserMeasure("timestep.too_slow_alert", ts);
	}
	return true;
}

double World::get_simul_timestep() const
{
	ASSERT_GE_(simulTimestep_, .0);
	static bool firstTimeCheck = true;

	auto lambdaMinimumSensorPeriod = [this]() -> std::optional<double>
	{
		std::optional<double> ret;
		for (const auto& veh : vehicles_)
		{
			if (!veh.second)
			{
				continue;
			}
			for (const auto& s : veh.second->getSensors())
			{
				const double T = s->sensor_period();
				if (ret)
				{
					mrpt::keep_min(*ret, T);
				}
				else
				{
					ret = T;
				}
			}
		}
		return ret;
	};

	if (simulTimestep_ == 0)
	{
		// `0` means auto-determine as the minimum of 5 ms and the shortest
		// sensor sample period.
		simulTimestep_ = 5e-3;

		auto sensorMinPeriod = lambdaMinimumSensorPeriod();
		if (sensorMinPeriod)
		{
			mrpt::keep_min(simulTimestep_, *sensorMinPeriod);
		}

		MRPT_LOG_INFO_FMT(
			"Physics simulation timestep automatically determined as: %.02f ms",
			1e3 * simulTimestep_);

		firstTimeCheck = false;	 // no need to check.
	}
	else if (firstTimeCheck)
	{
		firstTimeCheck = false;
		auto sensorMinPeriod = lambdaMinimumSensorPeriod();
		if (sensorMinPeriod && simulTimestep_ > *sensorMinPeriod)
		{
			MRPT_LOG_WARN_FMT(
				"Physics simulation timestep (%.02f ms) should be >= than the "
				"minimum sensor period (%.02f ms) to avoid missing sensor "
				"readings!!",
				1e3 * simulTimestep_, 1e3 * *sensorMinPeriod);
		}
	}

	return simulTimestep_;
}

void World::internalPostSimulStepForRawlog()
{
	if (save_to_rawlog_.empty())
	{
		return;
	}
	ASSERT_GT_(rawlog_odometry_rate_, 0.0);

	const double now = get_simul_time();
	const double T_odom = 1.0 / rawlog_odometry_rate_;

	if (rawlog_last_odom_time_.has_value() && (now - *rawlog_last_odom_time_) < T_odom)
	{
		return;	 // not yet
	}

	rawlog_last_odom_time_ = now;

	// Create one observation per robot:
	for (const auto& [vehName, veh] : vehicles_)
	{
		auto obs = mrpt::obs::CObservationOdometry::Create();
		obs->timestamp = get_simul_timestamp();
		obs->sensorLabel = "odom";
		obs->odometry = veh->getOdometry();

		obs->hasVelocities = true;
		obs->velocityLocal = veh->getRefVelocityLocal();

		internalOnObservation(*veh, obs);
	}
}

void World::internalPostSimulStepForTrajectory()
{
	using namespace std::string_literals;

	if (save_ground_truth_trajectory_.empty())
	{
		return;
	}
	ASSERT_GT_(ground_truth_rate_, 0.0);

	const double now = get_simul_time();
	const double T_odom = 1.0 / ground_truth_rate_;

	if (gt_last_time_.has_value() && (now - *gt_last_time_) < T_odom)
	{
		return;	 // not yet
	}

	gt_last_time_ = now;

	// Create one entry per robot.
	auto lck = mrpt::lockHelper(gt_io_mtx_);

	const double t = mrpt::Clock::toDouble(get_simul_timestamp());

	for (const auto& [vehName, veh] : vehicles_)
	{
		// One file per vehicle, created the first time (vehicles may be inserted
		// at runtime):
		auto [itOut, isNew] = gt_io_per_veh_.try_emplace(vehName);
		if (isNew)
		{
			const std::string fileName = mrpt::system::fileNameChangeExtension(
				save_ground_truth_trajectory_, vehName + ".txt"s);

			MRPT_LOG_INFO_STREAM("Creating ground truth file: " << fileName);

			itOut->second = std::fstream(fileName, std::ios::out);
		}

		const auto p = mrpt::poses::CPose3DQuat(veh->getCPose3D());

		// each row contains these elements separated by spaces:
		// timestamp x y z q_x q_y q_z q_w

		itOut->second << mrpt::format(
			"%f %f %f %f %f %f %f %f\n", t, p.x(), p.y(), p.z(), p.quat().x(), p.quat().y(),
			p.quat().z(), p.quat().w());
	}
}

void World::internal_simul_pre_step_terrain_elevation()
{
	// For each vehicle:
	// (1/2) Compute its 3D pose according to the mesh tilt angle.
	//       and apply gravity force.
	mrpt::tfest::TMatchingPairList corrs;
	mrpt::poses::CPose3D optimalTf;

	const World::VehicleList& lstVehs = getListOfVehicles();
	for (auto& [name, veh] : lstVehs)
	{
		const size_t nWheels = veh->getNumWheels();

		// 1) Compute its 3D pose according to the mesh tilt angle.
		// Idea: run a least-squares method to find the best
		// SE(3) transformation that map the wheels contact point,
		// as seen in local & global coordinates.
		// (For large tilt angles, may have to run it iteratively...)
		// -------------------------------------------------------------
		// the final downwards direction (unit vector (0,0,-1)) as seen in
		// vehicle local frame.
		mrpt::math::TPoint3D dir_down;
		for (int iter = 0; iter < 2; iter++)
		{
			const mrpt::math::TPose3D& cur_pose = veh->getPose();

			// This object is faster for repeated point projections
			const mrpt::poses::CPose3D cur_cpose(cur_pose);

			mrpt::math::TPose3D new_pose = cur_pose;
			corrs.clear();

			bool all_equal = true;
			std::optional<float> equal_zs;

			for (size_t iW = 0; iW < nWheels; iW++)
			{
				const Wheel& wheel = veh->getWheelInfo(iW);

				// Local frame
				mrpt::tfest::TMatchingPair corr;

				corr.localIdx = iW;
				corr.local = mrpt::math::TPoint3D(wheel.x, wheel.y, 0);

				// Global frame
				const mrpt::math::TPoint3D gPt = cur_cpose.composePoint(corr.local);

				const mrpt::math::TPoint3D gPtWheelsAxis =
					gPt + mrpt::math::TPoint3D(.0, .0, 0.5 * wheel.diameter);

				// Get "the ground" under my wheel axis:
				const float z = this->getHighestElevationUnder(gPtWheelsAxis);

				if (!equal_zs)
				{
					equal_zs = z;
				}
				if (std::abs(*equal_zs - z) > 1e-4)
				{
					all_equal = false;
				}

				corr.globalIdx = iW;
				corr.global = mrpt::math::TPoint3D(gPt.x, gPt.y, z);

				corrs.push_back(corr);
			}  // end for each Wheel

			// Special case for trailer vehicles with 2 wheels: use pin point with tractor as "3rd
			// wheel":
			if (nWheels == 2)
			{
				// Does the veh have a revolute joint?
				std::optional<mrpt::math::TPoint2D> anchorLocal;
				for (const auto& joint : joints_)
				{
					if (veh->getName() == joint.bodyA_name)
					{
						anchorLocal = joint.anchorA;
						break;
					}
					if (veh->getName() == joint.bodyB_name)
					{
						anchorLocal = joint.anchorB;
						break;
					}
				}
				if (anchorLocal)
				{
					// Local frame
					mrpt::tfest::TMatchingPair corr;

					corr.localIdx = corrs.size();
					corr.local = mrpt::math::TPoint3D(anchorLocal->x, anchorLocal->y, 0);

					// Global frame
					const mrpt::math::TPoint3D gPt = cur_cpose.composePoint(corr.local);

					const mrpt::math::TPoint3D gPtWheelsAxis =
						gPt + mrpt::math::TPoint3D(.0, .0, 0.5);

					// Get "the ground" under my wheel axis:
					const float z = this->getHighestElevationUnder(gPtWheelsAxis);

					if (!equal_zs)
					{
						equal_zs = z;
					}
					if (std::abs(*equal_zs - z) > 1e-4)
					{
						all_equal = false;
					}

					corr.globalIdx = corr.localIdx;
					corr.global = mrpt::math::TPoint3D(gPt.x, gPt.y, z);

					corrs.push_back(corr);
				}
			}

			// Find optimal pose:
			if (all_equal && equal_zs.has_value())
			{
				// Optimization: just use the constant elevation without optimizing:
				new_pose.z = *equal_zs;
				new_pose.pitch = 0;
				new_pose.roll = 0;
			}
			else if (corrs.size() >= 3)
			{
				// Register:
				double transf_scale;
				mrpt::poses::CPose3DQuat tmpl;

				mrpt::tfest::se3_l2(corrs, tmpl, transf_scale, true /*force scale unity*/);

				optimalTf = mrpt::poses::CPose3D(tmpl);

				new_pose.z = optimalTf.z();
				// Do NOT override yaw from the terrain fit: yaw is determined
				// solely by Box2D 2D dynamics. The se3_l2 fit may introduce a
				// spurious yaw component on tilted surfaces, causing drift.
				new_pose.pitch = optimalTf.pitch();
				new_pose.roll = optimalTf.roll();
			}
			else if (corrs.size() == 2)
			{
				// Two wheels only (e.g. a differential robot): the height and roll
				// of the rigid axle between them; no pitch information.
				const auto& a = corrs[0];
				const auto& b = corrs[1];
				const double dy = b.local.y - a.local.y;
				const double dz = b.global.z - a.global.z;
				new_pose.pitch = 0;
				if (std::abs(dy) > 1e-6)
				{
					// Height at the vehicle origin (local y=0) along the axle:
					new_pose.z = a.global.z + (0.0 - a.local.y) * dz / dy;
					new_pose.roll = std::asin(std::clamp(dz / dy, -1.0, 1.0));
				}
				else
				{
					new_pose.z = 0.5 * (a.global.z + b.global.z);
					new_pose.roll = 0;
				}
			}

			veh->setPose(new_pose);

		}  // end iters

		// compute "down" direction and store on vehicle for friction models:
		{
			const mrpt::poses::CPose3D vehPose(veh->getPose());
			mrpt::poses::CPose3D rot_only;
			rot_only.setRotationMatrix(vehPose.getRotationMatrix());
			rot_only.inverseComposePoint(.0, .0, -1.0, dir_down.x, dir_down.y, dir_down.z);
			veh->setSlopeDirection(dir_down);
		}

		// Gravity slope effect: Instead of applying gravity XY forces
		// directly to the Box2D body (which causes drift because the
		// friction model can't preemptively counteract them), we pass
		// the slope direction to the friction model via
		// TFrictionInput::gravSlopeForce.  The friction model then
		// includes the slope force in its computation and applies the
		// net result at each wheel contact point, which correctly
		// handles both static friction (vehicle holds on slope) and
		// sliding (friction limit exceeded).
	}  // end for each vehicle

	// (2/2) Collisions due to steep slopes

	// Make a list of objects subject to collide with the occupancy grid:
	// - Vehicles
	// - Blocks
	const World::BlockList& lstBlocks = getListOfBlocks();
	const size_t nObjs = lstVehs.size() + lstBlocks.size();
	obstacles_for_each_obj_.resize(nObjs);
	size_t objIdx = 0;
	for (auto& [name, veh] : lstVehs)
	{
		auto& e = obstacles_for_each_obj_.at(objIdx);
		if (!e.has_value())
		{
			e.emplace();
		}

		TInfoPerCollidableobj& ipv = e.value();
		ipv.pose = veh->getCPose3D();
		ipv.representativeHeight = 1.05 * veh->chassisZMax();
		ipv.contour = veh->getChassisShape();
		ipv.maxWorkableStepHeight = 0.55 * veh->getWheelInfo(0).diameter;

		const auto& tw = veh->getRefVelocityGlobal();
		ipv.speed = mrpt::math::TVector2D(tw.vx, tw.vy).norm();

		objIdx++;
	}

#if 0  // Do not process blocks for now...
	for (const auto& [name, block] : lstBlocks)
	{
		auto& e = obstacles_for_each_obj_.at(objIdx);
		objIdx++;

		// only for moving blocks:
		if (block->isStatic()) continue;
		const auto tw = block->getRefVelocityLocal();
		if (std::abs(tw.vx) < 1e-4 && std::abs(tw.vy) < 1e-4 && std::abs(tw.omega) < 1e-4) continue;

		if (!e.has_value()) e.emplace();

		TInfoPerCollidableobj& ipv = e.value();
		ipv.pose = block->getCPose3D();
		ipv.representativeHeight = 1.05 * block->block_z_max();
		ipv.contour = block->blockShape();
	}
#endif

	// For each object, create a ground body with fixtures at each potential collision point
	// around the vehicle, so it can collide with the environment:
	for (auto& e : obstacles_for_each_obj_)
	{
		if (!e.has_value())
		{
			continue;
		}

		TInfoPerCollidableobj& ipv = e.value();

		ipv.contour_heights.assign(ipv.contour.size(), 0);
		// 1) get obstacles around the vehicle: the ground under each contour
		// point, above the plane of the wheels there (a uniform slope is not an
		// obstacle, only a step on it). The ground is searched below a point
		// right above the contour point on that plane, so a tilted vehicle
		// samples it where its contour is:
		for (size_t k = 0; k < ipv.contour.size(); k++)
		{
			const auto ptOnPlane = ipv.pose.composePoint(
				mrpt::math::TPoint3D(ipv.contour.at(k).x, ipv.contour.at(k).y, 0));
			const auto query = mrpt::math::TPoint3Df(
				static_cast<float>(ptOnPlane.x), static_cast<float>(ptOnPlane.y),
				static_cast<float>(ptOnPlane.z + ipv.representativeHeight));
			const float z = getHighestElevationUnder(query);
			ipv.contour_heights.at(k) = z - static_cast<float>(ptOnPlane.z);
		}
		// 2) Create a Box2D "ground body" with square "fixtures" so the
		// vehicle can collide with the occ. grid:

		// Create Box2D objects upon first usage:
		if (!ipv.collide_body)
		{
			b2BodyDef bdef;
			ipv.collide_body = getBox2DWorld()->CreateBody(&bdef);
			ASSERT_(ipv.collide_body);
		}
		// Force move the body to the vehicle origins (to use obstacles in
		// local coords):
		ipv.collide_body->SetTransform(b2Vec2(ipv.pose.x(), ipv.pose.y()), .0f);

		// Create fixtures at their place (or disable it if no obstacle has
		// been sensed):
		ipv.collide_fixtures.resize(ipv.contour.size());
		for (size_t k = 0; k < ipv.contour.size(); k++)
		{
			const double obsW = 0.01 + ipv.speed * 0.07;

			if (!ipv.collide_fixtures[k].fixture)
			{
				// Physical properties of each "obstacle":
				// make the size proportional to speed to avoid "going thru" walls:
				b2PolygonShape sqrPoly;
				sqrPoly.SetAsBox(obsW, obsW);
				sqrPoly.m_radius = 1e-3;  // The "skin" depth of the body
				b2FixtureDef fixtureDef;
				fixtureDef.shape = &sqrPoly;
				fixtureDef.restitution = 0.1f;	// restitution_;
				fixtureDef.density = 0;	 // Fixed (inf. mass)
				fixtureDef.friction = 0.5f;	 // lateral_friction_;  // 0.5f;

				ipv.collide_fixtures[k].fixture = ipv.collide_body->CreateFixture(&fixtureDef);
			}

			const bool is_collision = ipv.contour_heights[k] > ipv.maxWorkableStepHeight;

			if (!is_collision)
			{
				// Box2D's way of saying: don't collide with this!
				ipv.collide_fixtures[k].fixture->SetSensor(true);
				ipv.collide_fixtures[k].fixture->GetUserData().pointer =
					INVISIBLE_FIXTURE_USER_DATA;
			}
			else
			{
				ipv.collide_fixtures[k].fixture->SetSensor(false);
				ipv.collide_fixtures[k].fixture->GetUserData().pointer = 0;

				b2PolygonShape* poly =
					dynamic_cast<b2PolygonShape*>(ipv.collide_fixtures[k].fixture->GetShape());
				ASSERT_(poly != nullptr);

				// At the contour point of the (2D, full size) Box2D chassis:
				const double cosYaw = std::cos(ipv.pose.yaw());
				const double sinYaw = std::sin(ipv.pose.yaw());
				const auto& c = ipv.contour.at(k);
				auto ptGlobal = mrpt::math::TPoint2D(
					ipv.pose.x() + cosYaw * c.x - sinYaw * c.y,
					ipv.pose.y() + sinYaw * c.x + cosYaw * c.y);
				ptGlobal.x = mrpt::round(ptGlobal.x / obsW) * obsW;
				ptGlobal.y = mrpt::round(ptGlobal.y / obsW) * obsW;

				const float lx = ptGlobal.x - ipv.pose.x();
				const float ly = ptGlobal.y - ipv.pose.y();

				poly->SetAsBox(obsW, obsW, b2Vec2(lx, ly), .0f /*angle*/);
			}
		}
	}  // end for object
}

const World::LUTCache& World::getLUTCacheOfObjects() const
{
	if (!lut2d_objects_is_up_to_date_)
	{
		internal_update_lut_cache();
	}

	return lut2d_objects_;
}

World::lut_2d_coordinates_t World::xy_to_lut_coords(const mrpt::math::TPoint2Df& p)
{
	constexpr float LUT_GRID_SIZE = 2.0;
	World::lut_2d_coordinates_t c;
	c.x = static_cast<int32_t>(p.x / LUT_GRID_SIZE);
	c.y = static_cast<int32_t>(p.y / LUT_GRID_SIZE);
	return c;
}

void World::internal_update_lut_cache() const
{
	lut2d_objects_is_up_to_date_ = true;

	lut2d_objects_.clear();
	lut2d_oversized_objects_.clear();
	for (const auto& [name, obj] : blocks_)
	{
		// All the cells under the block bounding box (not only those of its
		// vertices, which would miss the inner cells of large blocks):
		const auto p = obj->getCPose3D();
		auto bb = mrpt::math::TBoundingBoxf::PlusMinusInfinity();
		for (const auto& vertex : obj->blockShape())
		{
			const auto pt = p.composePoint({vertex.x, vertex.y, .0});
			bb.updateWithPoint({static_cast<float>(pt.x), static_cast<float>(pt.y), .0f});
		}
		if (bb.min.x > bb.max.x)
		{
			continue;  // empty shape
		}
		const auto c0 = xy_to_lut_coords(mrpt::math::TPoint2Df(bb.min.x, bb.min.y));
		const auto c1 = xy_to_lut_coords(mrpt::math::TPoint2Df(bb.max.x, bb.max.y));
		const auto nCells =
			static_cast<std::size_t>(c1.x - c0.x + 1) * static_cast<std::size_t>(c1.y - c0.y + 1);
		if (nCells > MAX_LUT_CELLS_PER_OBJECT)
		{
			lut2d_oversized_objects_.push_back(obj);
			continue;
		}
		for (int32_t cx = c0.x; cx <= c1.x; cx++)
		{
			for (int32_t cy = c0.y; cy <= c1.y; cy++)
			{
				lut2d_objects_[{cx, cy}].push_back(obj);
			}
		}
	}
}

void World::internalUpdatePerformanceStats(double physicsTime, double sensorsWaitTime)
{
	// Length of each measuring window, in simulated time:
	constexpr double windowLength = 2.0;  // [s]

	const double tSim = get_simul_time();
	const double tWall = mrpt::Clock::nowDouble();

	auto lck = mrpt::lockHelper(perfStatsMtx_);
	if (!perfWindowStartSim_)
	{
		return;	 // reset meanwhile
	}
	auto& cur = perfStatsCurrent_;
	cur.steps++;
	// Exclude the CPU-side sensors run within the step:
	cur.physics_time += std::max(0.0, physicsTime - perfSensorTimeInStep_);
	perfSensorTimeInStep_ = 0;
	cur.sensors_wait_time += sensorsWaitTime;

	if (tSim - *perfWindowStartSim_ < windowLength)
	{
		return;
	}
	cur.window_simul_time = tSim - *perfWindowStartSim_;
	cur.window_wall_time = tWall - *perfWindowStartWall_;
	cur.realtime_factor =
		cur.window_wall_time > 0 ? cur.window_simul_time / cur.window_wall_time : .0;
	cur.window_end_wall_time = tWall;

	perfStatsLast_ = std::move(cur);
	perfStatsCurrent_ = {};
	perfWindowStartSim_ = tSim;
	perfWindowStartWall_ = tWall;
}

World::PerformanceStats World::getPerformanceStats() const
{
	auto lck = mrpt::lockHelper(perfStatsMtx_);
	return perfStatsLast_;
}

void World::internalAddSensorProcessingTime(
	const std::string& key, double seconds, bool inSimulationThread)
{
	auto lck = mrpt::lockHelper(perfStatsMtx_);
	perfStatsCurrent_.sensors[key].processing_time += seconds;
	if (inSimulationThread)
	{
		perfSensorTimeInStep_ += seconds;
	}
}
