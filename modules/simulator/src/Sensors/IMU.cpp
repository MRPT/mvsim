/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/core/lock_helper.h>
#include <mrpt/poses/Lie/SO.h>
#include <mrpt/version.h>
#include <mrpt/viz/stock_objects.h>
#include <mvsim/Sensors/IMU.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>

#include <sstream>

#include "xml_utils.h"

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
// #include <mvsim/mvsim-msgs/ObservationXXX.pb.h>
#endif

using namespace mvsim;
using namespace rapidxml;

namespace
{
/** Parses the six off-diagonal misalignment terms "xy xz yx yz zx zy". */
std::array<double, 6> parseMisalignment(const std::string& s, const char* tagName)
{
	std::array<double, 6> m{};
	std::stringstream ss(s);
	for (auto& v : m)
	{
		ss >> v;
	}
	std::string rest;
	ASSERTMSG_(
		!ss.fail() && !(ss >> rest),
		mrpt::format(
			"IMU <%s>: expected six numbers 'xy xz yx yz zx zy', got '%s'", tagName, s.c_str()));
	return m;
}
}  // namespace

IMU::IMU(Simulable& parent, const rapidxml::xml_node<char>* root) : SensorBase(parent)
{
	IMU::loadConfigFrom(root);
}

void IMU::loadConfigFrom(const rapidxml::xml_node<char>* root)
{
	SensorBase::loadConfigFrom(root);
	SensorBase::make_sure_we_have_a_name("imu");

	// Noise-model defaults (same as old hard-coded values):
	noiseModel_.gyroscope.white_noise_std = 2e-4;  // [rad/s]
	noiseModel_.accelerometer.white_noise_std = 0.017;	// [m/s²]

	TParameterDefinitions params;
	params["pose"] = TParamEntry("%pose2d_ptr3d", &obs_model_.sensorPose);
	params["pose_3d"] = TParamEntry("%pose3d", &obs_model_.sensorPose);
	params["sensor_period"] = TParamEntry("%lf", &sensor_period_);
	params["orientation_std_noise"] = TParamEntry("%lf", &orientationStdNoise_);
	params["measure_orientation"] = TParamEntry("%bool", &measure_orientation_);

	// Legacy parameter names (kept for backward compatibility):
	params["angular_velocity_std_noise"] =
		TParamEntry("%lf", &noiseModel_.gyroscope.white_noise_std);
	params["linear_acceleration_std_noise"] =
		TParamEntry("%lf", &noiseModel_.accelerometer.white_noise_std);

	// New Forster-model parameter names:
	params["angular_velocity_white_noise_std_noise"] =
		TParamEntry("%lf", &noiseModel_.gyroscope.white_noise_std);
	params["linear_acceleration_white_noise_std_noise"] =
		TParamEntry("%lf", &noiseModel_.accelerometer.white_noise_std);
	params["angular_velocity_random_walk_std_noise"] =
		TParamEntry("%lf", &noiseModel_.gyroscope.random_walk_std);
	params["linear_acceleration_random_walk_std_noise"] =
		TParamEntry("%lf", &noiseModel_.accelerometer.random_walk_std);

	// Deterministic errors: constant bias, scale factors and misalignment:
	params["angular_velocity_bias"] = TParamEntry("%point3d", &noiseModel_.gyroscope.initial_bias);
	params["linear_acceleration_bias"] =
		TParamEntry("%point3d", &noiseModel_.accelerometer.initial_bias);
	params["angular_velocity_scale"] = TParamEntry("%scale3d", &noiseModel_.gyroscope.scale);
	params["linear_acceleration_scale"] = TParamEntry("%scale3d", &noiseModel_.accelerometer.scale);
	std::string gyroMisalignment;
	std::string accMisalignment;
	params["angular_velocity_misalignment"] = TParamEntry("%s", &gyroMisalignment);
	params["linear_acceleration_misalignment"] = TParamEntry("%s", &accMisalignment);

	// Parse XML params:
	parse_xmlnode_children_as_param(*root, params, varValues_);

	if (!gyroMisalignment.empty())
	{
		noiseModel_.gyroscope.misalignment =
			parseMisalignment(gyroMisalignment, "angular_velocity_misalignment");
	}
	if (!accMisalignment.empty())
	{
		noiseModel_.accelerometer.misalignment =
			parseMisalignment(accMisalignment, "linear_acceleration_misalignment");
	}
	// The bias random walk starts at the constant bias:
	noiseModel_.reset();

	// Pass params to the template obj:
	obs_model_.sensorLabel = name_;
}

void IMU::internalGuiUpdate(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	[[maybe_unused]] const mrpt::optional_ref<mrpt::viz::Scene>& physical,
	[[maybe_unused]] bool childrenOnly)
{
	// 1st time?
	if (!gl_sensor_origin_ && viz)
	{
		gl_sensor_origin_ = mrpt::viz::CSetOfObjects::Create();
		gl_sensor_origin_->castShadows(false);
		gl_sensor_origin_corner_ = mrpt::viz::stock_objects::CornerXYZSimple(0.15f);

		gl_sensor_origin_->insert(gl_sensor_origin_corner_);

		gl_sensor_origin_->setVisibility(false);
		insertIntoScene(viz->get(), gl_sensor_origin_);
		insertIntoScene(SensorBase::GetAllSensorsOriginViz(), gl_sensor_origin_);
	}

	const mrpt::poses::CPose3D p =
		mrpt::poses::CPose3D(vehicle_.getChassisPose()) + obs_model_.sensorPose;
	const auto pp = parent()->applyWorldRenderOffset(p);

	if (gl_sensor_origin_)
	{
		gl_sensor_origin_->setPose(pp);
	}
	if (glCustomVisual_)
	{
		glCustomVisual_->setPose(pp);
	}
}

void IMU::simul_pre_timestep([[maybe_unused]] const TSimulContext& context) {}

// Simulate sensor AFTER timestep, with the updated vehicle dynamical state:
void IMU::simul_post_timestep(const TSimulContext& context)
{
	Simulable::simul_post_timestep(context);

	if (SensorBase::should_simulate_sensor(context))
	{
		internal_simulate_imu(context);
	}
	// Keep sensor global pose up-to-date:
	const auto& p = vehicle_.getChassisPose();
	const auto globalSensorPose = p + obs_model_.sensorPose.asTPose();
	Simulable::setPose(globalSensorPose, false /*do not notify*/);
}

void IMU::internal_simulate_imu(const TSimulContext& context)
{
	using mrpt::obs::CObservationIMU;

	auto tle = mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.IMU");

	if (!noiseSeeded_)
	{
		noiseSeeded_ = true;
		if (seedNoiseGenerator(rng_))
		{
			noiseModel_.seed(rng_.drawUniform32bit());
		}
	}

	auto outObs = CObservationIMU::Create(obs_model_);

	outObs->timestamp = world_->get_simul_timestamp();
	outObs->sensorLabel = name_;

	const double dt = context.dt;

	// Chassis suspension, if any:
	const auto* veh = dynamic_cast<const VehicleBase*>(&vehicle_);
	const Suspension* susp = veh ? veh->getSuspension() : nullptr;

	// --- Angular velocity ---
	// Ground-truth: yaw-rate from the 2D dynamics, plus the roll and pitch
	// rates of the chassis with suspension.
	mrpt::math::TVector3D trueW(0.0, 0.0, vehicle_.getRefVelocityLocal().omega);
	if (susp)
	{
		trueW.x = susp->absoluteVelocity()[Suspension::ROLL];
		trueW.y = susp->absoluteVelocity()[Suspension::PITCH];
	}

	// The sensor measures in its own frame, rotated on the vehicle:
	const auto Rs = obs_model_.sensorPose.getRotationMatrix();
	const auto toSensor = [&Rs](const mrpt::math::TVector3D& v)
	{
		return mrpt::math::TVector3D(
			Rs(0, 0) * v.x + Rs(1, 0) * v.y + Rs(2, 0) * v.z,
			Rs(0, 1) * v.x + Rs(1, 1) * v.y + Rs(2, 1) * v.z,
			Rs(0, 2) * v.x + Rs(1, 2) * v.y + Rs(2, 2) * v.z);
	};

	const mrpt::math::TVector3D w = noiseModel_.applyGyroscope(toSensor(trueW), dt);

	outObs->set(mrpt::obs::IMU_WX, w.x);
	outObs->set(mrpt::obs::IMU_WY, w.y);
	outObs->set(mrpt::obs::IMU_WZ, w.z);

	// --- Linear acceleration ---
	const auto g = mrpt::math::TVector3D(0.0, 0.0, -world_->get_gravity());

	// Rotate the global-frame acceleration vector into the vehicle's
	// local frame.
	const auto globalAcc = vehicle_.getLinearAcceleration() - g;
	const auto R = mrpt::poses::CPose3D(vehicle_.getChassisPose()).getRotationMatrix();	 // 3×3

	mrpt::math::TVector3D trueAccLocal(
		R(0, 0) * globalAcc.x + R(1, 0) * globalAcc.y + R(2, 0) * globalAcc.z,
		R(0, 1) * globalAcc.x + R(1, 1) * globalAcc.y + R(2, 1) * globalAcc.z,
		R(0, 2) * globalAcc.x + R(1, 2) * globalAcc.y + R(2, 2) * globalAcc.z);

	if (susp)
	{
		// Acceleration of the sensor point due to the chassis heave, roll and
		// pitch about its pivot (on the ground, under its center of mass):
		const auto& a = susp->absoluteAcceleration();
		const auto& com = susp->params().com;
		const double x = obs_model_.sensorPose.x() - com.x;
		const double y = obs_model_.sensorPose.y() - com.y;
		const double z = obs_model_.sensorPose.z();
		trueAccLocal.x += z * a[Suspension::PITCH];
		trueAccLocal.y -= z * a[Suspension::ROLL];
		trueAccLocal.z += a[Suspension::HEAVE] + y * a[Suspension::ROLL] - x * a[Suspension::PITCH];
	}

	const mrpt::math::TVector3D linAccLocal =
		noiseModel_.applyAccelerometer(toSensor(trueAccLocal), dt);

	outObs->set(mrpt::obs::IMU_X_ACC, linAccLocal.x);
	outObs->set(mrpt::obs::IMU_Y_ACC, linAccLocal.y);
	outObs->set(mrpt::obs::IMU_Z_ACC, linAccLocal.z);

	// --- Orientation ---
	if (measure_orientation_)
	{
		// If using geo-referenced coordinates, get world to ENU rotation:
		const auto& w2enu = parent()->georeferenceOptions().world_to_enu_rotation;

		// Get vehicle pose on the world:
		const auto& p = mrpt::poses::CPose3D(vehicle_.getChassisPose());

		// compose with sensor pose + orientation noise:
		mrpt::math::CVectorFixed<double, 3> oriNoiseVec;
		rng_.drawGaussian1DVector(oriNoiseVec, 0.0, orientationStdNoise_);

		const auto oriNoiseRot = mrpt::poses::Lie::SO<3>::exp(oriNoiseVec);

		const mrpt::poses::CPose3D sensorPoseEnu =
			mrpt::poses::CPose3D::FromYawPitchRoll(w2enu, 0.0, 0.0) + (p + obs_model_.sensorPose) +
			mrpt::poses::CPose3D::FromRotationAndTranslation(
				oriNoiseRot, mrpt::math::TVector3D(0, 0, 0));

		mrpt::math::CQuaternionDouble q;
		sensorPoseEnu.getAsQuaternion(q);

		outObs->set(mrpt::obs::IMU_ORI_QUAT_W, q.r());
		outObs->set(mrpt::obs::IMU_ORI_QUAT_X, q.x());
		outObs->set(mrpt::obs::IMU_ORI_QUAT_Y, q.y());
		outObs->set(mrpt::obs::IMU_ORI_QUAT_Z, q.z());
	}

	// Save:
	{
		std::lock_guard<std::mutex> csl(last_obs_cs_);
		last_obs_ = std::move(outObs);
	}

	// publish as generic Protobuf (mrpt serialized) object:
	SensorBase::reportNewObservation(last_obs_, context);
}

void IMU::notifySimulableSetPose(const mrpt::math::TPose3D&)
{
	// The editor has moved the sensor in global coordinates.
	// Convert back to local:
	// const auto& p = vehicle_.getChassisPose();
	// sensor_params_.sensorPose = mrpt::poses::CPose3D(newPose - p);
}

void IMU::registerOnServer(mvsim::Client& c)
{
	using namespace std::string_literals;

	SensorBase::registerOnServer(c);

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
	// Topic:
	if (!publishTopic_.empty())
	{
		// c.advertiseTopic<mvsim_msgs::ObservationIMU>(publishTopic_ +
		// "_scan"s);
	}
#endif
}