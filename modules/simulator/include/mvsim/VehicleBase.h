/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <box2d/b2_body.h>
#include <box2d/b2_fixture.h>
#include <box2d/b2_polygon_shape.h>
#include <box2d/b2_world.h>
#include <mrpt/img/TColor.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/viz/CSetOfLines.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mvsim/ClassFactory.h>
#include <mvsim/ControllerBase.h>
#include <mvsim/FrictionModels/FrictionBase.h>
#include <mvsim/Sensors/SensorBase.h>
#include <mvsim/Simulable.h>
#include <mvsim/Suspension.h>
#include <mvsim/VisualObject.h>
#include <mvsim/Wheel.h>
#include <mvsim/basic_types.h>

#include <atomic>
#include <map>
#include <mutex>
#include <string>

#include "CsvLogger.h"

namespace mvsim
{
/** Virtual base class for each vehicle "actor" in the simulation.
 * Derived classes implements different dynamical models (Differential,
 * Ackermann,...)
 *
 *  \ingroup virtual_interfaces_module
 */
class VehicleBase : public CVisualObject, public Simulable
{
   public:
	using Ptr = std::shared_ptr<VehicleBase>;

	/** Class factory: Creates a vehicle from XML description of type
	 * "<vehicle>...</vehicle>".  */
	static Ptr factory(World* parent, const rapidxml::xml_node<char>* xml_node);
	/// \overload
	static Ptr factory(World* parent, const std::string& xml_text);

	/** Register a new class of vehicles from XML description of type
	 * "<vehicle:class name='name'>...</vehicle:class>".  */
	static void register_vehicle_class(
		const World& parent, const rapidxml::xml_node<char>* xml_node);

	// ------- Interface with "World" ------
	virtual void simul_pre_timestep(const TSimulContext& context) override;
	virtual void simul_post_timestep(const TSimulContext& context) override;
	virtual void apply_force(
		const mrpt::math::TVector2D& force,
		const mrpt::math::TPoint2D& applyPoint = mrpt::math::TPoint2D(0, 0)) override;
	void setPoseAndVelocity(
		const mrpt::math::TPose3D& p, const mrpt::math::TTwist2D& dqLocal) override;

	/** Create bodies, fixtures, etc. for the dynamical simulation. May be
	 * overriden by derived classes */
	virtual void create_multibody_system(b2World& world);

	/** Get (an approximation of) the max radius of the vehicle, from its point
	 * of reference (in meters) */
	virtual double getMaxVehicleRadius() const { return maxRadius_; }

	/** Get the overall vehicle mass, excluding wheels. */
	virtual double getChassisMass() const { return chassis_mass_; }
	b2Body* getBox2DChassisBody() { return b2dBody_; }

	/// In local coordinates (this excludes the mass of wheels)
	mrpt::math::TPoint2D getChassisCenterOfMass() const { return chassis_com_; }

	size_t getNumWheels() const { return wheels_info_.size(); }
	const Wheel& getWheelInfo(const size_t idx) const { return wheels_info_[idx]; }
	Wheel& getWheelInfo(const size_t idx) { return wheels_info_[idx]; }

	/** Current velocity of each wheel's center point (in local coords). Call
	 * with veh_vel_local=getRefVelocityLocal() for ground-truth.  */
	std::vector<mrpt::math::TVector2D> getWheelsVelocityLocal(
		const mrpt::math::TTwist2D& veh_vel_local) const;

	/** Gets the current estimation of odometry-based velocity as reconstructed
	 * solely from wheels spinning velocities and geometry.
	 * This is the input of any realistic low-level controller onboard.
	 * \sa getRefVelocityLocal() */
	virtual mrpt::math::TTwist2D getVelocityLocalOdoEstimate() const = 0;

	/** Estimate the per-wheel torque needed to counteract gravity on a slope.
	 *  Returns the torque (in Nm) that would be needed per driven wheel
	 *  to hold the vehicle stationary on the current slope.
	 *  Positive = uphill resistance (opposing forward motion on an uphill).
	 *  \param[in] nDrivenWheels Number of driven wheels sharing the load.
	 */
	double estimateSlopeTorquePerWheel(size_t nDrivenWheels = 0) const;

	const TListSensors& getSensors() const { return sensors_; }
	TListSensors& getSensors() { return sensors_; }
	CSVLogger::Ptr getLoggerPtr(const std::size_t logger_index)
	{
		return loggers_.at(logger_index);
	}

	const std::vector<CSVLogger::Ptr>& getLoggers() const { return loggers_; }

	/** Get the 2D shape of the vehicle chassis, as set from the config file
	 * (only used for collision detection) */
	const mrpt::math::TPolygon2D& getChassisShape() const { return chassis_poly_; }

	/** Name of the vehicle frame in ROS (TF and message frame_id): "base_link"
	 * by default, or that of the optional XML tag <base_frame_id>. */
	const std::string& getBaseFrameId() const { return base_frame_id_; }

	/** Set the vehicle index in the World */
	void setVehicleIndex(size_t idx) { vehicle_index_ = idx; }
	/** Get the vehicle index in the World */
	size_t getVehicleIndex() const { return vehicle_index_; }
	void setRecording(bool record)
	{
		for (auto& logger : loggers_)
		{
			logger->setRecording(record);
		}
	}
	void clearLogs()
	{
		for (auto& logger : loggers_)
		{
			logger->clear();
		}
	}
	void newLogSession()
	{
		for (auto& logger : loggers_)
		{
			logger->newSession();
		}
	}

	virtual ControllerBaseInterface* getControllerInterface() = 0;

	void registerOnServer(mvsim::Client& c) override;

	b2Fixture* get_fixture_chassis() { return fixture_chassis_; }
	std::vector<b2Fixture*>& get_fixture_wheels() { return fixture_wheels_; }
	const b2Fixture* get_fixture_chassis() const { return fixture_chassis_; }
	const std::vector<b2Fixture*>& get_fixture_wheels() const { return fixture_wheels_; }

	void freeOpenGLResources() override
	{
		for (auto& sensor : sensors_)
		{
			sensor->freeOpenGLResources();
		}
	}
	void removeFromScenes() override
	{
		CVisualObject::removeFromScenes();
		for (auto& sensor : sensors_)
		{
			sensor->removeFromScenes();
		}
	}
	void chassisAndWheelsVisible(bool visible);

	double chassisZMin() const { return chassis_z_min_; }
	double chassisZMax() const { return chassis_z_max_; }

	/** The "down" direction (0,0,-1) in vehicle local frame, as computed
	 *  from the terrain slope. Updated each timestep by the terrain
	 *  elevation module. On flat ground this is (0,0,-1). On a slope,
	 *  the x/y components indicate the gravity slope force direction. */
	const mrpt::math::TPoint3D& getSlopeDirection() const { return slopeDir_; }

	/** Normal force on each wheel [N] (including the weight of the wheel) in
	 *  the last simulation step, see computeWheelLoads(). */
	const std::vector<double>& getWheelLoads() const { return wheelLoads_; }

	/// The friction model of each wheel
	const std::vector<FrictionBase::Ptr>& getFrictionModels() const { return frictions_; }
	void setSlopeDirection(const mrpt::math::TPoint3D& d) { slopeDir_ = d; }

	/** Gets the noisy, biased, odometry estimation.
	 */
	mrpt::poses::CPose2D getOdometry() const { return odometry_; }

	void resetOdometry()
	{
		odometry_ = mrpt::poses::CPose2D();
		odometry_pre_simul_pose_.reset();
	}

	/// The chassis suspension model, or nullptr if it is disabled
	const Suspension* getSuspension() const
	{
		return suspension_.initialized() ? &suspension_ : nullptr;
	}

	std::optional<mrpt::poses::CPose3D> chassisRelativePose() const override;

   protected:
	std::vector<CSVLogger::Ptr> loggers_;
	std::string log_path_;
	bool auto_start_recording_ = false;
	/// Period [s] (simulated time) between rows of the loggers (CSV files and
	/// log topics), set with <log_period>. 0: one row per simulation step.
	double log_period_ = 0;
	double last_log_time_ = -1;
	std::vector<bool> was_recording_;  //!< Per logger, at the last step
	std::string base_frame_id_ = "base_link";

	virtual void initLoggers();
	virtual void writeLogStrings();
	virtual void internalGuiUpdate(
		const mrpt::optional_ref<mrpt::viz::Scene>& viz,
		const mrpt::optional_ref<mrpt::viz::Scene>& physical, bool childrenOnly) override;

   protected:
	// Protected ctor for class factory
	VehicleBase(World* parent, size_t nWheels);

	/** Parse node <dynamics>: The derived-class part of load_params_from_xml(),
	 * also called in factory(). Includes parsing the <controller></controller>
	 * block. */
	virtual void dynamics_load_params_from_xml(const rapidxml::xml_node<char>* xml_node) = 0;

	/** Runs the controller and returns the motor torque for each wheel. It may
	 *  also fill wheelMotors_. */
	virtual std::vector<double> invoke_motor_controllers(const TSimulContext& context) = 0;

	/// Alternates the order in which wheel friction is solved, see simul_pre_timestep()
	bool reverseWheelOrder_ = false;

	std::vector<double> wheelLoads_;  //!< See getWheelLoads()

	/// Low-pass filtered chassis acceleration (vehicle frame) for load transfer
	mrpt::math::TVector2D accelForLoads_{0, 0};

	/** Normal force on each wheel [N] (including the weight of the wheel),
	 *  from the force and moment balance of the rigid vehicle: center of mass,
	 *  slope and (quasi-static) load transfer due to its acceleration. */
	std::vector<double> computeWheelLoads(const TSimulContext& context);

	Suspension::Config suspensionConfig_;  //!< From the <suspension> XML block
	Suspension suspension_;

	/// Builds suspension_ from suspensionConfig_, if enabled
	void initSuspension();
	/// Advances suspension_ with the motion of the vehicle in the last step
	void updateSuspension(const TSimulContext& context);

	/** For each wheel, the optional closed-loop motor model reported by the
	 *  controller in invoke_motor_controllers() (see MotorTorqueModel).
	 *  Empty means constant torques. */
	std::vector<MotorTorqueModel> wheelMotors_;

	virtual void invoke_motor_controllers_post_step([[maybe_unused]] const TSimulContext& context)
	{
	}

	CVisualObject* meAsCVisualObject() override { return this; }

	/** When true, friction forces are computed (for wheel spin updates and
	 *  logging) but NOT applied to the Box2D chassis body. This is set by
	 *  ideal controllers that directly override the vehicle twist, so that
	 *  friction reaction forces don't corrupt the kinematically-imposed
	 *  trajectory. */
	bool idealControllerActive_ = false;

	/** user-supplied index number: must be set/get'ed with setVehicleIndex()
	 * getVehicleIndex() (default=0) */
	size_t vehicle_index_ = 0;

	/** Instances of friction model for the vehicle-to-ground interaction, for each wheel */
	std::vector<FrictionBase::Ptr> frictions_;

	TListSensors sensors_;	//!< Sensors aboard

	// Chassis info:
	double chassis_mass_ = 15.0;
	mrpt::math::TPolygon2D chassis_poly_;

	/** Damping ("c" viscous friction coefficient) for linear velocities of the chassis on world */
	float linear_damping_ = 0.1;

	/** Damping ("c" viscous friction coefficient) for angular velocities of the chassis on world */
	float angular_damping_ = 0.1;

	/** Automatically computed from chassis_poly_ upon each change via
	 * updateMaxRadiusFromPoly() */
	double maxRadius_ = 0.1;

	double chassis_z_min_ = 0.05, chassis_z_max_ = 0.6;

	mrpt::img::TColor chassis_color_{0xff, 0x00, 0x00};

	/** center of mass. in local coordinates (this excludes the mass of wheels)
	 */
	mrpt::math::TPoint2D chassis_com_{0, 0};

	/** Gravity "down" direction in vehicle local frame. On flat ground = (0,0,-1).
	 *  Updated by internal_simul_pre_step_terrain_elevation() each timestep. */
	mrpt::math::TPoint3D slopeDir_{0, 0, -1};

	void updateMaxRadiusFromPoly();

	/** Noisy odometry parameters */
	struct OdometryNoise
	{
		// Initializes the multipliers with random factors near 1.0
		OdometryNoise();

		[[nodiscard]] mrpt::poses::CPose2D actualDeltaToNoisyOdo(
			const mrpt::poses::CPose2D& delta) const
		{
			return {
				delta.x() * x_multiplier, delta.y() * y_multiplier, delta.phi() * yaw_multiplier};
		}

		double x_multiplier;
		double y_multiplier;
		double yaw_multiplier;
	};
	OdometryNoise odometry_noise_;

	/** Wheels info.  The fixed size of this vector is set upon construction.
	 *  Derived classes must define the order of the wheels, e.g. [0]=rear left,
	 * etc.
	 */
	std::deque<Wheel> wheels_info_;

	// Box2D elements:
	b2Fixture* fixture_chassis_ = nullptr;	//!< Created at

	/** [0]:rear-left, etc. (depending on derived class). Size set at
	 * constructor. */
	std::vector<b2Fixture*> fixture_wheels_;

   private:
	// Called from internalGuiUpdate()
	void internal_internalGuiUpdate_sensors(
		const mrpt::optional_ref<mrpt::viz::Scene>& viz,
		const mrpt::optional_ref<mrpt::viz::Scene>& physical);
	// Called from internalGuiUpdate()
	void internal_internalGuiUpdate_forces(mrpt::viz::Scene& scene);
	// Called from internalGuiUpdate()
	void internal_internalGuiUpdate_trajectory();

	mrpt::viz::CSetOfObjects::Ptr glChassisViz_, glChassisPhysical_;
	std::vector<mrpt::viz::CSetOfObjects::Ptr> glWheelsViz_, glWheelsPhysical_;
	mrpt::viz::CSetOfLines::Ptr glForces_;
	mrpt::viz::CSetOfLines::Ptr glMotorTorques_;
	/** Static polyline of the "trajectory" controller path, if any (see
	 * ControllerBaseInterface::getTrajectoryPlotPoints()). Built once, lazily,
	 * and only ever toggled visible/invisible afterwards. */
	mrpt::viz::CSetOfLines::Ptr glTrajectory_;
	std::atomic_bool glInit_ = false;

	std::vector<mrpt::math::TSegment3D> forceSegmentsForRendering_;
	std::vector<mrpt::math::TSegment3D> torqueSegmentsForRendering_;
	std::mutex forceSegmentsForRenderingMtx_;

	/// Suspension: last pose of the wheels' body, and chassis pose relative to it
	std::optional<mrpt::math::TPose3D> suspensionPrevBasePose_;
	std::optional<mrpt::poses::CPose3D> chassisRelPose_;
	mutable std::mutex chassisRelPoseMtx_;
	/// Original poses of the custom visual parts linked to wheels
	std::map<std::string, mrpt::math::TPose3D> linkedObjectsPose0_;

	///  Accumulated noisy odometry.
	mrpt::poses::CPose2D odometry_;
	/// Temporary variable to detect pose change.
	std::optional<mrpt::poses::CPose3D> odometry_pre_simul_pose_;

   public:
	// data logger header entries
	static constexpr std::string_view DL_TIMESTAMP = "Timestamp";
	static constexpr std::size_t LOGGER_IDX_POSE = 0;
	static constexpr std::size_t LOGGER_IDX_WHEELS = 1;

	static constexpr std::string_view PL_Q_X = "q0x";
	static constexpr std::string_view PL_Q_Y = "q1y";
	static constexpr std::string_view PL_Q_Z = "q2z";
	static constexpr std::string_view PL_Q_YAW = "q3yaw";
	static constexpr std::string_view PL_Q_PITCH = "q4pitch";
	static constexpr std::string_view PL_Q_ROLL = "q5roll";
	static constexpr std::string_view PL_DQ_X = "dqx";
	static constexpr std::string_view PL_DQ_Y = "dqy";
	static constexpr std::string_view PL_DQ_W = "dqw";

	static constexpr std::string_view PL_ODO_X = "odo_x";
	static constexpr std::string_view PL_ODO_Y = "odo_y";
	static constexpr std::string_view PL_ODO_YAW = "odo_yaw";
	static constexpr std::string_view PL_SUSP_Z = "susp_z";
	static constexpr std::string_view PL_SUSP_ROLL = "susp_roll";
	static constexpr std::string_view PL_SUSP_PITCH = "susp_pitch";

	static constexpr std::string_view WL_TORQUE = "torque";
	static constexpr std::string_view WL_FORCE_Z = "force_z";
	static constexpr std::string_view WL_VEL_X = "velocity_x";
	static constexpr std::string_view WL_VEL_Y = "velocity_y";
	static constexpr std::string_view WL_FRIC_X = "friction_x";
	static constexpr std::string_view WL_FRIC_Y = "friction_y";

	bool isLogging() const;
};	// end VehicleBase

// Class factory:
typedef ClassFactory<VehicleBase, World*> TClassFactory_vehicleDynamics;
extern TClassFactory_vehicleDynamics classFactory_vehicleDynamics;

#define DECLARES_REGISTER_VEHICLE_DYNAMICS(CLASS_NAME) \
	DECLARES_REGISTER_CLASS1(CLASS_NAME, VehicleBase, World*)

#define REGISTER_VEHICLE_DYNAMICS(TEXTUAL_NAME, CLASS_NAME) \
	REGISTER_CLASS1(                                        \
		TClassFactory_vehicleDynamics, classFactory_vehicleDynamics, TEXTUAL_NAME, CLASS_NAME)
}  // namespace mvsim
