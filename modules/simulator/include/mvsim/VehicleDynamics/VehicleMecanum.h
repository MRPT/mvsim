/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/core/lock_helper.h>
#include <mvsim/PID_Controller.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/WheelJointsInterface.h>

#include <array>
#include <mutex>

namespace mvsim
{
/** Holonomic vehicle with four mecanum wheels (wheels with rollers, see
 * Wheel::roller_angle), each driven by its own motor.
 *
 * Wheels: `fl_wheel`, `fr_wheel`, `rl_wheel`, `rr_wheel` (front/rear,
 * left/right), with default roller angles +45, -45, -45 and +45 deg (the usual
 * layout: seen from above, the rollers on top of the wheels form an "X", and
 * those touching the ground a diamond), so that, without slip, each wheel spin
 * speed w_i (rad/s) for a vehicle twist (vx, vy, omega) is:
 *
 *  - FL: w*R = vx - vy - (lx+ly)*omega
 *  - FR: w*R = vx + vy + (lx+ly)*omega
 *  - RL: w*R = vx + vy - (lx+ly)*omega
 *  - RR: w*R = vx - vy + (lx+ly)*omega
 *
 * with lx, ly the longitudinal and lateral distances from the vehicle frame
 * to the wheels (as in ROS mecanum_drive_controller). Any other roller angle
 * or wheel layout can be set in the XML (`roller_angle_deg` and yaw of each
 * wheel, e.g. 90 deg omni wheels yawed +-45 deg for an "X-drive"), as long as
 * the vehicle twist can be recovered from the wheel speeds.
 *
 * The ground forces on the wheels come from the friction model ("default"),
 * along the roller axis of each wheel, so the vehicle may slip, e.g. when
 * accelerating beyond the traction limits (about mu*g/sqrt(2) forward or
 * sideways with 45 deg rollers). A wheel at rest is held unless its motor
 * drives it, so the vehicle does not creep on slopes.
 *
 * Controllers: `raw` (constant torques), `twist_ideal`, `twist_pid` (one PID
 * per wheel speed, the setpoints from the inverse kinematics; uses the "vy"
 * of twist commands) and `ros2_control` (per-wheel joint commands, e.g. from
 * mecanum_drive_controller).
 *
 * \ingroup vehicle_dynamics_module
 */
class DynamicsMecanum : public VehicleBase
{
	DECLARES_REGISTER_VEHICLE_DYNAMICS(DynamicsMecanum)

   public:
	enum
	{
		WHEEL_FL = 0,
		WHEEL_FR = 1,
		WHEEL_RL = 2,
		WHEEL_RR = 3,
		NUM_WHEELS = 4
	};

	DynamicsMecanum(World* parent);

	/** @name Controllers
		@{ */

	struct TControllerInput
	{
		TSimulContext context;
	};

	struct TControllerOutput
	{
		/** Torque of each wheel motor [N.m], in the order of WHEEL_FL...
		 * Negative torques make the vehicle move forwards, as in other
		 * vehicles. */
		std::array<double, NUM_WHEELS> wheel_torques = {0, 0, 0, 0};

		/** Optional closed-loop models of the motors, see MotorTorqueModel */
		std::array<MotorTorqueModel, NUM_WHEELS> wheel_motors;
	};

	/** Virtual base for controllers of vehicles of type DynamicsMecanum */
	using ControllerBase = ControllerBaseTempl<DynamicsMecanum>;

	/** Constant torque on each wheel (XML: `<T_fl>`, `<T_fr>`, `<T_rl>`,
	 * `<T_rr>` [N.m]) */
	class ControllerRawForces : public ControllerBase
	{
	   public:
		ControllerRawForces(DynamicsMecanum& veh) : ControllerBase(veh) {}
		static const char* class_name() { return "raw"; }

		std::array<double, NUM_WHEELS> setpoint_torques = {0, 0, 0, 0};

		void control_step(
			const DynamicsMecanum::TControllerInput& ci,
			DynamicsMecanum::TControllerOutput& co) override;
		void load_config(const rapidxml::xml_node<char>& node) override;
	};

	/** Common base of the controllers that accept twist commands, with
	 * holonomic teleoperation (keys w/s: vx, q/e: vy, a/d: omega; joystick:
	 * left stick for vx and vy, right stick X axis for omega) */
	class ControllerTwistBase : public ControllerBase
	{
	   public:
		ControllerTwistBase(DynamicsMecanum& veh) : ControllerBase(veh) {}

		bool setTwistCommand(const mrpt::math::TTwist2D& t) override
		{
			auto lck = mrpt::lockHelper(setpointMtx_);
			setpoint_ = t;
			return true;
		}

		/** Returns the current setpoint of the controller */
		mrpt::math::TTwist2D setpoint() const
		{
			auto lck = mrpt::lockHelper(setpointMtx_);
			return setpoint_;
		}

		void teleop_interface(const TeleopInput& in, TeleopOutput& out) override;

		double joyMaxLinSpeed = 1.0;
		double joyMaxAngSpeed = 0.5;

	   protected:
		virtual void onStopCommand() {}
		virtual const char* name() const = 0;

		mrpt::math::TTwist2D setpoint_{0, 0, 0};
		mutable std::mutex setpointMtx_;
	};

	/** One PID per wheel, on the wheel speed (at its radius, in m/s), with
	 * the setpoints from the inverse kinematics of the commanded twist
	 * (vx, vy, omega). */
	class ControllerTwistPID : public ControllerTwistBase
	{
	   public:
		ControllerTwistPID(DynamicsMecanum& veh) : ControllerTwistBase(veh) {}
		static const char* class_name() { return "twist_pid"; }

		void control_step(
			const DynamicsMecanum::TControllerInput& ci,
			DynamicsMecanum::TControllerOutput& co) override;
		void load_config(const rapidxml::xml_node<char>& node) override;

		/// PID controller parameters
		double KP = 10;
		double KI = 0;
		double KD = 0;
		/** Derivative filter coefficient (0=unfiltered, typical: 2-20) */
		double N = 0;
		/// Maximum abs. value torque (for clamp) [Nm]
		double max_torque = 100;
		bool enable_antiwindup = false;

		/** Slope feedforward: the wheel torques that hold the vehicle against
		 *  gravity along the ground (see rimForcesForWrench()) */
		bool enable_feedforward = false;

		/** Gain for slope feedforward (1.0 = full compensation) */
		double feedforward_gain = 1.0;

		/** Enable reference (setpoint) filter, see PID_Controller */
		bool enable_reference_filter = false;

		/** Time constant for reference filter [seconds] */
		double reference_filter_tau = 0.1;

		/** Order of the reference filter (1 or 2) */
		int reference_filter_order = 1;

	   protected:
		void onStopCommand() override;
		const char* name() const override { return class_name(); }

	   private:
		std::array<PID_Controller, NUM_WHEELS> PIDs_;
	};

	/** Ideal ("fake") controller, which perfectly and instantaneously sets
	 * the vehicle twist setpoint as vehicle twist. */
	class ControllerTwistIdeal : public ControllerTwistBase
	{
	   public:
		ControllerTwistIdeal(DynamicsMecanum& veh) : ControllerTwistBase(veh) {}
		static const char* class_name() { return "twist_ideal"; }

		void control_step(
			const DynamicsMecanum::TControllerInput& ci,
			DynamicsMecanum::TControllerOutput& co) override;
		void on_post_step(const TSimulContext& context) override;
		void load_config(const rapidxml::xml_node<char>& node) override;

	   protected:
		const char* name() const override { return class_name(); }
	};

	/** Per-wheel joint commands from an external controller (e.g.
	 * ros2_control mecanum_drive_controller), see WheelJointsInterface. */
	class ControllerJointCommands : public ControllerBase
	{
	   public:
		ControllerJointCommands(DynamicsMecanum& veh) : ControllerBase(veh) {}
		static const char* class_name() { return "ros2_control"; }

		void control_step(
			const DynamicsMecanum::TControllerInput& ci,
			DynamicsMecanum::TControllerOutput& co) override;
		void on_post_step(const TSimulContext& context) override;
		void load_config(const rapidxml::xml_node<char>& node) override;

		WheelJointsInterface* wheelJointsInterface() override { return &joints_; }

	   private:
		WheelJointsInterface joints_;
	};

	const ControllerBase::Ptr& getController() const { return controller_; }
	ControllerBase::Ptr& getController() { return controller_; }
	ControllerBaseInterface* getControllerInterface() override { return controller_.get(); }

	/** @} */  // end controllers

	/** Odometry velocity: the vehicle twist from the wheel speeds, assuming
	 * no slip (least squares). */
	mrpt::math::TTwist2D getVelocityLocalOdoEstimate() const override;

	/** Wheel spin speeds [rad/s] that, without slip, give the vehicle twist
	 * (vx,vy,omega), in the vehicle frame (inverse kinematics). */
	std::array<double, NUM_WHEELS> wheelSpeedsForTwist(const mrpt::math::TTwist2D& t) const;

	/** Vehicle twist from the wheel spin speeds [rad/s], assuming no slip
	 * (forward kinematics, least squares). */
	mrpt::math::TTwist2D twistFromWheelSpeeds(const std::array<double, NUM_WHEELS>& w) const;

	/** Forces at the wheel rims [N] (along their rolling direction, forward
	 * positive) that apply the force (Fx, Fy) and the moment Mz (about the
	 * vehicle frame origin) to the vehicle, with the minimum sum of squares. */
	std::array<double, NUM_WHEELS> rimForcesForWrench(double Fx, double Fy, double Mz) const;

   protected:
	void dynamics_load_params_from_xml(const rapidxml::xml_node<char>* xml_node) override;
	std::vector<double> invoke_motor_controllers(const TSimulContext& context) override;
	void invoke_motor_controllers_post_step(const TSimulContext& context) override;

   private:
	ControllerBase::Ptr controller_;  //!< The installed controller

	/** Kinematics: wheel i rolls without slipping if
	 * w_i*R_i = kinRows_[i] . (vx, vy, omega) */
	std::array<std::array<double, 3>, NUM_WHEELS> kinRows_{};
	/** Pseudo-inverse of the kinematics matrix (3x4) */
	std::array<std::array<double, NUM_WHEELS>, 3> kinPinv_{};

	void updateKinematics();
};

}  // namespace mvsim
