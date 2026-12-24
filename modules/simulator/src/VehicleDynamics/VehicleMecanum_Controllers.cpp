/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mvsim/VehicleDynamics/VehicleMecanum.h>
#include <mvsim/World.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "xml_utils.h"

using namespace mvsim;

namespace
{
constexpr std::array<const char*, DynamicsMecanum::NUM_WHEELS> wheelNames = {
	"fl", "fr", "rl", "rr"};
}  // namespace

// ---------------------------------------------------------------------------
// raw
// ---------------------------------------------------------------------------
void DynamicsMecanum::ControllerRawForces::control_step(
	[[maybe_unused]] const DynamicsMecanum::TControllerInput& ci,
	DynamicsMecanum::TControllerOutput& co)
{
	co.wheel_torques = setpoint_torques;
}

void DynamicsMecanum::ControllerRawForces::load_config(const rapidxml::xml_node<char>& node)
{
	TParameterDefinitions params;
	params["T_fl"] = TParamEntry("%lf", &setpoint_torques[WHEEL_FL]);
	params["T_fr"] = TParamEntry("%lf", &setpoint_torques[WHEEL_FR]);
	params["T_rl"] = TParamEntry("%lf", &setpoint_torques[WHEEL_RL]);
	params["T_rr"] = TParamEntry("%lf", &setpoint_torques[WHEEL_RR]);
	parse_xmlnode_children_as_param(node, params);
}

// ---------------------------------------------------------------------------
// Twist teleop (common)
// ---------------------------------------------------------------------------
void DynamicsMecanum::ControllerTwistBase::teleop_interface(
	const TeleopInput& in, TeleopOutput& out)
{
	ControllerBase::teleop_interface(in, out);

	bool stop = false;
	{
		auto lck = mrpt::lockHelper(setpointMtx_);
		switch (in.keycode)
		{
			case 'W':
			case 'w':
				setpoint_.vx += 0.1;
				break;
			case 'S':
			case 's':
				setpoint_.vx -= 0.1;
				break;
			case 'Q':
			case 'q':
				setpoint_.vy += 0.1;
				break;
			case 'E':
			case 'e':
				setpoint_.vy -= 0.1;
				break;
			case 'A':
			case 'a':
				setpoint_.omega += 2.0 * M_PI / 180;
				break;
			case 'D':
			case 'd':
				setpoint_.omega -= 2.0 * M_PI / 180;
				break;
			case ' ':
				setpoint_ = {0, 0, 0};
				stop = true;
				break;
			default:
				break;
		};

		if (in.js && in.js->axes.size() >= 2)
		{
			const auto& js = in.js.value();
			// Left stick: translation. Right stick X axis (if any): rotation
			// (axis 2 is a trigger in many gamepads, resting at -1)
			setpoint_.vx = -js.axes[1] * joyMaxLinSpeed;
			setpoint_.vy = -js.axes[0] * joyMaxLinSpeed;
			setpoint_.omega = js.axes.size() > 3 ? -js.axes[3] * joyMaxAngSpeed : 0.0;
			if (js.buttons.size() > 3 && js.buttons[3])
			{
				setpoint_ = {0, 0, 0};
				stop = true;
			}
		}
	}
	if (stop)
	{
		onStopCommand();
	}

	const auto sp = setpoint();
	out.append_gui_lines += "[Controller=" + std::string(name()) + "]";
	out.append_gui_lines +=
		"Teleop keys:\n"
		"w/s=forward/backward.\n"
		"q/e=left/right (sideways).\n"
		"a/d=turn left/right.\n"
		"spacebar=stop.\n"
		"Joystick: left stick=move, right stick=turn.\n";
	out.append_gui_lines += mrpt::format(
		"setpoint: vx=%.03f vy=%.03f m/s omega=%.03f deg/s\n", sp.vx, sp.vy,
		mrpt::RAD2DEG(sp.omega));
}

// ---------------------------------------------------------------------------
// twist_pid
// ---------------------------------------------------------------------------
void DynamicsMecanum::ControllerTwistPID::control_step(
	const DynamicsMecanum::TControllerInput& ci, DynamicsMecanum::TControllerOutput& co)
{
	const auto sp = setpoint();
	const auto wSp = veh_.wheelSpeedsForTwist(sp);
	const double dt = ci.context.dt;

	// Wheel speed setpoints at their radius [m/s], optionally filtered:
	constexpr double zero_threshold = 0.001;  // m/s
	bool setpointIsZero = true;
	std::array<double, NUM_WHEELS> spVel{};
	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		auto& pid = PIDs_[i];
		pid.KP = KP;
		pid.KI = KI;
		pid.KD = KD;
		pid.N = N;
		pid.max_out = max_torque;
		pid.enable_antiwindup = enable_antiwindup;
		pid.enable_reference_filter = enable_reference_filter;
		pid.reference_filter_tau = reference_filter_tau;
		pid.reference_filter_order = reference_filter_order;

		spVel[i] = pid.filterReference(wSp[i] * 0.5 * veh_.getWheelInfo(i).diameter, dt);
		if (std::abs(spVel[i]) >= zero_threshold)
		{
			setpointIsZero = false;
		}
	}

	// Slope feedforward, in the PID output units (forward positive):
	std::array<double, NUM_WHEELS> ff{};
	if (enable_feedforward)
	{
		const b2Body* body = veh_.getBox2DChassisBody();
		const auto& down = veh_.getSlopeDirection();
		const double mg = body->GetMass() * veh_.parent()->get_gravity();
		const b2Vec2 com = body->GetLocalCenter();
		const double Fx = -mg * down.x;
		const double Fy = -mg * down.y;
		const auto F = veh_.rimForcesForWrench(Fx, Fy, com.x * Fy - com.y * Fx);
		for (size_t i = 0; i < NUM_WHEELS; i++)
		{
			ff[i] = feedforward_gain * 0.5 * veh_.getWheelInfo(i).diameter * F[i];
		}
	}

	const double maxT = max_torque > 0 ? max_torque : std::numeric_limits<double>::infinity();

	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		const auto& wheel = veh_.getWheelInfo(i);
		const double R = 0.5 * wheel.diameter;
		const double actVel = wheel.getW() * R;

		auto& pid = PIDs_[i];
		double sens = 0;
		auto& motor = co.wheel_motors[i];
		if (setpointIsZero)
		{
			// Braking toward a full stop: proportional action only (see the
			// differential twist_pid controller).
			pid.reset();
			co.wheel_torques[i] = std::clamp(KP * actVel - ff[i], -maxT, maxT);
			motor.unsaturated = ff[i] - KP * actVel;
			sens = KP;
		}
		else
		{
			// "-" because tau<0 makes the vehicle move forwards:
			co.wheel_torques[i] = -pid.compute(spVel[i] - actVel, dt, ff[i]);
			motor.unsaturated = pid.lastUnsaturatedOutput();
			sens = pid.lastOutputSensitivity();
		}
		// Motor model for the implicit integration of the wheel spin:
		// d(actVel)/d(w) = R
		motor.damping = sens * R;
		motor.limit = max_torque;
	}

	if (auto logger = veh_.getLoggerPtr(VehicleBase::LOGGER_IDX_WHEELS))
	{
		if (logger->isActive())
		{
			for (size_t i = 0; i < NUM_WHEELS; i++)
			{
				logger->updateColumn(std::string("pid_sp_w_") + wheelNames[i], wSp[i]);
				logger->updateColumn(
					std::string("pid_torque_") + wheelNames[i], co.wheel_torques[i]);
				logger->updateColumn(std::string("pid_feedforward_") + wheelNames[i], ff[i]);
			}
		}
	}
}

void DynamicsMecanum::ControllerTwistPID::onStopCommand()
{
	for (auto& pid : PIDs_)
	{
		pid.reset();
	}
}

void DynamicsMecanum::ControllerTwistPID::load_config(const rapidxml::xml_node<char>& node)
{
	TParameterDefinitions params;
	params["KP"] = TParamEntry("%lf", &KP);
	params["KI"] = TParamEntry("%lf", &KI);
	params["KD"] = TParamEntry("%lf", &KD);
	params["N"] = TParamEntry("%lf", &N);
	params["max_torque"] = TParamEntry("%lf", &max_torque);
	params["enable_antiwindup"] = TParamEntry("%bool", &enable_antiwindup);
	params["enable_feedforward"] = TParamEntry("%bool", &enable_feedforward);
	params["feedforward_gain"] = TParamEntry("%lf", &feedforward_gain);
	params["enable_reference_filter"] = TParamEntry("%bool", &enable_reference_filter);
	params["reference_filter_tau"] = TParamEntry("%lf", &reference_filter_tau);
	params["reference_filter_order"] = TParamEntry("%d", &reference_filter_order);
	params["joyMaxLinSpeed"] = TParamEntry("%lf", &joyMaxLinSpeed);
	params["joyMaxAngSpeed"] = TParamEntry("%lf", &joyMaxAngSpeed);

	// Initial setpoint:
	params["V"] = TParamEntry("%lf", &setpoint_.vx);
	params["VY"] = TParamEntry("%lf", &setpoint_.vy);
	params["W"] = TParamEntry("%lf_deg", &setpoint_.omega);

	parse_xmlnode_children_as_param(node, params);
}

// ---------------------------------------------------------------------------
// twist_ideal
// ---------------------------------------------------------------------------
void DynamicsMecanum::ControllerTwistIdeal::control_step(
	[[maybe_unused]] const DynamicsMecanum::TControllerInput& ci,
	DynamicsMecanum::TControllerOutput& co)
{
	co.wheel_torques = {0, 0, 0, 0};
	// The twist is imposed directly: friction reactions are not applied to
	// the chassis (set on every step, the vehicle resets it).
	veh_.idealControllerActive_ = true;
}

void DynamicsMecanum::ControllerTwistIdeal::on_post_step(
	[[maybe_unused]] const TSimulContext& context)
{
	veh_.setRefVelocityLocal(setpoint());
}

void DynamicsMecanum::ControllerTwistIdeal::load_config(const rapidxml::xml_node<char>& node)
{
	TParameterDefinitions params;
	params["joyMaxLinSpeed"] = TParamEntry("%lf", &joyMaxLinSpeed);
	params["joyMaxAngSpeed"] = TParamEntry("%lf", &joyMaxAngSpeed);
	parse_xmlnode_children_as_param(node, params);
}

// ---------------------------------------------------------------------------
// ros2_control
// ---------------------------------------------------------------------------
void DynamicsMecanum::ControllerJointCommands::control_step(
	const DynamicsMecanum::TControllerInput& ci, DynamicsMecanum::TControllerOutput& co)
{
	std::vector<MotorTorqueModel> motors;
	const auto torques = joints_.computeWheelTorques(veh_, ci.context.dt, motors);
	ASSERT_EQUAL_(torques.size(), static_cast<size_t>(NUM_WHEELS));
	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		co.wheel_torques[i] = torques[i];
		if (i < motors.size())
		{
			co.wheel_motors[i] = motors[i];
		}
	}
}

void DynamicsMecanum::ControllerJointCommands::on_post_step(const TSimulContext& context)
{
	joints_.updateStates(veh_, context.dt, {});
}

void DynamicsMecanum::ControllerJointCommands::load_config(const rapidxml::xml_node<char>& node)
{
	joints_.loadConfig(node, veh_);
}
