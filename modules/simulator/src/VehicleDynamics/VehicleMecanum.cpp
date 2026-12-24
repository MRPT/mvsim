/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mvsim/VehicleDynamics/VehicleMecanum.h>
#include <mvsim/World.h>

#include <cmath>
#include <rapidxml.hpp>

#include "xml_utils.h"

using namespace mvsim;

namespace
{
struct WheelDefaults
{
	const char* tag;
	double x;
	double y;
	double rollerAngleDeg;
};
constexpr std::array<WheelDefaults, DynamicsMecanum::NUM_WHEELS> wheelDefaults = {{
	{"fl_wheel", 0.2, 0.2, 45.0},
	{"fr_wheel", 0.2, -0.2, -45.0},
	{"rl_wheel", -0.2, 0.2, -45.0},
	{"rr_wheel", -0.2, -0.2, 45.0},
}};
}  // namespace

DynamicsMecanum::DynamicsMecanum(World* parent) : VehicleBase(parent, NUM_WHEELS)
{
	chassis_mass_ = 10.0;
	chassis_z_min_ = 0.05;
	chassis_z_max_ = 0.25;
	chassis_color_ = mrpt::img::TColor(0x30, 0x60, 0xc0);

	chassis_poly_.clear();
	chassis_poly_.emplace_back(-0.25, -0.15);
	chassis_poly_.emplace_back(0.25, -0.15);
	chassis_poly_.emplace_back(0.25, 0.15);
	chassis_poly_.emplace_back(-0.25, 0.15);
	updateMaxRadiusFromPoly();

	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		auto& w = wheels_info_[i];
		w.x = wheelDefaults[i].x;
		w.y = wheelDefaults[i].y;
		w.diameter = 0.1;
		w.width = 0.05;
		w.mass = 0.3;
		w.recalcInertia();
		w.roller_angle = mrpt::DEG2RAD(wheelDefaults[i].rollerAngleDeg);
	}
	updateKinematics();
}

void DynamicsMecanum::dynamics_load_params_from_xml(const rapidxml::xml_node<char>* xml_node)
{
	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		auto& w = wheels_info_[i];
		if (const auto* xml_wheel = xml_node->first_node(wheelDefaults[i].tag); xml_wheel)
		{
			w.loadFromXML(xml_wheel);
		}
		if (w.joint_name.empty())
		{
			w.joint_name = std::string(wheelDefaults[i].tag) + "_joint";
		}
		ASSERTMSG_(
			w.hasRollers(), mrpt::format(
								"[DynamicsMecanum] Wheel '%s' must have a non-zero "
								"'roller_angle_deg'",
								wheelDefaults[i].tag));
	}
	updateKinematics();

	// Vehicle controller:
	if (const auto* xml_control = xml_node->first_node("controller"); xml_control)
	{
		const auto* control_class = xml_control->first_attribute("class");
		if (!control_class || control_class->value_size() == 0)
		{
			THROW_EXCEPTION("[DynamicsMecanum] Missing 'class' attribute in <controller> XML node");
		}
		const std::string sCtrlClass = control_class->value();
		if (sCtrlClass == ControllerRawForces::class_name())
		{
			controller_ = std::make_shared<ControllerRawForces>(*this);
		}
		else if (sCtrlClass == ControllerTwistPID::class_name())
		{
			controller_ = std::make_shared<ControllerTwistPID>(*this);
		}
		else if (sCtrlClass == ControllerTwistIdeal::class_name())
		{
			controller_ = std::make_shared<ControllerTwistIdeal>(*this);
		}
		else if (sCtrlClass == ControllerJointCommands::class_name())
		{
			controller_ = std::make_shared<ControllerJointCommands>(*this);
		}
		else
		{
			THROW_EXCEPTION_FMT(
				"[DynamicsMecanum] Unknown 'class'='%s' in <controller> XML node",
				sCtrlClass.c_str());
		}
		controller_->load_config(*xml_control);
	}

	if (!controller_)
	{
		controller_ = std::make_shared<ControllerRawForces>(*this);
	}
}

void DynamicsMecanum::updateKinematics()
{
	// Rows of the kinematics matrix: wheel i rolls without slipping along its
	// roller axis n (wheel frame) if  n.x * w_i * R_i = n . v_i, with v_i the
	// velocity of the wheel center in the wheel frame.
	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		const auto& w = wheels_info_[i];
		const double nx = -std::sin(w.roller_angle);
		const double ny = std::cos(w.roller_angle);
		ASSERTMSG_(
			std::abs(nx) > 1e-6, "[DynamicsMecanum] roller_angle_deg cannot be 0 or 180 deg");
		const double c = std::cos(w.yaw);
		const double s = std::sin(w.yaw);
		// v_i (wheel frame) = Rot(-yaw) * [vx - omega*y ; vy + omega*x]
		kinRows_[i] = {
			(nx * c - ny * s) / nx,
			(nx * s + ny * c) / nx,
			(nx * (s * w.x - c * w.y) + ny * (s * w.y + c * w.x)) / nx,
		};
	}

	// Pseudo-inverse: (A^T A)^-1 A^T
	double AtA[3][3] = {};
	for (size_t r = 0; r < 3; r++)
	{
		for (size_t col = 0; col < 3; col++)
		{
			for (size_t i = 0; i < NUM_WHEELS; i++)
			{
				AtA[r][col] += kinRows_[i][r] * kinRows_[i][col];
			}
		}
	}
	const double det = AtA[0][0] * (AtA[1][1] * AtA[2][2] - AtA[1][2] * AtA[2][1]) -
					   AtA[0][1] * (AtA[1][0] * AtA[2][2] - AtA[1][2] * AtA[2][0]) +
					   AtA[0][2] * (AtA[1][0] * AtA[2][1] - AtA[1][1] * AtA[2][0]);
	// (relative to the product of the diagonal, an upper bound of det(A^T A),
	// so the test does not depend on the vehicle size)
	ASSERTMSG_(
		det > 1e-9 * AtA[0][0] * AtA[1][1] * AtA[2][2],
		"[DynamicsMecanum] The vehicle twist cannot be recovered from the wheel speeds: "
		"check the wheel positions, yaw angles and roller angles");
	double inv[3][3];
	inv[0][0] = (AtA[1][1] * AtA[2][2] - AtA[1][2] * AtA[2][1]) / det;
	inv[0][1] = (AtA[0][2] * AtA[2][1] - AtA[0][1] * AtA[2][2]) / det;
	inv[0][2] = (AtA[0][1] * AtA[1][2] - AtA[0][2] * AtA[1][1]) / det;
	inv[1][0] = (AtA[1][2] * AtA[2][0] - AtA[1][0] * AtA[2][2]) / det;
	inv[1][1] = (AtA[0][0] * AtA[2][2] - AtA[0][2] * AtA[2][0]) / det;
	inv[1][2] = (AtA[0][2] * AtA[1][0] - AtA[0][0] * AtA[1][2]) / det;
	inv[2][0] = (AtA[1][0] * AtA[2][1] - AtA[1][1] * AtA[2][0]) / det;
	inv[2][1] = (AtA[0][1] * AtA[2][0] - AtA[0][0] * AtA[2][1]) / det;
	inv[2][2] = (AtA[0][0] * AtA[1][1] - AtA[0][1] * AtA[1][0]) / det;

	for (size_t r = 0; r < 3; r++)
	{
		for (size_t i = 0; i < NUM_WHEELS; i++)
		{
			kinPinv_[r][i] = 0;
			for (size_t k = 0; k < 3; k++)
			{
				kinPinv_[r][i] += inv[r][k] * kinRows_[i][k];
			}
		}
	}
}

std::array<double, DynamicsMecanum::NUM_WHEELS> DynamicsMecanum::wheelSpeedsForTwist(
	const mrpt::math::TTwist2D& t) const
{
	std::array<double, NUM_WHEELS> w{};
	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		const auto& a = kinRows_[i];
		const double R = 0.5 * wheels_info_[i].diameter;
		w[i] = (a[0] * t.vx + a[1] * t.vy + a[2] * t.omega) / R;
	}
	return w;
}

mrpt::math::TTwist2D DynamicsMecanum::twistFromWheelSpeeds(
	const std::array<double, NUM_WHEELS>& w) const
{
	double v[3] = {0, 0, 0};
	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		const double wR = w[i] * 0.5 * wheels_info_[i].diameter;
		for (size_t r = 0; r < 3; r++)
		{
			v[r] += kinPinv_[r][i] * wR;
		}
	}
	return {v[0], v[1], v[2]};
}

std::array<double, DynamicsMecanum::NUM_WHEELS> DynamicsMecanum::rimForcesForWrench(
	double Fx, double Fy, double Mz) const
{
	// The wrench is A' * F (virtual power), whose minimum-norm solution is
	// F = A * (A'A)^-1 * wrench = kinPinv' * wrench:
	std::array<double, NUM_WHEELS> F{};
	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		F[i] = kinPinv_[0][i] * Fx + kinPinv_[1][i] * Fy + kinPinv_[2][i] * Mz;
	}
	return F;
}

mrpt::math::TTwist2D DynamicsMecanum::getVelocityLocalOdoEstimate() const
{
	std::array<double, NUM_WHEELS> w{};
	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		w[i] = wheels_info_[i].getW();
	}
	return twistFromWheelSpeeds(w);
}

std::vector<double> DynamicsMecanum::invoke_motor_controllers(const TSimulContext& context)
{
	std::vector<double> torques(NUM_WHEELS, 0.0);
	wheelMotors_.assign(NUM_WHEELS, MotorTorqueModel());
	if (!controller_)
	{
		return torques;
	}

	// Reset before invoking, the ideal controller will re-set it if active:
	idealControllerActive_ = false;

	TControllerInput ci;
	ci.context = context;
	TControllerOutput co;
	controller_->control_step(ci, co);

	for (size_t i = 0; i < NUM_WHEELS; i++)
	{
		torques[i] = co.wheel_torques[i];
		wheelMotors_[i] = co.wheel_motors[i];
	}
	return torques;
}

void DynamicsMecanum::invoke_motor_controllers_post_step(const TSimulContext& context)
{
	if (controller_)
	{
		controller_->on_post_step(context);
	}
}
