/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mvsim/FrictionModels/DefaultFriction.h>
#include <mvsim/FrictionModels/EllipseCurveMethod.h>
#include <mvsim/FrictionModels/FrictionBase.h>
#include <mvsim/FrictionModels/WardIagnemmaFriction.h>
#include <mvsim/VehicleBase.h>

#include <algorithm>
#include <cmath>
#include <limits>
#include <rapidxml.hpp>

using namespace mvsim;

TClassFactory_friction mvsim::classFactory_friction;

// Explicit registration calls seem to be one (the unique?) way to assure
// registration takes place:
void register_all_friction()
{
	static bool done = false;
	if (done)
	{
		return;
	}

	done = true;

	REGISTER_FRICTION("default", DefaultFriction)
	REGISTER_FRICTION("wardiagnemma", WardIagnemmaFriction)
	REGISTER_FRICTION("ellipse", EllipseCurveMethod)
}

FrictionBase::FrictionBase(VehicleBase& my_vehicle)
	: world_(my_vehicle.parent()), myVehicle_(my_vehicle)
{
}

FrictionBase::~FrictionBase() {}
FrictionBase::Ptr FrictionBase::factory(
	VehicleBase& parent, const rapidxml::xml_node<char>* xml_node)
{
	register_all_friction();

	using namespace std;
	using namespace rapidxml;

	if (!xml_node || 0 != strcmp(xml_node->name(), "friction"))
	{
		throw runtime_error("[FrictionBase::factory] Expected XML node <friction>");
	}

	// Parse:
	const xml_attribute<>* frict_class = xml_node->first_attribute("class");
	if (!frict_class || !frict_class->value())
	{
		throw runtime_error(
			"[FrictionBase::factory] Missing mandatory attribute 'class' in "
			"node <friction>");
	}

	return classFactory_friction.create(frict_class->value(), parent, xml_node);
}

void FrictionBase::setLogger(const std::weak_ptr<CSVLogger>& logger) { logger_ = logger; }

bool FrictionBase::contactHoldsWheel(const TFrictionInput& input, double vel_x, double R)
{
	// Speed below which a wheel is considered to be at rest [m/s]:
	constexpr double restSpeed = 0.01;

	if (input.longitudinalMass <= 0)
	{
		return true;
	}
	return std::abs(vel_x) < restSpeed && std::abs(input.wheel.getW() * R) < restSpeed;
}

double FrictionBase::desiredWheelAlpha(
	const TFrictionInput& input, double vel_x, double gravSlope_x, double R, bool contactHolds)
{
	const double dt = input.context.dt;
	double groundSpeed = vel_x;
	if (!contactHolds)
	{
		// The wheel center is accelerated along the slope by its share of the
		// vehicle weight within this step:
		groundSpeed += gravSlope_x * dt / input.longitudinalMass;
	}
	return (groundSpeed / R - input.wheel.getW()) / dt;
}

void FrictionBase::solveWheelSpin(
	const TFrictionInput& input, double otherTorque, double spinDamping, double desiredAlpha,
	double R, double maxF, double& F, double& alpha)
{
	const double dt = input.context.dt;
	const auto solve = [&](double motorTorque, double motorDamping)
	{
		// Effective inertia includes the reaction of the motor and the other
		// torques to the spin change (linearly-implicit integration):
		const double I = input.wheel.Iyy + dt * (motorDamping + spinDamping);
		const double torque = motorTorque + otherTorque;
		// No-slip force, reduced by the chassis reaction within the step: the
		// ground point speed changes by F*dt/longitudinalMass while the wheel
		// spins up by -R*F*dt/I.
		const double k =
			input.longitudinalMass > 0 ? 1.0 / (1.0 + I / (input.longitudinalMass * R * R)) : 1.0;
		F = std::clamp(k * (torque - I * desiredAlpha) / R, -maxF, maxF);
		alpha = (torque - R * F) / I;
	};

	const auto& m = input.motor;
	if (m.damping <= 0)
	{
		solve(input.motorTorque, 0);
		return;
	}

	solve(m.unsaturated, m.damping);

	// If the motor would end up saturated, it applies its limit all along the
	// step (exact, since the torque law is monotonic):
	const double endTorque = m.unsaturated - m.damping * dt * alpha;
	if (m.limit > 0 && std::abs(endTorque) > m.limit)
	{
		solve(endTorque > 0 ? m.limit : -m.limit, 0);
	}
}

void FrictionBase::rollingResistance(
	double C_rr, double Fnormal, double R, double w, double& T, double& dT_dw)
{
	T = 0;
	dT_dw = 0;
	if (C_rr <= 0)
	{
		return;
	}
	constexpr double k = 100.0;	 // [s/rad] sharpness of the tanh() sign approximation
	const double th = std::tanh(k * w);
	T = C_rr * Fnormal * R * th;
	dT_dw = C_rr * Fnormal * R * k * (1.0 - th * th);
}

void FrictionBase::solveContact(
	const TFrictionInput& input, double otherTorque, double spinDamping, double desiredAlpha,
	double R, double latForceToStick, const mrpt::math::TVector2D& slipVel, double maxF, double& Fx,
	double& Fy, double& alpha)
{
	// Forces to stick:
	solveWheelSpin(
		input, otherTorque, spinDamping, desiredAlpha, R, std::numeric_limits<double>::infinity(),
		Fx, alpha);
	Fy = latForceToStick;

	const double Fnorm = std::hypot(Fx, Fy);
	if (Fnorm <= maxF)
	{
		return;
	}

	// Sliding: Coulomb friction opposes the slip velocity (or, if it is
	// negligible, points along the force needed to stick):
	const double slipNorm = slipVel.norm();
	const double dy = slipNorm > 1e-4 ? -slipVel.y / slipNorm : Fy / Fnorm;
	Fy = maxF * dy;
	// Friction cannot reverse the lateral slip within the step:
	if ((Fy - latForceToStick) * Fy > 0)
	{
		Fy = std::clamp(latForceToStick, -maxF, maxF);
	}
	const double maxFx = std::sqrt(std::max(0.0, maxF * maxF - Fy * Fy));
	solveWheelSpin(input, otherTorque, spinDamping, desiredAlpha, R, maxFx, Fx, alpha);
}

void FrictionBase::solveRollerContact(
	const TFrictionInput& input, double otherTorque, double spinDamping, double R,
	const mrpt::math::TVector2D& vel_w, const mrpt::math::TVector2D& gravSlope_w, double maxF,
	double& Fx, double& Fy, double& alpha)
{
	using mrpt::math::TVector2D;

	const double dt = input.context.dt;
	const double gamma = input.wheel.roller_angle;
	ASSERT_(gamma != 0);

	// Roller axis (the only direction the ground can push the wheel along),
	// and the free rolling direction of the rollers, in the wheel frame:
	const TVector2D n(-std::sin(gamma), std::cos(gamma));
	const TVector2D t(std::cos(gamma), std::sin(gamma));

	// Inverse effective mass matrix of the chassis at the contact point, in
	// the wheel frame (zero if the chassis does not react to the wheel
	// forces, e.g. with ideal controllers):
	const bool chassisReacts = input.longitudinalMass > 0 && input.lateralMass > 0;
	const double Wxx = chassisReacts ? 1.0 / input.longitudinalMass : 0.0;
	const double Wyy = chassisReacts ? 1.0 / input.lateralMass : 0.0;
	const double Wxy = chassisReacts ? input.crossInvMass : 0.0;
	const auto W = [&](const TVector2D& u, const TVector2D& v)
	{ return u.x * (Wxx * v.x + Wxy * v.y) + u.y * (Wxy * v.x + Wyy * v.y); };
	const auto dot = [](const TVector2D& u, const TVector2D& v) { return u.x * v.x + u.y * v.y; };

	// Gravity along the slope accelerates the chassis within the step:
	const TVector2D g = chassisReacts ? gravSlope_w : TVector2D(0, 0);
	const double c = input.wheel.roller_damping;

	// Forces along the roller axis (f) and the free direction (Ft) such that,
	// at the end of the step, the contact point does not slip along n, and
	// the roller damping opposes its slip along t (implicit, so it is passive).
	// slip: initial slip velocity; invI: wheel spin compliance (0: the spin
	// does not change); torque: on the wheel, other than the ground one.
	// The slip at the end of the step is slip + dt*(b + M*(f*n + Ft*t)), with
	// M = W + R^2*invI*ex*ex' and b = W*g - ex*R*torque*invI.
	double f = 0;
	double Ft = 0;
	const auto solveForces = [&](const TVector2D& slip, double invI, double torque)
	{
		const auto M = [&](const TVector2D& u, const TVector2D& v)
		{ return W(u, v) + u.x * v.x * R * R * invI; };
		const double Mnn = M(n, n);
		const double Mnt = M(n, t);
		const double Mtt = M(t, t);
		const double bn = dot(n, slip) / dt + W(n, g) - n.x * R * torque * invI;
		const double bt = dot(t, slip) / dt + W(t, g) - t.x * R * torque * invI;
		//  Mnn*f + Mnt*Ft = -bn
		//  k*Mnt*f + (1 + k*Mtt)*Ft = -k*bt,  with k = c*dt
		const double k = c * dt;
		const double det = Mnn * (1 + k * Mtt) - k * Mnt * Mnt;
		if (det <= 0)
		{
			f = 0;
			Ft = 0;
			return;
		}
		f = (k * Mnt * bt - (1 + k * Mtt) * bn) / det;
		Ft = k * (Mnt * bn - Mnn * bt) / det;

		// Coulomb limit (a smaller impulse along the same direction is still
		// passive):
		const double norm = std::hypot(f, Ft);
		if (norm > maxF)
		{
			const double scale = maxF / norm;
			f *= scale;
			Ft *= scale;
		}
	};

	const TVector2D slip(vel_w.x - input.wheel.getW() * R, vel_w.y);
	double torque = 0;
	const auto solve = [&](double motorTorque, double motorDamping)
	{
		const double I = input.wheel.Iyy + dt * (motorDamping + spinDamping);
		torque = motorTorque + otherTorque;
		solveForces(slip, 1.0 / I, torque);
		alpha = (torque - R * (f * n.x + Ft * t.x)) / I;
	};

	const auto& m = input.motor;
	if (m.damping <= 0)
	{
		solve(input.motorTorque, 0);
	}
	else
	{
		solve(m.unsaturated, m.damping);
		// If the motor would end up saturated, it applies its limit all along
		// the step (as in solveWheelSpin()):
		const double endTorque = m.unsaturated - m.damping * dt * alpha;
		if (m.limit > 0 && std::abs(endTorque) > m.limit)
		{
			solve(endTorque > 0 ? m.limit : -m.limit, 0);
		}
	}

	// A wheel at rest is not spun by the ground unless its motor drives it
	// (as a non-backdrivable drivetrain or a brake): then it is stopped, and
	// the ground force only accounts for the chassis motion.
	if (chassisReacts && contactHoldsWheel(input, std::hypot(vel_w.x, vel_w.y), R) &&
		alpha * torque <= 0)
	{
		solveForces(vel_w, 0.0, 0.0);
		alpha = -input.wheel.getW() / dt;
	}

	Fx = f * n.x + Ft * t.x;
	Fy = f * n.y + Ft * t.y;
}
