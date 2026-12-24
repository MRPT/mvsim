/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mvsim/ClassFactory.h>
#include <mvsim/CsvLogger.h>
#include <mvsim/Wheel.h>
#include <mvsim/basic_types.h>	// fwrd decls.

#include <algorithm>
#include <cmath>
#include <limits>
#include <optional>

namespace mvsim
{
/** @addtogroup friction_module  Friction simulation module
 * \ingroup mvsim_simulator_module
 */

/** Linear model of a closed-loop motor controller (e.g. a wheel velocity PID)
 *  around the current wheel spin speed w. The torque it applies (forward
 *  positive) if the wheel spin becomes w' is:
 *  `clamp(unsaturated - damping * (w' - w), -limit, limit)`.
 *  Friction models use it to integrate the wheel spin implicitly, so stiff
 *  controllers remain stable for any simulation time step.
 * \ingroup friction_module
 */
struct MotorTorqueModel
{
	double damping = 0;	 //!< [N.m.s/rad], >=0. 0 means a constant torque
	double unsaturated = 0;	 //!< [N.m] torque at the current w, before clamping
	double limit = std::numeric_limits<double>::infinity();	 //!< [N.m] (<=0: none)
};

/** Virtual base class for all friction models
 * \ingroup friction_module
 */
class FrictionBase
{
   public:
	using Ptr = std::shared_ptr<FrictionBase>;

	FrictionBase(VehicleBase& my_vehicle);
	virtual ~FrictionBase();

	/** Class factory: Creates a friction object from XML description of type
	 * "<friction>...</friction>".  */
	static FrictionBase::Ptr factory(VehicleBase& parent, const rapidxml::xml_node<char>* xml_node);

	struct TFrictionInput
	{
		const TSimulContext& context;
		Wheel& wheel;

		/** Weight on this wheel from the car chassis (Newtons), excluding the
		 * weight of the wheel itself.
		 */
		double Fz = 0;

		/** The force applied by the motor to the wheel (Nm). Negative means
		 * backwards, which makes the vehicle go forwards. */
		double motorTorque = 0;

		/** Effective mass of the chassis at the wheel contact point along the
		 *  wheel lateral and longitudinal directions [kg], for the friction
		 *  impulses that cancel the wheel slip in one time step. If 0, the wheel
		 *  share of the vehicle mass is used laterally, and the chassis is
		 *  assumed not to react to the longitudinal force within the step. */
		double lateralMass = 0;
		double longitudinalMass = 0;

		/** Off-diagonal term of the inverse effective mass matrix of the
		 *  chassis at the wheel contact point, in the wheel frame [1/kg]:
		 *  the velocity change along the wheel longitudinal direction per unit
		 *  impulse along its lateral direction (and vice versa). Its diagonal
		 *  terms are 1/longitudinalMass and 1/lateralMass. Needed for forces
		 *  along directions other than these two (e.g. mecanum rollers).
		 *  Only meaningful if both masses are >0. */
		double crossInvMass = 0;

		/** Optional closed-loop motor model, only used if its damping is >0.
		 *  Then, it replaces motorTorque in the wheel spin dynamics. */
		MotorTorqueModel motor;

		/** Instantaneous velocity vector (in vehicle local coordinates) of the wheel
		 *  center of gravity (cog) point. */
		mrpt::math::TVector2D wheelCogLocalVel{0, 0};

		/** Gravity slope force (Newtons) acting on this wheel's share of the
		 *  vehicle mass, in vehicle local coordinates. This allows friction
		 *  models to preemptively counteract gravity on slopes, preventing
		 *  drift. On flat ground this is (0,0). */
		mrpt::math::TVector2D gravSlopeForce{0, 0};

		/** If set, overrides friction model's mu (from PropertyRegion) */
		std::optional<double> mu_override;

		/** If set, overrides friction model's C_rr (from PropertyRegion) */
		std::optional<double> C_rr_override;

		TFrictionInput(const TSimulContext& _context, Wheel& _wheel)
			: context(_context), wheel(_wheel)
		{
		}
	};

	/** Evaluates the net force on this wheel (in vehicle local coordinates).
	 * Refer to the manual for the theorical model. */
	virtual mrpt::math::TVector2D evaluate_friction(
		const FrictionBase::TFrictionInput& input) const = 0;

	/** Peak friction coefficient of the model (ratio of maximum friction force
	 *  to normal force), e.g. to estimate traction limits. */
	virtual double peakFrictionCoefficient() const = 0;

	/** Whether the model supports wheels with rollers (see
	 *  Wheel::roller_angle). Checked when loading the vehicle. */
	virtual bool supportsRollers() const { return false; }

	bool hasLogger() const { return logger_.has_value(); }
	void setLogger(const std::weak_ptr<CSVLogger>& logger);

   protected:
	World* world_;
	VehicleBase& myVehicle_;

	/** Gravity on slopes: the component of gravity along the ground acts on the
	 * chassis, and the ground friction that balances it goes through the wheel
	 * spin dynamics, so the motors must provide the torque to hold or climb a
	 * slope. The exception is a wheel at rest (both its spin and the velocity
	 * of its center below a small threshold): then the contact patch holds it,
	 * as a non-backdrivable drivetrain or a brake would, so a vehicle stopped
	 * on a slope does not creep. Also when the chassis does not react to
	 * forces (ideal controllers), since gravity is not applied to it then.
	 * \return true if the contact patch absorbs the gravity component. */
	static bool contactHoldsWheel(const TFrictionInput& input, double vel_x, double R);

	/** Desired wheel spin acceleration for rolling without slipping within the
	 * step, from the longitudinal velocity of the wheel center (vel_x) and,
	 * unless the contact holds the wheel, the change of that velocity within
	 * the step due to this wheel share of gravity along the slope (gravSlope_x).
	 * \sa contactHoldsWheel() */
	static double desiredWheelAlpha(
		const TFrictionInput& input, double vel_x, double gravSlope_x, double R, bool contactHolds);

	/** Solves the wheel spin dynamics in one time step:
	 *  `Iyy * alpha = motor_torque + otherTorque - R * F`, where the motor
	 *  torque comes from input.motor (implicit) or input.motorTorque, and F is
	 *  the longitudinal ground force, the one making the wheel roll without
	 *  slipping at the end of the step (also accounting for the chassis
	 *  reaction, see input.longitudinalMass) unless it exceeds maxF in
	 *  magnitude.
	 *  \param[in] otherTorque Torques other than the motor one (bearing
	 *  damping, rolling resistance) at the current spin speed [N.m]
	 *  \param[in] spinDamping Decrease of otherTorque per unit increase of the
	 *  spin speed [N.m.s/rad], >=0, so it is integrated implicitly too.
	 *  \param[out] F Longitudinal friction force on the wheel [N]
	 *  \param[out] alpha Wheel angular acceleration [rad/s^2]
	 */
	static void solveWheelSpin(
		const TFrictionInput& input, double otherTorque, double spinDamping, double desiredAlpha,
		double R, double maxF, double& F, double& alpha);

	/** Longitudinal friction force still available within the friction circle
	 *  of radius maxF, given the current forces Fx, Fy [N]. */
	static double remainingLongitudinalForce(double maxF, double Fx, double Fy)
	{
		return std::max(0.0, std::sqrt(std::max(0.0, maxF * maxF - Fy * Fy)) - std::abs(Fx));
	}

	/** Rolling resistance torque opposing the wheel spin w [rad/s]:
	 *  `T = C_rr * Fnormal * R * tanh(100 w)` (smooth near w=0), and its
	 *  derivative with respect to w, for implicit integration. */
	static void rollingResistance(
		double C_rr, double Fnormal, double R, double w, double& T, double& dT_dw);

	/** Solves the longitudinal (wheel spin, see solveWheelSpin()) and lateral
	 *  friction forces of a wheel with Coulomb's law: if the forces that cancel
	 *  the wheel slip within the step (latForceToStick for the lateral one) fit
	 *  in the friction circle of radius maxF, they are used (sticking);
	 *  otherwise the wheel slides with a force of magnitude maxF opposing its
	 *  slip velocity (in the wheel frame).
	 *  \param[out] Fx Longitudinal friction force [N]
	 *  \param[out] Fy Lateral friction force [N]
	 *  \param[out] alpha Wheel angular acceleration [rad/s^2]
	 */
	static void solveContact(
		const TFrictionInput& input, double otherTorque, double spinDamping, double desiredAlpha,
		double R, double latForceToStick, const mrpt::math::TVector2D& slipVel, double maxF,
		double& Fx, double& Fy, double& alpha);

	/** Solves the contact of a wheel with rollers (mecanum or omni wheels,
	 *  see Wheel::roller_angle): the ground pushes the wheel along the roller
	 *  axis \f$ \mathbf{n} \f$ with the force that cancels the slip velocity
	 *  of the contact point along that axis at the end of the step (accounting
	 *  for the wheel spin dynamics, as solveWheelSpin(), and the chassis
	 *  reaction, see TFrictionInput::crossInvMass). Along the perpendicular
	 *  direction the rollers spin freely, with an optional viscous damping
	 *  (Wheel::roller_damping). Both forces are solved together and implicitly,
	 *  then scaled down to the friction circle of radius maxF.
	 *  A wheel at rest is not spun by the ground against (or without) its motor
	 *  torque, see contactHoldsWheel(): then its spin is held at zero.
	 *  \param[in] vel_w Velocity of the wheel center, in the wheel frame
	 *  \param[in] gravSlope_w Gravity slope force on the wheel share of the
	 *  vehicle mass, in the wheel frame
	 *  \param[out] Fx Longitudinal friction force (wheel frame) [N]
	 *  \param[out] Fy Lateral friction force (wheel frame) [N]
	 *  \param[out] alpha Wheel angular acceleration [rad/s^2]
	 */
	static void solveRollerContact(
		const TFrictionInput& input, double otherTorque, double spinDamping, double R,
		const mrpt::math::TVector2D& vel_w, const mrpt::math::TVector2D& gravSlope_w, double maxF,
		double& Fx, double& Fy, double& alpha);

	std::optional<std::weak_ptr<CSVLogger>> logger_;
};

// Class factory:
typedef ClassFactory<FrictionBase, VehicleBase&, const rapidxml::xml_node<char>*>
	TClassFactory_friction;
extern TClassFactory_friction classFactory_friction;

#define DECLARES_REGISTER_FRICTION(CLASS_NAME) \
	DECLARES_REGISTER_CLASS2(                  \
		CLASS_NAME, FrictionBase, VehicleBase&, const rapidxml::xml_node<char>*)

#define REGISTER_FRICTION(TEXTUAL_NAME, CLASS_NAME) \
	REGISTER_CLASS2(TClassFactory_friction, classFactory_friction, TEXTUAL_NAME, CLASS_NAME)
}  // namespace mvsim
