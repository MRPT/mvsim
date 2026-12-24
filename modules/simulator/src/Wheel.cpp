/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/img/TColor.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/CVectorFixed.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/math/geometry.h>
#include <mrpt/version.h>
#include <mrpt/viz/CBox.h>
#include <mrpt/viz/CCylinder.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/stock_objects.h>
#include <mvsim/Wheel.h>
#include <mvsim/World.h>

#include <algorithm>
#include <cmath>
#include <rapidxml.hpp>

#include "xml_utils.h"

using namespace mvsim;
using namespace std;

namespace
{
// Default 3D model of a wheel with rollers (wheel frame: x forward, y along
// the axle, z up): a hub and barrel-shaped rollers, each tangent to the rim,
// with the roller angle of the one touching the ground.
void insertRollerWheel(
	mrpt::viz::CSetOfObjects& obj, float R, float W, double rollerAngle,
	const mrpt::img::TColor& color)
{
	const auto hubColor = mrpt::img::TColor(
		static_cast<uint8_t>((color.R + 0xc0) / 2), static_cast<uint8_t>((color.G + 0xc0) / 2),
		static_cast<uint8_t>((color.B + 0xc0) / 2), color.A);

	constexpr int numRollers = 10;
	const float r = 0.18f * R;	// roller radius at its center
	const float rc = R - r;	 // radius of the roller axes
	const double sg = std::sin(rollerAngle);
	const double cg = std::cos(rollerAngle);
	const double L = std::min(
		1.1 * 2 * M_PI * rc / numRollers / std::max(std::abs(sg), 1e-3),
		W / std::max(std::abs(cg), 1e-3));

	auto gl_hub = mrpt::viz::CCylinder::Create(rc - 0.6f * r, rc - 0.6f * r, 0.8f * W, 32);
	gl_hub->setColor_u8(hubColor);
	gl_hub->setPose(mrpt::poses::CPose3D(0, 0.4 * W, 0, 0, 0, mrpt::DEG2RAD(90)));
	obj.insert(gl_hub);

	for (int k = 0; k < numRollers; k++)
	{
		// The ground roller, (0, 0, -rc) with axis (-sin, cos, 0), turned
		// about the axle:
		const double th = 2 * M_PI * k / numRollers;
		const double c = std::cos(th);
		const double s = std::sin(th);
		const mrpt::math::TVector3D a(-sg * c, cg, sg * s);
		const mrpt::math::TVector3D p(-rc * s, 0, -rc * c);

		// Two cones from the roller center to its ends:
		for (const double side : {1.0, -1.0})
		{
			const mrpt::math::TVector3D z = a * side;
			// Any unit vector normal to z, and the third axis:
			const mrpt::math::TVector3D x0 = std::abs(z.y) < 0.9 ? mrpt::math::TVector3D(0, 1, 0)
																 : mrpt::math::TVector3D(1, 0, 0);
			const mrpt::math::TVector3D x = mrpt::math::crossProduct3D(x0, z).unitarize();
			const mrpt::math::TVector3D y = mrpt::math::crossProduct3D(z, x);
			mrpt::math::CMatrixDouble33 rot;
			for (int i = 0; i < 3; i++)
			{
				rot(i, 0) = x[i];
				rot(i, 1) = y[i];
				rot(i, 2) = z[i];
			}
			auto gl_roller = mrpt::viz::CCylinder::Create(r, 0.6f * r, 0.5f * L, 12);
			gl_roller->setColor_u8(k % 2 == 0 ? color : hubColor);
			gl_roller->setPose(
				mrpt::poses::CPose3D(rot, mrpt::math::CVectorFixedDouble<3>({p.x, p.y, p.z})));
			obj.insert(gl_roller);
		}
	}
}
}  // namespace

Wheel::Wheel(World* world) : CVisualObject(world) { recalcInertia(); }

void Wheel::getAs3DObject(mrpt::viz::CSetOfObjects& obj, [[maybe_unused]] bool isPhysicalScene)
{
	obj.clear();

	if (glCustomVisual_)
	{
		obj.insert(glCustomVisual_);
	}
	else if (hasRollers())
	{
		insertRollerWheel(
			obj, static_cast<float>(0.5 * diameter), static_cast<float>(width), roller_angle,
			color);
	}
	else
	{
		const float wheelR = static_cast<float>(0.5 * diameter);
		const float wheelW = static_cast<float>(width);

		// Tire:
		auto gl_wheel = mrpt::viz::CCylinder::Create(wheelR, wheelR, wheelW, 32);
		gl_wheel->setColor_u8(color);
		gl_wheel->setPose(mrpt::poses::CPose3D(0, 0.5 * wheelW, 0, 0, 0, mrpt::DEG2RAD(90)));
		obj.insert(gl_wheel);

		// Hub caps on both sides, with a cross of spokes so rotation is visible:
		const auto hubColor = mrpt::img::TColor(
			static_cast<uint8_t>((color.R + 0xc0) / 2), static_cast<uint8_t>((color.G + 0xc0) / 2),
			static_cast<uint8_t>((color.B + 0xc0) / 2), color.A);
		const float hubR = 0.6f * wheelR;
		const float hubT = 0.02f * wheelW + 0.002f;
		const float spokeL = 0.9f * hubR;
		const float spokeW = 0.12f * hubR;
		for (const float side : {1.0f, -1.0f})
		{
			const float y0 = side * 0.5f * wheelW;
			auto gl_hub = mrpt::viz::CCylinder::Create(hubR, hubR, hubT, 32);
			gl_hub->setColor_u8(hubColor);
			gl_hub->setPose(
				mrpt::poses::CPose3D(0, side > 0 ? y0 + hubT : y0, 0, 0, 0, mrpt::DEG2RAD(90)));
			obj.insert(gl_hub);

			const float ys = y0 + side * hubT;
			for (int k = 0; k < 2; k++)
			{
				const float ax = k == 0 ? spokeL : spokeW;
				const float az = k == 0 ? spokeW : spokeL;
				auto gl_spoke = mrpt::viz::CBox::Create(
					mrpt::math::TPoint3D(-ax, ys - 0.5f * hubT, -az),
					mrpt::math::TPoint3D(ax, ys + 0.5f * hubT, az));
				gl_spoke->setColor_u8(color);
				obj.insert(gl_spoke);
			}
		}
	}

	obj.setPose(mrpt::math::TPose3D(x, y, 0.5 * diameter, yaw, 0.0, 0.0));
}

void Wheel::loadFromXML(const rapidxml::xml_node<char>* xml_node)
{
	ASSERT_(xml_node);
	// Parse attributes:
	// <l_wheel pos="0.0 -0.5 [OPTIONAL_ANG]" mass="2.0" width="0.10"
	// diameter="0.30" />
	// pos:
	if (const auto attr = xml_node->first_attribute("pos"); attr && attr->value())
	{
		const std::string sAttr = attr->value();
		mrpt::math::TPose2D v = parseXYPHI(sAttr, true);
		this->x = v.x;
		this->y = v.y;
		this->yaw = v.phi;
	}

	// Detect if inertia is manually set:
	const double INERTIA_NOT_SET = -1.;
	this->Iyy = INERTIA_NOT_SET;

	parse_xmlnode_attribs(*xml_node, params_, {}, "[Wheel]");

	// Rollers in the wheel plane cannot transmit any traction:
	ASSERTMSG_(
		!hasRollers() || std::abs(std::sin(roller_angle)) > 1e-6,
		"[Wheel] 'roller_angle_deg' cannot be 180 deg");
	ASSERTMSG_(roller_damping >= 0, "[Wheel] 'roller_damping' cannot be negative");

	// If not manually overridden, calc automatically:
	if (Iyy == INERTIA_NOT_SET)
	{
		this->recalcInertia();
	}

	// parse custom visual stuff:
	this->parseVisual(*xml_node);
}

// Recompute Iyy from mass, diameter and height.
void Wheel::recalcInertia()
{
	// Iyy = m*r^2 / 2
	Iyy = mass * (0.25 * diameter * diameter) * 0.5;
}

void Wheel::integrateSpin(double dt)
{
	// Explicit Euler:
	phi += w * dt;

	// Wrap by whole turns so the stored value stays small (keeps 'double'
	// accuracy), while getPhiContinuous() remains continuous:
	if (std::abs(phi) > 1e4)
	{
		const double turns = std::trunc(phi / (2 * M_PI));
		phi -= turns * 2 * M_PI;
		phi_turns += static_cast<int64_t>(turns);
	}
}

void Wheel::internalGuiUpdate(
	[[maybe_unused]] const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	[[maybe_unused]] const mrpt::optional_ref<mrpt::viz::Scene>& physical,
	[[maybe_unused]] bool childrenOnly)
{
	// nothing to do, already done in getAs3DObject()
}

std::string Wheel::asString() const
{
	std::stringstream ss;
	ss << "Pose on vehicle: " << pose().asString() << "\n"
	   << "Diameter: " << diameter << "\n"
	   << "Width: " << width << "\n"
	   << "Mass: " << mass << "\n"
	   << "Iyy: " << Iyy << "\n"
	   << "Roller angle: " << mrpt::RAD2DEG(roller_angle) << " deg\n"
	   << "Kinematic status: phi:" << mrpt::RAD2DEG(phi)
	   << " deg "
		  " w:"
	   << mrpt::RAD2DEG(w) << " deg/s\n";

	return ss.str();
}
