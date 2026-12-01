/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/math/TPoint3D.h>
#include <mvsim/raytracer/RayScene.h>

#include <vector>

namespace mvsim::rt
{
/** `n` unit directions spread evenly over the sky above the elevation
 * `elevationMask` [rad] (world +Z up), along a Fibonacci spiral: each one
 * stands for the same solid angle. Always the same for the same arguments. */
std::vector<mrpt::math::TVector3D> skyDirections(int n, double elevationMask);

/** The visible fraction of the sky from `org`: the mean over `dirs` of the
 * share of the signal that gets through along each one, up to `maxRange`
 * [m]. A ray that hits nothing in `scene` counts 1, one that hits an opaque
 * primitive 0, and one that only crosses partly transparent ones the product
 * of their Primitive::gnssTransmission, once per crossed entity (one solid
 * crossed in a row counts once, whatever its surfaces). Without transparent
 * geometry and with skyDirections(), the open fraction of the sky solid
 * angle above the mask. 1 if `dirs` is empty. `org` must be above all the
 * geometry (see isAboveSurface()). */
double openSkyFraction(
	const RayScene& scene, const mrpt::math::TPoint3D& org,
	const std::vector<mrpt::math::TVector3D>& dirs, double maxRange);

/** Whether a ray from `org` straight down hits a surface at 1 mm or more.
 * From a point inside a solid or below the ground, openSkyFraction() is
 * wrong (usually 0); this is false there, but also with no surface below. */
bool isAboveSurface(const RayScene& scene, const mrpt::math::TPoint3D& org);

}  // namespace mvsim::rt
