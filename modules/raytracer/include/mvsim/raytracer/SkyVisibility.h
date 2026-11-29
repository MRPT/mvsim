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

/** The fraction of `dirs` along which a ray from `org` hits nothing in
 * `scene` up to `maxRange` [m]: with skyDirections(), the open fraction of
 * the sky solid angle above the mask. 1 if `dirs` is empty. `org` must be
 * above all the geometry (see isAboveSurface()). */
double openSkyFraction(
	const RayScene& scene, const mrpt::math::TPoint3D& org,
	const std::vector<mrpt::math::TVector3D>& dirs, double maxRange);

/** Whether a ray from `org` straight down hits a surface within `maxRange`
 * [m], and not right at `org`. Rays from a point on, inside or under some
 * geometry may see through it, so openSkyFraction() needs this. */
bool isAboveSurface(const RayScene& scene, const mrpt::math::TPoint3D& org, double maxRange);

}  // namespace mvsim::rt
