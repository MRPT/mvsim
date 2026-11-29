/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/core/bits_math.h>
#include <mvsim/raytracer/SkyVisibility.h>

#include <algorithm>
#include <cmath>

std::vector<mrpt::math::TVector3D> mvsim::rt::skyDirections(int n, double elevationMask)
{
	std::vector<mrpt::math::TVector3D> dirs;
	if (n <= 0)
	{
		return dirs;
	}
	dirs.reserve(static_cast<size_t>(n));
	// Equal areas: z is uniform over [sin(mask), 1] (Archimedes), and the
	// azimuth advances by the golden angle.
	const double zMin = std::sin(elevationMask);
	const double goldenAngle = M_PI * (3.0 - std::sqrt(5.0));
	for (int i = 0; i < n; i++)
	{
		const double z = zMin + (1.0 - zMin) * (i + 0.5) / n;
		const double r = std::sqrt(std::max(0.0, 1.0 - z * z));
		const double azimuth = goldenAngle * i;
		dirs.emplace_back(r * std::cos(azimuth), r * std::sin(azimuth), z);
	}
	return dirs;
}

double mvsim::rt::openSkyFraction(
	const RayScene& scene, const mrpt::math::TPoint3D& org,
	const std::vector<mrpt::math::TVector3D>& dirs, double maxRange)
{
	if (dirs.empty())
	{
		return 1.0;
	}
	Ray ray;
	ray.org = org;
	ray.tMax = maxRange;
	size_t open = 0;
	for (const auto& d : dirs)
	{
		ray.dir = d;
		if (!scene.castRay(ray))
		{
			open++;
		}
	}
	return static_cast<double>(open) / static_cast<double>(dirs.size());
}

bool mvsim::rt::isAboveSurface(
	const RayScene& scene, const mrpt::math::TPoint3D& org, double maxRange)
{
	// Closer hits mean a point on a surface, or inside a solid:
	constexpr double minClearance = 1e-3;  // [m]
	Ray ray;
	ray.org = org;
	ray.dir = {0, 0, -1};
	ray.tMax = maxRange;
	const auto hit = scene.castRay(ray);
	return hit.has_value() && hit->t >= minClearance;
}
