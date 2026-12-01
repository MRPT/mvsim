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

namespace
{
/** The share of the signal from direction `dir` that reaches `org`. */
double transmissionAlong(
	const mvsim::rt::RayScene& scene, const mrpt::math::TPoint3D& org,
	const mrpt::math::TVector3D& dir, double maxRange)
{
	// Beyond this many crossed surfaces, the signal is taken as lost:
	constexpr int kMaxCrossings = 32;
	// Step past each crossed surface, so the next cast does not hit it again:
	constexpr double kStep = 1e-4;	// [m]

	mvsim::rt::Ray ray;
	ray.org = org;
	ray.dir = dir;
	ray.tMax = maxRange;
	double transmission = 1;
	const void* lastSource = nullptr;
	for (int i = 0; i < kMaxCrossings; i++)
	{
		const auto hit = scene.castRay(ray);
		if (!hit)
		{
			return transmission;
		}
		const auto& prim = scene.primitive(hit->primIndex);
		if (prim.gnssTransmission <= 0)
		{
			return 0;
		}
		if (prim.source == nullptr || prim.source != lastSource)
		{
			transmission *= std::min(prim.gnssTransmission, 1.0);
		}
		lastSource = prim.source;
		// Continue where the ray leaves this primitive: a solid is hit at
		// once from inside, so its exit is found by the reversed ray from
		// the far end (exact for convex primitives).
		mvsim::rt::Ray back;
		back.org = ray.at(ray.tMax);
		back.dir = -dir;
		back.tMax = ray.tMax - hit->t;
		mvsim::rt::Hit exit;
		double tNext = hit->t;
		if (mvsim::rt::intersectPrimitive(prim, back, exit))
		{
			tNext = std::max(tNext, ray.tMax - exit.t);
		}
		ray.tMin = tNext + kStep;
	}
	return 0;
}
}  // namespace

double mvsim::rt::openSkyFraction(
	const RayScene& scene, const mrpt::math::TPoint3D& org,
	const std::vector<mrpt::math::TVector3D>& dirs, double maxRange)
{
	if (dirs.empty())
	{
		return 1.0;
	}
	double visible = 0;
	for (const auto& d : dirs)
	{
		visible += transmissionAlong(scene, org, d, maxRange);
	}
	return visible / static_cast<double>(dirs.size());
}

bool mvsim::rt::isAboveSurface(const RayScene& scene, const mrpt::math::TPoint3D& org)
{
	// Closer hits mean a point on a surface, or inside a solid:
	constexpr double minClearance = 1e-3;  // [m]
	Ray ray;
	ray.org = org;
	ray.dir = {0, 0, -1};
	const auto hit = scene.castRay(ray);
	return hit.has_value() && hit->t >= minClearance;
}
