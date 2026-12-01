/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Sky visibility: the pattern of sky directions, and the open sky fraction
// in the open, under a roof, inside a box and next to a wall (analytic), and
// under partly transparent covers.

#include <mrpt/core/bits_math.h>
#include <mvsim/raytracer/RayScene.h>
#include <mvsim/raytracer/SkyVisibility.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <limits>

#include "test_utils.h"

int g_failures = 0;

using namespace mvsim::rt;
using mrpt::math::TPoint3D;

namespace
{
Prism box(double x0, double y0, double x1, double y1, double z0, double z1)
{
	Prism p;
	p.contour = mrpt::math::TPolygon2D({{x0, y0}, {x1, y0}, {x1, y1}, {x0, y1}});
	p.zMin = z0;
	p.zMax = z1;
	return p;
}

Plane horizontalPlane(double z, double halfSize)
{
	Plane pl;
	pl.center = {0, 0, z};
	pl.halfU = halfSize;
	pl.halfV = halfSize;
	return pl;
}

/** The open fraction of the sky solid angle above `mask` [rad], next to an
 * infinite vertical wall at a horizontal distance `d`, rising `h` above the
 * observer: it hides the directions with an azimuth `phi` within 90 deg of
 * the wall normal and an elevation below atan(h cos(phi) / d). */
double wallOpenFraction(double d, double h, double mask)
{
	const double zMin = std::sin(mask);
	const int n = 100000;
	double hidden = 0;
	for (int i = 0; i < n; i++)
	{
		const double phi = -M_PI / 2 + M_PI * (i + 0.5) / n;
		const double x = h * std::cos(phi) / d;
		const double zTop = x / std::sqrt(1 + x * x);  // sin(atan(x))
		hidden += std::max(0.0, zTop - zMin) * M_PI / n;
	}
	return 1.0 - hidden / (2 * M_PI * (1 - zMin));
}
}  // namespace

int main()
{
	const double mask = mrpt::DEG2RAD(15.0);
	const double zMin = std::sin(mask);

	// The directions: unit vectors above the mask, spread uniformly in solid
	// angle (the mean of z over the cap is (1 + sin(mask)) / 2), and always
	// the same ones:
	{
		const auto dirs = skyDirections(400, mask);
		EXPECT_TRUE(dirs.size() == 400);
		TPoint3D mean(0, 0, 0);
		double minZ = 1;
		double maxNormErr = 0;
		for (const auto& d : dirs)
		{
			mean = mean + d * (1.0 / static_cast<double>(dirs.size()));
			minZ = std::min(minZ, d.z);
			maxNormErr = std::max(maxNormErr, std::abs(d.norm() - 1));
		}
		EXPECT_LT(maxNormErr, 1e-12);
		EXPECT_GT(minZ, zMin);
		EXPECT_NEAR(mean.z, (1 + zMin) / 2, 1e-9);
		EXPECT_NEAR(mean.x, 0.0, 0.01);
		EXPECT_NEAR(mean.y, 0.0, 0.01);

		const auto again = skyDirections(400, mask);
		bool same = again.size() == dirs.size();
		for (size_t i = 0; same && i < dirs.size(); i++)
		{
			same = again[i].x == dirs[i].x && again[i].y == dirs[i].y && again[i].z == dirs[i].z;
		}
		EXPECT_TRUE(same);
		EXPECT_TRUE(skyDirections(0, mask).empty());
	}

	const TPoint3D antenna(0, 0, 1.5);
	const double maxRange = 1000;
	const auto dirs = skyDirections(400, mask);
	const auto fractionWith =
		[&](const Primitive& p, const std::vector<mrpt::math::TVector3D>& d, double range)
	{
		RayScene scene;
		scene.addPrimitive(Primitive{horizontalPlane(0, 100), "ground"});
		scene.addPrimitive(p);
		scene.build();
		return openSkyFraction(scene, antenna, d, range);
	};

	// In the open (the ground plane and a far, low box):
	EXPECT_NEAR(fractionWith(Primitive{box(50, 50, 51, 51, 0, 1), "box"}, dirs, maxRange), 1.0, 0);
	EXPECT_NEAR(openSkyFraction(RayScene(), antenna, {}, maxRange), 1.0, 0);

	// Under a wide roof, whose edges are seen below the mask:
	EXPECT_NEAR(fractionWith(Primitive{horizontalPlane(4, 50), "roof"}, dirs, maxRange), 0.0, 0);

	// Inside a closed box:
	EXPECT_NEAR(fractionWith(Primitive{box(-2, -2, 2, 2, 0, 3), "box"}, dirs, maxRange), 0.0, 0);

	// Next to a long wall 3 m away, rising 10 m above the antenna:
	{
		const Primitive wall{box(3, -2000, 3.3, 2000, 0, antenna.z + 10), "wall"};
		const double expected = wallOpenFraction(3, 10, mask);
		std::printf("Wall: analytic open fraction %.4f\n", expected);
		EXPECT_GT(expected, 0.6);
		EXPECT_LT(expected, 0.8);
		EXPECT_NEAR(fractionWith(wall, dirs, maxRange), expected, 0.01);
		EXPECT_NEAR(fractionWith(wall, skyDirections(4000, mask), maxRange), expected, 0.002);
		// Obstacles beyond the maximum range do not count:
		EXPECT_NEAR(fractionWith(wall, dirs, 2.9), 1.0, 0);
	}

	// Partly transparent covers: each ray keeps the product of the
	// transmissions of the entities it crosses, once per entity:
	{
		const char coverA = 'a';
		const char coverB = 'b';
		const auto cover = [](PrimitiveGeometry g, double transmission, const void* source)
		{
			Primitive p{std::move(g), "cover"};
			p.gnssTransmission = transmission;
			p.source = source;
			return p;
		};
		const auto fractionUnder = [&](const std::vector<Primitive>& prims)
		{
			RayScene scene;
			scene.addPrimitive(Primitive{horizontalPlane(0, 100), "ground"});
			for (const auto& p : prims)
			{
				scene.addPrimitive(p);
			}
			scene.build();
			return openSkyFraction(scene, antenna, dirs, maxRange);
		};
		// A thin roof, whose edges are seen below the mask:
		EXPECT_NEAR(fractionUnder({cover(horizontalPlane(4, 50), 0.7, &coverA)}), 0.7, 1e-9);
		EXPECT_NEAR(fractionUnder({cover(horizontalPlane(4, 50), 1.0, &coverA)}), 1.0, 1e-9);
		// A thick slab: two surfaces of one entity count once:
		const auto slab = [](double z) { return box(-200, -200, 200, 200, z, z + 0.2); };
		EXPECT_NEAR(fractionUnder({cover(slab(4), 0.5, &coverA)}), 0.5, 1e-9);
		// Two slabs, one above the other:
		EXPECT_NEAR(
			fractionUnder({cover(slab(4), 0.5, &coverA), cover(slab(6), 0.5, &coverB)}), 0.25,
			1e-9);
		// Opaque geometry beyond a transparent cover hides the sky:
		EXPECT_NEAR(
			fractionUnder(
				{cover(slab(4), 0.5, &coverA), Primitive{horizontalPlane(6, 300), "roof"}}),
			0.0, 0);
		// Objects inside a transparent solid still count:
		EXPECT_NEAR(
			fractionUnder(
				{cover(box(-200, -200, 200, 200, 4, 10), 0.5, &coverA),
				 Primitive{horizontalPlane(7, 300), "inner roof"}}),
			0.0, 0);
		EXPECT_NEAR(
			fractionUnder(
				{cover(box(-200, -200, 200, 200, 4, 10), 0.5, &coverA),
				 cover(horizontalPlane(7, 300), 0.5, &coverB)}),
			0.25, 1e-9);
		// An entity counts once, also around another one (two surfaces of A
		// with B between them):
		EXPECT_NEAR(
			fractionUnder(
				{cover(horizontalPlane(4, 300), 0.5, &coverA),
				 cover(horizontalPlane(5, 300), 0.8, &coverB),
				 cover(horizontalPlane(6, 300), 0.5, &coverA)}),
			0.4, 1e-9);
		// A transparent cylinder (a tree canopy) does not hide an opaque one
		// inside it (its trunk):
		{
			Cylinder trunk;
			trunk.pose = mrpt::poses::CPose3D(4, 0, 0, 0, 0, 0);
			trunk.radius = 0.5;
			trunk.length = 5;
			trunk.cappedBottom = true;
			trunk.cappedTop = true;
			Cylinder canopy = trunk;
			canopy.pose = mrpt::poses::CPose3D(4, 0, 3, 0, 0, 0);
			canopy.radius = 2;
			canopy.length = 4;
			const double trunkOnly = fractionUnder({Primitive{trunk, "trunk"}});
			EXPECT_LT(trunkOnly, 1.0);
			EXPECT_NEAR(
				fractionUnder({Primitive{trunk, "trunk"}, cover(canopy, 1.0, &coverA)}), trunkOnly,
				1e-9);
		}
		// An opaque surface at the range of a transparent one:
		EXPECT_NEAR(
			fractionUnder(
				{cover(horizontalPlane(4, 300), 0.5, &coverA),
				 Primitive{horizontalPlane(4, 300), "same height"}}),
			0.0, 0);
		// No maximum range:
		{
			RayScene scene;
			scene.addPrimitive(cover(box(-200, -200, 200, 200, 4, 4.2), 0.5, &coverA));
			scene.build();
			EXPECT_NEAR(
				openSkyFraction(scene, antenna, dirs, std::numeric_limits<double>::infinity()), 0.5,
				1e-9);
		}
		// Next to the long wall above, now transparent:
		const double open = wallOpenFraction(3, 10, mask);
		EXPECT_NEAR(
			fractionUnder({cover(box(3, -2000, 3.3, 2000, 0, antenna.z + 10), 0.6, &coverA)}),
			open + 0.6 * (1 - open), 0.01);
	}

	// The antenna must be above the geometry:
	{
		RayScene scene;
		scene.addPrimitive(Primitive{horizontalPlane(0, 100), "ground"});
		scene.addPrimitive(Primitive{box(5, 5, 7, 7, 0, 3), "box"});
		scene.build();
		EXPECT_TRUE(isAboveSurface(scene, antenna));
		EXPECT_TRUE(isAboveSurface(scene, TPoint3D(6, 6, 3.5)));  // above the box
		EXPECT_TRUE(!isAboveSurface(scene, TPoint3D(6, 6, 1)));	 // inside
		EXPECT_TRUE(!isAboveSurface(scene, TPoint3D(0, 0, 0)));	 // on the ground
		EXPECT_TRUE(!isAboveSurface(scene, TPoint3D(0, 0, -1)));  // below it
	}

	if (g_failures)
	{
		std::fprintf(stderr, "%d failure(s)\n", g_failures);
		return 1;
	}
	std::printf("All tests passed.\n");
	return 0;
}
