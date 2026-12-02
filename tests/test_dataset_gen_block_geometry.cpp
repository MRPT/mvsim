/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// The blocks ray-traced by mvsim-dataset-gen (SceneBuilder) must have the
// same geometry as their visual models (seen by cameras), for every block
// geometry type: rays cast from around each block (rotated) must hit both at
// the same range, up to the tessellation of cylinders and spheres (analytic
// in the ray tracer). Ray-traced blocks are built in the world and in their
// own frame.

#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>
#include <string>
#include <utility>
#include <vector>

#include "SceneBuilder.h"
#include "test_utils.h"

int g_failures = 0;

namespace
{
using mrpt::math::TPoint3D;
using M44 = mrpt::math::CMatrixDouble44;

struct Triangle
{
	TPoint3D a;
	TPoint3D b;
	TPoint3D c;
};

struct BlockCase
{
	std::string name;
	std::string xml;
	double maxError;  //!< Max range difference [m] (all rays, or 99% if curved)
	bool curved;
	double yawDeg = 30;
	double z = 0;  //!< Over the ground (0: on it, hits under it do not count)
};

// Bumps are traced as their visual models, for any vertex_count; cylinders
// and spheres are analytic, so they differ by their tessellation: a few mm
// with vertex_count=64.
const std::vector<BlockCase> kBlocks = {
	{"box", R"(<geometry type="box" lx="1.5" ly="1.0" lz="1.2"/>)", 1e-4, false},
	{"cylinder", R"(<geometry type="cylinder" radius="0.4" length="1.5" vertex_count="64"/>)", 1e-2,
	 true},
	{"sphere", R"(<geometry type="sphere" radius="0.5" vertex_count="64"/>)", 1e-2, true},
	{"ramp", R"(<geometry type="ramp" lx="2.0" ly="1.0" lz="0.5"/>)", 1e-4, false},
	{"bump", R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.6" lz="0.2"/>)", 1e-4, false},
	{"bump5",
	 R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.6" lz="0.2" vertex_count="5"/>)", 1e-4,
	 false},
	{"bump64",
	 R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.6" lz="0.2" vertex_count="64"/>)", 1e-4,
	 false},
	{"tall_bump",
	 R"(<geometry type="semi_cylinder_bump" lx="0.8" ly="0.4" lz="0.5" vertex_count="7"/>)", 1e-4,
	 false},
	{"road_bump", R"(<geometry type="semi_cylinder_bump" lx="2.0" ly="0.2" lz="0.02"/>)", 1e-4,
	 false},
	// Raised (all of it is checked, also the part of the bump under its base):
	{"raised_bump", R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.6" lz="0.2"/>)", 1e-4,
	 false, 30, 0.5},
	{"raised_sphere", R"(<geometry type="sphere" radius="0.5" vertex_count="64"/>)", 1e-2, true, 30,
	 1.0},
	// Axis-aligned:
	{"box_yaw0", R"(<geometry type="box" lx="1.5" ly="1.0" lz="1.2"/>)", 1e-4, false, 0},
	{"ramp_yaw90", R"(<geometry type="ramp" lx="2.0" ly="1.0" lz="0.5"/>)", 1e-4, false, 90},
	{"bump_yaw0", R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.6" lz="0.2"/>)", 1e-4,
	 false, 0},
	{"bump_yaw90", R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.6" lz="0.2"/>)", 1e-4,
	 false, 90},
	{"prism_yaw90",
	 "<zmin>0.2</zmin><zmax>1.3</zmax><shape><pt>0 0</pt><pt>0 1</pt><pt>1 1.5</pt><pt>2 "
	 "1</pt><pt>2 0</pt></shape>",
	 1e-4, false, 90},
	{"prism",
	 "<zmin>0.2</zmin><zmax>1.3</zmax><shape><pt>0 0</pt><pt>0 1</pt><pt>1 1.5</pt><pt>2 "
	 "1</pt><pt>2 0</pt></shape>",
	 1e-4, false},
};

/** Appends the triangles of `o` and its children, transformed by `parent`
 * and their own poses and scales. */
void collectTriangles(
	const mrpt::viz::CVisualObject::Ptr& o, const M44& parent, std::vector<Triangle>& out)
{
	if (!o || !o->isVisible())
	{
		return;
	}
	M44 scale = M44::Identity();
	scale(0, 0) = o->getScaleX();
	scale(1, 1) = o->getScaleY();
	scale(2, 2) = o->getScaleZ();
	const M44 m = parent * o->getCPose().getHomogeneousMatrixVal<M44>() * scale;
	if (const auto set = std::dynamic_pointer_cast<mrpt::viz::CSetOfObjects>(o); set)
	{
		for (const auto& child : *set)
		{
			collectTriangles(child, m, out);
		}
		return;
	}
	const auto xf = [&](const mrpt::math::TPoint3Df& p)
	{
		TPoint3D r;
		for (int i = 0; i < 3; i++)
		{
			r[i] = m(i, 0) * p.x + m(i, 1) * p.y + m(i, 2) * p.z + m(i, 3);
		}
		return r;
	};
	o->updateBuffers();
	if (const auto* t = dynamic_cast<const mrpt::viz::VisualObjectParams_Triangles*>(o.get()); t)
	{
		for (const auto& tri : t->shaderTrianglesBuffer())
		{
			out.push_back({xf(tri.vertex(0)), xf(tri.vertex(1)), xf(tri.vertex(2))});
		}
	}
}

/** Range of the nearest hit of a ray with a triangle (Moller-Trumbore), or a
 * negative number. */
double hitTriangle(const Triangle& t, const TPoint3D& org, const TPoint3D& dir)
{
	const auto e1 = t.b - t.a;
	const auto e2 = t.c - t.a;
	const auto p = dir.cross(e2);
	const double det = e1.dot(p);
	if (std::abs(det) < 1e-14)
	{
		return -1;
	}
	const auto s = org - t.a;
	const double u = s.dot(p) / det;
	if (u < 0 || u > 1)
	{
		return -1;
	}
	const auto q = s.cross(e1);
	const double v = dir.dot(q) / det;
	if (v < 0 || u + v > 1)
	{
		return -1;
	}
	return e2.dot(q) / det;
}

constexpr double kNoHit = 1e9;

/** Range of the nearest hit with the triangles, or kNoHit. */
double castTriangles(const std::vector<Triangle>& tris, const TPoint3D& org, const TPoint3D& dir)
{
	double range = kNoHit;
	for (const auto& t : tris)
	{
		const double r = hitTriangle(t, org, dir);
		if (r > 1e-9 && r < range)
		{
			range = r;
		}
	}
	return range;
}

double castScene(const mvsim::rt::RayScene& scene, const TPoint3D& org, const TPoint3D& dir)
{
	mvsim::rt::Ray ray;
	ray.org = org;
	ray.dir = dir;
	const auto hit = scene.castRay(ray);
	return hit ? hit->t : kNoHit;
}

/** Differences between the ranges to the visual model and to a ray-traced one. */
struct Comparison
{
	int rays = 0;
	int mismatches = 0;	 //!< Rays hitting only one of them
	std::vector<double> errors;	 //!< Range differences of rays hitting both

	void add(double visualRange, double rtRange)
	{
		rays++;
		if ((visualRange < kNoHit) != (rtRange < kNoHit))
		{
			mismatches++;
		}
		else if (visualRange < kNoHit)
		{
			errors.push_back(std::abs(visualRange - rtRange));
		}
	}

	void check(const BlockCase& bc, const std::string& what)
	{
		std::sort(errors.begin(), errors.end());
		const double maxError = errors.empty() ? 0 : errors.back();
		const double p99 = errors.empty() ? 0 : errors[errors.size() * 99 / 100];
		std::cout << bc.name << " (" << what << "): " << rays << " rays, " << errors.size()
				  << " hit both, " << mismatches << " hit only one; range differences: p99=" << p99
				  << " m, max=" << maxError << " m\n";
		EXPECT_GT(errors.size(), rays / 10);  // enough rays hit the block
		if (bc.curved)
		{
			// Silhouettes of the analytic surfaces and their polygons differ:
			EXPECT_LT(mismatches, rays / 500 + 1);
			EXPECT_LT(p99, bc.maxError);
		}
		else
		{
			EXPECT_TRUE(mismatches == 0);
			EXPECT_LT(maxError, bc.maxError);
		}
	}
};

void checkBlock(mvsim::World& world, const BlockCase& bc)
{
	const auto& blocks = world.getListOfBlocks();
	const auto it = blocks.find(bc.name);
	ASSERT_(it != blocks.end());
	auto& block = *it->second;
	const auto pose = block.getCPose3D();

	// The visual model, in the world frame (the ground is at z=0):
	mrpt::viz::Scene viz;
	mrpt::viz::Scene physical;
	block.guiUpdate(viz, physical);
	std::vector<Triangle> tris;
	for (const auto& o : *physical.getViewport())
	{
		collectTriangles(o, M44::Identity(), tris);
	}
	EXPECT_GT(tris.size(), 0U);

	// The ray-traced block, alone in the world, and in its own frame:
	mvsim_dataset_gen::SceneBuilder::Options opts;
	for (const auto& [name, b] : blocks)
	{
		if (name != bc.name)
		{
			opts.excludedBlocks.insert(name);
		}
	}
	const auto worldScene = mvsim_dataset_gen::SceneBuilder::build(world, "", opts);
	const auto blockScene = mvsim_dataset_gen::SceneBuilder::buildBlock(block);

	TPoint3D bbMin(1e9, 1e9, 1e9);
	TPoint3D bbMax(-1e9, -1e9, -1e9);
	for (const auto& t : tris)
	{
		for (const auto& p : {t.a, t.b, t.c})
		{
			for (int k = 0; k < 3; k++)
			{
				bbMin[k] = std::min(bbMin[k], p[k]);
				bbMax[k] = std::max(bbMax[k], p[k]);
			}
		}
	}
	const bool onGround = bc.z == 0;
	if (onGround)
	{
		bbMin.z = std::max(bbMin.z, 0.0);
	}
	const TPoint3D center = (bbMin + bbMax) * 0.5;

	Comparison inWorld;
	Comparison inBlockFrame;
	for (const double elevDeg : {3.0, 20.0, 45.0, 75.0})
	{
		for (double azDeg = 0; azDeg < 360; azDeg += 30)
		{
			const double el = mrpt::DEG2RAD(elevDeg);
			const double az = mrpt::DEG2RAD(azDeg);
			const TPoint3D org =
				center +
				TPoint3D(std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el)) *
					4.0;
			for (int ix = 0; ix < 5; ix++)
			{
				for (int iy = 0; iy < 5; iy++)
				{
					for (int iz = 0; iz < 5; iz++)
					{
						// (off the symmetric positions, to avoid aiming at edges)
						const TPoint3D target(
							bbMin.x + (bbMax.x - bbMin.x) * (ix + 0.43) / 5,
							bbMin.y + (bbMax.y - bbMin.y) * (iy + 0.43) / 5,
							bbMin.z + (bbMax.z - bbMin.z) * (iz + 0.43) / 5);
						const TPoint3D dir = (target - org).unitarize();

						// Hits under the ground do not count (blocks on it):
						const double ground = onGround && dir.z < 0 ? -org.z / dir.z : kNoHit;
						const auto clip = [ground](double r) { return r > ground ? kNoHit : r; };

						const double visualRange = clip(castTriangles(tris, org, dir));
						inWorld.add(visualRange, clip(castScene(worldScene, org, dir)));
						const TPoint3D localOrg = pose.inverseComposePoint(org);
						const TPoint3D localDir = pose.inverseComposePoint(org + dir) - localOrg;
						inBlockFrame.add(
							visualRange, clip(castScene(blockScene, localOrg, localDir)));
					}
				}
			}
		}
	}
	inWorld.check(bc, "world");
	inBlockFrame.check(bc, "block frame");
}

void test_block_geometry()
{
	std::string xml = "<mvsim_world version=\"1.0\">\n";
	int i = 0;
	for (const auto& bc : kBlocks)
	{
		// Rotated, axis-aligned or raised, to check the poses too:
		xml += mrpt::format(
			"<block name=\"%s\"><static>true</static><init_pose3d>%d 3 %f %f 0 "
			"0</init_pose3d>%s</block>\n",
			bc.name.c_str(), 6 * i++, bc.z, bc.yawDeg, bc.xml.c_str());
	}
	xml += "</mvsim_world>";

	mvsim::World world;
	world.load_from_XML(xml);
	for (const auto& bc : kBlocks)
	{
		checkBlock(world, bc);
	}
}
/** Openings of a raised wall are cut above its base, and one above its top
 * leaves the wall as it is. */
void test_wall_openings()
{
	mvsim::World world;
	world.load_from_XML(R"(<mvsim_world version="1.0">
  <element class="vertical_plane"><x0>0</x0><y0>0</y0><x1>4</x1><y1>0</y1><z>3</z>
    <height>2.75</height><thickness>0.2</thickness><door position="0.25" width="1.0"/>
    <window position="0.75" width="1.0" z_min="3.0" z_max="3.5"/></element>
</mvsim_world>)");
	const auto scene = mvsim_dataset_gen::SceneBuilder::build(world, "", {});
	// Whether a ray across the wall (along +y) at (x, z) hits it:
	const auto hits = [&](double x, double z)
	{ return castScene(scene, TPoint3D(x, -2, z), TPoint3D(0, 1, 0)) < kNoHit; };
	EXPECT_TRUE(!hits(1.0, 4.0));  // through the door, from 3 to 5.1 m
	EXPECT_TRUE(hits(1.0, 5.4));  // above the door
	EXPECT_TRUE(hits(3.0, 4.0));  // under the window above the top
	EXPECT_TRUE(!hits(3.0, 5.9));  // above the top (5.75 m)
	EXPECT_TRUE(!hits(1.0, 2.9));  // under the wall
	std::cout << "Ray-traced wall openings checked.\n";
}
}  // namespace

int main()
{
	try
	{
		test_block_geometry();
		test_wall_openings();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		return 1;
	}
	if (g_failures == 0)
	{
		std::cout << "All block geometry tests passed.\n";
		return 0;
	}
	std::cerr << g_failures << " test(s) FAILED.\n";
	return 1;
}
