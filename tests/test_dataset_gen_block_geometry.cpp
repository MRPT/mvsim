/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// The blocks ray-traced by mvsim-dataset-gen (SceneBuilder) must have the
// same geometry as their visual models (seen by cameras), for every block
// geometry type: rays cast from around each block, in its frame, must hit
// both at the same range (up to the tessellation of curved surfaces).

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
};

// vertex_count=64: the visual model of bumps has the same vertices as the
// ray-traced one, and cylinders and spheres differ by a few mm at most.
const std::vector<BlockCase> kBlocks = {
	{"box", R"(<geometry type="box" lx="1.5" ly="1.0" lz="1.2"/>)", 1e-4, false},
	{"cylinder", R"(<geometry type="cylinder" radius="0.4" length="1.5" vertex_count="64"/>)", 1e-2,
	 true},
	{"sphere", R"(<geometry type="sphere" radius="0.5" vertex_count="64"/>)", 1e-2, true},
	{"ramp", R"(<geometry type="ramp" lx="2.0" ly="1.0" lz="0.5"/>)", 1e-4, false},
	{"bump",
	 R"(<geometry type="semi_cylinder_bump" lx="1.0" ly="0.6" lz="0.2" vertex_count="64"/>)", 1e-4,
	 false},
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

void checkBlock(mvsim::World& world, const BlockCase& bc)
{
	const auto& blocks = world.getListOfBlocks();
	const auto it = blocks.find(bc.name);
	ASSERT_(it != blocks.end());
	auto& block = *it->second;

	// Both models, in the block frame (the ground is at z=0):
	const auto rayScene = mvsim_dataset_gen::SceneBuilder::buildBlock(block);
	mrpt::viz::Scene viz;
	mrpt::viz::Scene physical;
	block.guiUpdate(viz, physical);
	std::vector<Triangle> tris;
	const auto worldToBlock = block.getCPose3D().getInverseHomogeneousMatrixVal<M44>();
	for (const auto& o : *physical.getViewport())
	{
		collectTriangles(o, worldToBlock, tris);
	}
	EXPECT_GT(tris.size(), 0U);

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
	bbMin.z = std::max(bbMin.z, 0.0);
	const TPoint3D center = (bbMin + bbMax) * 0.5;

	int rays = 0;
	int mismatches = 0;
	std::vector<double> errors;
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
						// Hits under the ground do not count:
						const double ground = dir.z < 0 ? -org.z / dir.z : kNoHit;

						double visualRange = kNoHit;
						for (const auto& t : tris)
						{
							const double r = hitTriangle(t, org, dir);
							if (r > 1e-9 && r < visualRange)
							{
								visualRange = r;
							}
						}
						mvsim::rt::Ray ray;
						ray.org = org;
						ray.dir = dir;
						const auto hit = rayScene.castRay(ray);
						double rtRange = hit ? hit->t : kNoHit;
						if (visualRange > ground)
						{
							visualRange = kNoHit;
						}
						if (rtRange > ground)
						{
							rtRange = kNoHit;
						}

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
				}
			}
		}
	}
	std::sort(errors.begin(), errors.end());
	const double maxError = errors.empty() ? 0 : errors.back();
	const double p99 = errors.empty() ? 0 : errors[errors.size() * 99 / 100];
	std::cout << bc.name << ": " << rays << " rays, " << errors.size() << " hit both, "
			  << mismatches << " hit only one; range differences: p99=" << p99
			  << " m, max=" << maxError << " m\n";
	EXPECT_GT(errors.size(), rays / 4);
	EXPECT_LT(mismatches, rays / 500 + 1);
	EXPECT_LT(bc.curved ? p99 : maxError, bc.maxError);
}

void test_block_geometry()
{
	std::string xml = "<mvsim_world version=\"1.0\">\n";
	int i = 0;
	for (const auto& bc : kBlocks)
	{
		// Rotated, to check the block frame too:
		xml += mrpt::format(
			"<block name=\"%s\"><static>true</static><init_pose>%d 3 30</init_pose>%s</block>\n",
			bc.name.c_str(), 6 * i++, bc.xml.c_str());
	}
	xml += "</mvsim_world>";

	mvsim::World world;
	world.load_from_XML(xml);
	for (const auto& bc : kBlocks)
	{
		checkBlock(world, bc);
	}
}
}  // namespace

int main()
{
	try
	{
		test_block_geometry();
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
