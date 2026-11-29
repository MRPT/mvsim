/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Every triangle of a vertical plane (faces, end caps, door and window jambs;
// plain and textured) must have texture coordinates that give a shading
// tangent not parallel to its normal: MRPT falls back to (1,0,0) for
// degenerate coordinates, and lit faces along +-X then render black. No GPU.

#include <mrpt/viz/CSetOfTexturedTriangles.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/VerticalPlane.h>

#include <cmath>
#include <exception>
#include <iostream>
#include <string>

#include "test_utils.h"

int g_failures = 0;

namespace
{
// Walls along Y and along X, thin and thick, with a door and a window:
const char* WORLD_XML = R"(<mvsim_world version="1.0">
  <element class="vertical_plane"><x0>6</x0><y0>-10</y0><x1>6</x1><y1>10</y1><z>0</z><height>3</height>
    <color>#c0c0c0</color></element>
  <element class="vertical_plane"><x0>6</x0><y0>-10</y0><x1>6</x1><y1>10</y1><z>0</z><height>3</height>
    <thickness>0.2</thickness><color>#c0c0c0</color><door position="0.3" width="1.0"/>
    <window position="0.7" width="1.5" z_min="1.0" z_max="2.0"/></element>
  <element class="vertical_plane"><x0>-5</x0><y0>3</y0><x1>5</x1><y1>3</y1><z>0</z><height>3</height>
    <color>#c0c0c0</color></element>
  <element class="vertical_plane"><x0>-5</x0><y0>3</y0><x1>5</x1><y1>3</y1><z>0</z><height>3</height>
    <thickness>0.2</thickness><color>#c0c0c0</color><door position="0.3" width="1.0"/>
    <window position="0.7" width="1.5" z_min="1.0" z_max="2.0"/></element>
</mvsim_world>)";

mrpt::math::TVector3Df cross(const mrpt::math::TVector3Df& a, const mrpt::math::TVector3Df& b)
{
	return {a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x};
}

/** Whether the tangent MRPT derives from the texture coordinates (or its
 * (1,0,0) fallback) is parallel to the triangle normal. */
bool degenerateTangent(const mrpt::viz::TTriangle& t)
{
	const auto& p0 = t.vertices[0].xyzrgba.pt;
	const auto e1 = t.vertices[1].xyzrgba.pt - p0;
	const auto e2 = t.vertices[2].xyzrgba.pt - p0;
	const float du1 = t.u(1) - t.u(0);
	const float dv1 = t.v(1) - t.v(0);
	const float du2 = t.u(2) - t.u(0);
	const float dv2 = t.v(2) - t.v(0);
	const float det = du1 * dv2 - du2 * dv1;
	mrpt::math::TVector3Df tangent(1.0f, 0.0f, 0.0f);
	if (std::abs(det) > 1e-12f)
	{
		tangent = (e1 * dv2 - e2 * dv1) * (1.0f / det);
	}
	const auto n = cross(e1, e2);
	return cross(n, tangent).norm() < 1e-3 * n.norm() * tangent.norm();
}

void test_tangents()
{
	mvsim::World world;
	world.load_from_XML(WORLD_XML);
	int planes = 0;
	size_t triangles = 0;
	int bad = 0;
	for (const auto& e : world.getListOfWorldElements())
	{
		auto vp = std::dynamic_pointer_cast<mvsim::VerticalPlane>(e);
		if (!vp)
		{
			continue;
		}
		planes++;
		mrpt::viz::Scene viz;
		mrpt::viz::Scene physical;
		vp->guiUpdate(viz, physical);
		auto obj = viz.getByClass<mrpt::viz::CSetOfTexturedTriangles>();
		EXPECT_TRUE(obj != nullptr);
		if (!obj)
		{
			continue;
		}
		for (size_t i = 0; i < obj->getTrianglesCount(); i++)
		{
			triangles++;
			if (degenerateTangent(obj->getTriangle(i)))
			{
				bad++;
			}
		}
	}
	EXPECT_TRUE(planes == 4);
	EXPECT_GT(triangles, 0U);
	EXPECT_TRUE(bad == 0);
	std::cout << "Vertical planes: " << triangles << " triangles, " << bad
			  << " with a degenerate shading tangent\n";
}
}  // namespace

int main()
{
	try
	{
		test_tangents();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		return 1;
	}
	if (g_failures == 0)
	{
		std::cout << "All vertical plane tests passed.\n";
		return 0;
	}
	std::cerr << g_failures << " test(s) FAILED.\n";
	return 1;
}
