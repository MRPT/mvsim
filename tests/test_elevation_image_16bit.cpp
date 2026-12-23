/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Elevation maps from 16-bit grayscale images keep every pixel level: the
// fixture has pixel(row, col) = 1000 * row + 7 * col + 3 (values up to 4031),
// so with these z limits the heights are row + 0.007 * col [m].

#include <mvsim/World.h>
#include <mvsim/WorldElements/ElevationMap.h>

#include <cmath>
#include <iostream>
#include <memory>

#include "test_utils.h"

int g_failures = 0;

namespace
{
void test_16bit_levels()
{
	mvsim::World world;
	world.load_from_XML(
		"<mvsim_world version=\"1.0\"><element class=\"elevation_map\">"
		"<elevation_image>" MVSIM_TEST_DIR
		"/elevation_16bit.png</elevation_image>"
		"<elevation_image_min_z>0.0</elevation_image_min_z>"
		"<elevation_image_max_z>4.028</elevation_image_max_z>"
		"<resolution>1.0</resolution>"
		"<corner_min_x>0</corner_min_x><corner_min_y>0</corner_min_y>"
		"</element></mvsim_world>");

	std::shared_ptr<mvsim::ElevationMap> em;
	for (const auto& e : world.getListOfWorldElements())
	{
		if (auto p = std::dynamic_pointer_cast<mvsim::ElevationMap>(e); p)
		{
			em = p;
		}
	}
	EXPECT_TRUE(em != nullptr);
	if (!em)
	{
		return;
	}

	// Image rows run along world X, columns along world Y:
	for (int row = 0; row < 4; row++)
	{
		for (int col = 0; col < 4; col++)
		{
			const auto z = em->getElevationAt({1.0 * row, 1.0 * col});
			EXPECT_TRUE(z.has_value());
			if (!z)
			{
				continue;
			}
			const double expected = row + 0.007 * col;
			if (!std::isfinite(*z) || std::abs(*z - expected) > 1e-4)
			{
				std::cerr << "row=" << row << " col=" << col << " z=" << *z
						  << " expected=" << expected << "\n";
				g_failures++;
			}
		}
	}
}
}  // namespace

int main()
{
	try
	{
		test_16bit_levels();
	}
	catch (const std::exception& e)
	{
		std::cerr << e.what() << "\n";
		return 1;
	}
	return g_failures == 0 ? 0 : 1;
}
