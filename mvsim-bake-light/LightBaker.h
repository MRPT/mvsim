/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/img/TColor.h>
#include <mrpt/math/TBoundingBox.h>
#include <mrpt/viz/Viewport.h>

#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)

#include <mrpt/viz/CIrradianceVolume.h>

#include <cstddef>
#include <functional>
#include <optional>
#include <string>

namespace mvsim_bake_light
{
struct BakeOptions
{
	/** Region to fill with probes. Default: that of all the objects, except
	 * large horizontal planes such as the ground. */
	std::optional<mrpt::math::TBoundingBox> bounds;

	/** Distance between probes [m] */
	float step = 0.15f;

	/** Minimum number of rays per probe */
	int rays = 512;

	/** Noisy probes use more rays, up to this number */
	int maxRays = 4096;

	/** Relative error, of the light in each probe, to stop adding rays. The later
	 * average with its neighbors makes it about four times smaller. */
	float maxNoise = 0.05f;

	/** Times that light is reflected again, after its first reflection */
	int bounces = 10;

	/** Light of the sky at the zenith and at the horizon, in the units of the
	 * other lights: a white surface under a uniform sky would look like this. */
	mrpt::img::TColorf skyZenith = {0.4f, 0.4f, 0.4f};
	mrpt::img::TColorf skyHorizon = {0.4f, 0.4f, 0.4f};

	/** 0: all CPU cores */
	unsigned int threads = 0;

	/** Called with the progress of the computation */
	std::function<void(const std::string&)> log;
};

/** Computes the indirect light of a scene: that of the sky, and all the
 * reflections of the sky, of the lights of the viewport and in the scene, and of
 * the objects that emit light. The direct light of the former lights is not
 * included, since the renderer adds it.
 *
 * Objects are the triangles of the scene, opaque and diffuse, each one with the
 * mean color of its texture. The result does not depend on the number of
 * threads. */
mrpt::viz::CIrradianceVolume::Ptr bake(
	const mrpt::viz::Viewport& viewport, const BakeOptions& options);

}  // namespace mvsim_bake_light

#endif
