/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/core/exceptions.h>
#include <mrpt/system/CTicTac.h>
#include <mvsim/World.h>

#include <CLI/CLI.hpp>
#include <filesystem>
#include <iostream>
#include <string>
#include <vector>

#include "LightBaker.h"

#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
namespace
{
int run(int argc, char** argv)
{
	CLI::App cli{
		"mvsim-bake-light: computes the indirect light of the static objects of a world, for its "
		"camera sensors"};

	std::string worldFile;
	std::string outputFile;
	std::vector<double> bounds;
	float skyRatio = 0.4f;
	mvsim_bake_light::BakeOptions options;

	cli.add_option("world_xml", worldFile, "World XML file")->required()->check(CLI::ExistingFile);
	cli.add_option(
		"-o,--output", outputFile,
		"Output file (default: that in the <irradiance_volume> tag of the world)");
	cli.add_option("--step", options.step, "Distance between probes [m]")
		->capture_default_str()
		->check(CLI::PositiveNumber);
	cli.add_option("--rays", options.rays, "Minimum number of rays per probe")
		->capture_default_str()
		->check(CLI::Range(32, 1000000));
	cli.add_option("--max-rays", options.maxRays, "Maximum number of rays, for noisy probes")
		->capture_default_str()
		->check(CLI::PositiveNumber);
	cli.add_option("--noise", options.maxNoise, "Relative error to stop adding rays to a probe")
		->capture_default_str()
		->check(CLI::PositiveNumber);
	cli.add_option(
		   "--bounces", options.bounces,
		   "Number of further reflections of light, after the first one")
		->capture_default_str()
		->check(CLI::Range(0, 100));
	cli.add_option(
		   "--bounds", bounds,
		   "Region to compute, as: x_min y_min z_min x_max y_max z_max [m] (default: all objects, "
		   "except horizontal planes)")
		->expected(6);
	cli.add_option("--sky", skyRatio, "Light of the sky, relative to <light_diffuse>")
		->capture_default_str()
		->check(CLI::NonNegativeNumber);
	cli.add_option("--threads", options.threads, "Threads (default: all CPU cores)");
	CLI11_PARSE(cli, argc, argv);

	mvsim::World world;
	world.headless(true);
	world.load_from_XML_file(worldFile);

	if (outputFile.empty())
	{
		outputFile = world.irradianceVolumeFile();
		ASSERTMSG_(
			!outputFile.empty(),
			"Use --output, or add an <irradiance_volume> tag to the <lights> of the world");
		ASSERTMSG_(
			!mvsim::RemoteResourcesManager::is_remote(outputFile),
			"The <irradiance_volume> of the world is a URL: use --output to create a new file");
	}
	// Before the computation, which may be long:
	const auto outputDir = std::filesystem::absolute(outputFile).parent_path();
	ASSERTMSG_(
		std::filesystem::is_directory(outputDir),
		"The output directory does not exist: '" + outputDir.string() + "'");
	if (!bounds.empty())
	{
		const auto offset = world.worldRenderOffset();
		options.bounds = mrpt::math::TBoundingBox::FromUnsortedPoints(
			mrpt::math::TPoint3D(bounds[0], bounds[1], bounds[2]) + offset,
			mrpt::math::TPoint3D(bounds[3], bounds[4], bounds[5]) + offset);
	}

	// Only the static objects:
	mrpt::viz::Scene visual;
	mrpt::viz::Scene physical;
	for (const auto& e : world.getListOfWorldElements())
	{
		e->guiUpdate(visual, physical);
	}
	for (const auto& [name, block] : world.getListOfBlocks())
	{
		block->guiUpdate(visual, physical);
	}
	auto& viewport = *physical.getViewport();
	world.applyLightOptionsTo(viewport);

	const auto& lp = viewport.lightParameters();
	const float sun = lp.lights.empty() ? 1.0f : lp.lights[0].diffuse;
	options.skyZenith = lp.ambientSkyColor;
	for (float* c : {&options.skyZenith.R, &options.skyZenith.G, &options.skyZenith.B})
	{
		*c *= skyRatio * sun;
	}
	options.skyHorizon = options.skyZenith;

	const mrpt::system::CTicTac timer;
	options.log = [&](const std::string& s)
	{ std::cout << mrpt::format("[%6.1f s] ", timer.Tac()) << s << std::endl; };

	const auto volume = mvsim_bake_light::bake(viewport, options);
	world.saveIrradianceVolume(*volume, outputFile);
	std::cout << "Saved: " << outputFile << "\n";
	return 0;
}
}  // namespace
#endif

int main(int argc, char** argv)
{
	try
	{
#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
		return run(argc, argv);
#else
		(void)argc;
		(void)argv;
		THROW_EXCEPTION("mvsim-bake-light needs MRPT 3.9.0 or newer");
#endif
	}
	catch (const std::exception& e)
	{
		std::cerr << "ERROR: " << mrpt::exception_to_str(e) << std::endl;
		return 1;
	}
}
