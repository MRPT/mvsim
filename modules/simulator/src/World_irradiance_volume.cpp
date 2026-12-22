/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/core/format.h>
#include <mrpt/core/lock_helper.h>
#include <mrpt/io/CCompressedInputStream.h>
#include <mrpt/io/CCompressedOutputStream.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>
#include <mvsim/World.h>

using namespace mvsim;

std::string World::describeLights() const
{
	const auto& lo = lightOptions_;
	std::string s = mrpt::format(
		"sun: azimuth=%.6g deg, elevation=%.6g deg, light_diffuse=%.6g, "
		"light_color=#%02x%02x%02x, ambient_sky_color=#%02x%02x%02x",
		mrpt::RAD2DEG(lo.light_azimuth), mrpt::RAD2DEG(lo.light_elevation), lo.light_diffuse,
		lo.light_color.R, lo.light_color.G, lo.light_color.B, lo.ambient_sky_color.R,
		lo.ambient_sky_color.G, lo.ambient_sky_color.B);
	for (const auto& l : lo.extra_lights)
	{
		s += mrpt::format(
			"; %s light: position=(%.6g %.6g %.6g), direction=(%.6g %.6g %.6g), "
			"diffuse=%.6g, color=(%.6g %.6g %.6g), range=%.6g, "
			"attenuation=(%.6g %.6g %.6g)",
			l.type == mrpt::viz::TLightType::Spot ? "spot" : "point", l.position.x, l.position.y,
			l.position.z, l.direction.x, l.direction.y, l.direction.z, l.diffuse, l.color.R,
			l.color.G, l.color.B, l.range, l.attenuation_constant, l.attenuation_linear,
			l.attenuation_quadratic);
		if (l.type == mrpt::viz::TLightType::Spot)
		{
			s += mrpt::format(
				", cone=(%.6g %.6g) deg", l.spot_inner_cutoff_deg, l.spot_outer_cutoff_deg);
		}
	}
	return s;
}

#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)

using mrpt::viz::CIrradianceVolume;

namespace
{
CIrradianceVolume::Ptr translated(
	const CIrradianceVolume& volume, const mrpt::math::TVector3D& offset)
{
	auto out = CIrradianceVolume::Create();
	const auto& [nx, ny, nz] = volume.size();
	out->setGrid(volume.size(), volume.origin() + offset.cast<float>(), volume.step());
	for (size_t iz = 0; iz < nz; iz++)
	{
		for (size_t iy = 0; iy < ny; iy++)
		{
			for (size_t ix = 0; ix < nx; ix++)
			{
				out->probe(ix, iy, iz) = volume.probe(ix, iy, iz);
			}
		}
	}
	return out;
}
}  // namespace

void World::saveIrradianceVolume(const CIrradianceVolume& volume, const std::string& fileName) const
{
	// The volume goes first, so CIrradianceVolume::loadFromFile() can read these files.
	// It is in rendering coordinates, since world ones may be too large for floats:
	mrpt::io::CCompressedOutputStream f(fileName);
	mrpt::serialization::archiveFrom(f) << volume << worldRenderOffset() << describeLights();
}

std::string World::irradianceVolumeFile() const
{
	const auto& file = lightOptions_.irradiance_volume;
	if (file.empty() || RemoteResourcesManager::is_remote(file))
	{
		return file;
	}
	return xmlPathToActualPath(file);
}

CIrradianceVolume::ConstPtr World::irradianceVolume() const
{
	auto lck = mrpt::lockHelper(irradianceVolumeMtx_);
	if (irradianceVolume_ || lightOptions_.irradiance_volume.empty())
	{
		return irradianceVolume_;
	}

	const std::string fileName = xmlPathToActualPath(lightOptions_.irradiance_volume);
	ASSERTMSG_(
		mrpt::system::fileExists(fileName), "<irradiance_volume> file not found: '" + fileName +
												"'. Create it with: mvsim-bake-light <world.xml>");

	CIrradianceVolume volume;
	mrpt::math::TVector3D offset;
	std::string lights;
	mrpt::io::CCompressedInputStream f(fileName);
	mrpt::serialization::archiveFrom(f) >> volume >> offset >> lights;

	if (const auto now = describeLights(); lights != now)
	{
		logStr(
			mrpt::system::LVL_WARN,
			"The precomputed light in '" + fileName +
				"' is for other lights: run mvsim-bake-light again.\n - File: " + lights +
				"\n - World: " + now);
	}
	irradianceVolume_ = translated(volume, worldRenderOffset() - offset);
	return irradianceVolume_;
}

#endif
