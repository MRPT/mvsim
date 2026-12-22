/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// mvsim-dataset-gen cameras, end to end: images are rendered at the exact
// times of the trajectory (a known landmark is where its projection says,
// with a global and a rolling shutter), depths match the geometry and the
// depth error model, gray images are the luminance of the RGB ones, the
// ground truth describes them, and cameras do not change the other streams.
// Requires off-screen OpenGL rendering (skipped if not available).

#include <mrpt/containers/yaml.h>
#include <mrpt/img/CImage.h>
#include <mrpt/io/CFileGZInputStream.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/CObservationOdometry.h>
#include <mrpt/obs/CObservationPointCloud.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/serialization/CArchive.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/version.h>
#include <mvsim/Sensors/DepthCameraSensor.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <functional>
#include <iostream>
#include <map>
#include <optional>
#include <sstream>
#include <string>
#include <vector>

#include "test_utils.h"

int g_failures = 0;

namespace
{
constexpr double kT0 = 100.0;
constexpr double kSpeed = 1.0;	//!< Lateral (+Y) speed of the vehicle [m/s]
const mrpt::math::TPoint3D kLandmark(5.0, 0.3, 1.2);
constexpr double kWallX = 8.0;
constexpr double kCamX = 0.2;  //!< Camera positions on the vehicle

std::string tempPath(const std::string& suffix)
{
	return mrpt::system::getTempFileName() + "_" + suffix;
}

/** A flat world with a wall facing the cameras and a thin red disk (the landmark,
 * 20 cm wide, centered at kLandmark, facing the cameras and uniformly lit),
 * with an RGB camera (20 Hz, at height camZ) and an RGB-D camera (10 Hz). */
std::string writeWorld(
	const std::string& cameraTags, const std::string& rgbdTags, double camZ = kLandmark.z,
	const std::string& lights = "")
{
	const std::string path = tempPath("cameras.world.xml");
	std::ofstream f(path);
	f << R"(<mvsim_world version="1.0">
  <lights>)"
	  << lights << R"(</lights>
  <element class="horizontal_plane"><x_min>-20</x_min><x_max>20</x_max><y_min>-20</y_min><y_max>20</y_max><z>0</z><color>#808080</color></element>
  <block name="wall"><static>true</static><color>#4060a0</color><zmin>0</zmin><zmax>4</zmax>
    <shape><pt>8 -10</pt><pt>8.5 -10</pt><pt>8.5 10</pt><pt>8 10</pt></shape><init_pose>0 0 0</init_pose></block>
  <block name="landmark"><static>true</static><skip_elevation_adjust/><color>#ff0000</color>
    <geometry type="cylinder" radius="0.1" length="0.001" vertex_count="64" />
    <init_pose3d>5 0.3 1.2 0 90 0</init_pose3d></block>
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>0 0 0</init_pose>
    <sensor class="lidar3d" name="lidar1"><pose_3d>0 0 0.75 0 0 0</pose_3d><vert_nrays>8</vert_nrays>
      <vert_fov_degrees>30</vert_fov_degrees><horz_nrays>360</horz_nrays><sensor_period>0.1</sensor_period>
      <range_std_noise>0.01</range_std_noise></sensor>
    <sensor class="camera" name="cam1">
      <pose_3d>0.2 0 )"
	  << camZ << R"( -90 0 -90</pose_3d>
      <sensor_period>0.05</sensor_period>
      <ncols>640</ncols><nrows>480</nrows><cx>320</cx><cy>240</cy><fx>500</fx><fy>500</fy>
      <clip_min>0.05</clip_min><clip_max>200</clip_max>
      )"
	  << cameraTags << R"(
    </sensor>
    <sensor class="rgbd_camera" name="rgbd1">
      <pose_3d>0.2 0 1.0 0 0 0</pose_3d>
      <relativePoseIntensityWRTDepth>0 0 0 -90 0 -90</relativePoseIntensityWRTDepth>
      <sensor_period>0.1</sensor_period>
      <depth_ncols>320</depth_ncols><depth_nrows>240</depth_nrows><depth_cx>160</depth_cx><depth_cy>120</depth_cy>
      <depth_fx>250</depth_fx><depth_fy>250</depth_fy>
      <rgb_ncols>320</rgb_ncols><rgb_nrows>240</rgb_nrows><rgb_cx>160</rgb_cx><rgb_cy>120</rgb_cy>
      <rgb_fx>250</rgb_fx><rgb_fy>250</rgb_fy>
      <depth_clip_min>0.1</depth_clip_min><depth_clip_max>15</depth_clip_max>
      <rgb_clip_min>0.1</rgb_clip_min><rgb_clip_max>200</rgb_clip_max>
      <depth_resolution>1e-3</depth_resolution><depth_noise_sigma>0</depth_noise_sigma>
      )"
	  << rgbdTags << R"(
    </sensor>
  </vehicle>
</mvsim_world>
)";
	return path;
}

/** The vehicle moves along +Y at `speed`, from y0 at kT0, and turns at
 * `yawRate` [rad/s]. */
std::string writeTrajectory(double speed = kSpeed, double y0 = 0, double yawRate = 0)
{
	const std::string path = tempPath("cameras.tum");
	std::ofstream f(path);
	f << std::fixed;
	for (int i = 0; i <= 40; i++)
	{
		const double t = 0.1 * i;
		f << kT0 + t << " 0 " << y0 + speed * t << " 0 0 0 " << std::sin(0.5 * yawRate * t) << " "
		  << std::cos(0.5 * yawRate * t) << "\n";
	}
	return path;
}

/** Runs mvsim-dataset-gen, with its console output to `log`. */
int runDatasetGen(
	const std::string& world, const std::string& traj, const std::string& out,
	const std::string& extraArgs, const std::string& log = "/dev/null")
{
	std::ostringstream cmd;
	cmd << "\"" << MVSIM_DATASET_GEN_EXE_PATH << "\" \"" << world << "\" --trajectory \"" << traj
		<< "\" -o \"" << out << "\" " << extraArgs << " > \"" << log << "\" 2>&1";
	return std::system(cmd.str().c_str());
}

std::string imagesDirOf(const std::string& rawlog)
{
	return mrpt::system::pathJoin(
		{mrpt::system::extractFileDirectory(rawlog),
		 mrpt::system::extractFileName(rawlog) + "_Images"});
}

void removeOutputs(const std::string& rawlog)
{
	for (const char* ext : {"gt.tum", "lidar1.gt.tum", "gt.yaml"})
	{
		std::remove(mrpt::system::fileNameChangeExtension(rawlog, ext).c_str());
	}
	std::remove(rawlog.c_str());
	mrpt::system::deleteFilesInDirectory(imagesDirOf(rawlog), true);
}

std::vector<mrpt::obs::CObservation::Ptr> loadObservations(const std::string& rawlogPath)
{
	std::vector<mrpt::obs::CObservation::Ptr> out;
	mrpt::io::CFileGZInputStream f(rawlogPath);
	auto arch = mrpt::serialization::archiveFrom(f);
	for (;;)
	{
		mrpt::serialization::CSerializable::Ptr obj;
		try
		{
			arch >> obj;
		}
		catch (const std::exception&)
		{
			break;	// EOF
		}
		if (auto obs = std::dynamic_pointer_cast<mrpt::obs::CObservation>(obj); obs)
		{
			out.push_back(obs);
		}
		else
		{
			break;
		}
	}
	return out;
}

std::vector<mrpt::obs::CObservationImage::Ptr> loadImages(const std::string& out)
{
	mrpt::img::CImage::setImagesPathBase(imagesDirOf(out));
	std::vector<mrpt::obs::CObservationImage::Ptr> images;
	for (const auto& o : loadObservations(out))
	{
		if (auto im = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o); im)
		{
			im->load();
			images.push_back(im);
		}
	}
	return images;
}

/** The linear irradiance of an sRGB level in [0, 255]. */
double srgbDecode(double level)
{
	const double c = level / 255.0;
	return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
}

/** The camera response of an irradiance in [0, 1]: sRGB (gamma 0) or
 * E^(1 / gamma), in [0, 1]. */
double cameraResponse(double e, double gamma)
{
	e = std::clamp(e, 0.0, 1.0);
	if (gamma > 0)
	{
		return std::pow(e, 1 / gamma);
	}
	return e <= 0.0031308 ? 12.92 * e : 1.055 * std::pow(e, 1 / 2.4) - 0.055;
}

/** The gray level of the luminance (Rec. 709) of RGB levels (in [0, 255],
 * not necessarily integers), both through the same camera response. */
int lumaLevel(double r, double g, double b, double gamma)
{
	const auto irradiance = [gamma](double level)
	{
		level = std::clamp(level, 0.0, 255.0);
		return gamma > 0 ? std::pow(level / 255.0, gamma) : srgbDecode(level);
	};
	const double y = 0.2126 * irradiance(r) + 0.7152 * irradiance(g) + 0.0722 * irradiance(b);
	return static_cast<int>(std::round(255 * cameraResponse(y, gamma)));
}

/** How gray images differ from the luminance levels of the RGB images of the
 * same frames (gray minus luminance). Not `paired` if their frames or image
 * sizes differ. */
struct LumaError
{
	bool paired = false;
	int maxAbs = 0;	 //!< [levels]
	double offFraction = 0;	 //!< Pixels not equal
	double mean = 0;  //!< [levels]
	/** Pixels whose gray level is not the luminance of any irradiance that
	 * rounds to their RGB levels. */
	size_t inconsistent = 0;
};

LumaError lumaError(
	const std::vector<mrpt::obs::CObservationImage::Ptr>& rgb,
	const std::vector<mrpt::obs::CObservationImage::Ptr>& gray, double gamma)
{
	LumaError e;
	if (rgb.empty() || rgb.size() != gray.size())
	{
		return e;
	}
	size_t n = 0;
	size_t off = 0;
	double sum = 0;
	for (size_t i = 0; i < rgb.size(); i++)
	{
		const auto& a = rgb[i]->image;
		const auto& b = gray[i]->image;
		if (rgb[i]->timestamp != gray[i]->timestamp || a.channels() != 3 || b.channels() != 1 ||
			a.getWidth() != b.getWidth() || a.getHeight() != b.getHeight())
		{
			return e;
		}
		for (int v = 0; v < static_cast<int>(a.getHeight()); v++)
		{
			const uint8_t* ra = a.ptrLine<uint8_t>(v);
			const uint8_t* rb = b.ptrLine<uint8_t>(v);
			for (int u = 0; u < static_cast<int>(a.getWidth()); u++)
			{
				const uint8_t* px = ra + 3 * u;
				const int d = rb[u] - lumaLevel(px[0], px[1], px[2], gamma);
				e.maxAbs = std::max(e.maxAbs, std::abs(d));
				off += d != 0 ? 1 : 0;
				sum += d;
				n++;
				// The luminance grows with each channel: its range over the
				// irradiances that round to these levels, plus a margin for
				// the interpolation error of the response table. Irradiances
				// never exceed 1 in these tests (renders are at most 1, and
				// vignetting gains at most 1), as lumaLevel() clamps:
				constexpr double h = 0.52;
				const int lo = lumaLevel(px[0] - h, px[1] - h, px[2] - h, gamma);
				const int hi = lumaLevel(px[0] + h, px[1] + h, px[2] + h, gamma);
				e.inconsistent += rb[u] < lo || rb[u] > hi ? 1 : 0;
			}
		}
	}
	e.paired = n > 0;
	e.offFraction = n > 0 ? static_cast<double>(off) / static_cast<double>(n) : 0.0;
	e.mean = n > 0 ? sum / static_cast<double>(n) : 0.0;
	return e;
}

/** Checks gray images against the luminance of the RGB ones: within one
 * level, consistent with the RGB levels, and if `exact` (both from the same
 * 8-bit sRGB renders) equal but in very few pixels. Otherwise RGB levels are
 * rounded from the irradiance before their luminance is taken: large
 * surfaces of one color keep the same rounding errors, so the mean error is
 * not necessarily 0. */
void checkLuma(const LumaError& e, bool exact, const std::string& what)
{
	EXPECT_TRUE(e.paired);
	EXPECT_TRUE(e.maxAbs <= 1);
	EXPECT_TRUE(e.inconsistent == 0);
	if (exact)
	{
		EXPECT_LT(e.offFraction, 1e-3);
	}
	std::cout << "Gray images, " << what << ": luminance max error " << e.maxAbs
			  << " levels, pixels off " << e.offFraction << ", mean error " << e.mean
			  << ", inconsistent pixels " << e.inconsistent << "\n";
}

/** Centroid of the red pixels of an image, if any. */
std::optional<mrpt::math::TPoint2D> redBlob(const mrpt::img::CImage& img)
{
	double su = 0;
	double sv = 0;
	size_t n = 0;
	const size_t nCh = img.channels();
	for (int v = 0; v < static_cast<int>(img.getHeight()); v++)
	{
		const uint8_t* row = img.ptrLine<uint8_t>(v);
		for (int u = 0; u < static_cast<int>(img.getWidth()); u++)
		{
			// RGB order:
			const int R = row[u * nCh];
			const int G = row[u * nCh + 1];
			const int B = row[u * nCh + 2];
			if (R > 50 && R > 2 * std::max(G, B) + 20)
			{
				su += u;
				sv += v;
				n++;
			}
		}
	}
	if (n < 10)
	{
		return std::nullopt;
	}
	return mrpt::math::TPoint2D(su / n, sv / n);
}

/** Projection of the landmark by a pinhole camera of focal f and principal
 * point (cx, cy), at height camZ on the vehicle at time t (see
 * writeTrajectory()), optionally with plumb_bob distortion (OpenCV
 * convention: the center of pixel (u,v) at (u,v)). */
mrpt::math::TPoint2D project(
	double t, double camZ, double f, double cx, double cy, double speed = kSpeed, double y0 = 0,
	const std::vector<double>& dist = {})
{
	const double depth = kLandmark.x - kCamX;
	double x = -(kLandmark.y - (y0 + speed * (t - kT0))) / depth;
	double y = -(kLandmark.z - camZ) / depth;
	if (!dist.empty())
	{
		const double k1 = dist[0];
		const double k2 = dist[1];
		const double p1 = dist[2];
		const double p2 = dist[3];
		const double r2 = x * x + y * y;
		const double radial = 1 + k1 * r2 + k2 * r2 * r2;
		const double xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
		const double yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
		x = xd;
		y = yd;
	}
	return {cx + f * x, cy + f * y};
}

/** Max over the RGB camera frames of the error between the landmark seen
 * and its projection at the row time (`lineTime` per row; 0: the frame
 * stamp), and the number of frames. */
std::pair<double, int> landmarkError(
	const std::vector<mrpt::obs::CObservation::Ptr>& obs, double clockOffset, double lineTime,
	double camZ = kLandmark.z)
{
	double maxErr = 0;
	int n = 0;
	for (const auto& o : obs)
	{
		auto im = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o);
		if (!im)
		{
			continue;
		}
		im->load();
		const auto blob = redBlob(im->image);
		if (!blob)
		{
			continue;
		}
		const double t = mrpt::Clock::toDouble(im->timestamp) - clockOffset;
		// The row of the landmark tells its exposure time:
		const auto p0 = project(t, camZ, 500, 320, 240);
		const auto p = project(t + p0.y * lineTime, camZ, 500, 320, 240);
		maxErr = std::max(maxErr, std::hypot(blob->x - p.x, blob->y - p.y));
		n++;
	}
	return {maxErr, n};
}

void test_frame_times_and_depth()
{
	const std::string world = writeWorld("", "");
	const std::string traj = writeTrajectory();
	const std::string out = tempPath("cams.rawlog");
	EXPECT_TRUE(
		runDatasetGen(world, traj, out, "--duration 1.5 --seed 3 --clock-offset cam1=0.01") == 0);

	mrpt::img::CImage::setImagesPathBase(imagesDirOf(out));
	const auto obs = loadObservations(out);

	// The image time is the trajectory time: a frame off (5 cm at 4.8 m)
	// would move the landmark 5 px.
	const auto [err, nFrames] = landmarkError(obs, 0.01, 0);
	EXPECT_TRUE(nFrames == 31);
	EXPECT_LT(err, 0.3);
	std::cout << "Landmark reprojection error (global shutter): " << err << " px in " << nFrames
			  << " frames\n";

	// Depth of the wall (fronto-parallel, x = 8 m) and of the landmark:
	double maxWallErr = 0;
	int nDepth = 0;
	for (const auto& o : obs)
	{
		auto d = std::dynamic_pointer_cast<mrpt::obs::CObservation3DRangeScan>(o);
		if (!d)
		{
			continue;
		}
		d->load();
		EXPECT_TRUE(d->hasRangeImage && d->hasIntensityImage);
		EXPECT_TRUE(d->rangeImage.cols() == 320 && d->rangeImage.rows() == 240);
		nDepth++;
		// Rows 30-60 see the wall only (below its top, above the landmark):
		for (int r = 30; r < 60; r++)
		{
			for (int c = 0; c < 320; c++)
			{
				const double z = d->rangeImage(r, c) * d->rangeUnits;
				maxWallErr = std::max(maxWallErr, std::abs(z - (kWallX - kCamX)));
			}
		}
		// The RGB image of the RGB-D camera, at 1.0 m:
		const auto blob = redBlob(d->intensityImage);
		const double t = mrpt::Clock::toDouble(d->timestamp);
		const auto p = project(t, 1.0, 250, 160, 120);
		EXPECT_TRUE(blob.has_value());
		if (blob)
		{
			EXPECT_LT(std::hypot(blob->x - p.x, blob->y - p.y), 0.5);
		}
	}
	EXPECT_TRUE(nDepth == 16);
	EXPECT_LT(maxWallErr, 0.0006);
	std::cout << "Wall depth max error: " << maxWallErr * 1e3 << " mm\n";

	// Ground truth:
	const auto gt =
		mrpt::containers::yaml::FromFile(mrpt::system::fileNameChangeExtension(out, "gt.yaml"));
	const auto& cam = gt["sensors"]["cam1"];
	EXPECT_TRUE(cam["type"].as<std::string>() == "camera");
	EXPECT_NEAR(cam["clock_offset_s"].as<double>(), 0.01, 1e-12);
	EXPECT_NEAR(cam["rate_hz"].as<double>(), 20.0, 1e-9);
	EXPECT_NEAR(cam["intrinsics"]["fx"].as<double>(), 500.0, 1e-12);
	EXPECT_TRUE(cam["intrinsics"]["width"].as<int>() == 640);
	EXPECT_TRUE(cam["intrinsics"]["distortion"]["model"].as<std::string>() == "none");
	EXPECT_NEAR(cam["pose_in_vehicle"]["xyz"](2).as<double>(), 1.2, 1e-12);
	const auto& rgbd = gt["sensors"]["rgbd1"];
	EXPECT_TRUE(rgbd["type"].as<std::string>() == "rgbd_camera");
	// Values the sensors hold in single precision, written as given:
	EXPECT_TRUE(rgbd["intrinsics"]["depth"]["depth_unit_m"].as<double>() == 1e-3);
	EXPECT_TRUE(rgbd["intrinsics"]["depth"]["clip_m"](0).as<double>() == 0.1);
	EXPECT_NEAR(rgbd["intrinsics"]["rgb"]["pose_in_vehicle"]["xyz"](2).as<double>(), 1.0, 1e-12);
	// Both optical frames look along +X of the vehicle:
	EXPECT_NEAR(rgbd["pose_in_vehicle"]["ypr_deg"](0).as<double>(), -90.0, 1e-9);

	// Cameras do not change the other streams:
	const std::string outNoCam = tempPath("nocams.rawlog");
	EXPECT_TRUE(runDatasetGen(world, traj, outNoCam, "--duration 1.5 --seed 3 --no-cameras") == 0);
	std::vector<mrpt::obs::CObservation::Ptr> others;
	for (const auto& o : obs)
	{
		if (!std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o) &&
			!std::dynamic_pointer_cast<mrpt::obs::CObservation3DRangeScan>(o))
		{
			others.push_back(o);
		}
	}
	const auto noCam = loadObservations(outNoCam);
	EXPECT_TRUE(others.size() == noCam.size());
	bool same = others.size() == noCam.size();
	for (size_t i = 0; same && i < others.size(); i++)
	{
		same = others[i]->timestamp == noCam[i]->timestamp;
		auto oa = std::dynamic_pointer_cast<mrpt::obs::CObservationOdometry>(others[i]);
		auto ob = std::dynamic_pointer_cast<mrpt::obs::CObservationOdometry>(noCam[i]);
		if (oa || ob)
		{
			same = same && oa && ob && oa->odometry == ob->odometry;
		}
		auto a = std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(others[i]);
		auto b = std::dynamic_pointer_cast<mrpt::obs::CObservationPointCloud>(noCam[i]);
		if (a && b)
		{
			same = same && a->pointcloud->size() == b->pointcloud->size();
			for (size_t k = 0; same && k < a->pointcloud->size(); k++)
			{
				float ax;
				float ay;
				float az;
				float bx;
				float by;
				float bz;
				a->pointcloud->getPoint(k, ax, ay, az);
				b->pointcloud->getPoint(k, bx, by, bz);
				same = ax == bx && ay == by && az == bz;
			}
		}
	}
	EXPECT_TRUE(same);

	removeOutputs(out);
	removeOutputs(outNoCam);
	std::remove(world.c_str());
	std::remove(traj.c_str());
}

void test_rolling_shutter()
{
	// 0.1 ms per row. The camera is 1 m above the landmark, which it sees at
	// row 344: exposed 34 ms after the first row (3.6 px of motion), and 21 ms
	// later than if the rows were read bottom-up.
	constexpr double camZ = 2.2;
	const std::string world = writeWorld(
		"<rolling_shutter_line_time>1e-4</rolling_shutter_line_time>"
		"<rolling_shutter_bands>48</rolling_shutter_bands>",
		"", camZ);
	const std::string traj = writeTrajectory();
	const std::string out = tempPath("rs.rawlog");
	EXPECT_TRUE(runDatasetGen(world, traj, out, "--duration 1.0 --seed 3") == 0);

	mrpt::img::CImage::setImagesPathBase(imagesDirOf(out));
	const auto obs = loadObservations(out);
	const auto [errRs, n] = landmarkError(obs, 0, 1e-4, camZ);
	const auto [errGlobal, n2] = landmarkError(obs, 0, 0, camZ);
	EXPECT_TRUE(n == 21 && n2 == 21);
	EXPECT_LT(errRs, 0.3);
	EXPECT_GT(errGlobal, 1.5);
	std::cout << "Landmark error with a rolling shutter: " << errRs
			  << " px (global shutter model: " << errGlobal << " px)\n";

	const auto gt =
		mrpt::containers::yaml::FromFile(mrpt::system::fileNameChangeExtension(out, "gt.yaml"));
	EXPECT_NEAR(
		gt["sensors"]["cam1"]["intrinsics"]["rolling_shutter_line_time_s"].as<double>(), 1e-4,
		1e-15);

	removeOutputs(out);
	std::remove(world.c_str());
	std::remove(traj.c_str());
}

void test_lens_distortion()
{
	// The landmark crosses the image from u = 70 to u = 590 (at 2 m/s):
	const std::vector<double> dist = {-0.2, 0.05, 0.001, -0.001};
	const std::string world = writeWorld(
		"<distortion_model>plumb_bob</distortion_model><k1>-0.2</k1><k2>0.05</k2>"
		"<p1>0.001</p1><p2>-0.001</p2>",
		"");
	const std::string traj = writeTrajectory(2.0, -2.1);
	const std::string out = tempPath("dist.rawlog");
	EXPECT_TRUE(runDatasetGen(world, traj, out, "--duration 1.25 --seed 3") == 0);

	mrpt::img::CImage::setImagesPathBase(imagesDirOf(out));
	double maxErr = 0;
	double maxDistortion = 0;
	int n = 0;
	for (const auto& o : loadObservations(out))
	{
		auto im = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o);
		if (!im)
		{
			continue;
		}
		im->load();
		const auto blob = redBlob(im->image);
		if (!blob)
		{
			continue;
		}
		const double t = mrpt::Clock::toDouble(im->timestamp);
		const auto p = project(t, 1.2, 500, 320, 240, 2.0, -2.1, dist);
		const auto p0 = project(t, 1.2, 500, 320, 240, 2.0, -2.1);
		maxErr = std::max(maxErr, std::hypot(blob->x - p.x, blob->y - p.y));
		maxDistortion = std::max(maxDistortion, std::hypot(p.x - p0.x, p.y - p0.y));
		n++;
	}
	EXPECT_GT(n, 20);
	EXPECT_GT(maxDistortion, 5.0);
	// The distorted image is resampled, so its edges blend: noisier for this
	// binary detector (no trend with the distortion).
	EXPECT_LT(maxErr, 0.5);
	std::cout << "Landmark error with lens distortion: " << maxErr << " px in " << n
			  << " frames (distortion up to " << maxDistortion << " px)\n";

	const auto gt =
		mrpt::containers::yaml::FromFile(mrpt::system::fileNameChangeExtension(out, "gt.yaml"));
	const auto& d = gt["sensors"]["cam1"]["intrinsics"]["distortion"];
	EXPECT_TRUE(d["model"].as<std::string>() == "plumb_bob");
	EXPECT_NEAR(d["coeffs"](0).as<double>(), -0.2, 1e-12);

	removeOutputs(out);
	std::remove(world.c_str());
	std::remove(traj.c_str());
}

/** Red pixels centroid in a window of the image, if any. */
std::optional<mrpt::math::TPoint2D> redBlobNear(
	const mrpt::img::CImage& img, const mrpt::math::TPoint2D& p, int halfWidth)
{
	double su = 0;
	double sv = 0;
	size_t n = 0;
	const int W = static_cast<int>(img.getWidth());
	const int H = static_cast<int>(img.getHeight());
	for (int v = std::max(0, static_cast<int>(p.y) - halfWidth);
		 v <= std::min(H - 1, static_cast<int>(p.y) + halfWidth); v++)
	{
		const uint8_t* row = img.ptrLine<uint8_t>(v);
		for (int u = std::max(0, static_cast<int>(p.x) - halfWidth);
			 u <= std::min(W - 1, static_cast<int>(p.x) + halfWidth); u++)
		{
			const int R = row[3 * u];
			const int G = row[3 * u + 1];
			const int B = row[3 * u + 2];
			if (R > 50 && R > 2 * std::max(G, B) + 20)
			{
				su += u;
				sv += v;
				n++;
			}
		}
	}
	if (n < 10)
	{
		return std::nullopt;
	}
	return mrpt::math::TPoint2D(su / n, sv / n);
}

void test_fisheye()
{
	// A fisheye camera with a 200 deg image circle, at rest, sees red disks
	// (30 cm wide, 3 m away, facing it, above the floor) at 0 to 97 deg from
	// its optical axis: each is where the Kannala-Brandt projection of its
	// center says.
	constexpr double fx = 180;
	constexpr double fy = 181;
	constexpr double cx = 321.3;
	constexpr double cy = 238.7;
	const std::array<double, 4> k = {0.02, -0.004, 0.0005, -0.00005};
	const mrpt::math::TPoint3D cam(kCamX, 0, 1.2);	// on the vehicle (and world)
	// Directions (deg): angle from the optical axis, azimuth in the image:
	const std::vector<std::pair<double, double>> dirs = {
		{0, 0}, {40, 180}, {70, -30}, {85, 170}, {97, -35}};

	const auto opticalToWorld = [](const mrpt::math::TPoint3D& d)
	{
		// The optical frame (+Z forward, +X right, +Y down) of a camera
		// looking along +X of the vehicle:
		return mrpt::math::TPoint3D(d.z, -d.x, -d.y);
	};
	const auto projectKB = [&](const mrpt::math::TPoint3D& p)
	{
		const double r = std::hypot(p.x, p.y);
		const double th = std::atan2(r, p.z);
		const double t2 = th * th;
		const double td = th * (1 + t2 * (k[0] + t2 * (k[1] + t2 * (k[2] + t2 * k[3]))));
		const double s = r > 1e-12 ? td / r : 1.0;
		return mrpt::math::TPoint2D(cx + fx * s * p.x, cy + fy * s * p.y);
	};

	std::ostringstream disks;
	std::vector<mrpt::math::TPoint2D> expected;
	for (size_t i = 0; i < dirs.size(); i++)
	{
		const double th = mrpt::DEG2RAD(dirs[i].first);
		const double ph = mrpt::DEG2RAD(dirs[i].second);
		const mrpt::math::TPoint3D d(
			std::sin(th) * std::cos(ph), std::sin(th) * std::sin(ph), std::cos(th));
		expected.push_back(projectKB(d));
		const auto w = opticalToWorld(d);
		const auto pos = cam + w * 3.0;
		// The disk axis (local +Z) along the viewing ray:
		const double yaw = mrpt::RAD2DEG(std::atan2(w.y, w.x));
		const double pitch = mrpt::RAD2DEG(std::acos(std::clamp(w.z, -1.0, 1.0)));
		disks
			<< "<block name=\"disk" << i
			<< "\"><static>true</static><skip_elevation_adjust/><color>#ff0000</color>"
			   "<geometry type=\"cylinder\" radius=\"0.15\" length=\"0.001\" vertex_count=\"64\" />"
			   "<init_pose3d>"
			<< pos.x << " " << pos.y << " " << pos.z << " " << yaw << " " << pitch
			<< " 0</init_pose3d></block>\n";
	}

	const std::string world = tempPath("fisheye.world.xml");
	{
		std::ofstream f(world);
		f << R"(<mvsim_world version="1.0">
  <lights><light_ambient>1.0</light_ambient><enable_shadows>false</enable_shadows></lights>
  <element class="horizontal_plane"><x_min>-20</x_min><x_max>20</x_max><y_min>-20</y_min><y_max>20</y_max><z>0</z><color>#808080</color></element>
)" << disks.str()
		  << R"(  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>0 0 0</init_pose>
    <sensor class="lidar3d" name="lidar1"><pose_3d>0 0 0.75 0 0 0</pose_3d><vert_nrays>8</vert_nrays>
      <vert_fov_degrees>30</vert_fov_degrees><horz_nrays>360</horz_nrays><sensor_period>0.1</sensor_period></sensor>
    <sensor class="camera" name="cam1">
      <pose_3d>)"
		  << kCamX << R"( 0 1.2 -90 0 -90</pose_3d>
      <sensor_period>0.05</sensor_period>
      <ncols>640</ncols><nrows>480</nrows><cx>321.3</cx><cy>238.7</cy><fx>180</fx><fy>181</fy>
      <clip_min>0.05</clip_min><clip_max>200</clip_max>
      <distortion_model>kannala_brandt</distortion_model>
      <k1>0.02</k1><k2>-0.004</k2><k3>0.0005</k3><k4>-0.00005</k4>
      <image_circle_fov_deg>200</image_circle_fov_deg>
      <image_noise_std>2.0</image_noise_std>
    </sensor>
  </vehicle>
</mvsim_world>
)";
	}
	const std::string traj = writeTrajectory(0.0);
	const std::string out = tempPath("fisheye.rawlog");
	EXPECT_TRUE(runDatasetGen(world, traj, out, "--duration 0.1 --seed 3") == 0);

	mrpt::img::CImage::setImagesPathBase(imagesDirOf(out));
	double maxErr = 0;
	int n = 0;
	int nFound = 0;
	for (const auto& o : loadObservations(out))
	{
		auto im = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o);
		if (!im)
		{
			continue;
		}
		im->load();
		n++;
		for (const auto& p : expected)
		{
			const auto blob = redBlobNear(im->image, p, 30);
			if (!blob)
			{
				continue;
			}
			nFound++;
			maxErr = std::max(maxErr, std::hypot(blob->x - p.x, blob->y - p.y));
		}
		// Outside the image circle (100 deg: 325 px from the center), black
		// (also with pixel noise):
		const uint8_t* top = im->image.ptrLine<uint8_t>(0);
		const uint8_t* bottom = im->image.ptrLine<uint8_t>(479);
		EXPECT_TRUE(top[0] == 0 && top[3 * 639] == 0 && bottom[0] == 0 && bottom[3 * 639] == 0);
		// ...and the floor inside it (60 deg below the optical axis):
		const uint8_t* floorRow = im->image.ptrLine<uint8_t>(431);
		EXPECT_TRUE(floorRow[3 * 321] > 30);
	}
	EXPECT_TRUE(n == 3);
	EXPECT_TRUE(nFound == 3 * static_cast<int>(expected.size()));
	EXPECT_LT(maxErr, 0.5);
	std::cout << "Fisheye landmark error: " << maxErr << " px (" << nFound
			  << " landmarks, up to 97 deg off-axis)\n";

	const auto gt =
		mrpt::containers::yaml::FromFile(mrpt::system::fileNameChangeExtension(out, "gt.yaml"));
	const auto& in = gt["sensors"]["cam1"]["intrinsics"];
	EXPECT_TRUE(in["distortion"]["model"].as<std::string>() == "kannala_brandt");
	EXPECT_NEAR(in["distortion"]["coeffs"](3).as<double>(), -0.00005, 1e-15);
	EXPECT_NEAR(in["image_circle_fov_deg"].as<double>(), 200.0, 1e-12);

	// The world with more camera tags:
	const auto worldWith = [&world](const std::string& name, const std::string& tags)
	{
		const std::string path = tempPath(name);
		std::ifstream fin(world);
		std::stringstream ss;
		ss << fin.rdbuf();
		std::string xml = ss.str();
		xml.insert(xml.find("<image_circle_fov_deg>"), tags);
		std::ofstream fout(path);
		fout << xml;
		return path;
	};

	// No rolling shutter with this lens model:
	const std::string worldRs = worldWith(
		"fisheye_rs.world.xml", "<rolling_shutter_line_time>1e-5</rolling_shutter_line_time>");
	const std::string outRs = tempPath("fisheye_rs.rawlog");
	EXPECT_TRUE(runDatasetGen(worldRs, traj, outRs, "--duration 0.1 --seed 3") != 0);

	// Gray images: black beyond the image circle (also with pixel noise),
	// not inside it.
	const std::string worldGray =
		worldWith("fisheye_gray.world.xml", "<grayscale>true</grayscale>");
	const std::string outGray = tempPath("fisheye_gray.rawlog");
	EXPECT_TRUE(runDatasetGen(worldGray, traj, outGray, "--duration 0.1 --seed 3") == 0);
	mrpt::img::CImage::setImagesPathBase(imagesDirOf(outGray));
	// Radius of the image circle (100 deg off-axis), in normalized coordinates:
	const double thMax = mrpt::DEG2RAD(100.0);
	const double thMax2 = thMax * thMax;
	const double circle =
		thMax * (1 + thMax2 * (k[0] + thMax2 * (k[1] + thMax2 * (k[2] + thMax2 * k[3]))));
	int nGray = 0;
	size_t outsideLit = 0;
	size_t outside = 0;
	double insideSum = 0;
	size_t inside = 0;
	for (const auto& o : loadObservations(outGray))
	{
		auto im = std::dynamic_pointer_cast<mrpt::obs::CObservationImage>(o);
		if (!im)
		{
			continue;
		}
		im->load();
		EXPECT_TRUE(im->image.channels() == 1);
		if (im->image.channels() != 1)
		{
			continue;
		}
		nGray++;
		for (int v = 0; v < 480; v++)
		{
			const uint8_t* row = im->image.ptrLine<uint8_t>(v);
			for (int u = 0; u < 640; u++)
			{
				const double rd = std::hypot((u - cx) / fx, (v - cy) / fy);
				if (rd > 1.002 * circle)
				{
					outside++;
					outsideLit += row[u] != 0 ? 1 : 0;
				}
				else if (rd < 0.998 * circle)
				{
					insideSum += row[u];
					inside++;
				}
			}
		}
	}
	EXPECT_TRUE(nGray == 3);
	EXPECT_GT(outside, 10000U);
	EXPECT_TRUE(outsideLit == 0);
	EXPECT_GT(insideSum / std::max<size_t>(inside, 1), 30.0);
	std::cout << "Gray fisheye: " << outsideLit << " of " << outside
			  << " pixels beyond the image circle not black, mean level inside "
			  << insideSum / std::max<size_t>(inside, 1) << "\n";

	// Without noise (--noise-scale 0 keeps the image formation), gray levels
	// are the luminance of RGB images also formed on the CPU (forced by a
	// vignetting too small to change them): both resampled in linear light.
	const std::string worldCpu =
		worldWith("fisheye_cpu.world.xml", "<vignetting_v1>1e-12</vignetting_v1>");
	const std::string outCpu = tempPath("fisheye_cpu.rawlog");
	const std::string outGrayIdeal = tempPath("fisheye_gray_ideal.rawlog");
	const std::string idealArgs = "--duration 0.1 --seed 3 --noise-scale 0";
	EXPECT_TRUE(runDatasetGen(worldCpu, traj, outCpu, idealArgs) == 0);
	EXPECT_TRUE(runDatasetGen(worldGray, traj, outGrayIdeal, idealArgs) == 0);
	checkLuma(lumaError(loadImages(outCpu), loadImages(outGrayIdeal), 0.0), false, "fisheye");

	removeOutputs(out);
	removeOutputs(outRs);
	removeOutputs(outGray);
	removeOutputs(outCpu);
	removeOutputs(outGrayIdeal);
	std::remove(world.c_str());
	std::remove(worldRs.c_str());
	std::remove(worldGray.c_str());
	std::remove(worldCpu.c_str());
	std::remove(traj.c_str());
}

void test_determinism()
{
	// The same seed gives the same images, with depth and pixel noise:
	const std::string rgbNoise = "<rgb_image_noise_std>3</rgb_image_noise_std>";
	const std::string world =
		writeWorld("", "<depth_noise_sigma>0.003</depth_noise_sigma>" + rgbNoise);
	const std::string traj = writeTrajectory();
	const std::string outA = tempPath("detA.rawlog");
	const std::string outB = tempPath("detB.rawlog");
	EXPECT_TRUE(runDatasetGen(world, traj, outA, "--duration 0.3 --seed 5") == 0);
	EXPECT_TRUE(runDatasetGen(world, traj, outB, "--duration 0.3 --seed 5") == 0);

	const auto load = [](const std::string& out)
	{
		mrpt::img::CImage::setImagesPathBase(imagesDirOf(out));
		std::vector<mrpt::obs::CObservation3DRangeScan::Ptr> frames;
		for (const auto& o : loadObservations(out))
		{
			if (auto d = std::dynamic_pointer_cast<mrpt::obs::CObservation3DRangeScan>(o); d)
			{
				d->load();
				frames.push_back(d);
			}
		}
		return frames;
	};
	const auto a = load(outA);
	const auto b = load(outB);
	EXPECT_TRUE(a.size() == 4 && a.size() == b.size());
	bool same = a.size() == b.size();
	bool noisy = false;
	for (size_t i = 0; same && i < a.size(); i++)
	{
		same = a[i]->rangeImage == b[i]->rangeImage;
		const auto& ia = a[i]->intensityImage;
		const auto& ib = b[i]->intensityImage;
		const size_t rowBytes = ia.getWidth() * ia.channels();
		for (int r = 0; same && r < static_cast<int>(ia.getHeight()); r++)
		{
			same = std::equal(
				ia.ptrLine<uint8_t>(r), ia.ptrLine<uint8_t>(r) + rowBytes, ib.ptrLine<uint8_t>(r));
		}
		// The wall (fronto-parallel) has noisy depths:
		noisy = noisy || a[i]->rangeImage(40, 100) != a[i]->rangeImage(40, 101);
	}
	EXPECT_TRUE(same);
	EXPECT_TRUE(noisy);

	removeOutputs(outA);
	removeOutputs(outB);
	std::remove(world.c_str());
	std::remove(traj.c_str());
}

/** Mass, mean and variance of the column of the linear "redness" (R - G of
 * the decoded sRGB intensities, minus its mean on the window border, so that
 * it is linear in the landmark coverage of each pixel) within `half` pixels
 * of (u0, v0). */
struct RedStats
{
	double mass = 0;
	double mean = 0;
	double var = 0;
};

RedStats redStats(const mrpt::img::CImage& img, double u0, double v0, int half)
{
	const size_t nCh = img.channels();
	const int uc = static_cast<int>(u0);
	const int vc = static_cast<int>(v0);
	const auto redness = [&](int u, int v)
	{
		const uint8_t* px = img.ptrLine<uint8_t>(v) + u * nCh;
		return srgbDecode(px[0]) - srgbDecode(px[1]);
	};
	double border = 0;
	int nBorder = 0;
	for (int k = -half; k <= half; k++)
	{
		border += redness(uc + k, vc - half) + redness(uc + k, vc + half) +
				  redness(uc - half, vc + k) + redness(uc + half, vc + k);
		nBorder += 4;
	}
	border /= nBorder;

	double sw = 0;
	double su = 0;
	double suu = 0;
	for (int v = vc - half; v <= vc + half; v++)
	{
		for (int u = uc - half; u <= uc + half; u++)
		{
			const double w = redness(u, v) - border;
			sw += w;
			su += w * u;
			suu += w * u * u;
		}
	}
	RedStats st;
	st.mass = sw;
	if (sw > 0)
	{
		st.mean = su / sw;
		st.var = suu / sw - st.mean * st.mean;
	}
	return st;
}

/** The landmark statistics over all frames of a camera run: the largest
 * error of its column mean against `expectedU(t)`, the mean variance and
 * the mean redness mass. */
struct BlurStats
{
	int frames = 0;
	double maxCenterError = 0;
	double meanVar = 0;
	double meanMass = 0;
};

BlurStats blurStats(
	const std::string& out, const std::function<mrpt::math::TPoint2D(double)>& expected)
{
	BlurStats bs;
	for (const auto& im : loadImages(out))
	{
		const auto p = expected(mrpt::Clock::toDouble(im->timestamp));
		const auto st = redStats(im->image, p.x, p.y, 40);
		bs.maxCenterError = std::max(bs.maxCenterError, std::abs(st.mean - p.x));
		bs.meanVar += st.var;
		bs.meanMass += st.mass;
		bs.frames++;
	}
	if (bs.frames > 0)
	{
		bs.meanVar /= bs.frames;
		bs.meanMass /= bs.frames;
	}
	return bs;
}

/** Lateral motion: the landmark moves L = f v T / depth pixels during the
 * exposure. Its blurred image is the mean of n copies spread over L, which
 * adds L^2/12 (1 - 1/n^2) to the variance of its columns and leaves its
 * center (at the frame time, mid exposure) and total irradiance unchanged.
 * `movingBlock`: the landmark moves instead of the camera. */
void checkMotionBlur(bool movingBlock)
{
	constexpr double speed = 3.0;
	constexpr double exposure = 0.04;
	constexpr int n = 4;
	const std::string traj = writeTrajectory(movingBlock ? 0.0 : speed);
	std::string extraArgs = "--duration 0.5 --seed 3";
	std::string blockTraj;
	if (movingBlock)
	{
		// The landmark (pitched 90 deg) moves along +Y at `speed`:
		blockTraj = tempPath("landmark.tum");
		std::ofstream f(blockTraj);
		f << std::fixed;
		for (int i = 0; i <= 40; i++)
		{
			const double t = 0.1 * i;
			f << kT0 + t << " " << kLandmark.x << " " << kLandmark.y + speed * t << " "
			  << kLandmark.z << " 0 0.7071067811865476 0 0.7071067811865476\n";
		}
		extraArgs += " --moving-block \"landmark=" + blockTraj + "\"";
	}
	// The camera moves at +speed, or the landmark (projected as the camera
	// moving at -speed):
	const double relSpeed = movingBlock ? -speed : speed;
	const auto expected = [&](double t)
	{ return project(t, kLandmark.z, 500, 320, 240, relSpeed); };

	const std::string outSharp = tempPath("sharp.rawlog");
	const std::string outBlur = tempPath("blur.rawlog");
	std::string world = writeWorld("", "");
	EXPECT_TRUE(runDatasetGen(world, traj, outSharp, extraArgs) == 0);
	world = writeWorld(
		"<exposure_time>" + std::to_string(exposure) + "</exposure_time><exposure_max_samples>" +
			std::to_string(n) + "</exposure_max_samples>",
		"");
	EXPECT_TRUE(runDatasetGen(world, traj, outBlur, extraArgs) == 0);

	const auto sharp = blurStats(outSharp, expected);
	const auto blur = blurStats(outBlur, expected);
	EXPECT_GT(sharp.frames, 5);
	EXPECT_GT(blur.frames, 5);
	const double L = 500 * speed * exposure / (kLandmark.x - kCamX);
	const double ratio = (blur.meanVar - sharp.meanVar) / (L * L / 12 * (1 - 1.0 / (n * n)));
	const double massChange = std::abs(blur.meanMass / sharp.meanMass - 1);
	EXPECT_GT(ratio, 0.85);
	EXPECT_LT(ratio, 1.15);
	EXPECT_LT(blur.maxCenterError, 0.15);
	EXPECT_LT(massChange, 0.05);
	std::cout << "Motion blur of " << L << " px (" << (movingBlock ? "moving block" : "camera")
			  << "): added variance " << ratio << " of the expected, center error "
			  << blur.maxCenterError << " px (sharp: " << sharp.maxCenterError
			  << "), irradiance change " << massChange << "\n";

	removeOutputs(outSharp);
	removeOutputs(outBlur);
	std::remove(world.c_str());
	std::remove(traj.c_str());
	if (!blockTraj.empty())
	{
		std::remove(blockTraj.c_str());
	}
}

void test_motion_blur()
{
	checkMotionBlur(false);
	checkMotionBlur(true);
}

void test_vignetting_and_response()
{
	// Without noise, each pixel is 255 (gain E)^(1 / gamma), with E the
	// irradiance of the plain (sRGB) image:
	constexpr double v1 = -0.3;
	constexpr double v2 = 0.05;
	constexpr double gamma = 1.8;
	const std::string traj = writeTrajectory();
	const std::string outPlain = tempPath("plain.rawlog");
	const std::string outPhoto = tempPath("photo.rawlog");
	std::string world = writeWorld("", "");
	EXPECT_TRUE(runDatasetGen(world, traj, outPlain, "--duration 0.2 --seed 3") == 0);
	world = writeWorld(
		"<vignetting_v1>" + std::to_string(v1) + "</vignetting_v1><vignetting_v2>" +
			std::to_string(v2) + "</vignetting_v2><response_gamma>" + std::to_string(gamma) +
			"</response_gamma>",
		"");
	EXPECT_TRUE(runDatasetGen(world, traj, outPhoto, "--duration 0.2 --seed 3") == 0);

	const auto plain = loadImages(outPlain);
	const auto photo = loadImages(outPhoto);
	EXPECT_TRUE(!plain.empty() && plain.size() == photo.size());
	int maxErr = 0;
	for (size_t i = 0; i < std::min(plain.size(), photo.size()); i++)
	{
		const auto& a = plain[i]->image;
		const auto& b = photo[i]->image;
		for (int v = 0; v < static_cast<int>(a.getHeight()); v++)
		{
			const uint8_t* ra = a.ptrLine<uint8_t>(v);
			const uint8_t* rb = b.ptrLine<uint8_t>(v);
			for (int u = 0; u < static_cast<int>(a.getWidth()); u++)
			{
				const double r2 = ((u - 320.0) * (u - 320.0) + (v - 240.0) * (v - 240.0)) /
								  (0.25 * (640.0 * 640.0 + 480.0 * 480.0));
				const double gain = 1 + r2 * (v1 + r2 * v2);
				for (int c = 0; c < 3; c++)
				{
					const double e = std::clamp(gain * srgbDecode(ra[3 * u + c]), 0.0, 1.0);
					const int expected = static_cast<int>(std::round(255 * std::pow(e, 1 / gamma)));
					maxErr = std::max(maxErr, std::abs(expected - rb[3 * u + c]));
				}
			}
		}
	}
	EXPECT_TRUE(maxErr <= 1);
	std::cout << "Vignetting and response: max error " << maxErr << " levels\n";

	removeOutputs(outPlain);
	removeOutputs(outPhoto);
	std::remove(world.c_str());
	std::remove(traj.c_str());
}

void test_cpu_image_formation()
{
	// A still camera with an exposure gives the image of an instantaneous one
	// (the sRGB response undoes the decoding exactly); its pixel noise has the
	// given std and depends only on the seed.
	const std::string traj = writeTrajectory(0.0);
	const std::string outPlain = tempPath("still_plain.rawlog");
	const std::string outExposed = tempPath("still_exposed.rawlog");
	const std::string outNoisyA = tempPath("still_noisyA.rawlog");
	const std::string outNoisyB = tempPath("still_noisyB.rawlog");
	const std::string args = "--duration 0.2 --seed 3";
	std::string world = writeWorld("", "");
	EXPECT_TRUE(runDatasetGen(world, traj, outPlain, args) == 0);
	world = writeWorld("<exposure_time>0.01</exposure_time>", "");
	EXPECT_TRUE(runDatasetGen(world, traj, outExposed, args) == 0);
	world =
		writeWorld("<exposure_time>0.01</exposure_time><image_noise_std>3</image_noise_std>", "");
	EXPECT_TRUE(runDatasetGen(world, traj, outNoisyA, args) == 0);
	EXPECT_TRUE(runDatasetGen(world, traj, outNoisyB, args) == 0);
	// --noiseless turns the exposure off but keeps the frame times:
	const std::string outIdeal = tempPath("still_ideal.rawlog");
	EXPECT_TRUE(runDatasetGen(world, traj, outIdeal, args + " --noiseless") == 0);

	const auto plain = loadImages(outPlain);
	const auto exposed = loadImages(outExposed);
	const auto noisyA = loadImages(outNoisyA);
	const auto noisyB = loadImages(outNoisyB);
	const auto ideal = loadImages(outIdeal);
	bool sameTimes = ideal.size() == noisyA.size();
	for (size_t i = 0; sameTimes && i < ideal.size(); i++)
	{
		sameTimes = ideal[i]->timestamp == noisyA[i]->timestamp;
	}
	EXPECT_TRUE(sameTimes);
	// Frames keep their times; with an exposure the first and last ones
	// (exposed before the start and after the end of the interval) are not
	// generated. The camera does not move, so frames are compared in order.
	EXPECT_GT(plain.size(), 3U);
	EXPECT_TRUE(exposed.size() + 2 == plain.size());
	EXPECT_TRUE(noisyA.size() == exposed.size() && noisyA.size() == noisyB.size());
	EXPECT_TRUE(
		!exposed.empty() && plain.size() > 1 && exposed[0]->timestamp == plain[1]->timestamp);
	// The noise changes from frame to frame:
	const auto sameImage = [](const mrpt::img::CImage& a, const mrpt::img::CImage& b)
	{
		const size_t rowBytes = a.getWidth() * a.channels();
		for (int r = 0; r < static_cast<int>(a.getHeight()); r++)
		{
			if (!std::equal(
					a.ptrLine<uint8_t>(r), a.ptrLine<uint8_t>(r) + rowBytes, b.ptrLine<uint8_t>(r)))
			{
				return false;
			}
		}
		return true;
	};
	EXPECT_TRUE(noisyA.size() > 1 && !sameImage(noisyA[0]->image, noisyA[1]->image));
	bool same = true;
	bool repeatable = true;
	double sum2 = 0;
	size_t n = 0;
	for (size_t i = 0;
		 i < std::min({plain.size() - 1, exposed.size(), noisyA.size(), noisyB.size()}); i++)
	{
		const auto& p = plain[i + 1]->image;
		const auto& e = exposed[i]->image;
		const auto& a = noisyA[i]->image;
		const auto& b = noisyB[i]->image;
		const size_t rowBytes = p.getWidth() * p.channels();
		for (int r = 0; r < static_cast<int>(p.getHeight()); r++)
		{
			const uint8_t* rp = p.ptrLine<uint8_t>(r);
			const uint8_t* re = e.ptrLine<uint8_t>(r);
			const uint8_t* ra = a.ptrLine<uint8_t>(r);
			const uint8_t* rb = b.ptrLine<uint8_t>(r);
			same = same && std::equal(rp, rp + rowBytes, re);
			repeatable = repeatable && std::equal(ra, ra + rowBytes, rb);
			for (size_t j = 0; j < rowBytes; j++)
			{
				// Away from saturation, the noise is not clipped:
				if (re[j] > 20 && re[j] < 235)
				{
					const double d = static_cast<double>(ra[j]) - re[j];
					sum2 += d * d;
					n++;
				}
			}
		}
	}
	const double noiseStd = n > 0 ? std::sqrt(sum2 / static_cast<double>(n)) : 0.0;
	EXPECT_TRUE(same);
	EXPECT_TRUE(repeatable);
	// Rounding adds 1/12 to the variance:
	EXPECT_NEAR(noiseStd, std::sqrt(9.0 + 1.0 / 12), 0.1);
	std::cout << "CPU image formation: still camera identical " << same << ", noise std "
			  << noiseStd << ", repeatable " << repeatable << "\n";

	for (const auto& out : {outPlain, outExposed, outNoisyA, outNoisyB, outIdeal})
	{
		removeOutputs(out);
	}
	std::remove(world.c_str());
	std::remove(traj.c_str());
}

/** The color type (0: gray, 2: RGB) and bit depth of a PNG file, or -1. */
std::pair<int, int> pngFormat(const std::string& path)
{
	std::ifstream f(path, std::ios::binary);
	std::array<char, 26> header{};
	if (!f.read(header.data(), header.size()) || std::string(header.data() + 1, 3) != "PNG")
	{
		return {-1, -1};
	}
	return {static_cast<uint8_t>(header[25]), static_cast<uint8_t>(header[24])};
}

/** Runs mvsim-dataset-gen on the world of writeWorld() with these tags.
 * Returns whether it succeeded. */
bool runWithTags(
	const std::string& cameraTags, const std::string& rgbdTags, const std::string& traj,
	const std::string& out, const std::string& args, const std::string& lights = "")
{
	const std::string world = writeWorld(cameraTags, rgbdTags, kLandmark.z, lights);
	const bool ok = runDatasetGen(world, traj, out, args) == 0;
	std::remove(world.c_str());
	return ok;
}

/** The number of pixels that differ between two images (all of them if
 * their sizes differ). */
size_t differingPixels(const mrpt::img::CImage& a, const mrpt::img::CImage& b)
{
	const size_t W = a.getWidth();
	const size_t H = a.getHeight();
	const size_t nCh = a.channels();
	if (b.getWidth() != W || b.getHeight() != H || b.channels() != nCh)
	{
		return std::max(W * H, static_cast<size_t>(b.getWidth()) * b.getHeight());
	}
	size_t n = 0;
	for (size_t r = 0; r < H; r++)
	{
		const uint8_t* ra = a.ptrLine<uint8_t>(static_cast<int>(r));
		const uint8_t* rb = b.ptrLine<uint8_t>(static_cast<int>(r));
		for (size_t u = 0; u < W; u++)
		{
			n += std::equal(ra + nCh * u, ra + nCh * (u + 1), rb + nCh * u) ? 0 : 1;
		}
	}
	return n;
}

/** Whether two runs gave the same images, frame by frame. Reports the first
 * frame that differs. */
bool sameImages(
	const std::vector<mrpt::obs::CObservationImage::Ptr>& a,
	const std::vector<mrpt::obs::CObservationImage::Ptr>& b, const std::string& what)
{
	if (a.size() != b.size())
	{
		std::cerr << what << ": " << a.size() << " vs " << b.size() << " frames\n";
		return false;
	}
	for (size_t i = 0; i < a.size(); i++)
	{
		if (const size_t n = differingPixels(a[i]->image, b[i]->image); n > 0)
		{
			std::cerr << what << ": frame " << i << " differs in " << n << " pixels\n";
			return false;
		}
	}
	return true;
}

void test_grayscale()
{
	// A still monochrome camera: 8-bit gray PNG files, loaded back with one
	// channel; each level is the luminance of the irradiance through the
	// response, and the noise is one draw per pixel, with the given std.
	const std::string traj = writeTrajectory(0.0);
	const std::string args = "--duration 0.2 --seed 3";
	const std::string gray = "<grayscale>true</grayscale>";
	const std::string outRgb = tempPath("mono_rgb.rawlog");
	const std::string outGray = tempPath("mono_gray.rawlog");
	const std::string outNoisyA = tempPath("mono_noisyA.rawlog");
	const std::string outNoisyB = tempPath("mono_noisyB.rawlog");
	const std::string outIdeal = tempPath("mono_ideal.rawlog");
	const std::string noisy = gray + "<image_noise_std>3</image_noise_std>";
	EXPECT_TRUE(runWithTags("", "", traj, outRgb, args));
	EXPECT_TRUE(runWithTags(gray, "", traj, outGray, args));
	EXPECT_TRUE(runWithTags(noisy, "", traj, outNoisyA, args));
	EXPECT_TRUE(runWithTags(noisy, "", traj, outNoisyB, args));
	// --noiseless removes the noise, but images stay gray:
	EXPECT_TRUE(runWithTags(noisy, "", traj, outIdeal, args + " --noiseless"));

	const auto [colorType, bitDepth] = pngFormat(imagesDirOf(outGray) + "/cam1_000000.png");
	EXPECT_TRUE(colorType == 0 && bitDepth == 8);
	const auto rgb = loadImages(outRgb);
	const auto g = loadImages(outGray);
	EXPECT_GT(g.size(), 3U);
	bool oneChannel = true;
	for (const auto& im : g)
	{
		oneChannel = oneChannel && im->image.channels() == 1 && !im->image.isColor();
	}
	EXPECT_TRUE(oneChannel);

	// Every pixel: the floor, the wall and the landmark (flat surfaces of
	// three colors):
	checkLuma(lumaError(rgb, g, 0.0), true, "still camera");

	// Image noise (older MRPT versions reject it):
	const auto noisyA = loadImages(outNoisyA);
	const auto noisyB = loadImages(outNoisyB);
	const auto ideal = loadImages(outIdeal);
	EXPECT_TRUE(sameImages(ideal, g, "Gray images with --noiseless"));
	EXPECT_TRUE(sameImages(noisyA, noisyB, "Gray images with the same seed"));
	EXPECT_TRUE(noisyA.size() > 1 && differingPixels(noisyA[0]->image, noisyA[1]->image) > 0);

	// A flat region of the wall (one level without noise): the noise std is
	// the configured one, plus the rounding (1/12 of variance). Noise drawn
	// per RGB channel and then mixed would give 0.75 of it.
	double sum = 0;
	double sum2 = 0;
	size_t n = 0;
	int flatMin = 255;
	int flatMax = 0;
	for (size_t i = 0; i < std::min(g.size(), noisyA.size()); i++)
	{
		for (int v = 80; v < 140; v++)
		{
			const uint8_t* rowIdeal = g[i]->image.ptrLine<uint8_t>(v);
			const uint8_t* rowNoisy = noisyA[i]->image.ptrLine<uint8_t>(v);
			for (int u = 420; u < 620; u++)
			{
				flatMin = std::min<int>(flatMin, rowIdeal[u]);
				flatMax = std::max<int>(flatMax, rowIdeal[u]);
				sum += rowNoisy[u];
				sum2 += static_cast<double>(rowNoisy[u]) * rowNoisy[u];
				n++;
			}
		}
	}
	const double mean = n > 0 ? sum / static_cast<double>(n) : 0.0;
	const double noiseStd = n > 0 ? std::sqrt(sum2 / static_cast<double>(n) - mean * mean) : 0.0;
	EXPECT_TRUE(flatMin == flatMax);
	EXPECT_GT(flatMin, 20);
	EXPECT_LT(flatMax, 235);
	EXPECT_NEAR(noiseStd, std::sqrt(9.0 + 1.0 / 12), 0.1);
	std::cout << "Gray images: flat wall at level " << flatMin << " with noise std " << noiseStd
			  << " (" << n << " pixels)\n";

	const auto gt =
		mrpt::containers::yaml::FromFile(mrpt::system::fileNameChangeExtension(outGray, "gt.yaml"));
	EXPECT_TRUE(gt["sensors"]["cam1"]["intrinsics"]["encoding"].as<std::string>() == "mono8");
	const auto gtRgb =
		mrpt::containers::yaml::FromFile(mrpt::system::fileNameChangeExtension(outRgb, "gt.yaml"));
	EXPECT_TRUE(!gtRgb["sensors"]["cam1"]["intrinsics"].has("encoding"));

	// Lens distortion (applied by the renderer, also for gray images):
	const std::string dist =
		"<distortion_model>plumb_bob</distortion_model><k1>-0.2</k1><k2>0.05</k2>"
		"<p1>0.001</p1><p2>-0.001</p2>";
	const std::string outRgbDist = tempPath("mono_rgb_dist.rawlog");
	const std::string outGrayDist = tempPath("mono_gray_dist.rawlog");
	EXPECT_TRUE(runWithTags(dist, "", traj, outRgbDist, args));
	EXPECT_TRUE(runWithTags(dist + gray, "", traj, outGrayDist, args));
	checkLuma(lumaError(loadImages(outRgbDist), loadImages(outGrayDist), 0.0), true, "plumb_bob");
	removeOutputs(outRgbDist);
	removeOutputs(outGrayDist);

	// Only simulated for camera sensors:
	const std::string outRgbd = tempPath("mono_rgbd.rawlog");
	const std::string log = tempPath("mono_rgbd.log");
	{
		const std::string world = writeWorld("", "<rgb_grayscale>true</rgb_grayscale>");
		EXPECT_TRUE(runDatasetGen(world, traj, outRgbd, args, log) != 0);
		std::remove(world.c_str());
	}
	std::ifstream logFile(log);
	std::stringstream logText;
	logText << logFile.rdbuf();
	EXPECT_TRUE(
		logText.str().find("'rgbd1': exposure, vignetting, camera response and gray images are "
						   "only simulated for camera sensors") != std::string::npos);
	std::remove(log.c_str());

	for (const auto& out : {outRgb, outGray, outNoisyA, outNoisyB, outIdeal, outRgbd})
	{
		removeOutputs(out);
	}
	std::remove(traj.c_str());
}

void test_grayscale_motion()
{
	// A moving camera with a rolling shutter, without and with an exposure
	// (and vignetting, and a gamma response): gray images are the luminance
	// of the RGB ones, so their bands and exposures are rendered at the same
	// times.
	const std::string traj = writeTrajectory();
	const std::string args = "--duration 0.5 --seed 3";
	const std::string rollingShutter =
		"<rolling_shutter_line_time>1e-4</rolling_shutter_line_time>"
		"<rolling_shutter_bands>48</rolling_shutter_bands>";
	for (const bool exposure : {false, true})
	{
		const double gamma = exposure ? 1.8 : 0.0;
		const std::string tags = rollingShutter + (exposure ? "<exposure_time>0.02</exposure_time>"
															  "<vignetting_v1>-0.3</vignetting_v1>"
															  "<vignetting_v2>0.05</vignetting_v2>"
															  "<response_gamma>1.8</response_gamma>"
															: "");
		const std::string outRgb = tempPath("mono_motion_rgb.rawlog");
		const std::string outGray = tempPath("mono_motion_gray.rawlog");
		EXPECT_TRUE(runWithTags(tags, "", traj, outRgb, args));
		EXPECT_TRUE(runWithTags(tags + "<grayscale>true</grayscale>", "", traj, outGray, args));

		const auto rgb = loadImages(outRgb);
		const auto gray = loadImages(outGray);
		EXPECT_GT(rgb.size(), 5U);
		// With an exposure, RGB images are formed on the CPU too: their levels
		// are rounded from the irradiance.
		checkLuma(
			lumaError(rgb, gray, gamma), !exposure,
			exposure ? "rolling shutter, exposure, vignetting and gamma" : "rolling shutter");
		removeOutputs(outRgb);
		removeOutputs(outGray);
	}
	std::remove(traj.c_str());
}

void test_depth_error_model()
{
	// Depths beyond the range stay out of it, those that become non-positive
	// are no return, and r is measured from the pixel centers (u, v):
	mvsim::DepthErrorModel e;
	e.scale = 0.8;
	e.offset = -0.5;
	e.radialK1 = 0.1;
	mrpt::img::TCamera cam;
	cam.ncols = 4;
	cam.nrows = 1;
	cam.fx(2.0);
	cam.fy(2.0);
	cam.cx(1.0);
	cam.cy(0.0);
	mrpt::math::CMatrixFloat d(1, 4);
	d(0, 0) = 0.5f;	 // 0.5 (0.8 + 0.1 * 0.25) - 0.5 < 0
	d(0, 1) = 4.0f;	 // At the principal point
	d(0, 2) = 6.0f;	 // Beyond 5 m, although it would become 4.45 m
	d(0, 3) = 3.0f;	 // r = 1
	e.apply(d, cam, 5.0);
	EXPECT_NEAR(d(0, 0), 0.0, 1e-9);
	EXPECT_NEAR(d(0, 1), 4.0 * 0.8 - 0.5, 1e-6);
	EXPECT_NEAR(d(0, 2), 0.0, 1e-9);
	EXPECT_NEAR(d(0, 3), 3.0 * 0.9 - 0.5, 1e-6);
}

void test_depth_errors()
{
	// A depth-only camera (rendered on its own), d -> d (1.02 + 0.01 r^2) + 0.05:
	const std::string world = writeWorld(
		"",
		"<sense_rgb>false</sense_rgb>"
		"<depth_error_scale>1.02</depth_error_scale><depth_error_offset>0.05</depth_error_offset>"
		"<depth_error_radial_k1>0.01</depth_error_radial_k1>");
	const std::string traj = writeTrajectory();
	const std::string out = tempPath("deptherr.rawlog");
	EXPECT_TRUE(runDatasetGen(world, traj, out, "--duration 0.5 --seed 3") == 0);

	mrpt::img::CImage::setImagesPathBase(imagesDirOf(out));
	double maxWallErr = 0;
	double maxFloorErr = 0;
	int n = 0;
	for (const auto& o : loadObservations(out))
	{
		auto d = std::dynamic_pointer_cast<mrpt::obs::CObservation3DRangeScan>(o);
		if (!d)
		{
			continue;
		}
		d->load();
		EXPECT_TRUE(d->hasRangeImage && !d->hasIntensityImage);
		n++;
		// The wall (rows 30-60), and the floor (rows 160-240, the camera is
		// 1 m above it): the depth of the floor changes 2 to 6 cm per row, so
		// it also checks the pixel centers of the depth image.
		for (int r = 30; r < 240; r++)
		{
			if (r >= 60 && r < 160)
			{
				continue;
			}
			const double y = (r - 120.0) / 250.0;
			const double z = r < 60 ? kWallX - kCamX : 1.0 / y;
			double& maxErr = r < 60 ? maxWallErr : maxFloorErr;
			for (int c = 0; c < 320; c += 7)
			{
				const double x = (c - 160.0) / 250.0;
				const double expected = z * (1.02 + 0.01 * (x * x + y * y)) + 0.05;
				maxErr = std::max(maxErr, std::abs(d->rangeImage(r, c) * d->rangeUnits - expected));
			}
		}
	}
	EXPECT_TRUE(n == 6);
	// Rounding to 1 mm units, and the depth buffer resolution on the floor:
	EXPECT_LT(maxWallErr, 0.0006);
	EXPECT_LT(maxFloorErr, 0.001);
	std::cout << "Depth error model max deviation: " << maxWallErr * 1e3 << " mm (wall), "
			  << maxFloorErr * 1e3 << " mm (floor)\n";

	const auto gt =
		mrpt::containers::yaml::FromFile(mrpt::system::fileNameChangeExtension(out, "gt.yaml"));
	const auto& cam = gt["sensors"]["rgbd1"];
	EXPECT_TRUE(cam["type"].as<std::string>() == "depth_camera");
	const auto& e = cam["intrinsics"]["depth_errors"];
	EXPECT_NEAR(e["scale"].as<double>(), 1.02, 1e-12);
	EXPECT_NEAR(e["offset_m"].as<double>(), 0.05, 1e-12);
	EXPECT_NEAR(e["radial"](0).as<double>(), 0.01, 1e-12);

	removeOutputs(out);
	std::remove(world.c_str());
	std::remove(traj.c_str());
}

/** The largest difference between the images of two datasets with the same
 * timestamp, in intensity levels. Only those at both ends may be missing in one
 * of them, since their exposure would be out of the dataset. */
int maxLevelDifference(const std::string& outA, const std::string& outB)
{
	const auto a = loadImages(outA);
	const auto b = loadImages(outB);
	int d = 0;
	size_t numPairs = 0;
	for (const auto& imageA : a)
	{
		const auto it = std::find_if(
			b.begin(), b.end(),
			[&](const auto& imageB) {
				return std::abs(mrpt::system::timeDifference(
						   imageA->timestamp, imageB->timestamp)) < 1e-6;
			});
		if (it == b.end())
		{
			continue;
		}
		numPairs++;
		const auto& ia = imageA->image;
		const auto& ib = (*it)->image;
		EXPECT_TRUE(ia.getWidth() == ib.getWidth() && ia.getHeight() == ib.getHeight());
		for (int v = 0; v < static_cast<int>(ia.getHeight()); v++)
		{
			const uint8_t* ra = ia.ptrLine<uint8_t>(v);
			const uint8_t* rb = ib.ptrLine<uint8_t>(v);
			for (size_t k = 0; k < ia.getWidth() * ia.channels(); k++)
			{
				d = std::max(d, std::abs(static_cast<int>(ra[k]) - rb[k]));
			}
		}
	}
	EXPECT_TRUE(numPairs > 0 && numPairs + 2 >= std::max(a.size(), b.size()));
	return numPairs > 0 ? d : 255;
}

/** The first image of the RGB-D camera of writeWorld() with these tags. */
mrpt::obs::CObservation3DRangeScan::Ptr rgbdFrame(
	const std::string& rgbdTags, const std::string& traj, const std::string& lights = "")
{
	const std::string out = tempPath("rgbd.rawlog");
	EXPECT_TRUE(runWithTags("", rgbdTags, traj, out, "--duration 0.2 --seed 3", lights));
	mrpt::img::CImage::setImagesPathBase(imagesDirOf(out));
	mrpt::obs::CObservation3DRangeScan::Ptr frame;
	for (const auto& o : loadObservations(out))
	{
		if (auto d = std::dynamic_pointer_cast<mrpt::obs::CObservation3DRangeScan>(o); d)
		{
			d->load();
			d->intensityImage.forceLoad();
			frame = d;
			break;
		}
	}
	removeOutputs(out);
	return frame;
}

void test_antialiasing()
{
	if (!mvsim::CameraDistortionOptions::antialiasingSupported())
	{
		std::cout << "[SKIPPED] Antialiasing needs a newer MRPT version\n";
		return;
	}
	const std::string traj = writeTrajectory(0.0);
	const std::string args = "--duration 0.2 --seed 3";
	const std::string none = "<antialiasing_samples>1</antialiasing_samples>";
	const std::string smooth = "<antialiasing_samples>4</antialiasing_samples>";
	const std::string exposure = "<exposure_time>0.01</exposure_time>";
	const std::string outA = tempPath("aa_a.rawlog");
	const std::string outB = tempPath("aa_b.rawlog");

	EXPECT_TRUE(runWithTags(none, "", traj, outA, args));
	EXPECT_TRUE(runWithTags(smooth, "", traj, outB, args));
	EXPECT_GT(maxLevelDifference(outA, outB), 20);	// at edges
	const auto gt =
		mrpt::containers::yaml::FromFile(mrpt::system::fileNameChangeExtension(outB, "gt.yaml"));
	EXPECT_TRUE(gt["sensors"]["cam1"]["intrinsics"]["antialiasing_samples"].as<int>() == 4);

	// The same images if formed on the CPU:
	EXPECT_TRUE(runWithTags(smooth + exposure, "", traj, outA, args));
	EXPECT_TRUE(maxLevelDifference(outA, outB) <= 1);

	// Fisheye images:
	const std::string fisheye = "<distortion_model>kannala_brandt</distortion_model>";
	EXPECT_TRUE(runWithTags(fisheye + none, "", traj, outA, args));
	EXPECT_TRUE(runWithTags(fisheye + smooth, "", traj, outB, args));
	EXPECT_GT(maxLevelDifference(outA, outB), 20);

	// RGB-D cameras: only the edges of the RGB image change.
	const auto rgbd = rgbdFrame("", traj);
	const auto smoothRgbd =
		rgbdFrame("<rgb_antialiasing_samples>4</rgb_antialiasing_samples>", traj);
	EXPECT_TRUE(rgbd && smoothRgbd);
	if (rgbd && smoothRgbd)
	{
		EXPECT_TRUE(rgbd->rangeImage == smoothRgbd->rangeImage);
		EXPECT_GT(differingPixels(rgbd->intensityImage, smoothRgbd->intensityImage), 0);
	}
	const auto autoRgbd = rgbdFrame("<rgb_antialiasing_samples>0</rgb_antialiasing_samples>", traj);
	EXPECT_TRUE(autoRgbd != nullptr);
	if (autoRgbd && smoothRgbd)
	{
		EXPECT_TRUE(differingPixels(autoRgbd->intensityImage, smoothRgbd->intensityImage) == 0);
	}

	removeOutputs(outA);
	removeOutputs(outB);
	std::remove(traj.c_str());
}

void test_hdr()
{
	if (!mvsim::CameraHDROptions::supported())
	{
		std::cout << "[SKIPPED] HDR images need a newer MRPT version\n";
		return;
	}
	const std::string traj = writeTrajectory(0.0);
	const std::string args = "--duration 0.2 --seed 3";
	const std::string sun = "<light_diffuse>5</light_diffuse>";
	const std::string hdr = "<hdr>true</hdr><hdr_white_balance>0.5</hdr_white_balance>";
	const std::string exposure = "<exposure_time>0.01</exposure_time>";
	const std::string outA = tempPath("hdr_a.rawlog");
	const std::string outB = tempPath("hdr_b.rawlog");

	// Images developed on the GPU and on the CPU look the same:
	EXPECT_TRUE(runWithTags(hdr, "", traj, outA, args, sun));
	EXPECT_TRUE(runWithTags(hdr + exposure, "", traj, outB, args, sun));
	const int gpuVsCpu = maxLevelDifference(outA, outB);
	EXPECT_TRUE(gpuVsCpu <= 2);

	// ...also if made of several renders:
	const std::string rolling =
		"<rolling_shutter_line_time>1e-5</rolling_shutter_line_time>"
		"<rolling_shutter_bands>4</rolling_shutter_bands>";
	EXPECT_TRUE(runWithTags(hdr + rolling, "", traj, outB, args, sun));
	const int bands = maxLevelDifference(outA, outB);
	EXPECT_TRUE(bands == 0);

	// A camera that turns, with a slow exposure, in a scene of high contrast
	// (the sun is behind the wall). The image size is not a multiple of the
	// blocks used to measure the exposure. Without antialiasing, which gives other
	// edges on the CPU next to very bright areas.
	const std::string turning = writeTrajectory(0.0, 0.0, 1.0);
	const std::string sunBehind =
		"<light_ambient>0.02</light_ambient><light_diffuse>8</light_diffuse>"
		"<light_azimuth_deg>0</light_azimuth_deg><light_elevation_deg>30</light_elevation_deg>";
	const std::string slow =
		"<hdr_auto_adaptation>0.3</hdr_auto_adaptation>"
		"<antialiasing_samples>1</antialiasing_samples>"
		"<ncols>1030</ncols><nrows>590</nrows><cx>515</cx><cy>295</cy>";
	const std::string onCpu = "<vignetting_v1>1e-12</vignetting_v1>";
	const std::string longer = "--duration 0.4 --seed 3";
	int turningDiff = 0;
	for (const char* glow : {"<hdr_glow>0</hdr_glow>", "<hdr_glow>0.2</hdr_glow>"})
	{
		EXPECT_TRUE(runWithTags(hdr + slow + glow, "", turning, outA, longer, sunBehind));
		EXPECT_TRUE(runWithTags(hdr + slow + glow + onCpu, "", turning, outB, longer, sunBehind));
		const int d = maxLevelDifference(outA, outB);
		std::cout << "HDR: turning camera, " << glow << ": " << d << " levels\n";
		turningDiff = std::max(turningDiff, d);
	}
	EXPECT_TRUE(turningDiff <= 3);
	std::remove(turning.c_str());

	// RGB-D cameras: only the RGB image changes.
	const auto rgbdDefault = rgbdFrame("", traj, sun);
	const auto rgbdHdr = rgbdFrame("<rgb_hdr>true</rgb_hdr>", traj, sun);
	EXPECT_TRUE(rgbdDefault && rgbdHdr);
	if (rgbdDefault && rgbdHdr)
	{
		EXPECT_TRUE(rgbdDefault->rangeImage == rgbdHdr->rangeImage);
		const auto& im = rgbdHdr->intensityImage;
		EXPECT_GT(
			differingPixels(rgbdDefault->intensityImage, im), im.getWidth() * im.getHeight() / 2);
	}

	// They are not the default images:
	EXPECT_TRUE(runWithTags(hdr, "", traj, outA, args, sun));
	EXPECT_TRUE(runWithTags("", "", traj, outB, args, sun));
	EXPECT_GT(maxLevelDifference(outA, outB), 20);

	// Fisheye images: without exposure, tone curve nor any light above 1, HDR
	// changes nothing.
	const std::string fisheye = "<distortion_model>kannala_brandt</distortion_model>" + exposure;
	const std::string neutral =
		"<hdr>true</hdr><hdr_auto_exposure>false</hdr_auto_exposure>"
		"<hdr_tone_curve>clip</hdr_tone_curve><hdr_glow>0</hdr_glow>";
	EXPECT_TRUE(runWithTags(fisheye, "", traj, outA, args));
	EXPECT_TRUE(runWithTags(fisheye + neutral, "", traj, outB, args));
	const int fisheyeDiff = maxLevelDifference(outA, outB);
	EXPECT_TRUE(fisheyeDiff <= 1);
	std::cout << "HDR: GPU vs CPU: " << gpuVsCpu << " levels, in bands: " << bands
			  << ", neutral fisheye: " << fisheyeDiff << "\n";

	// The exposure ignores the pixels out of the image circle. With a dark key,
	// no pixel saturates:
	const double key = 0.02;
	const std::string circle =
		fisheye +
		"<hdr>true</hdr><hdr_tone_curve>clip</hdr_tone_curve><hdr_glow>0</hdr_glow>"
		"<hdr_auto_key>0.02</hdr_auto_key><image_circle_fov_deg>50</image_circle_fov_deg>";
	EXPECT_TRUE(runWithTags(circle, "", traj, outA, args, sun));
	const auto images = loadImages(outA);
	EXPECT_TRUE(!images.empty());
	double sumLog = 0;
	size_t n = 0;
	int maxLevel = 0;
	int numNotBlack = 0;
	const double circleRadius = 500 * mrpt::DEG2RAD(25.0);	// [px]
	for (int v = 0; !images.empty() && v < 480; v++)
	{
		const uint8_t* row = images[0]->image.ptrLine<uint8_t>(v);
		for (int u = 0; u < 640; u++)
		{
			const double r = std::hypot(u - 320.0, v - 240.0);
			const uint8_t* px = row + 3 * u;
			if (r > circleRadius + 1)
			{
				numNotBlack += (px[0] != 0 || px[1] != 0 || px[2] != 0) ? 1 : 0;
			}
			else if (r < circleRadius - 1)
			{
				sumLog += std::log(
					0.2126 * srgbDecode(px[0]) + 0.7152 * srgbDecode(px[1]) +
					0.0722 * srgbDecode(px[2]));
				maxLevel = std::max<int>({maxLevel, px[0], px[1], px[2]});
				n++;
			}
		}
	}
	// The image would be much brighter if they counted. Not exact, since the
	// exposure is measured on the averages of blocks of pixels:
	const double average = std::exp(sumLog / static_cast<double>(n));
	std::cout << "HDR: average luminance in the image circle: " << average
			  << ", maximum level: " << maxLevel << "\n";
	EXPECT_LT(maxLevel, 255);
	EXPECT_TRUE(numNotBlack == 0);
	EXPECT_NEAR(average, key, 0.15 * key);

	removeOutputs(outA);
	removeOutputs(outB);
	std::remove(traj.c_str());
}
}  // namespace

int main()
{
	try
	{
		test_depth_error_model();

		// Skip the rest only if off-screen rendering is not available at all:
		try
		{
			mrpt::opengl::CFBORender probe(16, 16);
		}
		catch (const std::exception& e)
		{
			std::cout << "[SKIPPED] No OpenGL rendering available: " << e.what() << "\n";
			return g_failures == 0 ? 0 : 1;
		}

		test_frame_times_and_depth();
		test_rolling_shutter();
		test_lens_distortion();
		test_fisheye();
		test_determinism();
		test_depth_errors();
		test_motion_blur();
		test_vignetting_and_response();
		test_cpu_image_formation();
		test_grayscale();
		test_grayscale_motion();
		test_antialiasing();
		test_hdr();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		return 1;
	}

	if (g_failures == 0)
	{
		std::printf("All mvsim-dataset-gen camera tests passed.\n");
	}
	else
	{
		std::fprintf(stderr, "%d test(s) FAILED.\n", g_failures);
	}
	return g_failures == 0 ? 0 : 1;
}
