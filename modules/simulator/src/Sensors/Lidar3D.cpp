/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/core/lock_helper.h>
#include <mrpt/maps/CGenericPointsMap.h>
#include <mrpt/opengl/OpenGLDepth2LinearLUTs.h>
#include <mrpt/random.h>
#include <mrpt/version.h>
#include <mrpt/viz/stock_objects.h>
#include <mvsim/Sensors/CameraSensor.h>
#include <mvsim/Sensors/Lidar3D.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/OccupancyGridMap.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <initializer_list>
#include <type_traits>
#include <utility>

#include "xml_utils.h"

using namespace mvsim;
using namespace rapidxml;

// TODO(jlbc): Also store obs as CObservationRotatingScan??

namespace
{
// Point colors are sRGB (as in camera images), but the renderer takes vertex
// colors as linear and encodes them to sRGB (gamma correction): convert them
// back for display, so they look like the scene.
void linearizePointColors(const mrpt::maps::CPointsMap& pts, mrpt::viz::CPointCloudColoured& gl)
{
	using mrpt::maps::CPointsMap;
	const auto* R = pts.getPointsBufferRef_uint8_field(CPointsMap::POINT_FIELD_COLOR_Ru8);
	const auto* G = pts.getPointsBufferRef_uint8_field(CPointsMap::POINT_FIELD_COLOR_Gu8);
	const auto* B = pts.getPointsBufferRef_uint8_field(CPointsMap::POINT_FIELD_COLOR_Bu8);
	if (!R || !G || !B || R->size() != gl.size())
	{
		return;
	}

	static const std::array<uint8_t, 256> lut = []()
	{
		std::array<uint8_t, 256> t{};
		for (size_t i = 0; i < t.size(); i++)
		{
			const double c = static_cast<double>(i) / 255.0;
			const double lin = c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
			t[i] = static_cast<uint8_t>(std::lround(255.0 * lin));
		}
		return t;
	}();

	for (size_t i = 0; i < R->size(); i++)
	{
		gl.setPointColor_u8_fast(i, lut[(*R)[i]], lut[(*G)[i]], lut[(*B)[i]]);
	}
	gl.markAllPointsAsNew();
}
}  // namespace

Lidar3D::Lidar3D(Simulable& parent, const rapidxml::xml_node<char>* root) : SensorBase(parent)
{
	Lidar3D::loadConfigFrom(root);
}

void Lidar3D::loadConfigFrom(const rapidxml::xml_node<char>* root)
{
	gui_uptodate_ = false;

	SensorBase::loadConfigFrom(root);
	SensorBase::make_sure_we_have_a_name("laser");

	// Other scalar params:
	TParameterDefinitions params;
	params["pose_3d"] = TParamEntry("%pose3d", &sensorPoseOnVeh_);
	params["range_std_noise"] = TParamEntry("%lf", &rangeStdNoise_);
	params["sensor_period"] = TParamEntry("%lf", &sensor_period_);
	params["min_range"] = TParamEntry("%f", &minRange_);
	params["max_range"] = TParamEntry("%f", &maxRange_);
	params["viz_pointSize"] = TParamEntry("%f", &viz_pointSize_);
	params["ignore_parent_body"] = TParamEntry("%bool", &ignore_parent_body_);

	params["vert_fov_degrees"] = TParamEntry("%lf", &vertical_fov_);
	params["vertical_ray_angles"] = TParamEntry("%s", &vertical_ray_angles_str_);

	params["vert_nrays"] = TParamEntry("%i", &vertNumRays_);
	params["horz_nrays"] = TParamEntry("%i", &horzNumRays_);
	params["horz_resolution_factor"] = TParamEntry("%lf", &horzResolutionFactor_);
	params["vert_resolution_factor"] = TParamEntry("%lf", &vertResolutionFactor_);

	params["max_vert_relative_depth_to_interpolate"] =
		TParamEntry("%f", &maxDepthInterpolationStepVert_);
	params["max_horz_relative_depth_to_interpolate"] =
		TParamEntry("%f", &maxDepthInterpolationStepHorz_);
	params["generate_intensity"] = TParamEntry("%bool", &generateIntensityFromRGB_);
	params["generate_rgb"] = TParamEntry("%bool", &generateRGB_);
	params["render_mode"] = TParamEntry("%s", &renderMode_);

	params["range_std_noise_per_meter"] = TParamEntry("%lf", &errorModel_.rangeStdNoisePerMeter);
	params["beam_divergence_deg"] = TParamEntry("%lf", &errorModel_.beamDivergenceDeg);
	params["max_incidence_deg"] = TParamEntry("%lf", &errorModel_.maxIncidenceDeg);
	params["mixed_pixel_probability"] = TParamEntry("%lf", &errorModel_.mixedPixelProbability);
	params["echo_separation"] = TParamEntry("%lf", &errorModel_.echoSeparation);
	params["detection_range"] = TParamEntry("%lf", &errorModel_.detectionRange);
	params["beam_elevation_std_deg"] = TParamEntry("%lf", &errorModel_.beamElevationStdDeg);
	params["beam_azimuth_std_deg"] = TParamEntry("%lf", &errorModel_.beamAzimuthStdDeg);
	params["beam_range_bias_std"] = TParamEntry("%lf", &errorModel_.beamRangeBiasStd);
	params["calibration_seed"] = TParamEntry("%i", &errorModel_.calibrationSeed);

	// Parse XML params:
	parse_xmlnode_children_as_param(*root, params, varValues_);

	if (renderMode_ != "cylinder" && renderMode_ != "cubemap")
	{
		THROW_EXCEPTION_FMT(
			"render_mode must be 'cylinder' or 'cubemap', not '%s'", renderMode_.c_str());
	}

	// The error model must be finite and non-negative:
	const auto& em = errorModel_;
	for (const auto& [name, v] : std::initializer_list<std::pair<const char*, double>>{
			 {"range_std_noise_per_meter", em.rangeStdNoisePerMeter},
			 {"beam_divergence_deg", em.beamDivergenceDeg},
			 {"max_incidence_deg", em.maxIncidenceDeg},
			 {"mixed_pixel_probability", em.mixedPixelProbability},
			 {"echo_separation", em.echoSeparation},
			 {"detection_range", em.detectionRange},
			 {"beam_elevation_std_deg", em.beamElevationStdDeg},
			 {"beam_azimuth_std_deg", em.beamAzimuthStdDeg},
			 {"beam_range_bias_std", em.beamRangeBiasStd}})
	{
		if (!std::isfinite(v) || v < 0)
		{
			THROW_EXCEPTION_FMT("Lidar3D '%s': invalid %s=%f", name_.c_str(), name, v);
		}
	}
	ASSERTMSG_(em.mixedPixelProbability <= 1.0, "mixed_pixel_probability must be <= 1");
	ASSERTMSG_(em.maxIncidenceDeg < 90.0, "max_incidence_deg must be < 90");
	if (em.echoSeparation > 0)
	{
		ASSERTMSG_(em.beamDivergenceDeg > 0, "echo_separation needs beam_divergence_deg > 0");
		ASSERTMSG_(
			em.mixedPixelProbability == 0,
			"echo_separation replaces mixed_pixel_probability: set it to 0");
	}
}

void Lidar3D::internalGuiUpdate(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	[[maybe_unused]] const mrpt::optional_ref<mrpt::viz::Scene>& physical,
	[[maybe_unused]] bool childrenOnly)
{
	mrpt::viz::CSetOfObjects::Ptr glVizSensors;
	if (viz)
	{
		glVizSensors = std::dynamic_pointer_cast<mrpt::viz::CSetOfObjects>(
			viz->get().getByName("group_sensors_viz"));
		if (!glVizSensors)
		{
			return;	 // may happen during shutdown
		}
	}

	// 1st time?
	if (!glPoints_ && glVizSensors)
	{
		glPoints_ = mrpt::viz::CPointCloudColoured::Create();
		glPoints_->setPointSize(viz_pointSize_);
		glPoints_->setLocalRepresentativePoint({0, 0, 0.10f});

		insertIntoScene(glVizSensors, glPoints_);
	}
	if (!gl_sensor_origin_ && viz)
	{
		gl_sensor_origin_ = mrpt::viz::CSetOfObjects::Create();
		gl_sensor_origin_->castShadows(false);
		gl_sensor_origin_corner_ = mrpt::viz::stock_objects::CornerXYZSimple(0.15f);

		gl_sensor_origin_->insert(gl_sensor_origin_corner_);

		gl_sensor_origin_->setVisibility(false);
		insertIntoScene(viz->get(), gl_sensor_origin_);
		insertIntoScene(SensorBase::GetAllSensorsOriginViz(), gl_sensor_origin_);
	}
	if (!gl_sensor_fov_ && viz)
	{
		gl_sensor_fov_ = mrpt::viz::CSetOfObjects::Create();

		// Create lines to represent the FOV, as a "360 deg" frustum:
		auto fovLines = mrpt::viz::CSetOfLines::Create();
		const float fovRange = 1.0f;  // unit sphere
		const size_t N_LINES = 32;
		double ang_vert_min = -0.5 * mrpt::DEG2RAD(vertical_fov_);
		double ang_vert_max = 0.5 * mrpt::DEG2RAD(vertical_fov_);
		std::vector<std::string> angles;
		mrpt::system::tokenize(vertical_ray_angles_str_, " \t\r\n", angles);
		if (!angles.empty())
		{
			ang_vert_min = M_PI;
			ang_vert_max = -M_PI;
			for (const auto& a : angles)
			{
				ang_vert_min = std::min(ang_vert_min, mrpt::DEG2RAD(std::stod(a)));
				ang_vert_max = std::max(ang_vert_max, mrpt::DEG2RAD(std::stod(a)));
			}
		}

		for (size_t i = 0; i < N_LINES; i++)
		{
			const double ang_horz = 2 * M_PI * static_cast<double>(i) / N_LINES;
			// Lower line:
			fovLines->appendLine(
				0, 0, 0, fovRange * std::cos(ang_vert_min) * std::cos(ang_horz),
				fovRange * std::cos(ang_vert_min) * std::sin(ang_horz),
				fovRange * std::sin(ang_vert_min));
			// Upper line:
			fovLines->appendLine(
				0, 0, 0, fovRange * std::cos(ang_vert_max) * std::cos(ang_horz),
				fovRange * std::cos(ang_vert_max) * std::sin(ang_horz),
				fovRange * std::sin(ang_vert_max));
		}
		// Vertical lines:
		for (size_t i = 0; i < N_LINES; i++)
		{
			const double ang_horz = 2 * M_PI * static_cast<double>(i) / N_LINES;
			fovLines->appendLine(
				fovRange * std::cos(ang_vert_min) * std::cos(ang_horz),
				fovRange * std::cos(ang_vert_min) * std::sin(ang_horz),
				fovRange * std::sin(ang_vert_min),
				fovRange * std::cos(ang_vert_max) * std::cos(ang_horz),
				fovRange * std::cos(ang_vert_max) * std::sin(ang_horz),
				fovRange * std::sin(ang_vert_max));
		}
		gl_sensor_fov_->insert(fovLines);

		gl_sensor_fov_->setVisibility(false);
		insertIntoScene(viz->get(), gl_sensor_fov_);
		insertIntoScene(SensorBase::GetAllSensorsFOVViz(), gl_sensor_fov_);
	}

	if (!gui_uptodate_ && glVizSensors->isVisible())
	{
		{
			std::lock_guard<std::mutex> csl(last_scan_cs_);
			if (last_scan2gui_ && last_scan2gui_->pointcloud)
			{
				glPoints_->loadFromPointsMap(last_scan2gui_->pointcloud.get());
				if (generateRGB_ && viz &&
					viz->get().getViewport()->lightParameters().gamma_correction)
				{
					linearizePointColors(*last_scan2gui_->pointcloud, *glPoints_);
				}
				last_scan2gui_.reset();
			}
		}
		gui_uptodate_ = true;
	}

	const mrpt::poses::CPose3D p =
		mrpt::poses::CPose3D(vehicle_.getChassisPose()) + sensorPoseOnVeh_;
	const auto pp = parent()->applyWorldRenderOffset(p);

	if (glPoints_)
	{
		glPoints_->setPose(pp);
	}
	if (gl_sensor_fov_)
	{
		gl_sensor_fov_->setPose(pp);
	}
	if (gl_sensor_origin_)
	{
		gl_sensor_origin_->setPose(pp);
	}
	if (glCustomVisual_)
	{
		glCustomVisual_->setPose(pp);
	}
}

void Lidar3D::simul_pre_timestep([[maybe_unused]] const TSimulContext& context) {}

// Simulate sensor AFTER timestep, with the updated vehicle dynamical state:
void Lidar3D::simul_post_timestep(const TSimulContext& context)
{
	Simulable::simul_post_timestep(context);

	if (SensorBase::should_simulate_sensor(context))
	{
		auto lckHasTo = mrpt::lockHelper(has_to_render_mtx_);

		// Will run upon next async call of simulateOn3DScene()
		if (has_to_render_.has_value())
		{
			world_->logFmt(
				mrpt::system::LVL_WARN,
				"Time for a new sample came without still simulating the "
				"last one (!) for simul_time=%.03f s.",
				has_to_render_->simul_time);
		}

		has_to_render_ = context;
		world_->mark_as_pending_running_sensors_on_3D_scene();
	}

	// Keep sensor global pose up-to-date:
	const auto& p = vehicle_.getChassisPose();
	const auto globalSensorPose = p + sensorPoseOnVeh_.asTPose();
	Simulable::setPose(globalSensorPose, false /*do not notify*/);
}

void Lidar3D::notifySimulableSetPose(const mrpt::math::TPose3D& newPose)
{
	// The editor has moved the sensor in global coordinates.
	// Convert back to local:
	const auto& p = vehicle_.getChassisPose();
	sensorPoseOnVeh_ = mrpt::poses::CPose3D(newPose - p);
}

void Lidar3D::freeOpenGLResources()
{
	// Free fbo:
	fbo_renderer_depth_.reset();
}

// Do the log->linear conversion ourselves for this sensor,
// since only a few depth points are actually used:
// (older mrpt versions already returned the linearized depth)
constexpr int DEPTH_LOG2LIN_BITS = 20;
using depth_log2lin_t = mrpt::opengl::OpenGLDepth2LinearLUTs<DEPTH_LOG2LIN_BITS>;

namespace
{
float safeInterpolateRangeImage(
	const mrpt::math::CMatrixFloat& depthImage, const float maxDepthInterpolationStepVert,
	const float maxDepthInterpolationStepHorz, const int NCOLS, const int NROWS, float v, float u,
	const depth_log2lin_t::lut_t& depth_log2lin_lut)
{
	const int u0 = static_cast<int>(u);
	const int v0 = static_cast<int>(v);
	const int u1 = std::min(u0 + 1, NCOLS - 1);
	const int v1 = std::min(v0 + 1, NROWS - 1);

	const float uw = u - static_cast<float>(u0);
	const float vw = v - static_cast<float>(v0);

	const float raw_d00 = depthImage(v0, u0);
	const float raw_d01 = depthImage(v1, u0);
	const float raw_d10 = depthImage(v0, u1);
	const float raw_d11 = depthImage(v1, u1);

	// Linearize:
	// Do the log->linear conversion ourselves for this sensor,
	// since only a few depth points are actually used:

	// map d in [-1.0f,+1.0f] ==> real depth values:

	// The last entry is the background (no return): only raw depth 1 maps to it, and the other
	// depths are rounded to the closest one of the rest.
	const auto toIdx = [](float raw_d) -> depth_log2lin_t::lut_t::size_type
	{
		constexpr auto lastIdx = depth_log2lin_t::NUM_ENTRIES - 1;
		if (raw_d >= 1.0f)
		{
			return lastIdx;
		}
		return static_cast<depth_log2lin_t::lut_t::size_type>(std::lround(std::clamp(
			(raw_d + 1.0f) * static_cast<float>(lastIdx) / 2.0f, 0.0f,
			static_cast<float>(lastIdx - 1))));
	};
	const float d00 = depth_log2lin_lut[toIdx(raw_d00)];
	const float d01 = depth_log2lin_lut[toIdx(raw_d01)];
	const float d10 = depth_log2lin_lut[toIdx(raw_d10)];
	const float d11 = depth_log2lin_lut[toIdx(raw_d11)];

	// max relative range difference in u and v directions:
	const float A_u = std::max(std::abs(d00 - d10), std::abs(d01 - d11));
	const float A_v = std::max(std::abs(d00 - d01), std::abs(d10 - d11));

	const auto maxStepU = maxDepthInterpolationStepHorz * d00;
	const auto maxStepV = maxDepthInterpolationStepVert * d00;

	if (A_v < maxStepV && A_u < maxStepU)
	{
		// smooth bilinear interpolation in (u,v):
		return d00 * (1.0f - uw) * (1.0f - vw) +  //
			   d01 * (1.0f - uw) * vw +	 //
			   d10 * uw * (1.0f - vw) +	 //
			   d11 * uw * vw;
	}

	if (A_v < maxStepV)
	{
		// Linear interpolation in "v" only:
		// Pick closest "u":
		const float d0 = uw < 0.5f ? d00 : d10;
		const float d1 = uw < 0.5f ? d01 : d11;

		return d0 * (1.0f - vw) + d1 * vw;
	}

	if (A_u < maxStepU)
	{
		// Linear interpolation in "u" only:

		// Pick closest "v":
		const float d0 = vw < 0.5f ? d00 : d01;
		const float d1 = vw < 0.5f ? d10 : d11;

		return d0 * (1.0f - uw) + d1 * uw;
	}

	// too many changes in depth, do not interpolate:
	return d00;
}
}  // namespace

void Lidar3D::buildCylinderViews()
{
	using namespace mrpt;  // _deg

	// The depth images grow with tan(elevation): far from the zenith only. Checked here, not when
	// loading, since worlds loaded only for offline ray tracing never render.
	const double maxElevation =
		std::max(std::abs(vertical_ray_angles_.front()), std::abs(vertical_ray_angles_.back()));
	if (maxElevation >= mrpt::DEG2RAD(85.0))
	{
		THROW_EXCEPTION_FMT(
			"Lidar3D '%s': rays up to %.1f deg above or below the horizontal need "
			"<render_mode>cubemap</render_mode>.",
			name_.c_str(), mrpt::RAD2DEG(maxElevation));
	}
	if (maxElevation > mrpt::DEG2RAD(75.0))
	{
		world_->logFmt(
			mrpt::system::LVL_WARN,
			"Lidar3D '%s': rays up to %.1f deg above or below the horizontal make very tall "
			"depth images in the 'cylinder' render mode; 'cubemap' renders them faster.",
			name_.c_str(), mrpt::RAD2DEG(maxElevation));
	}

	constexpr double camModel_hFOV = 120.01_deg;

	// This FBO is for camModel_hFOV only:
	// Minimum horz resolution=360deg /120 deg
	const int FBO_NCOLS =
		mrpt::round(horzResolutionFactor_ * horzNumRays_ / (2 * M_PI / camModel_hFOV));

	mrpt::img::TCamera camModel;
	camModel.ncols = FBO_NCOLS;
	// Pixel centers at integer coordinates (mrptRenderCamera()): the first and last columns are
	// the rays at -/+ camModel_hFOV/2.
	camModel.cx((camModel.ncols - 1) / 2.0);
	camModel.fx(camModel.cx() / tan(camModel_hFOV * 0.5));	// tan(FOV/2)=cx/fx

	// worst vFOV case: at each sub-scan render corner:
	// (derivation in hand notes... to be passed to a paper)
	// Rows above and below the optical axis, none on a side without rays (e.g. all of them below
	// the horizontal):
	using mrpt::square;
	const double vertFOVMax = std::max(0.0, vertical_ray_angles_.back());
	const double vertFOVMin = std::max(0.0, -vertical_ray_angles_.front());

	const int FBO_NROWS_UP = static_cast<int>(
		vertResolutionFactor_ * tan(vertFOVMax) *
		sqrt(square(camModel.fx()) + square(camModel.cx())));
	const int FBO_NROWS_DOWN = static_cast<int>(
		vertResolutionFactor_ * tan(vertFOVMin) *
		sqrt(square(camModel.fx()) + square(camModel.cx())));

	const int FBO_NROWS = FBO_NROWS_DOWN + FBO_NROWS_UP + 2;
	camModel.nrows = FBO_NROWS;
	camModel.cy(FBO_NROWS_UP + 1);
	camModel.fy(camModel.fx());

	const auto fixedAxisConventionRot =
		mrpt::poses::CPose3D(0, 0, 0, -90.0_deg, 0.0_deg, -90.0_deg);

	// ----------------------------------------------------------
	// Decompose the horizontal lidar FOV into "n" depth images,
	// of camModel_hFOV each.
	// ----------------------------------------------------------
	constexpr bool scanIsCW = false;
	constexpr double aperture = 2 * M_PI;

	const double firstAngle = -aperture * 0.5;

	const unsigned int numRenders = std::ceil((aperture / camModel_hFOV) - 1e-3);
	const auto numHorzRaysPerRender =
		mrpt::round(horzNumRays_ * std::min<double>(1.0, (camModel_hFOV / aperture)));

	ASSERT_(numHorzRaysPerRender > 0);

	const size_t nRows = vertical_ray_angles_.size();

	// Precomputed LUT of bearings to pixel coordinates:
	//                         cx - u
	//  tan(horzBearing) = --------------
	//                          fx
	//
	//                             cy - v
	//  tan(vertBearing) = -------------------------
	//                      fy / cos(horzBearing)
	//
	std::vector<std::vector<RenderRay>> lut(numHorzRaysPerRender);
	for (int i = 0; i < numHorzRaysPerRender; i++)
	{
		lut[i].resize(nRows);

		const double horzAng =
			(scanIsCW ? -1 : 1) *
			(camModel_hFOV * 0.5 - i * camModel_hFOV / (numHorzRaysPerRender - 1));

		const double cosHorzAng = std::cos(horzAng);

		const auto pixel_u = mrpt::saturate_val<float>(
			camModel.cx() - camModel.fx() * std::tan(horzAng), 0, camModel.ncols - 1);

		for (size_t j = 0; j < nRows; j++)
		{
			auto& entry = lut[i][j];
			entry.ring = static_cast<uint16_t>(j);

			const double vertAng = vertical_ray_angles_.at(j);
			const double cosVertAng = std::cos(vertAng);

			const auto pixel_v = camModel.cy() - camModel.fy() * std::tan(vertAng) / cosHorzAng;

			// out of the simulated camera (should not happen?)
			if (pixel_v < 0 || pixel_v >= static_cast<int>(camModel.nrows))
			{
				continue;
			}

			entry.u = pixel_u;
			entry.v = pixel_v;
			entry.depth2range = 1.0f / (cosHorzAng * cosVertAng);
		}
	}

	renderViews_.clear();
	for (size_t renderIdx = 0; renderIdx < numRenders; renderIdx++)
	{
		const double thisRenderMidAngle =
			firstAngle + (camModel_hFOV / 2.0 + camModel_hFOV * static_cast<double>(renderIdx)) *
							 (scanIsCW ? 1 : -1);

		RenderView view;
		view.poseWrtSensor = mrpt::poses::CPose3D::FromYawPitchRoll(thisRenderMidAngle, 0.0, 0.0) +
							 fixedAxisConventionRot;

		for (int i = 0; i < numHorzRaysPerRender; i++)
		{
			const int iAbs = i + numHorzRaysPerRender * renderIdx;
			if (iAbs >= horzNumRays_)
			{
				continue;  // we don't need this image part
			}
			view.rays.insert(view.rays.end(), lut[i].begin(), lut[i].end());
		}
		renderViews_.push_back(std::move(view));
	}

	renderCamModel_ = camModel;
	nearDepthFactor_ = std::cos(camModel_hFOV * 0.5) * std::cos(std::max(vertFOVMax, vertFOVMin));
}

void Lidar3D::buildCubemapViews()
{
	using namespace mrpt;  // _deg

	// Square renders a bit wider than 90 deg, so rays along the cube edges
	// fall inside the image of the face they are sampled from:
	constexpr double faceFOV = 92.0_deg;
	const double tanHalf = std::tan(0.5 * faceFOV);

	// Pixels enough, at the face center (pixels only get finer towards its
	// edges), for the horizontal ray spacing at the horizon and for the
	// closest rings:
	double minRingStep = M_PI;
	for (size_t j = 1; j < vertical_ray_angles_.size(); j++)
	{
		minRingStep = std::min(minRingStep, vertical_ray_angles_[j] - vertical_ray_angles_[j - 1]);
	}
	ASSERTMSG_(minRingStep > 0, "Lidar3D: the vertical ray angles must be different");
	const double pixelsPerRad = std::max(
		horzResolutionFactor_ * horzNumRays_ / (2 * M_PI), vertResolutionFactor_ / minRingStep);
	const double faceSize = 2 * std::ceil(pixelsPerRad * tanHalf);
	// Checked here, not when loading, as the cylinder mode limits (see buildCylinderViews()):
	constexpr int maxFaceSize = 8192;
	ASSERTMSG_(
		faceSize <= maxFaceSize,
		mrpt::format(
			"Lidar3D '%s': cubemap faces of %.0f pixels, more than %d: fewer horizontal rays, "
			"rings further apart or lower resolution factors, please.",
			name_.c_str(), faceSize, maxFaceSize));
	const int N = static_cast<int>(faceSize);

	mrpt::img::TCamera camModel;
	camModel.ncols = N;
	camModel.nrows = N;
	// Pixel centers at integer coordinates (mrptRenderCamera()), image centered on the axis:
	camModel.cx(0.5 * (N - 1));
	camModel.cy(0.5 * (N - 1));
	camModel.fx(camModel.cx() / tanHalf);
	camModel.fy(camModel.fx());

	const auto fixedAxisConventionRot =
		mrpt::poses::CPose3D(0, 0, 0, -90.0_deg, 0.0_deg, -90.0_deg);

	// Front, left, back, right, up and down faces (yaw, pitch):
	const std::array<std::array<double, 2>, 6> faceAngles = {
		{{0.0, 0.0},
		 {90.0_deg, 0.0},
		 {180.0_deg, 0.0},
		 {-90.0_deg, 0.0},
		 {0.0, -90.0_deg},
		 {0.0, 90.0_deg}}};
	std::vector<RenderView> faces(faceAngles.size());
	for (size_t f = 0; f < faces.size(); f++)
	{
		faces[f].poseWrtSensor =
			mrpt::poses::CPose3D::FromYawPitchRoll(faceAngles[f][0], faceAngles[f][1], 0.0) +
			fixedAxisConventionRot;
	}

	nearDepthFactor_ = 1.0;
	// Rays go to the faces in the column order of the cylinder mode (from 180
	// deg, clockwise), but the scan comes out face after face: front, left,
	// back, right, up and down.
	for (int i = 0; i < horzNumRays_; i++)
	{
		const double az = M_PI - 2 * M_PI * i / horzNumRays_;
		for (size_t j = 0; j < vertical_ray_angles_.size(); j++)
		{
			const double el = vertical_ray_angles_[j];
			const mrpt::math::TVector3D dir(
				std::cos(el) * std::cos(az), std::cos(el) * std::sin(az), std::sin(el));

			// The ray in the camera frame of the face it is most aligned with:
			size_t best = 0;
			mrpt::math::TVector3D bestDir(0, 0, -1);
			for (size_t f = 0; f < faces.size(); f++)
			{
				const auto d = faces[f].poseWrtSensor.inverseRotateVector(dir);
				if (d.z > bestDir.z)
				{
					best = f;
					bestDir = d;
				}
			}

			RenderRay ray;
			ray.u = static_cast<float>(camModel.cx() + camModel.fx() * bestDir.x / bestDir.z);
			ray.v = static_cast<float>(camModel.cy() + camModel.fy() * bestDir.y / bestDir.z);
			ray.depth2range = static_cast<float>(1.0 / bestDir.z);
			ray.ring = static_cast<uint16_t>(j);
			faces[best].rays.push_back(ray);
			nearDepthFactor_ = std::min(nearDepthFactor_, bestDir.z);
		}
	}

	renderViews_.clear();
	for (auto& face : faces)
	{
		if (!face.rays.empty())
		{
			renderViews_.push_back(std::move(face));
		}
	}
	renderCamModel_ = camModel;
}

void Lidar3D::simulateOn3DScene(mrpt::viz::Scene& world3DScene)
{
	using namespace mrpt;  // _deg

	{
		auto lckHasTo = mrpt::lockHelper(has_to_render_mtx_);
		if (!has_to_render_.has_value())
		{
			return;
		}
	}

	auto tleWhole = mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.3Dlidar");

	auto tle1 = mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.3Dlidar.acqGuiMtx");

	tle1.stop();

	// The sensor body must be made of transparent material! :-)
	if (glCustomVisual_)
	{
		glCustomVisual_->setVisibility(false);
	}

	// Create empty observation:
	auto curObs = mrpt::obs::CObservationPointCloud::Create();
	curObs->sensorPose = sensorPoseOnVeh_;
	curObs->timestamp = world_->get_simul_timestamp();
	curObs->sensorLabel = name_;

	auto curPtsPtr = mrpt::maps::CGenericPointsMap::Create();
	curPtsPtr->registerField_float("intensity");
	curPtsPtr->registerField_float("t");
	curPtsPtr->registerField_uint16("ring");

	auto& curPts = *curPtsPtr;
	curObs->pointcloud = curPtsPtr;

	auto* curPts_Is =
		curPts.getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_INTENSITY);
	auto* curPts_Ts =
		curPts.getPointsBufferRef_float_field(mrpt::maps::CPointsMap::POINT_FIELD_TIMESTAMP);
	auto* curPts_Rs =
		curPts.getPointsBufferRef_uint16_field(mrpt::maps::CPointsMap::POINT_FIELD_RING_ID);

	ASSERT_(curPts_Is);
	ASSERT_(curPts_Ts);
	ASSERT_(curPts_Rs);

	if (generateRGB_)
	{
		curPts.registerField_uint8(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Ru8);
		curPts.registerField_uint8(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Gu8);
		curPts.registerField_uint8(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Bu8);
	}
	// nullptr if not registered:
	auto* curPts_R =
		curPts.getPointsBufferRef_uint8_field(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Ru8);
	auto* curPts_G =
		curPts.getPointsBufferRef_uint8_field(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Gu8);
	auto* curPts_B =
		curPts.getPointsBufferRef_uint8_field(mrpt::maps::CPointsMap::POINT_FIELD_COLOR_Bu8);
	ASSERT_(!generateRGB_ || (curPts_R && curPts_G && curPts_B));
	const bool needsRgbRender = generateIntensityFromRGB_ || generateRGB_;

	// Build list of vertical angles, in increasing order (first negative, below
	// horizontal plane, final ones positive, above it):
	if (vertical_ray_angles_.empty())
	{
		if (vertical_ray_angles_str_.empty())
		{
			// even distribution:
			vertical_ray_angles_.resize(vertNumRays_);
			for (int i = 0; i < vertNumRays_; i++)
			{
				vertical_ray_angles_[i] = vertical_fov_ * (-0.5 + i * 1.0 / (vertNumRays_ - 1));
			}
		}
		else
		{
			// custom distribution:
			std::vector<std::string> vertAnglesStrs;
			mrpt::system::tokenize(vertical_ray_angles_str_, " \t\r\n", vertAnglesStrs);
			ASSERT_EQUAL_(vertAnglesStrs.size(), static_cast<size_t>(vertNumRays_));
			std::set<double> angles;
			for (const auto& s : vertAnglesStrs)
			{
				angles.insert(std::stod(s));
			}
			ASSERT_EQUAL_(angles.size(), static_cast<size_t>(vertNumRays_));
			for (const auto a : angles)
			{
				vertical_ray_angles_.push_back(a);
			}
		}

		// Pass to radians:
		for (double& a : vertical_ray_angles_)
		{
			a = mrpt::DEG2RAD(a);
		}
	}

	ASSERT_GT_(horzNumRays_, 1);
	ASSERT_GT_(vertNumRays_, 1);

	// The depth renders, and the rays sampled from each one:
	if (renderViews_.empty())
	{
		if (renderMode_ == "cubemap")
		{
			buildCubemapViews();
		}
		else
		{
			buildCylinderViews();
		}
	}
	const auto& camModel = renderCamModel_;
	const int FBO_NCOLS = static_cast<int>(camModel.ncols);
	const int FBO_NROWS = static_cast<int>(camModel.nrows);

	// Create FBO on first use, now that we are here at the GUI / OpenGL thread.
	if (!fbo_renderer_depth_)
	{
		mrpt::opengl::CFBORender::Parameters p;
		p.width = FBO_NCOLS;
		p.height = FBO_NROWS;
		p.create_EGL_context = world()->sensor_has_to_create_egl_context();

		// Do the log->linear conversion ourselves for this sensor, since only a
		// few depth points are actually used.
		p.raw_depth = true;

		fbo_renderer_depth_ = std::make_shared<mrpt::opengl::CFBORender>(p);
	}

	curPts.reserve(static_cast<size_t>(vertNumRays_) * static_cast<size_t>(horzNumRays_));

	auto viewport = world3DScene.getViewport();

	// Disable rendering of shadows for this sensor:
	const bool wasShadowEnabled = viewport->isShadowCastingEnabled();
	viewport->enableShadowCasting(false);

	if (!fbo_renderer_depth_->hasCameraOverride())
	{
		fbo_renderer_depth_->setCamera(mrpt::viz::CCamera());
	}
	auto& cam = fbo_renderer_depth_->getCameraOverride();

	const auto vehiclePose = mrpt::poses::CPose3D(vehicle_.getChassisPose());

	// ----------------------------------------------------------
	// "DEPTH camera" to generate lidar readings:
	// ----------------------------------------------------------
	cam.set6DOFMode(true);
	// Pixel (u,v) of the depth image is the ray at (u,v) of camModel:
	cam.setProjectiveFromPinhole(mrptRenderCamera(camModel));

	// The OpenGL near clip must be small enough so that no valid lidar
	// return (range >= minRange_) is clipped: the most oblique ray in its
	// render has depth = range * nearDepthFactor_. But not below 1 cm, since a smaller near clip
	// makes all ranges coarser: closer returns are lost, whatever minRange_ (documented).
	const double worstCaseNearDepth = static_cast<double>(minRange_) * nearDepthFactor_;

	const float actualNearClip = static_cast<float>(std::max(0.01, worstCaseNearDepth));

	viewport->setViewportClipDistances(actualNearClip, maxRange_);

	mrpt::math::CMatrixFloat depthImage;
	mrpt::img::CImage convergenceRgbImage;

	// make owner's own body invisible?
	auto visVeh = dynamic_cast<CVisualObject*>(&vehicle_);
	auto veh = dynamic_cast<VehicleBase*>(&vehicle_);
	bool formerVisVehState = true;
	if (ignore_parent_body_)
	{
		if (visVeh)
		{
			formerVisVehState = visVeh->customVisualVisible();
			visVeh->customVisualVisible(false);
		}
		if (veh)
		{
			veh->chassisAndWheelsVisible(false);
		}
	}

	// Do the log->linear conversion ourselves for this sensor,
	// since only a few depth points are actually used:
	auto& depth_log2lin = depth_log2lin_t::Instance();
	const auto& depth_log2lin_lut = depth_log2lin.lut_from_zn_zf(actualNearClip, maxRange_);

	for (const auto& view : renderViews_)
	{
		const auto& thisDepthSensorPoseWrtSensor = view.poseWrtSensor;

		const auto thisDepthSensorPoseOnVeh = curObs->sensorPose + thisDepthSensorPoseWrtSensor;

		const auto thisDepthSensorPose = vehiclePose + thisDepthSensorPoseOnVeh;

		// Camera pose: vehicle + relativePoseOnVehicle:
		cam.setPose(world()->applyWorldRenderOffset(thisDepthSensorPose));

		auto tleRender =
			mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.3Dlidar.renderSubScan");

		if (needsRgbRender)
		{
			fbo_renderer_depth_->render_RGBD(world3DScene, convergenceRgbImage, depthImage);
			ASSERT_EQUAL_(convergenceRgbImage.channels(), 3);
		}
		else
		{
			fbo_renderer_depth_->render_depth(world3DScene, depthImage);
		}

		tleRender.stop();

		// Add random noise:
		auto& noiseSeq = noiseSeq_;
		auto& noiseIdx = noiseIdx_;
		constexpr size_t noiseLen = 7823;  // prime
		if (rangeStdNoise_ > 0)
		{
			if (noiseSeq.empty())
			{
				mrpt::random::CRandomGenerator rng;
				seedNoiseGenerator(rng);
				noiseSeq.reserve(noiseLen);
				for (size_t i = 0; i < noiseLen; i++)
				{
					// Unit noise, scaled by each sensor's own std. deviation:
					noiseSeq.push_back(static_cast<float>(rng.drawGaussian1D(0.0, 1.0)));
				}
			}
		}

		auto tleStore =
			mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.3Dlidar.storeObs");

		// Convert depth into range and store the points.
		// The loop is instantiated for each combination of optional channels,
		// so depth-only lidars do no per-point work for them.
		const auto storeRays = [&](auto withIntensity, auto withRGB)
		{
			constexpr bool kIntensity = decltype(withIntensity)::value;
			constexpr bool kRGB = decltype(withRGB)::value;

			for (const auto& e : view.rays)
			{
				const auto u = e.u;
				const auto v = e.v;

				ASSERTDEB_LT_(u, depthImage.cols());
				ASSERTDEB_LT_(v, depthImage.rows());

				// Depth:
				float d = safeInterpolateRangeImage(
					depthImage, maxDepthInterpolationStepVert_, maxDepthInterpolationStepHorz_,
					FBO_NCOLS, FBO_NROWS, v, u, depth_log2lin_lut);

				// Add noise (d==0: invalid range):
				if (d != 0 && rangeStdNoise_ > 0)
				{
					const float dNoisy =
						d + static_cast<float>(rangeStdNoise_) * noiseSeq[noiseIdx++];
					if (noiseIdx >= noiseLen)
					{
						noiseIdx = 0;
					}

					if (dNoisy < 0 || dNoisy > maxRange_)
					{
						continue;
					}

					d = dNoisy;
				}

				// un-project: depth -> range:
				const float range = d * e.depth2range;

				if (range <= minRange_ || range >= maxRange_)
				{
					continue;  // invalid or out of sensor range
				}

				// add points:
				const mrpt::math::TPoint3D pt_wrt_cam = {
					d * (u - camModel.cx()) / camModel.fx(),
					d * (v - camModel.cy()) / camModel.fy(), d};
				const auto pt = thisDepthSensorPoseWrtSensor.composePoint(pt_wrt_cam);
				curPts.insertPointFast(
					static_cast<float>(pt.x), static_cast<float>(pt.y), static_cast<float>(pt.z));

				// Add "ring" field:
				curPts_Rs->push_back(e.ring);

				// Add "timestamp" field: all to zero since we are simulating an ideal
				// "flash" lidar:
				curPts_Ts->push_back(0.0f);

				if constexpr (kIntensity || kRGB)
				{
					// Nearest pixel of the rendered RGB image (no blending across
					// depth edges):
					const int pu = std::clamp(
						static_cast<int>(std::round(u)), 0,
						static_cast<int>(convergenceRgbImage.getWidth()) - 1);
					const int pv = std::clamp(
						static_cast<int>(std::round(v)), 0,
						static_cast<int>(convergenceRgbImage.getHeight()) - 1);
					const auto* px = convergenceRgbImage.ptr<uint8_t>(pu, pv, 0);

					if constexpr (kIntensity)
					{
						// ITU-R BT.601 luminance (RGB channel order):
						curPts_Is->push_back(
							(0.299f * static_cast<float>(px[0]) +
							 0.587f * static_cast<float>(px[1]) +
							 0.114f * static_cast<float>(px[2])) /
							255.0f);
					}
					else
					{
						curPts_Is->push_back(1.0f);
					}
					if constexpr (kRGB)
					{
						curPts_R->push_back(px[0]);
						curPts_G->push_back(px[1]);
						curPts_B->push_back(px[2]);
					}
				}
				else
				{
					curPts_Is->push_back(1.0f);
				}
			}
		};

		if (generateRGB_)
		{
			if (generateIntensityFromRGB_)
			{
				storeRays(std::true_type(), std::true_type());
			}
			else
			{
				storeRays(std::false_type(), std::true_type());
			}
		}
		else if (generateIntensityFromRGB_)
		{
			storeRays(std::true_type(), std::false_type());
		}
		else
		{
			storeRays(std::false_type(), std::false_type());
		}
		tleStore.stop();
	}
	// Points were inserted with insertPointFast():
	curPts.mark_as_modified();

	if (ignore_parent_body_)
	{
		if (visVeh)
		{
			visVeh->customVisualVisible(formerVisVehState);
		}
		if (veh)
		{
			veh->chassisAndWheelsVisible(formerVisVehState);
		}
	}

	viewport->enableShadowCasting(wasShadowEnabled);

	// Store generated obs:
	{
		auto tle3 =
			mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.3Dlidar.acqObsMtx");

		std::lock_guard<std::mutex> csl(last_scan_cs_);
		last_scan_ = std::move(curObs);
		last_scan2gui_ = last_scan_;
	}

	{
		auto lckHasTo = mrpt::lockHelper(has_to_render_mtx_);

		auto tlePub =
			mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.3Dlidar.report");

		SensorBase::reportNewObservation(last_scan_, *has_to_render_);

		tlePub.stop();

		if (glCustomVisual_)
		{
			glCustomVisual_->setVisibility(true);
		}

		gui_uptodate_ = false;

		has_to_render_.reset();
	}
}
