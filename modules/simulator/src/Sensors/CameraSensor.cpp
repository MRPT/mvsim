/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/core/lock_helper.h>
#include <mrpt/random.h>
#include <mrpt/version.h>
#include <mrpt/viz/CFrustum.h>
#include <mrpt/viz/Scene.h>
#include <mrpt/viz/stock_objects.h>
#include <mvsim/Sensors/CameraSensor.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>

#include <cmath>

#include "xml_utils.h"

using namespace mvsim;
using namespace rapidxml;

CameraSensor::CameraSensor(Simulable& parent, const rapidxml::xml_node<char>* root)
	: SensorBase(parent)
{
	this->loadConfigFrom(root);
}

CameraSensor::~CameraSensor() {}

void CameraSensor::loadConfigFrom(const rapidxml::xml_node<char>* root)
{
	gui_uptodate_ = false;

	SensorBase::loadConfigFrom(root);
	SensorBase::make_sure_we_have_a_name("camera");

	fbo_renderer_rgb_.reset();

	using namespace mrpt;  // _deg
	sensor_params_.cameraPose = mrpt::poses::CPose3D(0, 0, 0.5, 90.0_deg, 0, 90.0_deg);

	// Default values:
	{
		auto& c = sensor_params_.cameraParams;
		c.ncols = 640;
		c.nrows = 480;
		c.cx(c.ncols / 2);
		c.cy(c.nrows / 2);
		c.fx(500);
		c.fy(500);
	}

	// Other scalar params:
	TParameterDefinitions params;
	params["pose_3d"] = TParamEntry("%pose3d", &sensor_params_.cameraPose);

	auto& rgbCam = sensor_params_.cameraParams;
	params["cx"] = TParamEntry("%lf", &rgbCam.intrinsicParams(0, 2));
	params["cy"] = TParamEntry("%lf", &rgbCam.intrinsicParams(1, 2));
	params["fx"] = TParamEntry("%lf", &rgbCam.intrinsicParams(0, 0));
	params["fy"] = TParamEntry("%lf", &rgbCam.intrinsicParams(1, 1));

	unsigned int rgb_ncols = rgbCam.ncols, rgb_nrows = rgbCam.nrows;
	params["ncols"] = TParamEntry("%u", &rgb_ncols);
	params["nrows"] = TParamEntry("%u", &rgb_nrows);

	params["clip_min"] = TParamEntry("%f", &rgbClipMin_);
	params["clip_max"] = TParamEntry("%f", &rgbClipMax_);

	// Lens distortion and noise:
	distortion_ = CameraDistortionOptions();
	distortion_.declareParams(params);

	// Parse XML params:
	parse_xmlnode_children_as_param(*root, params, varValues_);

	rgbCam.ncols = rgb_ncols;
	rgbCam.nrows = rgb_nrows;

	distortion_.applyTo(rgbCam);

	// save sensor label here too:
	sensor_params_.sensorLabel = name_;
}

void CameraSensor::internalGuiUpdate(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	[[maybe_unused]] const mrpt::optional_ref<mrpt::viz::Scene>& physical,
	[[maybe_unused]] bool childrenOnly)
{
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
		gl_sensor_fov_->setVisibility(false);
		insertIntoScene(viz->get(), gl_sensor_fov_);
		insertIntoScene(SensorBase::GetAllSensorsFOVViz(), gl_sensor_fov_);
	}

	if (!gui_uptodate_)
	{
		{
			std::lock_guard<std::mutex> csl(last_obs_cs_);
			if (last_obs2gui_)
			{
				gl_sensor_origin_corner_->setPose(last_obs2gui_->sensorPose());

				if (!gl_sensor_frustum_)
				{
					gl_sensor_frustum_ = mrpt::viz::CSetOfObjects::Create();

					const float frustumScale = 0.4e-3;
					auto frustum =
						mrpt::viz::CFrustum::Create(last_obs2gui_->cameraParams, frustumScale);

					gl_sensor_frustum_->insert(frustum);
					gl_sensor_fov_->insert(gl_sensor_frustum_);
				}

				using namespace mrpt;  // _deg

				gl_sensor_frustum_->setPose(
					last_obs2gui_->cameraPose +
					(-mrpt::poses::CPose3D::FromYawPitchRoll(-90.0_deg, 0.0_deg, -90.0_deg)));

				last_obs2gui_.reset();
			}
		}
		gui_uptodate_ = true;
	}

	// Move with vehicle:
	const auto& p = vehicle_.getChassisPose();
	const auto pp = parent()->applyWorldRenderOffset(p);

	gl_sensor_fov_->setPose(pp);
	gl_sensor_origin_->setPose(pp);

	const auto globalSensorPose = pp + sensor_params_.cameraPose.asTPose();
	if (glCustomVisual_)
	{
		glCustomVisual_->setPose(globalSensorPose);
	}
}

void CameraSensor::simul_pre_timestep([[maybe_unused]] const TSimulContext& context) {}

void CameraSensor::simulateOn3DScene(mrpt::viz::Scene& world3DScene)
{
	using namespace mrpt;  // _deg

	{
		auto lckHasTo = mrpt::lockHelper(has_to_render_mtx_);
		if (!has_to_render_.has_value())
		{
			return;
		}
	}

	auto tleWhole = mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.RGB");

	if (glCustomVisual_)
	{
		glCustomVisual_->setVisibility(false);
	}

	// Start making a copy of the pattern observation:
	auto curObs = mrpt::obs::CObservationImage::Create(sensor_params_);

	// Set timestamp:
	curObs->timestamp = world_->get_simul_timestamp();

	// Create FBO on first use, now that we are here at the GUI / OpenGL thread.
	if (!fbo_renderer_rgb_)
	{
		mrpt::opengl::CFBORender::Parameters p;
		p.width = sensor_params_.cameraParams.ncols;
		p.height = sensor_params_.cameraParams.nrows;
		p.create_EGL_context = world()->sensor_has_to_create_egl_context();
		distortion_.applyTo(p);

		fbo_renderer_rgb_ = std::make_shared<mrpt::opengl::CFBORender>(p);
		distortion_.applyTo(*fbo_renderer_rgb_, sensor_params_.cameraParams, noiseSeed());
		if (distortion_.grayscale)
		{
			world()->logStr(
				mrpt::system::LVL_WARN,
				"Camera '" + name_ +
					"': <grayscale> is only simulated by mvsim-dataset-gen, "
					"images are RGB here.");
		}
		if (distortion_.hdr.enabled && !CameraHDROptions::supported())
		{
			world()->logStr(
				mrpt::system::LVL_WARN,
				"Camera '" + name_ + "': ignoring <hdr>, this MRPT version does not support it.");
		}
		if (distortion_.antialiasingSamples > 1 &&
			!CameraDistortionOptions::antialiasingSupported())
		{
			world()->logStr(
				mrpt::system::LVL_WARN,
				"Camera '" + name_ +
					"': ignoring <antialiasing_samples>, this MRPT version does not support it.");
		}
	}

	auto viewport = world3DScene.getViewport();

	if (!fbo_renderer_rgb_->hasCameraOverride()) fbo_renderer_rgb_->setCamera(mrpt::viz::CCamera());
	auto& cam = fbo_renderer_rgb_->getCameraOverride();

	const auto fixedAxisConventionRot =
		mrpt::poses::CPose3D(0, 0, 0, -90.0_deg, 0.0_deg, -90.0_deg);

	// ----------------------------------------------------------
	// RGB with its camera intrinsics & clip distances
	// ----------------------------------------------------------
	cam.set6DOFMode(true);
	cam.setProjectiveFromPinhole(mrptRenderCamera(curObs->cameraParams));

	// RGB camera pose:
	//   vehicle (+) relativePoseOnVehicle (+) relativePoseIntensityWRTDepth
	//
	// Note: relativePoseOnVehicle should be (y,p,r)=(-90deg,0,-90deg) to make
	// the camera to look forward:

	const auto vehiclePose = mrpt::poses::CPose3D(vehicle_.getChassisPose());
	const auto rgbSensorPose = vehiclePose + curObs->cameraPose;

	cam.setPose(world()->applyWorldRenderOffset(rgbSensorPose));

	ASSERT_(fbo_renderer_rgb_);

	auto tle2 = mrpt::system::CTimeLoggerEntry(world_->getTimeLogger(), "sensor.RGB.render");

	// viewport->setCustomBackgroundColor({0.3f, 0.3f, 0.3f, 1.0f});
	viewport->setViewportClipDistances(rgbClipMin_, rgbClipMax_);

	{
		ViewportShadowSettingsGuard shadowGuard(*viewport);
		shadowGuard.useCameraSensorSettings(*world());

		fbo_renderer_rgb_->render_RGB(world3DScene, curObs->image);
	}

	tle2.stop();

	// Store generated obs:
	{
		std::lock_guard<std::mutex> csl(last_obs_cs_);
		last_obs_ = std::move(curObs);
		last_obs2gui_ = last_obs_;
	}

	{
		auto lckHasTo = mrpt::lockHelper(has_to_render_mtx_);
		SensorBase::reportNewObservation(last_obs_, *has_to_render_);

		if (glCustomVisual_)
		{
			glCustomVisual_->setVisibility(true);
		}

		gui_uptodate_ = false;
		has_to_render_.reset();
	}
}

// Simulate sensor AFTER timestep, with the updated vehicle dynamical state:
void CameraSensor::simul_post_timestep(const TSimulContext& context)
{
	Simulable::simul_post_timestep(context);
	if (SensorBase::should_simulate_sensor(context))
	{
		has_to_render_ = context;
		world_->mark_as_pending_running_sensors_on_3D_scene();
	}

	// Keep sensor global pose up-to-date:
	const auto& p = vehicle_.getChassisPose();
	const auto globalSensorPose = p + sensor_params_.cameraPose.asTPose();
	Simulable::setPose(globalSensorPose, false /*do not notify*/);
}

void CameraSensor::notifySimulableSetPose(const mrpt::math::TPose3D& newPose)
{
	// The editor has moved the sensor in global coordinates.
	// Convert back to local:
	const auto& p = vehicle_.getChassisPose();
	sensor_params_.cameraPose = mrpt::poses::CPose3D(newPose - p);
}

void CameraSensor::freeOpenGLResources() { fbo_renderer_rgb_.reset(); }

void CameraDistortionOptions::declareParams(
	TParameterDefinitions& params, const std::string& prefix)
{
	params[prefix + "distortion_model"] = TParamEntry("%s", &distortionModel);
	params[prefix + "k1"] = TParamEntry("%lf", &k1);
	params[prefix + "k2"] = TParamEntry("%lf", &k2);
	params[prefix + "p1"] = TParamEntry("%lf", &p1);
	params[prefix + "p2"] = TParamEntry("%lf", &p2);
	params[prefix + "k3"] = TParamEntry("%lf", &k3);
	params[prefix + "k4"] = TParamEntry("%lf", &k4);
	params[prefix + "image_noise_std"] = TParamEntry("%lf", &imageNoiseStd);
	params[prefix + "image_circle_fov_deg"] = TParamEntry("%lf", &imageCircleFovDeg);
	params[prefix + "rolling_shutter_line_time"] = TParamEntry("%lf", &rollingShutterLineTime);
	params[prefix + "rolling_shutter_bands"] = TParamEntry("%i", &rollingShutterBands);
	params[prefix + "exposure_time"] = TParamEntry("%lf", &exposureTime);
	params[prefix + "exposure_max_samples"] = TParamEntry("%i", &exposureMaxSamples);
	params[prefix + "vignetting_v1"] = TParamEntry("%lf", &vignettingV1);
	params[prefix + "vignetting_v2"] = TParamEntry("%lf", &vignettingV2);
	params[prefix + "vignetting_v3"] = TParamEntry("%lf", &vignettingV3);
	params[prefix + "response_gamma"] = TParamEntry("%lf", &responseGamma);
	params[prefix + "grayscale"] = TParamEntry("%bool", &grayscale);
	params[prefix + "antialiasing_samples"] = TParamEntry("%i", &antialiasingSamples);
	hdr.declareParams(params, prefix);
}

bool CameraDistortionOptions::antialiasingSupported()
{
#if defined(MRPT_OPENGL_HAS_ANTIALIASING)
	return true;
#else
	return false;
#endif
}

int CameraDistortionOptions::effectiveAntialiasingSamples() const
{
	if (antialiasingSamples != 0)
	{
		return antialiasingSamples;
	}
	return antialiasingSupported() ? 4 : 1;
}

void CameraDistortionOptions::applyTo(
	[[maybe_unused]] mrpt::opengl::CFBORender::Parameters& p) const
{
#if defined(MRPT_OPENGL_HAS_ANTIALIASING)
	p.samples = static_cast<unsigned int>(effectiveAntialiasingSamples());
#endif
}

bool CameraHDROptions::supported()
{
#if defined(MRPT_OPENGL_HAS_HDR)
	return true;
#else
	return false;
#endif
}

void CameraHDROptions::declareParams(TParameterDefinitions& params, const std::string& prefix)
{
	params[prefix + "hdr"] = TParamEntry("%bool", &enabled);
	params[prefix + "hdr_auto_exposure"] = TParamEntry("%bool", &autoExposure);
	params[prefix + "hdr_exposure_ev"] = TParamEntry("%lf", &exposureEV);
	params[prefix + "hdr_auto_key"] = TParamEntry("%lf", &autoKey);
	params[prefix + "hdr_auto_min_ev"] = TParamEntry("%lf", &autoMinEV);
	params[prefix + "hdr_auto_max_ev"] = TParamEntry("%lf", &autoMaxEV);
	params[prefix + "hdr_auto_adaptation"] = TParamEntry("%lf", &autoAdaptation);
	params[prefix + "hdr_white_balance"] = TParamEntry("%lf", &whiteBalance);
	params[prefix + "hdr_glow"] = TParamEntry("%lf", &glow);
	params[prefix + "hdr_tone_curve"] = TParamEntry("%s", &toneCurve);
}

void CameraHDROptions::check() const
{
	ASSERTMSG_(std::isfinite(exposureEV), "<hdr_exposure_ev> must be a finite number");
	ASSERTMSG_(
		std::isfinite(autoKey) && autoKey > 0, "<hdr_auto_key> must be a finite, positive number");
	ASSERTMSG_(
		std::isfinite(autoMinEV) && std::isfinite(autoMaxEV) && autoMinEV <= autoMaxEV,
		"<hdr_auto_min_ev> and <hdr_auto_max_ev> must be finite numbers, in increasing order");
	const auto inUnitRange = [](double v) { return v >= 0 && v <= 1; };
	ASSERTMSG_(inUnitRange(autoAdaptation), "<hdr_auto_adaptation> must be between 0 and 1");
	ASSERTMSG_(inUnitRange(whiteBalance), "<hdr_white_balance> must be between 0 and 1");
	ASSERTMSG_(inUnitRange(glow), "<hdr_glow> must be between 0 and 1");
	ASSERTMSG_(
		toneCurve == "filmic" || toneCurve == "clip",
		"<hdr_tone_curve> must be 'filmic' or 'clip'");
}

void CameraHDROptions::applyTo([[maybe_unused]] mrpt::opengl::CFBORender& renderer) const
{
#if defined(MRPT_OPENGL_HAS_HDR)
	using HDR = mrpt::opengl::CFBORender::HDRParameters;
	HDR p;
	p.enabled = enabled;
	p.exposureMode = autoExposure ? HDR::ExposureMode::Automatic : HDR::ExposureMode::Manual;
	p.exposureEV = static_cast<float>(exposureEV);
	p.autoKey = static_cast<float>(autoKey);
	p.autoMinEV = static_cast<float>(autoMinEV);
	p.autoMaxEV = static_cast<float>(autoMaxEV);
	p.autoAdaptation = static_cast<float>(autoAdaptation);
	p.whiteBalance = static_cast<float>(whiteBalance);
	p.glow = static_cast<float>(glow);
	p.toneCurve = toneCurve == "clip" ? HDR::ToneCurve::Clip : HDR::ToneCurve::Filmic;
	renderer.setHDR(p);
#endif
}

void CameraDistortionOptions::applyTo(mrpt::img::TCamera& cam) const
{
	for (const double k : {k1, k2, p1, p2, k3, k4})
	{
		ASSERTMSG_(std::isfinite(k), "Camera distortion coefficients must be finite numbers");
	}
	ASSERTMSG_(
		std::isfinite(imageNoiseStd) && imageNoiseStd >= 0,
		"<image_noise_std> must be a finite, non-negative number");
	ASSERTMSG_(
		std::isfinite(rollingShutterLineTime) && rollingShutterLineTime >= 0,
		"<rolling_shutter_line_time> must be a finite, non-negative number");
	ASSERTMSG_(rollingShutterBands >= 1, "<rolling_shutter_bands> must be at least 1");
	ASSERTMSG_(
		std::isfinite(exposureTime) && exposureTime >= 0,
		"<exposure_time> must be a finite, non-negative number");
	ASSERTMSG_(exposureMaxSamples >= 1, "<exposure_max_samples> must be at least 1");
	for (const double v : {vignettingV1, vignettingV2, vignettingV3})
	{
		ASSERTMSG_(std::isfinite(v), "Vignetting coefficients must be finite numbers");
	}
	ASSERTMSG_(
		std::isfinite(responseGamma) && responseGamma >= 0,
		"<response_gamma> must be a finite, non-negative number (0: sRGB)");
	ASSERTMSG_(
		std::isfinite(imageCircleFovDeg) && imageCircleFovDeg >= 0 && imageCircleFovDeg <= 360,
		"<image_circle_fov_deg> must be a number between 0 and 360");
	ASSERTMSG_(
		antialiasingSamples >= 0 && antialiasingSamples <= 64,
		"<antialiasing_samples> must be between 0 and 64");
	hdr.check();

	if (distortionModel == "plumb_bob")
	{
		cam.distortion = mrpt::img::DistortionModel::plumb_bob;
		cam.k1(k1);
		cam.k2(k2);
		cam.p1(p1);
		cam.p2(p2);
		cam.k3(k3);
	}
	else if (distortionModel == "kannala_brandt" || distortionModel == "equidistant")
	{
		cam.setDistortionKannalaBrandt(k1, k2, k3, k4);
	}
	else
	{
		ASSERTMSG_(
			distortionModel == "none",
			"<distortion_model> must be 'none', 'plumb_bob' or 'kannala_brandt'");
		cam.distortion = mrpt::img::DistortionModel::none;
	}
	ASSERTMSG_(
		imageCircleFovDeg == 0 || cam.distortion == mrpt::img::DistortionModel::kannala_brandt,
		"<image_circle_fov_deg> is only valid with the kannala_brandt distortion model");
}

mrpt::img::TCamera mvsim::mrptRenderCamera(const mrpt::img::TCamera& cam)
{
	auto c = cam;
	c.cx(cam.cx() + 0.5);
	c.cy(cam.cy() + 0.5);
	return c;
}

void CameraDistortionOptions::applyTo(
	[[maybe_unused]] mrpt::opengl::CFBORender& renderer,
	[[maybe_unused]] const mrpt::img::TCamera& cam, [[maybe_unused]] uint32_t noiseSeed) const
{
	// All are applied on the GPU:
	renderer.setLensDistortion(mrptRenderCamera(cam));
	renderer.setRGBNoise(static_cast<float>(imageNoiseStd), noiseSeed);
	hdr.applyTo(renderer);
}
