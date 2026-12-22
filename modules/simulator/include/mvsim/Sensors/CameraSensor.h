/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/obs/CObservationImage.h>
#include <mrpt/opengl/CFBORender.h>
#include <mvsim/Sensors/SensorBase.h>
#include <mvsim/TParameterDefinitions.h>

#include <mutex>
#include <string>

/** Lens distortion and pixel noise are applied by the MRPT GPU renderer */

namespace mvsim
{
/** High dynamic range options of an RGB camera image: the light of the scene
 * is not clipped at 1, but developed into an image with an exposure, white
 * balance, lens glow, and tone curve. See the documentation of each field in
 * mrpt::opengl::CFBORender::HDRParameters.
 * \ingroup sensors_module
 */
struct CameraHDROptions
{
	bool enabled = false;  //!< `hdr`
	bool autoExposure = true;  //!< `hdr_auto_exposure`
	double exposureEV = 0;	//!< `hdr_exposure_ev` [stops], if not automatic
	double autoKey = 0.24;	//!< `hdr_auto_key`
	double autoMinEV = -5;	//!< `hdr_auto_min_ev` [stops]
	double autoMaxEV = 5;  //!< `hdr_auto_max_ev` [stops]
	double autoAdaptation = 1;	//!< `hdr_auto_adaptation`
	double whiteBalance = 0;  //!< `hdr_white_balance`
	double glow = 0.05;	 //!< `hdr_glow`
	std::string toneCurve = "filmic";  //!< `hdr_tone_curve`: "filmic" or "clip"

	/** Whether the MRPT version in use can render these images. */
	static bool supported();

	/** Declares the XML tags, with their names prepended by `prefix`. */
	void declareParams(TParameterDefinitions& params, const std::string& prefix);

	/** Throws if any value is not valid. */
	void check() const;

	/** Sets these options in the renderer. Ignored if not supported(). */
	void applyTo(mrpt::opengl::CFBORender& renderer) const;
};

/** Lens distortion and pixel noise options of an RGB camera image, read from
 * the XML tags `distortion_model`, `k1`, `k2`, `p1`, `p2`, `k3`, `k4` and
 * `image_noise_std`, optionally with a prefix (e.g. `rgb_k1`). Also the
 * rolling shutter (`rolling_shutter_line_time`, `rolling_shutter_bands`),
 * the image circle of fisheye lenses (`image_circle_fov_deg`), the exposure
 * time (`exposure_time`, `exposure_max_samples`), vignetting (`vignetting_v1`,
 * `vignetting_v2`, `vignetting_v3`), the camera response (`response_gamma`)
 * and grayscale images (`grayscale`), only simulated by mvsim-dataset-gen.
 * And the high dynamic range options (CameraHDROptions).
 * \ingroup sensors_module
 */
struct CameraDistortionOptions
{
	/** "none", "plumb_bob" (k1 k2 p1 p2 k3) or "kannala_brandt" (fisheye,
	 * k1 k2 k3 k4; also accepted as "equidistant") */
	std::string distortionModel = "none";
	double k1 = 0;
	double k2 = 0;
	double p1 = 0;
	double p2 = 0;
	double k3 = 0;
	double k4 = 0;	//!< Only for kannala_brandt
	double imageNoiseStd = 0;  //!< Gaussian pixel noise [intensity levels, 0-255]

	/** Fisheye (kannala_brandt) lenses: full field of view of the image
	 * circle [deg]. Pixels whose rays are more than half of it away from the
	 * optical axis are black. 0: no image circle. Used by mvsim-dataset-gen
	 * only. */
	double imageCircleFovDeg = 0;

	/** Rolling shutter: time between the exposures of consecutive image rows
	 * [s] (0: global shutter). Used by mvsim-dataset-gen only. */
	double rollingShutterLineTime = 0;
	/** Rolling shutter: number of image bands rendered, each from the camera
	 * pose at its middle row's time. */
	int rollingShutterBands = 8;

	/** Exposure time [s]: each image is formed from the mean irradiance of
	 * renders over [t - exposure_time/2, t + exposure_time/2] around its time
	 * t (motion blur). 0: instantaneous. Used by mvsim-dataset-gen only. */
	double exposureTime = 0;
	/** Most renders averaged per exposure: fewer when the camera barely moves,
	 * all of them if any block moves. */
	int exposureMaxSamples = 8;

	/** Vignetting of the irradiance: gain 1 + v1 r^2 + v2 r^4 + v3 r^6, with r
	 * the distance to the principal point divided by half the image
	 * diagonal. Used by mvsim-dataset-gen only. */
	double vignettingV1 = 0;
	double vignettingV2 = 0;
	double vignettingV3 = 0;

	/** Camera response, from irradiance E in [0, 1] to intensity: 0 for
	 * sRGB (as rendered), else 255 E^(1 / gamma). Used by mvsim-dataset-gen
	 * only. */
	double responseGamma = 0;

	/** Monochrome sensor: 8-bit gray images, formed from the luminance of the
	 * irradiance, with one noise draw per pixel. Used by mvsim-dataset-gen
	 * only (the interactive simulator renders RGB images and warns). */
	bool grayscale = false;

	/** Antialiasing (smooth edges): samples per pixel (1: none; 0: automatic,
	 * see effectiveAntialiasingSamples()). */
	int antialiasingSamples = 0;

	/** High dynamic range, exposure, etc. */
	CameraHDROptions hdr;

	/** Adds the XML parameters, with tag names starting with `prefix` */
	void declareParams(TParameterDefinitions& params, const std::string& prefix = "");

	/** Whether the MRPT version in use has antialiasing. */
	static bool antialiasingSupported();

	/** The samples per pixel to use: if automatic, 4, or 1 if the MRPT version
	 * in use has no antialiasing. */
	int effectiveAntialiasingSamples() const;

	/** Sets the antialiasing of a new renderer. Ignored if not supported. */
	void applyTo(mrpt::opengl::CFBORender::Parameters& p) const;

	/** Validates the parsed options and sets the distortion model of `cam` */
	void applyTo(mrpt::img::TCamera& cam) const;

	/** Enables distortion, noise, and HDR in a renderer of `cam` images */
	void applyTo(
		mrpt::opengl::CFBORender& renderer, const mrpt::img::TCamera& cam,
		uint32_t noiseSeed = 0) const;
};

/** The camera to give MRPT renderers (pinhole projection and lens
 * distortion) for images that follow `cam` in the OpenCV / ROS camera_info
 * convention, the center of pixel (u,v) at image coordinates (u,v): MRPT
 * renders the center of pixel (u,v) at (u+0.5,v+0.5).
 * \ingroup sensors_module
 */
mrpt::img::TCamera mrptRenderCamera(const mrpt::img::TCamera& cam);

/** An "RGB" camera sensor on board a vehicle.
 * \ingroup sensors_module
 */
class CameraSensor : public SensorBase
{
	DECLARES_REGISTER_SENSOR(CameraSensor)

   public:
	CameraSensor(Simulable& parent, const rapidxml::xml_node<char>* root);
	virtual ~CameraSensor();

	// See docs in base class
	virtual void loadConfigFrom(const rapidxml::xml_node<char>* root) override;

	virtual void simul_pre_timestep(const TSimulContext& context) override;
	virtual void simul_post_timestep(const TSimulContext& context) override;

	void simulateOn3DScene(mrpt::viz::Scene& gl_scene) override;

	void freeOpenGLResources() override;
	bool rendersWithOpenGL() const override { return true; }

	/** \name Read-only access to the XML-configured parameters, for exact
	 * (non-simulation) consumers such as the offline dataset generator.
	 * @{ */
	/** Camera intrinsics (`cameraParams`, with the lens distortion) and pose
	 * on the vehicle (`cameraPose`, of the optical frame: +Z forward). */
	const mrpt::obs::CObservationImage& sensorParams() const { return sensor_params_; }
	float clipMin() const { return rgbClipMin_; }
	float clipMax() const { return rgbClipMax_; }
	const CameraDistortionOptions& imageOptions() const { return distortion_; }
	/** @} */

   protected:
	virtual void internalGuiUpdate(
		const mrpt::optional_ref<mrpt::viz::Scene>& viz,
		const mrpt::optional_ref<mrpt::viz::Scene>& physical, bool childrenOnly) override;

	void notifySimulableSetPose(const mrpt::math::TPose3D& newPose) override;

	mrpt::math::TPose3D getRelativePose() const override { return sensor_params_.sensorPose(); }
	void setRelativePose(const mrpt::math::TPose3D& p) override
	{
		sensor_params_.setSensorPose(mrpt::poses::CPose3D(p));
	}

	// Store here all sensor intrinsic parameters. This obj will be copied as a
	// "pattern" to fill it with actual scan data.
	mrpt::obs::CObservationImage sensor_params_;

	std::mutex last_obs_cs_;
	/** Last simulated scan */
	mrpt::obs::CObservationImage::Ptr last_obs_;
	mrpt::obs::CObservationImage::Ptr last_obs2gui_;

	std::shared_ptr<mrpt::opengl::CFBORender> fbo_renderer_rgb_;

	/** Whether gl_* have to be updated upon next call of
	 * internalGuiUpdate() from last_scan2gui_ */
	bool gui_uptodate_ = false;

	std::optional<TSimulContext> has_to_render_;
	std::mutex has_to_render_mtx_;

	float rgbClipMin_ = 1e-2, rgbClipMax_ = 1e+4;

	CameraDistortionOptions distortion_;

	mrpt::viz::CSetOfObjects::Ptr gl_sensor_origin_, gl_sensor_origin_corner_;
	mrpt::viz::CSetOfObjects::Ptr gl_sensor_fov_, gl_sensor_frustum_;
};
}  // namespace mvsim
