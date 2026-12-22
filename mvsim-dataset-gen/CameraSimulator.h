/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/img/CImage.h>
#include <mrpt/img/TCamera.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/obs/CObservation3DRangeScan.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/opengl/CFBORender.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/Sensors/CameraSensor.h>
#include <mvsim/Sensors/DepthCameraSensor.h>

#include <array>
#include <condition_variable>
#include <cstdint>
#include <deque>
#include <exception>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <random>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "TrajectorySource.h"

namespace mvsim
{
class World;
class Block;
class CameraSensor;
}  // namespace mvsim

namespace mvsim_dataset_gen
{
/** The OpenGL context of all camera renderers, current in the thread that
 * creates it: off-screen (EGL), on the first EGL device, as MRPT renderers
 * use. Robust if the driver allows it: GPU faults (the GPU resetting the
 * context) are then reported, instead of silently giving wrong images (e.g.
 * missing objects) from then on, and a context lost right after its creation
 * is created again. */
class RenderContext
{
   public:
	RenderContext();
	~RenderContext();
	RenderContext(const RenderContext&) = delete;
	RenderContext& operator=(const RenderContext&) = delete;

	/** Whether GPU faults are detected. */
	bool robust() const { return resetStatus_ != nullptr; }

	/** Throws if a GPU fault lost the context: images rendered since its
	 * creation cannot be trusted. */
	void checkNotLost() const;

	/** Runs `f` (rendering), and throws if the context was lost meanwhile,
	 * also if `f` failed because of it. */
	template <typename F>
	auto checked(const F& f) const
	{
		decltype(f()) result;
		try
		{
			result = f();
		}
		catch (...)
		{
			checkNotLost();
			throw;
		}
		checkNotLost();
		return result;
	}

   private:
	/** Creates the context and makes it current. Returns false if it was
	 * lost meanwhile. */
	bool create();
	void release();

	/** Whether the context is lost after a first render. */
	bool lostAfterProbe() const;

	void* display_ = nullptr;
	void* surface_ = nullptr;
	void* context_ = nullptr;
	unsigned int (*resetStatus_)() = nullptr;
};

/** The world as cameras see it: its world elements and blocks (never the
 * vehicle carrying the sensors), lit as the world XML says. Blocks that move
 * during the run follow their own trajectories. */
class CameraScene
{
   public:
	using MovingBlock =
		std::pair<std::shared_ptr<mvsim::Block>, std::shared_ptr<const TrajectorySource>>;

	CameraScene(mvsim::World& world, std::vector<MovingBlock> movingBlocks);

	/** Places the moving blocks at their poses at `tEpochSeconds`. */
	void setTime(double tEpochSeconds);

	mrpt::viz::Scene& scene() { return physical_; }
	bool hasMovingBlocks() const { return !movingBlocks_.empty(); }
	const mvsim::World& world() const { return world_; }

   private:
	mvsim::World& world_;
	mrpt::viz::Scene viz_;	//!< Visual-only objects, not rendered
	mrpt::viz::Scene physical_;	 //!< What sensors see
	std::vector<MovingBlock> movingBlocks_;
};

/** How an image is formed: intrinsics (with lens distortion), the pose of
 * the optical frame (+Z forward, +X right, +Y down) on the vehicle, clip
 * distances, pixel noise, rolling shutter, and optionally exposure,
 * vignetting, camera response and gray images (formed on the CPU). */
struct CameraImageModel
{
	mrpt::img::TCamera camera;
	mrpt::poses::CPose3D poseOnVehicle;
	float clipMin = 0.01f;
	float clipMax = 1e4f;
	double noiseStd = 0;  //!< [intensity levels, 0-255]
	/** Time between rows [s], 0: global shutter. The image is rendered as
	 * `rollingShutterBands` bands of rows (at most one per row), each from the
	 * pose at the time of its middle row. */
	double rollingShutterLineTime = 0;
	int rollingShutterBands = 8;
	/** Fisheye (kannala_brandt) cameras: field of view of the image circle
	 * [deg], black beyond it; 0: none. */
	double imageCircleFovDeg = 0;
	/** Exposure time [s] (motion blur): the image is formed from the mean
	 * irradiance of up to `exposureMaxSamples` renders evenly spread over
	 * [t - exposureTime/2, t + exposureTime/2]. 0: instantaneous. */
	double exposureTime = 0;
	int exposureMaxSamples = 8;
	/** Vignetting of the irradiance: gain 1 + v1 r^2 + v2 r^4 + v3 r^6, r:
	 * distance to the principal point over half the image diagonal. */
	std::array<double, 3> vignetting = {0, 0, 0};
	/** Camera response, from irradiance E in [0, 1] to intensity levels: 0
	 * for sRGB (as rendered), else 255 E^(1 / responseGamma). */
	double responseGamma = 0;
	/** Monochrome sensor: 8-bit gray images of the luminance of the
	 * irradiance, with one noise draw per pixel. */
	bool grayscale = false;
	/** High dynamic range: renders are not clipped at 1. The exposure and tone
	 * curve are applied once per image, after averaging all its renders. */
	mvsim::CameraHDROptions hdr;
	/** Antialiasing (smooth edges): samples per pixel (1: none). */
	int antialiasingSamples = 1;

	/** Whether images are formed on the CPU from the renders (exposure,
	 * vignetting, a response other than sRGB or gray images), with the pixel
	 * noise. */
	bool needsCpuImageFormation() const
	{
		return exposureTime > 0 || vignetting[0] != 0 || vignetting[1] != 0 || vignetting[2] != 0 ||
			   responseGamma > 0 || grayscale;
	}
};

/** Forms 8-bit RGB or gray images on the CPU from the mean linear irradiance
 * over the exposure (row-major RGB, in [0, 1]; with HDR, without an upper
 * limit, and negative for pixels to ignore). Gray images take the
 * luminance of each pixel, Y = 0.2126 R + 0.7152 G + 0.0722 B (Rec. 709,
 * the primaries of sRGB). Then vignetting, exposure, white balance and tone
 * curve (the last three, only with HDR), saturation, camera response and
 * pixel noise: a standard normal draw per pixel and channel, a deterministic
 * function of the seed, frame and pixel (one splitmix64 hash per pixel, 16
 * bits per channel; gray images use the lowest 16 bits, those of the red
 * channel of RGB images). Rows are formed in parallel (TBB), with the same
 * result. */
class ImageFormation
{
   public:
	ImageFormation(const CameraImageModel& m, uint64_t noiseSeed);

	void form(const std::vector<float>& irradiance, uint64_t frame, mrpt::img::CImage& out);

   private:
	/** Exposure and white balance, in stops. */
	struct Exposure
	{
		double ev = 0;
		std::array<double, 3> balanceEV = {0, 0, 0};
	};

	/** Light of the pixel with index `i`, with vignetting; all channels are the
	 * same for gray images. */
	std::array<double, 3> pixelLight(const std::vector<float>& irradiance, size_t i) const;

	/** Adapts the automatic exposure and white balance to a new image, and
	 * returns the gain per channel. */
	std::array<double, 3> measureExposure(const std::vector<float>& irradiance);

	/** The response of an irradiance in [0, 1], in intensity levels. */
	double response(double e) const;
	double exactResponse(double e) const;

	int width_ = 0;
	int height_ = 0;
	double gamma_ = 0;
	double noiseStd_ = 0;
	bool grayscale_ = false;
	mvsim::CameraHDROptions hdr_;
	std::optional<Exposure> exposure_;	//!< Set once there is an image
	uint64_t seed_ = 0;
	std::vector<float> gains_;	//!< Vignetting per pixel, empty if none
	std::vector<double> table_;	 //!< Tabulated response
};

/** Linear irradiance in [0, 1] of each 8-bit sRGB level (renders are sRGB). */
const std::array<float, 256>& srgbToLinear();

/** Renders fisheye (kannala_brandt) images of any field of view, also 180
 * degrees and wider: the scene is rendered as up to six 90-degree pinhole
 * views (the faces of a cube centered on the optical center, each cropped to
 * the part of it the image sees), which are then resampled (bilinear) into
 * the fisheye image. Pixel noise is added after resampling. */
class CubeFisheyeRenderer
{
   public:
	CubeFisheyeRenderer(const CameraImageModel& model, uint32_t noiseSeed);

	/** Renders the image of the camera on the vehicle following `traj` at
	 * `tEpochSeconds`. */
	void render(
		CameraScene& scene, const TrajectorySource& traj, double tEpochSeconds,
		mrpt::img::CImage& out);

	/** Largest camera motion between exposure renders [px]. */
	double maxExposureStep() const { return maxExposureStep_; }

	/** Faces rendered per image, and their total pixel count. */
	size_t faceCount() const { return faces_.size(); }
	size_t facePixels() const;

	/** The ray (unit vector in the optical frame: +Z forward, +X right, +Y
	 * down) of the pixel at image coordinates (u, v) (OpenCV convention), if
	 * the lens sees anything there. */
	static bool pixelRay(
		const mrpt::img::TCamera& cam, double maxThetaRad, double u, double v,
		mrpt::math::TPoint3D& ray);

   private:
	struct Face
	{
		mrpt::poses::CPose3D rotation;	//!< Of the face optical frame
		mrpt::img::TCamera camera;	//!< Cropped pinhole view
		std::shared_ptr<mrpt::opengl::CFBORender> renderer;
		mrpt::img::CImage image;
		std::vector<float> linearImage;	 //!< Instead of `image`, with HDR
	};
	/** Where each output pixel comes from: a face (-1: black) and the image
	 * coordinates in it. */
	struct Sample
	{
		int8_t face = -1;
		double x = 0;
		double y = 0;
	};

	/** Bilinear samples of the three channels of a face image at `s`: of its
	 * sRGB levels or, if `linear`, of their linear irradiance. */
	std::array<double, 3> sampleFace(const Sample& s, bool linear) const;

	CameraImageModel model_;
	std::vector<Face> faces_;
	std::vector<Sample> lut_;
	std::mt19937 rng_;
	std::unique_ptr<ImageFormation> formation_;	 //!< If formed on the CPU
	std::vector<float> irradiance_;
	uint64_t frames_ = 0;
	double maxExposureStep_ = 0;
};

/** What the depth images of a depth camera contain. */
struct DepthImageModel
{
	mrpt::img::TCamera camera;
	mrpt::poses::CPose3D poseOnVehicle;	 //!< Of the optical frame
	float clipMin = 0.1f;
	float clipMax = 15.0f;	//!< Also the maximum range
	double unit = 1e-3;	 //!< Range image unit [m]
	double noiseStd = 0;  //!< Gaussian depth noise [m]
	mvsim::DepthErrorModel errors;	//!< Systematic errors
};

/** Wall clock time spent per camera [s]. */
struct CameraTiming
{
	size_t frames = 0;
	double render = 0;	//!< Rendering, and depth conversion
	double write = 0;  //!< Image files
	double maxExposureStep = 0;	 //!< Largest camera motion between exposure renders [px]
};

/** Encodes and writes image files in worker threads (PNG encoding takes
 * longer than rendering). The queue is bounded, so memory stays bounded. */
class ImageWriter
{
   public:
	explicit ImageWriter(size_t threads);
	~ImageWriter();
	ImageWriter(const ImageWriter&) = delete;
	ImageWriter& operator=(const ImageWriter&) = delete;

	/** Queues a write of `img` (which must not share its pixels) to `path`. */
	void write(mrpt::img::CImage img, const std::string& path);

	/** Waits for every queued write. Throws if any of them failed. */
	void finish();

   private:
	void worker();
	void stopWorkers();

	std::vector<std::thread> threads_;
	std::mutex mtx_;
	std::condition_variable cv_;
	std::deque<std::pair<mrpt::img::CImage, std::string>> queue_;
	size_t busy_ = 0;
	bool stop_ = false;
	std::string error_;
};

/** Where and how image files are written: `<imagesDir>/<label>_<index>...`,
 * referenced from the observations by their file name only (relative to
 * the images directory of the rawlog). */
struct ImageFiles
{
	std::string imagesDir;
	std::string label;
	std::shared_ptr<ImageWriter> writer;
	size_t nextIndex = 0;

	/** The file name of the next frame, with this suffix and extension. */
	std::string name(const std::string& suffixAndExt) const;
};

/** Renders the images (RGB or gray) of a "camera" sensor. */
class RgbCameraSim
{
   public:
	RgbCameraSim(
		const CameraImageModel& model, const std::string& label, const std::string& imagesDir,
		std::shared_ptr<ImageWriter> writer, uint32_t noiseSeed);

	/** The observation of the frame sampled at `tEpochSeconds` (the time
	 * of the first row with a rolling shutter), with the vehicle following
	 * `traj`, and its image written to a PNG file. */
	mrpt::obs::CObservationImage::Ptr simulate(
		CameraScene& scene, const TrajectorySource& traj, double tEpochSeconds);

	const CameraImageModel& model() const { return model_; }
	const CameraTiming& timing() const { return timing_; }
	/** The cube face renderer of a fisheye camera, or null. */
	const CubeFisheyeRenderer* fisheye() const { return fisheye_.get(); }

   private:
	CameraImageModel model_;
	CameraTiming timing_;
	ImageFiles files_;
	std::shared_ptr<mrpt::opengl::CFBORender> renderer_;
	std::unique_ptr<CubeFisheyeRenderer> fisheye_;	//!< kannala_brandt cameras
	std::unique_ptr<ImageFormation> formation_;	 //!< If formed on the CPU
	std::vector<float> irradiance_;
};

/** Renders the images of a depth camera ("rgbd_camera" sensor): RGB and/or
 * depth, as its options say. */
class DepthCameraSim
{
   public:
	/** `noiseScale` scales the depth and image noise; 0 also disables the
	 * systematic depth errors. */
	DepthCameraSim(
		const mvsim::DepthCameraSensor& sensor, const std::string& imagesDir,
		std::shared_ptr<ImageWriter> writer, uint32_t noiseSeed, double noiseScale);

	/** The observation of the frame sampled at `tEpochSeconds`, with its
	 * images written to files: the RGB image as PNG, the range image in
	 * MRPT's external format (a compressed binary matrix of `uint16` depths
	 * in `rangeUnits`). */
	mrpt::obs::CObservation3DRangeScan::Ptr simulate(
		CameraScene& scene, const TrajectorySource& traj, double tEpochSeconds);

	bool hasRgb() const { return static_cast<bool>(rgbRenderer_) || singlePass_; }
	bool hasDepth() const { return static_cast<bool>(depthRenderer_) || singlePass_; }
	const CameraImageModel& rgbModel() const { return rgb_; }
	const DepthImageModel& depthModel() const { return depth_; }
	const CameraTiming& timing() const { return timing_; }

   private:
	CameraTiming timing_;
	mrpt::obs::CObservation3DRangeScan pattern_;
	CameraImageModel rgb_;
	DepthImageModel depth_;
	bool singlePass_ = false;  //!< Both images from one render
	ImageFiles files_;
	std::shared_ptr<mrpt::opengl::CFBORender> rgbRenderer_;
	std::shared_ptr<mrpt::opengl::CFBORender> depthRenderer_;
	std::mt19937 rng_;
	mrpt::math::CMatrixFloat depthImage_;
};

}  // namespace mvsim_dataset_gen
