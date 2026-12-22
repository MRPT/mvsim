/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include "LightBaker.h"

#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)

#include <mrpt/core/bits_math.h>
#include <mrpt/core/exceptions.h>
#include <mrpt/core/format.h>
#include <mrpt/img/CImage.h>
#include <mrpt/math/CMatrixFixed.h>
#include <mrpt/math/CQuaternion.h>
#include <mrpt/math/geometry.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/viz/CLight.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/CVisualObject.h>
#include <mvsim/raytracer/RayScene.h>

#include <Eigen/Dense>	// asEigen()
#include <algorithm>
#include <array>
#include <atomic>
#include <cmath>
#include <functional>
#include <limits>
#include <map>
#include <optional>
#include <random>
#include <thread>
#include <vector>

using mrpt::math::TPoint3D;
using mrpt::math::TPoint3Df;
using mrpt::math::TVector3D;
using mrpt::viz::CIrradianceVolume;
using mrpt::viz::TLight;
using mrpt::viz::TLightType;
using mvsim_bake_light::BakeOptions;
using Matrix44 = mrpt::math::CMatrixDouble44;
using RGB = std::array<float, 3>;

namespace
{
/** Distance to leave a surface [m], so rays do not hit it again */
constexpr double kSurfaceOffset = 1e-3;

RGB toRGB(const mrpt::img::TColorf& c) { return {c.R, c.G, c.B}; }

double dot(const TPoint3D& a, const TPoint3D& b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

struct Surface
{
	RGB albedo = {0, 0, 0};
	RGB emitted = {0, 0, 0};
	TVector3D normal{0, 0, 1};	//!< Towards the outside of the object
};

/** The scene, for the ray tracer */
struct BakeScene
{
	mvsim::rt::RayScene rays;
	mvsim::rt::RayScene shadowCasters;	//!< Without lamp models, etc.
	std::vector<Surface> surfaces;	//!< Of each primitive
	std::vector<TLight> lights;	 //!< In world coordinates
	std::array<float, 3> min = {
		CIrradianceVolume::FAR_AWAY, CIrradianceVolume::FAR_AWAY, CIrradianceVolume::FAR_AWAY};
	std::array<float, 3> max = {
		-CIrradianceVolume::FAR_AWAY, -CIrradianceVolume::FAR_AWAY, -CIrradianceVolume::FAR_AWAY};
};

/** The mean linear color of an sRGB image, and its mean opacity */
struct ImageMean
{
	RGB color = {1, 1, 1};
	float opacity = 1;
};

class SceneCollector
{
   public:
	explicit SceneCollector(BakeScene& out) : out_(out) {}

	void add(
		const mrpt::viz::CVisualObject& obj, const Matrix44& parent, bool parentCastsShadows = true)
	{
		if (!obj.isVisible())
		{
			return;
		}
		const bool castsShadows = parentCastsShadows && obj.castShadows();
		Matrix44 pose = parent;
		pose.asEigen() =
			parent.asEigen() * obj.getCPose().getHomogeneousMatrixVal<Matrix44>().asEigen();

		if (const auto* light = dynamic_cast<const mrpt::viz::CLight*>(&obj); light)
		{
			TLight l = light->light();
			l.position = transform(pose, l.position);
			l.direction = direction(pose, l.direction).unitarize();
			out_.lights.push_back(l);
			return;
		}

		Matrix44 scale = Matrix44::Identity();
		scale(0, 0) = obj.getScaleX();
		scale(1, 1) = obj.getScaleY();
		scale(2, 2) = obj.getScaleZ();
		pose.asEigen() = (pose.asEigen() * scale.asEigen()).eval();

		if (const auto* group = dynamic_cast<const mrpt::viz::CSetOfObjects*>(&obj); group)
		{
			for (const auto& child : *group)
			{
				if (child)
				{
					add(*child, pose, castsShadows);
				}
			}
			return;
		}

		obj.updateBuffersIfNeeded();
		const RGB emitted = toRGB(obj.materialEmissive());
		if (const auto* o = dynamic_cast<const mrpt::viz::VisualObjectParams_Triangles*>(&obj); o)
		{
			if (o->isLightEnabled())
			{
				addTriangles(o->shaderTrianglesBuffer(), pose, {}, emitted, castsShadows);
			}
		}
		if (const auto* o =
				dynamic_cast<const mrpt::viz::VisualObjectParams_TexturedTriangles*>(&obj);
			o && o->isLightEnabled())
		{
			ImageMean texture;
			if (o->textureImageHasBeenAssigned())
			{
				texture = meanOf(o->getTextureImage(), o->getTextureAlphaImage());
				if (o->effectiveAlphaMode() == mrpt::viz::TAlphaMode::Opaque)
				{
					texture.opacity = 1;
				}
			}
			RGB glow = emitted;
			if (o->emissiveMapHasBeenAssigned())
			{
				const auto map = meanOf(o->getEmissiveMapImage(), {});
				for (size_t ch = 0; ch < 3; ch++)
				{
					glow[ch] *= map.color[ch];
				}
			}
			addTriangles(
				o->shaderTexturedTrianglesBuffer(), pose,
				o->textureImageHasBeenAssigned() ? std::optional<ImageMean>(texture) : std::nullopt,
				glow, castsShadows);
		}
	}

   private:
	BakeScene& out_;
	std::map<const void*, ImageMean> meanCache_;

	static TPoint3Df transform(const Matrix44& m, const TPoint3Df& p)
	{
		return {
			static_cast<float>(m(0, 0) * p.x + m(0, 1) * p.y + m(0, 2) * p.z + m(0, 3)),
			static_cast<float>(m(1, 0) * p.x + m(1, 1) * p.y + m(1, 2) * p.z + m(1, 3)),
			static_cast<float>(m(2, 0) * p.x + m(2, 1) * p.y + m(2, 2) * p.z + m(2, 3))};
	}
	static TPoint3Df direction(const Matrix44& m, const TPoint3Df& v)
	{
		return transform(m, v) - transform(m, TPoint3Df(0, 0, 0));
	}

	ImageMean meanOf(const mrpt::img::CImage& image, const mrpt::img::CImage& alpha)
	{
		image.forceLoad();
		const size_t W = image.getWidth();
		const size_t H = image.getHeight();
		const int nCh = static_cast<int>(image.channels());
		if (W == 0 || H == 0)
		{
			return {};
		}
		const auto [it, isNew] = meanCache_.try_emplace(image.ptrLine<uint8_t>(0));
		if (!isNew)
		{
			return it->second;
		}
		// Subsampled, since a mean does not need all the pixels of a large image:
		const size_t skip = std::max<size_t>(1, std::max(W, H) / 512);
		std::array<double, 4> sum = {0, 0, 0, 0};
		size_t n = 0;
		for (size_t v = 0; v < H; v += skip)
		{
			const auto* row = image.ptrLine<uint8_t>(static_cast<unsigned int>(v));
			for (size_t u = 0; u < W; u += skip)
			{
				const uint8_t* px = row + u * nCh;
				for (int ch = 0; ch < 3; ch++)
				{
					sum[ch] += srgbToLinear(px[nCh >= 3 ? ch : 0]);
				}
				sum[3] += nCh == 4 ? px[3] / 255.0 : 1.0;
				n++;
			}
		}
		ImageMean& mean = it->second;
		for (size_t ch = 0; ch < 3; ch++)
		{
			mean.color[ch] = static_cast<float>(sum[ch] / static_cast<double>(n));
		}
		mean.opacity = static_cast<float>(sum[3] / static_cast<double>(n));
		if (!alpha.isEmpty())
		{
			mean.opacity *= meanLevel(alpha);
		}
		return mean;
	}

	static float meanLevel(const mrpt::img::CImage& image)
	{
		image.forceLoad();
		double sum = 0;
		for (unsigned int v = 0; v < image.getHeight(); v++)
		{
			const auto* row = image.ptrLine<uint8_t>(v);
			for (size_t u = 0; u < image.getWidth(); u++)
			{
				sum += row[u * image.channels()];
			}
		}
		return static_cast<float>(
			sum / (255.0 * static_cast<double>(image.getWidth()) * image.getHeight()));
	}

	static double srgbToLinear(uint8_t level)
	{
		const double c = level / 255.0;
		return c <= 0.04045 ? c / 12.92 : std::pow((c + 0.055) / 1.055, 2.4);
	}

	void addTriangles(
		const std::vector<mrpt::viz::TTriangle>& triangles, const Matrix44& pose,
		const std::optional<ImageMean>& texture, const RGB& emitted, bool castsShadows)
	{
		// Normals of scaled objects:
		Matrix44 normalPose = Matrix44::Identity();
		normalPose.asEigen().topLeftCorner<3, 3>() =
			pose.asEigen().topLeftCorner<3, 3>().inverse().transpose();

		mvsim::rt::Primitive primitive;
		primitive.geometry = mvsim::rt::Triangle{};
		for (const auto& t : triangles)
		{
			std::array<TPoint3D, 3> p;
			TPoint3Df normal(0, 0, 0);
			std::array<double, 4> color = {0, 0, 0, 0};
			for (size_t i = 0; i < 3; i++)
			{
				p[i] = transform(pose, t.vertices[i].xyzrgba.pt).cast<double>();
				normal += t.vertices[i].normal;
				color[0] += t.r(i) / (3 * 255.0);
				color[1] += t.g(i) / (3 * 255.0);
				color[2] += t.b(i) / (3 * 255.0);
				color[3] += t.a(i) / (3 * 255.0);
			}
			if (texture)
			{
				for (size_t ch = 0; ch < 3; ch++)
				{
					color[ch] *= texture->color[ch];
				}
				color[3] *= texture->opacity;
			}
			constexpr double kMinOpacity = 0.5;
			const TPoint3D cross = mrpt::math::crossProduct3D(p[1] - p[0], p[2] - p[0]);
			if (color[3] < kMinOpacity || cross.norm() < 1e-12)
			{
				continue;
			}

			Surface s;
			for (size_t ch = 0; ch < 3; ch++)
			{
				// No real material reflects all the light:
				s.albedo[ch] = std::clamp(static_cast<float>(color[ch]), 0.0f, 0.95f);
			}
			s.emitted = emitted;
			s.normal = cross.unitarize();
			if (dot(s.normal, direction(normalPose, normal).cast<double>()) < 0)
			{
				s.normal = -s.normal;
			}
			out_.surfaces.push_back(s);

			std::get<mvsim::rt::Triangle>(primitive.geometry) = {p[0], p[1], p[2]};
			out_.rays.addPrimitive(primitive);
			if (castsShadows)
			{
				out_.shadowCasters.addPrimitive(primitive);
			}

			// The ground, which may be huge, does not count for the size of the volume:
			if (std::abs(s.normal.z) < 0.99)
			{
				for (const auto& v : p)
				{
					for (int i = 0; i < 3; i++)
					{
						out_.min[i] = std::min(out_.min[i], static_cast<float>(v[i]));
						out_.max[i] = std::max(out_.max[i], static_cast<float>(v[i]));
					}
				}
			}
		}
	}
};

/** Learns from which directions light comes in one region of the volume, to send
 * more rays there: e.g. to a sunny spot seen through a door. */
class DirectionGuide
{
   public:
	struct Direction
	{
		TVector3D dir;
		size_t cell = 0;
		float weight = 1;  //!< So the average of all rays does not depend on the guide
	};

	/** Maps `u`, evenly distributed in [0,1), to a direction */
	template <class RNG>
	Direction draw(double u, RNG& rng) const
	{
		Direction d;
		float probability = 1.0f / kCells;
		if (cumulative_.empty())
		{
			d.cell = std::min(kCells - 1, static_cast<size_t>(u * kCells));
		}
		else
		{
			const auto it =
				std::upper_bound(cumulative_.begin(), cumulative_.end(), static_cast<float>(u));
			d.cell = std::min<size_t>(kCells - 1, std::distance(cumulative_.begin(), it));
			probability = cumulative_[d.cell] - (d.cell > 0 ? cumulative_[d.cell - 1] : 0.0f);
		}
		d.weight = 1.0f / (kCells * probability);

		// All cells have the same solid angle:
		std::uniform_real_distribution<double> uniform(0.0, 1.0);
		const double z = -1 + 2 * (static_cast<double>(d.cell / kColumns) + uniform(rng)) / kRows;
		const double angle =
			2 * M_PI * (static_cast<double>(d.cell % kColumns) + uniform(rng)) / kColumns;
		const double r = std::sqrt(std::max(0.0, 1 - z * z));
		d.dir = {r * std::cos(angle), r * std::sin(angle), z};
		return d;
	}

	void add(size_t cell, float light)
	{
		if (sumOfSquares_.empty())
		{
			sumOfSquares_.assign(kCells, 0.0f);
			count_.assign(kCells, 0.0f);
		}
		sumOfSquares_[cell] += light * light;
		count_[cell] += 1.0f;
	}

	/** Applies what was learned to the next directions */
	void update()
	{
		std::vector<float> p(sumOfSquares_.size(), 0.0f);
		float total = 0;
		for (size_t i = 0; i < p.size(); i++)
		{
			p[i] = count_[i] > 0 ? std::sqrt(sumOfSquares_[i] / count_[i]) : 0.0f;
			total += p[i];
		}
		if (total <= 0)
		{
			return;
		}
		// Half of the rays go everywhere, since the guide may have missed something:
		cumulative_.resize(kCells);
		double sum = 0;
		for (size_t i = 0; i < kCells; i++)
		{
			sum += 0.5 * p[i] / total + 0.5 / kCells;
			cumulative_[i] = static_cast<float>(sum);
		}
	}

   private:
	static constexpr size_t kRows = 16;
	static constexpr size_t kColumns = 32;
	static constexpr size_t kCells = kRows * kColumns;
	std::vector<float> sumOfSquares_;
	std::vector<float> count_;
	std::vector<float> cumulative_;
};

class Baker
{
   public:
	Baker(const BakeScene& scene, const BakeOptions& options) : scene_(scene), o_(options) {}

	CIrradianceVolume::Ptr run()
	{
		volume_ = std::make_shared<CIrradianceVolume>();
		setGrid(*volume_);
		numProbes_ = volume_->probes().size();
		findWalls();
		createRegions();

		for (int bounce = 0; bounce <= o_.bounces; bounce++)
		{
			// Only the last iteration defines the noise of the result:
			const bool last = bounce == o_.bounces;
			auto next = std::make_shared<CIrradianceVolume>(*volume_);
			iterate(*next, last ? o_.rays : std::max(32, o_.rays / 8), bounce, last);
			volume_ = next;
			log(mrpt::format("Bounce %i of %i done", bounce, o_.bounces));
		}
		for (size_t axis = 0; axis < 3; axis++)
		{
			volume_ = smoothAlong(axis);
		}
		return volume_;
	}

   private:
	const BakeScene& scene_;
	const BakeOptions& o_;
	CIrradianceVolume::Ptr volume_;	 //!< The result of the last iteration
	size_t numProbes_ = 0;

	/** Cubes of close probes, which see almost the same */
	struct Region
	{
		std::vector<size_t> probes;
		DirectionGuide guide;
	};
	std::vector<Region> regions_;

	void createRegions()
	{
		constexpr size_t kSide = 4;
		std::array<size_t, 3> n{};
		for (size_t i = 0; i < 3; i++)
		{
			n[i] = (volume_->size()[i] + kSide - 1) / kSide;
		}
		regions_.resize(n[0] * n[1] * n[2]);
		for (size_t k = 0; k < numProbes_; k++)
		{
			const auto [ix, iy, iz] = indicesOf(*volume_, k);
			if (volume_->probe(ix, iy, iz).valid)
			{
				regions_[ix / kSide + n[0] * (iy / kSide + n[1] * (iz / kSide))].probes.push_back(
					k);
			}
		}
	}

	void log(const std::string& s) const
	{
		if (o_.log)
		{
			o_.log(s);
		}
	}

	/** Calls f(i) for i in [0, count), in several threads */
	void parallelFor(size_t count, size_t blockSize, const std::function<void(size_t)>& f) const
	{
		const unsigned int n =
			o_.threads != 0 ? o_.threads : std::max(1U, std::thread::hardware_concurrency());
		std::atomic<size_t> next = 0;
		std::vector<std::thread> threads;
		for (unsigned int i = 0; i < n; i++)
		{
			threads.emplace_back(
				[&]
				{
					for (size_t first = next.fetch_add(blockSize); first < count;
						 first = next.fetch_add(blockSize))
					{
						for (size_t k = first; k < std::min(first + blockSize, count); k++)
						{
							f(k);
						}
					}
				});
		}
		for (auto& t : threads)
		{
			t.join();
		}
	}

	/** Calls f(probe index) for all of them, in several threads */
	void forEachProbe(const std::function<void(size_t)>& f) const
	{
		parallelFor(numProbes_, 64, f);
	}

	static std::array<size_t, 3> indicesOf(const CIrradianceVolume& v, size_t k)
	{
		const auto& s = v.size();
		return {k % s[0], (k / s[0]) % s[1], k / (s[0] * s[1])};
	}

	void setGrid(CIrradianceVolume& volume) const
	{
		std::array<float, 3> min = scene_.min;
		std::array<float, 3> max = scene_.max;
		if (o_.bounds)
		{
			for (int i = 0; i < 3; i++)
			{
				min[i] = static_cast<float>(o_.bounds->min[i]);
				max[i] = static_cast<float>(o_.bounds->max[i]);
			}
		}
		std::array<double, 3> count = {0, 0, 0};  // Maybe too large for an integer
		constexpr double kMaxPerAxis = 2048;  // As in CIrradianceVolume
		bool tooLong = false;
		for (int i = 0; i < 3; i++)
		{
			ASSERTMSG_(max[i] >= min[i], "There are no objects to compute the light for");
			// Away from the limits, where walls and floors usually are:
			min[i] += 0.4f * o_.step;
			count[i] = 1 + std::max(1.0, std::ceil(static_cast<double>(max[i] - min[i]) / o_.step));
			tooLong = tooLong || count[i] > kMaxPerAxis;
		}
		const double total = count[0] * count[1] * count[2];
		constexpr double kMaxProbes = 1e7;
		if (total > kMaxProbes || tooLong)
		{
			THROW_EXCEPTION_FMT(
				"Too many probes (%.4g million, %.4g x %.4g x %.4g) for the region from (%.1f, "
				"%.1f, "
				"%.1f) to (%.1f, %.1f, %.1f): set smaller --bounds, or a larger --step",
				1e-6 * total, count[0], count[1], count[2], min[0], min[1], min[2], max[0], max[1],
				max[2]);
		}
		const std::array<size_t, 3> size = {
			static_cast<size_t>(count[0]), static_cast<size_t>(count[1]),
			static_cast<size_t>(count[2])};
		volume.setGrid(size, {min[0], min[1], min[2]}, o_.step);
		log(mrpt::format(
			"%zu x %zu x %zu probes, from (%.02f, %.02f, %.02f)", size[0], size[1], size[2], min[0],
			min[1], min[2]));
	}

	/** Sets the free distances of each probe, and those inside of solids */
	void findWalls()
	{
		std::atomic<size_t> numInvalid = 0;
		forEachProbe(
			[&](size_t k)
			{
				const auto [ix, iy, iz] = indicesOf(*volume_, k);
				auto& probe = volume_->probe(ix, iy, iz);
				mvsim::rt::Ray ray;
				ray.org = volume_->probePosition(ix, iy, iz).cast<double>();
				ray.tMin = 0;
				ray.tMax = o_.step;
				for (int i = 0; i < 6; i++)
				{
					ray.dir = {0, 0, 0};
					ray.dir[i / 2] = i % 2 == 0 ? 1 : -1;
					if (const auto hit = scene_.rays.castRay(ray); hit)
					{
						probe.freeDistance[i] = static_cast<float>(hit->t);
					}
				}

				// From the inside of a solid, all surfaces are seen from behind:
				ray.tMax = std::numeric_limits<double>::max();
				int hits = 0;
				int behind = 0;
				for (const auto& dir : directions(32, k, 0))
				{
					ray.dir = dir;
					if (const auto hit = scene_.rays.castRay(ray); hit)
					{
						hits++;
						behind += dot(scene_.surfaces[hit->primIndex].normal, dir) > 0 ? 1 : 0;
					}
				}
				probe.valid = behind < 0.7 * hits || hits < 16;
				numInvalid += probe.valid ? 0 : 1;
			});
		log(mrpt::format(
			"%.0f%% of the probes are inside of solids",
			100.0 * static_cast<double>(numInvalid) / static_cast<double>(numProbes_)));
	}

	/** Evenly spread directions, with a different random rotation per probe */
	static std::vector<TVector3D> directions(int n, size_t probe, int iteration)
	{
		std::seed_seq seed = {static_cast<uint32_t>(probe), static_cast<uint32_t>(iteration)};
		std::mt19937 rng(seed);
		std::normal_distribution<double> gauss;
		std::array<double, 4> q = {0, 0, 0, 0};
		double norm = 0;
		for (double& v : q)
		{
			v = gauss(rng);
			norm += v * v;
		}
		norm = std::sqrt(norm);
		const mrpt::poses::CPose3D rotation(
			mrpt::math::CQuaternionDouble(q[0] / norm, q[1] / norm, q[2] / norm, q[3] / norm), 0, 0,
			0);

		std::vector<TVector3D> dirs;
		dirs.reserve(n);
		const double golden = M_PI * (1 + std::sqrt(5.0));
		for (int i = 0; i < n; i++)
		{
			const double z = 1 - 2 * (i + 0.5) / n;
			const double r = std::sqrt(1 - z * z);
			const double a = golden * (i + 0.5);
			dirs.push_back(
				rotation.rotateVector({r * std::cos(a), r * std::sin(a), z}).unitarize());
		}
		return dirs;
	}

	/** The light measured so far at one probe */
	struct Samples
	{
		/** First-order spherical harmonics of irradiance/pi, for each color */
		std::array<std::array<double, 4>, 3> sum{};
		double weights = 0;	 //!< Close to the number of rays
		// Mean intensity of the light in each group of rays, to estimate the noise:
		int groups = 0;
		double sumOfMeans = 0;
		double sumOfSquares = 0;

		double mean() const { return sumOfMeans / groups; }
		double error() const
		{
			const double variance = std::max(0.0, sumOfSquares / groups - mean() * mean());
			return std::sqrt(variance / (groups - 1));
		}
	};

	void addSamples(
		Samples& samples, DirectionGuide& guide, const TPoint3Df& position, int numRays,
		size_t probe, int seed) const
	{
		std::seed_seq seeds = {static_cast<uint32_t>(probe), static_cast<uint32_t>(seed)};
		std::mt19937 rng(seeds);
		std::uniform_real_distribution<double> uniform(0.0, 1.0);

		mvsim::rt::Ray ray;
		ray.org = position.cast<double>();
		ray.tMin = 0;
		double intensity = 0;
		double weights = 0;
		for (int i = 0; i < numRays; i++)
		{
			const auto d = guide.draw((i + uniform(rng)) / numRays, rng);
			ray.dir = d.dir;
			const RGB light = lightAlong(ray);
			guide.add(d.cell, light[0] + light[1] + light[2]);
			for (size_t ch = 0; ch < 3; ch++)
			{
				const double x = d.weight * light[ch];
				samples.sum[ch][0] += x;
				samples.sum[ch][1] += 2 * d.dir.x * x;
				samples.sum[ch][2] += 2 * d.dir.y * x;
				samples.sum[ch][3] += 2 * d.dir.z * x;
				intensity += x;
			}
			weights += d.weight;
		}
		const double mean = intensity / weights;
		samples.weights += weights;
		samples.groups++;
		samples.sumOfMeans += mean;
		samples.sumOfSquares += mean * mean;
	}

	/** Computes the light in all the probes, from that of the former iteration. If
	 * `refine`, more rays are used where the result is noisy, e.g. in a dark room
	 * with a small view of a sunny one. */
	void iterate(CIrradianceVolume& next, int numRays, int iteration, bool refine)
	{
		constexpr int kGroups = 8;	// Enough to estimate the noise
		const int64_t groupRays = std::max(1, numRays / kGroups);
		int seed = (iteration + 1) << 16;

		std::vector<Samples> samples(numProbes_);
		std::vector<uint8_t> isNoisy(numProbes_, 1);
		const auto addGroups = [&](int64_t numGroups, int64_t totalRays)
		{
			parallelFor(
				regions_.size(), 1,
				[&](size_t r)
				{
					auto& region = regions_[r];
					for (const size_t k : region.probes)
					{
						const auto [ix, iy, iz] = indicesOf(next, k);
						const auto position = next.probePosition(ix, iy, iz);
						for (int64_t g = 0; isNoisy[k] != 0 && g < numGroups; g++)
						{
							const auto n = static_cast<int>(
								totalRays * (g + 1) / numGroups - totalRays * g / numGroups);
							addSamples(
								samples[k], region.guide, position, n, k,
								seed + static_cast<int>(g));
						}
					}
					region.guide.update();
				});
			seed += static_cast<int>(numGroups);
		};
		int64_t rays = std::max(kGroups, numRays);
		addGroups(kGroups, rays);

		for (int64_t groups = kGroups; refine && rays + groups * groupRays <= o_.maxRays;
			 groups *= 2)
		{
			const size_t n = findNoisyProbes(next, samples, isNoisy);
			log(mrpt::format("%zu probes need more than %i rays", n, static_cast<int>(rays)));
			if (n == 0)
			{
				break;
			}
			addGroups(groups, groups * groupRays);
			rays += groups * groupRays;
		}

		forEachProbe(
			[&](size_t k)
			{
				const auto [ix, iy, iz] = indicesOf(next, k);
				auto& probe = next.probe(ix, iy, iz);
				for (size_t ch = 0; probe.valid && ch < 3; ch++)
				{
					for (size_t c = 0; c < 4; c++)
					{
						probe.light[ch][c] =
							static_cast<float>(samples[k].sum[ch][c] / samples[k].weights);
					}
				}
			});
	}

	/** Those with a large estimated error, and their neighbors: a probe that by
	 * chance missed a small bright area would look like a dark one without noise.
	 * Returns their number. */
	size_t findNoisyProbes(
		const CIrradianceVolume& volume, const std::vector<Samples>& samples,
		std::vector<uint8_t>& isNoisy) const
	{
		const auto& size = volume.size();
		double total = 0;
		size_t numValid = 0;
		for (const auto& s : samples)
		{
			total += s.groups > 0 ? s.mean() : 0.0;
			numValid += s.groups > 0 ? 1 : 0;
		}
		// Noise does not matter in places which are almost black, e.g. inside furniture:
		constexpr double kDark = 0.02;
		const double dark = kDark * total / static_cast<double>(std::max<size_t>(1, numValid));

		std::vector<uint8_t> hasError(numProbes_, 0);
		forEachProbe(
			[&](size_t k)
			{
				const auto& s = samples[k];
				hasError[k] =
					s.groups > 0 && s.error() > o_.maxNoise * std::max(dark, s.mean()) ? 1 : 0;
			});
		std::atomic<size_t> count = 0;
		forEachProbe(
			[&](size_t k)
			{
				constexpr size_t kReach = 2;
				const auto idx = indicesOf(volume, k);
				std::array<size_t, 3> first{};
				std::array<size_t, 3> last{};
				for (size_t i = 0; i < 3; i++)
				{
					first[i] = idx[i] - std::min(idx[i], kReach);
					last[i] = std::min(idx[i] + kReach, size[i] - 1);
				}
				isNoisy[k] = 0;
				if (samples[k].groups == 0)
				{
					return;	 // Inside of a solid
				}
				for (size_t z = first[2]; z <= last[2]; z++)
				{
					for (size_t y = first[1]; y <= last[1]; y++)
					{
						for (size_t x = first[0]; x <= last[0]; x++)
						{
							isNoisy[k] |= hasError[x + size[0] * (y + size[1] * z)];
						}
					}
				}
				count += isNoisy[k];
			});
		return count;
	}

	/** Removes noise, by averaging each probe with the former and the next ones along
	 * one axis. If any of them is behind a wall, or there is none, the light is
	 * kept, so gradients do not change. */
	CIrradianceVolume::Ptr smoothAlong(size_t axis) const
	{
		auto next = std::make_shared<CIrradianceVolume>(*volume_);
		forEachProbe(
			[&](size_t k)
			{
				const auto idx = indicesOf(*volume_, k);
				if (idx[axis] == 0 || idx[axis] + 1 == volume_->size()[axis])
				{
					return;
				}
				auto before = idx;
				auto after = idx;
				before[axis]--;
				after[axis]++;
				const auto& a = volume_->probe(before[0], before[1], before[2]);
				const auto& b = volume_->probe(idx[0], idx[1], idx[2]);
				const auto& c = volume_->probe(after[0], after[1], after[2]);
				const bool inSight =
					b.freeDistance[2 * axis] >= o_.step && b.freeDistance[2 * axis + 1] >= o_.step;
				if (!a.valid || !b.valid || !c.valid || !inSight)
				{
					return;
				}
				auto& light = next->probe(idx[0], idx[1], idx[2]).light;
				for (size_t ch = 0; ch < 3; ch++)
				{
					for (size_t i = 0; i < 4; i++)
					{
						light[ch][i] =
							0.5f * b.light[ch][i] + 0.25f * (a.light[ch][i] + c.light[ch][i]);
					}
				}
			});
		return next;
	}

	/** The light arriving along a ray, from its end */
	RGB lightAlong(const mvsim::rt::Ray& ray) const
	{
		const auto hit = scene_.rays.castRay(ray);
		if (!hit)
		{
			return sky(ray.dir);
		}
		// Both sides of all surfaces are alike, as for the renderer:
		const Surface& s = scene_.surfaces[hit->primIndex];
		const TVector3D normal = dot(s.normal, ray.dir) > 0 ? -s.normal : s.normal;
		const TPoint3D point = ray.at(hit->t) + normal * kSurfaceOffset;

		RGB light = directLight(point, normal);
		const auto indirect = volume_->lightAt(point.cast<float>(), normal.cast<float>());
		const RGB e = indirect ? toRGB(*indirect) : skyOnSurface(normal);
		for (size_t ch = 0; ch < 3; ch++)
		{
			light[ch] = s.emitted[ch] + s.albedo[ch] * (light[ch] + e[ch]);
		}
		return light;
	}

	RGB sky(const TVector3D& dir) const
	{
		const RGB horizon = toRGB(o_.skyHorizon);
		const RGB zenith = toRGB(o_.skyZenith);
		RGB c{};
		for (size_t ch = 0; ch < 3; ch++)
		{
			// Below the horizon, a dark ground:
			constexpr float kGround = 0.25f;
			const float t = std::sqrt(static_cast<float>(std::max(0.0, dir.z)));
			c[ch] =
				dir.z > 0 ? horizon[ch] + t * (zenith[ch] - horizon[ch]) : kGround * horizon[ch];
		}
		return c;
	}

	/** The light of the open sky on a surface out of the volume */
	RGB skyOnSurface(const TVector3D& normal) const
	{
		const auto visible = static_cast<float>(0.5 + 0.5 * normal.z);
		RGB c = toRGB(o_.skyHorizon);
		for (size_t ch = 0; ch < 3; ch++)
		{
			c[ch] = 0.5f * visible * (c[ch] + toRGB(o_.skyZenith)[ch]);
		}
		return c;
	}

	/** Same equations than in the fragment shaders of mrpt_opengl. All lights cast
	 * shadows here. */
	RGB directLight(const TPoint3D& point, const TVector3D& normal) const
	{
		RGB total = {0, 0, 0};
		for (const auto& l : scene_.lights)
		{
			mvsim::rt::Ray ray;
			ray.org = point;
			ray.tMin = 0;
			double attenuation = 1;
			if (l.type == TLightType::Directional)
			{
				ray.dir = -l.direction.cast<double>();
			}
			else
			{
				const TPoint3D toLight = l.position.cast<double>() - point;
				const double d = toLight.norm();
				if (d < 1e-6 || (l.range > 0 && d >= l.range))
				{
					continue;
				}
				ray.dir = toLight * (1.0 / d);
				ray.tMax = d;
				attenuation = 1.0 / (l.attenuation_constant + l.attenuation_linear * d +
									 l.attenuation_quadratic * d * d);
				if (l.range > 0)
				{
					const double w = 1.0 - std::pow(d / l.range, 4);
					attenuation *= w * w;
				}
				if (l.type == TLightType::Spot)
				{
					const double inner = std::cos(mrpt::DEG2RAD(l.spot_inner_cutoff_deg));
					const double outer = std::cos(mrpt::DEG2RAD(l.spot_outer_cutoff_deg));
					const double theta = -dot(ray.dir, l.direction.cast<double>());
					attenuation *= std::clamp((theta - outer) / (inner - outer), 0.0, 1.0);
				}
			}
			const double e = attenuation * l.diffuse * dot(ray.dir, normal);
			if (e <= 0 || scene_.shadowCasters.castRay(ray))
			{
				continue;
			}
			total[0] += static_cast<float>(e * l.color.R);
			total[1] += static_cast<float>(e * l.color.G);
			total[2] += static_cast<float>(e * l.color.B);
		}
		return total;
	}
};
}  // namespace

CIrradianceVolume::Ptr mvsim_bake_light::bake(
	const mrpt::viz::Viewport& viewport, const BakeOptions& options)
{
	ASSERTMSG_(options.step > 0, "The distance between probes must be positive");
	ASSERTMSG_(options.rays > 0 && options.bounces >= 0, "Invalid number of rays or bounces");
	ASSERTMSG_(options.maxNoise > 0, "The maximum noise must be positive");

	BakeScene scene;
	scene.lights = viewport.lightParameters().lights;
	SceneCollector collector(scene);
	for (const auto& obj : viewport)
	{
		if (obj)
		{
			collector.add(*obj, Matrix44::Identity());
		}
	}
	scene.rays.build();
	scene.shadowCasters.build();
	if (options.log)
	{
		options.log(
			mrpt::format("%zu triangles, %zu lights", scene.surfaces.size(), scene.lights.size()));
	}
	return Baker(scene, options).run();
}

#endif
