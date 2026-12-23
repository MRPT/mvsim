/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/io/vector_loadsave.h>
#include <mrpt/maps/CSimplePointsMap.h>
#include <mrpt/version.h>
#include <mrpt/viz/CVisualObject.h>	 // MRPT_VIZ_HAS_DETAIL_MAPS
#include <mrpt/viz/Scene.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/ElevationMap.h>

#include <Eigen/Dense>	// asEigen()
#include <cmath>
#include <limits>
#include <rapidxml.hpp>

#include "../parse_utils.h"
#include "JointXMLnode.h"
#include "xml_utils.h"

using namespace rapidxml;
using namespace mvsim;
using namespace std;

namespace
{
/** Rotates an image by a multiple of 90 degrees (clockwise for positive
 * angles), swapping width and height when needed so no pixel is lost. */
mrpt::img::CImage rotateImageRightAngle(const mrpt::img::CImage& src, int angle_deg)
{
	const int w = static_cast<int>(src.getWidth());
	const int h = static_cast<int>(src.getHeight());
	const int nCh = static_cast<int>(src.channels());
	const bool swapDims = (angle_deg == 90 || angle_deg == -90);
	mrpt::img::CImage dst(swapDims ? h : w, swapDims ? w : h, src.channels());
	for (int y = 0; y < h; y++)
	{
		for (int x = 0; x < w; x++)
		{
			int dx = x;
			int dy = y;
			if (angle_deg == 90)
			{
				dx = h - 1 - y;
				dy = x;
			}
			else if (angle_deg == -90)
			{
				dx = y;
				dy = w - 1 - x;
			}
			else
			{
				dx = w - 1 - x;
				dy = h - 1 - y;
			}
			for (int c = 0; c < nCh; c++)
			{
				dst.at<uint8_t>(dx, dy, c) = src.at<uint8_t>(x, y, c);
			}
		}
	}
	return dst;
}

/** Rotates a tangent-space normal map as rotateImageRightAngle() does, and
 * also the normals encoded in it, so they keep their directions on the
 * surface. */
mrpt::img::CImage rotateNormalMapRightAngle(const mrpt::img::CImage& src, int angle_deg)
{
	if (!src.isColor())
	{
		throw std::runtime_error("[ElevationMap] ERROR: normal map image must be RGB");
	}
	if (angle_deg == 0)
	{
		return src;
	}
	mrpt::img::CImage im = rotateImageRightAngle(src, angle_deg);
	for (int row = 0; row < static_cast<int>(im.getHeight()); row++)
	{
		for (int col = 0; col < static_cast<int>(im.getWidth()); col++)
		{
			uint8_t& r = im.at<uint8_t>(col, row, 0);
			uint8_t& g = im.at<uint8_t>(col, row, 1);
			const uint8_t r0 = r;
			const uint8_t g0 = g;
			if (angle_deg == 90)
			{
				r = g0;
				g = 255 - r0;
			}
			else if (angle_deg == -90)
			{
				r = 255 - g0;
				g = r0;
			}
			else
			{
				r = 255 - r0;
				g = 255 - g0;
			}
		}
	}
	return im;
}

#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
/** Orients a detail texture (or normal map) so it looks upright and
 * unmirrored from above (+X right, +Y up): CMesh lays image columns along +Y
 * and rows along +X, reversed if the texture extension along that axis is
 * negative. */
mrpt::img::CImage orientDetailImage(
	const mrpt::img::CImage& src, bool flipRows, bool flipCols, bool isNormalMap)
{
	mrpt::img::CImage im =
		isNormalMap ? rotateNormalMapRightAngle(src, 90) : rotateImageRightAngle(src, 90);
	if (flipRows)
	{
		im.flipVertical();
	}
	if (flipCols)
	{
		im.flipHorizontal();
	}
	if (isNormalMap && (flipRows || flipCols))
	{
		// Mirror the normals too:
		for (int row = 0; row < static_cast<int>(im.getHeight()); row++)
		{
			for (int col = 0; col < static_cast<int>(im.getWidth()); col++)
			{
				if (flipCols)
				{
					uint8_t& r = im.at<uint8_t>(col, row, 0);
					r = 255 - r;
				}
				if (flipRows)
				{
					uint8_t& g = im.at<uint8_t>(col, row, 1);
					g = 255 - g;
				}
			}
		}
	}
	return im;
}

/** Encodes a linear color channel as sRGB. */
uint8_t linearToSrgb(uint8_t c)
{
	const double v = c / 255.0;
	const double s = v <= 0.0031308 ? 12.92 * v : 1.055 * std::pow(v, 1 / 2.4) - 0.055;
	return static_cast<uint8_t>(std::lround(255 * s));
}
#endif

mrpt::math::CMatrixFloat applyConvolution(
	const mrpt::math::CMatrixFloat& data, const mrpt::math::CMatrixDouble& kernel)
{
	// Dimensions of the data and kernel
	const size_t rows = data.rows();
	const size_t cols = data.cols();
	const size_t kernelSize = kernel.rows();
	const size_t kernelRadius = kernelSize / 2;

	// Ensure kernel is square and normalized
	ASSERT_EQUAL_(kernelSize, static_cast<size_t>(kernel.cols()));

	ASSERTMSG_(std::abs(kernel.sum() - 1.0) < 5e-3, "Kernel must be normalized (sum to 1)");

	// Output matrix
	mrpt::math::CMatrixFloat result(rows, cols);

	// Apply convolution
	for (size_t i = 0; i < rows; ++i)
	{
		for (size_t j = 0; j < cols; ++j)
		{
			double sum = 0.0;

			// Convolution loop over kernel
			for (int ki = -kernelRadius; ki <= static_cast<int>(kernelRadius); ++ki)
			{
				for (int kj = -kernelRadius; kj <= static_cast<int>(kernelRadius); ++kj)
				{
					int ni = i + ki;
					int nj = j + kj;

					// Boundary check
					if (ni >= 0 && ni < static_cast<int>(rows) && nj >= 0 &&
						nj < static_cast<int>(cols))
					{
						sum += data(ni, nj) * kernel(ki + kernelRadius, kj + kernelRadius);
					}
				}
			}
			result(i, j) = sum;
		}
	}
	return result;
}
}  // namespace

ElevationMap::ElevationMap(World* parent, const rapidxml::xml_node<char>* root)
	: WorldElementBase(parent)
{
	ElevationMap::loadConfigFrom(root);
}

ElevationMap::~ElevationMap() {}
void ElevationMap::loadConfigFrom(const rapidxml::xml_node<char>* root)
{
	{
		JointXMLnode<> jnode;
		jnode.add(root);
		parseRayTracingTags(jnode);
	}

	// Other general params:
	TParameterDefinitions params;

	std::string sElevationImgFile;
	params["elevation_image"] = TParamEntry("%s", &sElevationImgFile);
	std::string sTextureImgFile;
	params["texture_image"] = TParamEntry("%s", &sTextureImgFile);
	int texture_rotate = 0;
	params["texture_image_rotate"] = TParamEntry("%i", &texture_rotate);
	std::string sNormalMapImgFile;
	params["normal_map_image"] = TParamEntry("%s", &sNormalMapImgFile);

	std::string sElevationMatrixData;
	params["elevation_data_matrix"] = TParamEntry("%s", &sElevationMatrixData);
	float elevation_data_matrix_scale = 1.0f;
	params["elevation_data_matrix_scale"] = TParamEntry("%f", &elevation_data_matrix_scale);

	std::string sDemTextFile;
	params["dem_xyzrgb_file"] = TParamEntry("%s", &sDemTextFile);

	mrpt::math::TPoint3Df dem_xyz_offset = {0, 0, 0};
	params["dem_offset_x"] = TParamEntry("%f", &dem_xyz_offset.x);
	params["dem_offset_y"] = TParamEntry("%f", &dem_xyz_offset.y);
	params["dem_offset_z"] = TParamEntry("%f", &dem_xyz_offset.z);

	double img_min_z = 0.0, img_max_z = 5.0;
	params["elevation_image_min_z"] = TParamEntry("%lf", &img_min_z);
	params["elevation_image_max_z"] = TParamEntry("%lf", &img_max_z);

	double corner_min_x = std::numeric_limits<double>::max();
	double corner_min_y = std::numeric_limits<double>::max();

	params["corner_min_x"] = TParamEntry("%lf", &corner_min_x);
	params["corner_min_y"] = TParamEntry("%lf", &corner_min_y);

	mrpt::img::TColor mesh_color(0xa0, 0xe0, 0xa0);
	params["mesh_color"] = TParamEntry("%color", &mesh_color);

	params["resolution"] = TParamEntry("%lf", &resolution_);
	params["texture_extension_x"] = TParamEntry("%lf", &textureExtensionX_);
	params["texture_extension_y"] = TParamEntry("%lf", &textureExtensionY_);

	std::string convolution_kernel_str;
	params["apply_kernel"] = TParamEntry("%s", &convolution_kernel_str);

	params["detail_texture"] = TParamEntry("%s", &detail_.image);
	params["detail_normal_map"] = TParamEntry("%s", &detail_.normalMap);
	params["detail_texture_size_x"] = TParamEntry("%lf", &detail_.sizeX);
	params["detail_texture_size_y"] = TParamEntry("%lf", &detail_.sizeY);

	parse_xmlnode_children_as_param(*root, params, world_->user_defined_variables());

	ASSERTMSG_(
		detail_.normalMap.empty() || !detail_.image.empty(),
		"[ElevationMap] <detail_normal_map> requires <detail_texture>");
	ASSERTMSG_(
		detail_.image.empty() || (detail_.sizeX > 0 && detail_.sizeY > 0),
		"[ElevationMap] <detail_texture_size_x> and <detail_texture_size_y> must be positive");

	// Load elevation data & (optional) image data:
	mrpt::math::CMatrixFloat elevation_data;
	std::optional<mrpt::img::CImage> mesh_image;
	std::optional<mrpt::img::CImage> normal_map_image;

	if (!sElevationImgFile.empty())
	{
		sElevationImgFile = world_->xmlPathToActualPath(sElevationImgFile);

		// Decoded from memory, which keeps the bit depth of 16-bit images
		// (loadFromFile() decodes them to 8 bits in MRPT <= 3.8.1):
		const auto encoded = mrpt::io::loadBinaryFile(sElevationImgFile);
		mrpt::img::CImage imgElev;
		if (!encoded || !imgElev.loadFromEncodedBuffer(
							encoded->data(), encoded->size(),
							mrpt::img::TImageChannels::CH_GRAY /*force load grayscale*/))
		{
			throw std::runtime_error(mrpt::format(
				"[ElevationMap] ERROR: Cannot read elevation image '%s'",
				sElevationImgFile.c_str()));
		}

		// Pixel values, then scaled from their [min,max] to [min_z,max_z]. 16-bit images
		// (e.g. real DEMs) keep their full resolution: 256 levels make visible steps.
		if (imgElev.getPixelDepth() == mrpt::img::PixelDepth::D16U)
		{
			const auto nRows = static_cast<int>(imgElev.getHeight());
			const auto nCols = static_cast<int>(imgElev.getWidth());
			elevation_data.resize(nRows, nCols);
			for (int r = 0; r < nRows; r++)
			{
				const auto* line = imgElev.ptrLine<uint16_t>(r);
				for (int c = 0; c < nCols; c++)
				{
					elevation_data(r, c) = static_cast<float>(line[c]);
				}
			}
		}
		else
		{
			imgElev.getAsMatrix(elevation_data);
		}
		ASSERT_(img_min_z != img_max_z);

		const double vmin = elevation_data.minCoeff();
		const double vmax = elevation_data.maxCoeff();
		mrpt::math::CMatrixFloat f = elevation_data;
		f -= vmin;
		// A constant image is flat at min_z:
		f *= vmax > vmin ? (img_max_z - img_min_z) / (vmax - vmin) : 0.0;
		mrpt::math::CMatrixFloat m(elevation_data.rows(), elevation_data.cols());
		m.setConstant(img_min_z);
		f += m;
		elevation_data = std::move(f);
	}
	else if (!sElevationMatrixData.empty())
	{
		sElevationMatrixData = mrpt::system::trim(sElevationMatrixData);

		std::stringstream sErrors;
		if (!elevation_data.fromMatlabStringFormat(sElevationMatrixData, sErrors))
		{
			THROW_EXCEPTION_FMT("Error parsing <elevation_data_matrix>: %s", sErrors.str().c_str());
		}

		elevation_data *= elevation_data_matrix_scale;
	}
	else
	{
		ASSERTMSG_(
			!sDemTextFile.empty(),
			"Either <elevation_image>, <elevation_data_matrix> or <dem_xyzrgb_file> must be "
			"provided");

		sDemTextFile = world_->xmlPathToActualPath(sDemTextFile);

		mrpt::math::CMatrixDouble data;
		data.loadFromTextFile(sDemTextFile);
		ASSERTMSG_(data.cols() == 6, "DEM txt file format error: expected 6 columns (x,y,z,r,g,b)");

		// Apply optional offset:
		data.col(0).array() += dem_xyz_offset.x;
		data.col(1).array() += dem_xyz_offset.y;
		data.col(2).array() += dem_xyz_offset.z;

		// Points from DEM geographic sources are not sorted, not even uniformly sampled.
		// Let's re-sample them:
		const double minx = data.col(0).minCoeff();
		const double maxx = data.col(0).maxCoeff();
		const double miny = data.col(1).minCoeff();
		const double maxy = data.col(1).maxCoeff();

		corner_min_x = minx;
		corner_min_y = miny;

		const auto nx = static_cast<unsigned int>(std::ceil((maxx - minx) / resolution_));
		const auto ny = static_cast<unsigned int>(std::ceil((maxy - miny) / resolution_));

		parent()->logFmt(
			mrpt::system::LVL_DEBUG,
			"[ElevationMap] Loaded %u points, min_corner=(%lf,%lf), max_corner=(%lf,%lf), "
			"cells=(%u,%u)",
			static_cast<unsigned>(data.rows()), minx, miny, maxx, maxy, nx, ny);

		// Store points in a map for using it as a KD-tree:
		// (this could be avoided writing a custom adaptor for nanoflann, but I don't
		//  have time for it now)
		mrpt::maps::CSimplePointsMap pts;
		pts.reserve(data.rows());
		// Insert points wrt the min. corner, to ensure accuracy with float's instead of double's:
		for (int i = 0; i < data.rows(); i++)
			pts.insertPoint(data(i, 0) - minx, data(i, 1) - miny, data(i, 2));

		pts.kdTreeEnsureIndexBuilt2D();	 // 2D queries, not 3D!
		elevation_data.resize(nx, ny);

		// Image data: rows=>+X in the world; cols=>+Y in the world
		// So we access image like: mesh_image(col,row)=>(cy,cx)
		mesh_image.emplace();
		mesh_image->resize(ny, nx, mrpt::img::CH_RGB);

		for (unsigned int cx = 0; cx < nx; cx++)
		{
			const float lx = (0.5f + cx) * resolution_;
			for (unsigned int cy = 0; cy < ny; cy++)
			{
				const float ly = (0.5f + cy) * resolution_;
				float closestSqrErr = 0;
				const auto idxPt = pts.kdTreeClosestPoint2D(lx, ly, closestSqrErr);
				// Store data in the cell:
				elevation_data(cx, cy) = data(idxPt, 2 /*z*/);
				const uint8_t R = data(idxPt, 3);
				const uint8_t G = data(idxPt, 4);
				const uint8_t B = data(idxPt, 5);
				// Copy the color (MRPT images are RGB):
				auto* dest = &mesh_image->ptrLine<uint8_t>(cx)[3 * cy];
				*dest++ = R;
				*dest++ = G;
				*dest++ = B;
			}
		}

	}  // end resample DEM geographic data

	// Load texture (if not defined already above):
	if (!mesh_image && !sTextureImgFile.empty())
	{
		mesh_image = world_->getTextureImage(sTextureImgFile);

		// Apply rotation:
		switch (texture_rotate)
		{
			case 0:
				break;
			case 90:
			case -90:
			case 180:
			case -180:
				mesh_image = rotateImageRightAngle(*mesh_image, texture_rotate);
				break;
			default:
				THROW_EXCEPTION("texture_image_rotate can only be: 0, 90, -90, 180");
		}
	}

	// Optional normal map for the texture image, rotated as the texture:
	if (mesh_image && !sTextureImgFile.empty() && !sNormalMapImgFile.empty())
	{
		normal_map_image =
			rotateNormalMapRightAngle(world_->getTextureImage(sNormalMapImgFile), texture_rotate);
	}

	// Optional height filtering:
	if (!convolution_kernel_str.empty())
	{
		mrpt::math::CMatrixDouble kernel;
		std::stringstream ss(mvsim::trim(convolution_kernel_str));
		try
		{
			kernel.loadFromTextFile(ss);
			ASSERT_(kernel.cols() == kernel.rows());
			ASSERT_(kernel.cols() > 1);
		}
		catch (const std::exception& e)
		{
			THROW_EXCEPTION_FMT(
				"Error parsing kernel as matrix: '%s'.\nError: %s", convolution_kernel_str.c_str(),
				e.what());
		}

		parent()->logFmt(
			mrpt::system::LVL_DEBUG, "[ElevationMap] Applying filtering convolution filter %ux%u",
			static_cast<unsigned>(kernel.rows()), static_cast<unsigned>(kernel.cols()));

		elevation_data = applyConvolution(elevation_data, kernel);

	}  // end apply convolution kernel

	// Extension: X,Y
	const double LX = (elevation_data.rows() - 1) * resolution_;
	const double LY = (elevation_data.cols() - 1) * resolution_;

	if (corner_min_x == std::numeric_limits<double>::max())
	{
		corner_min_x = -0.5 * LX;
	}
	if (corner_min_y == std::numeric_limits<double>::max())
	{
		corner_min_y = -0.5 * LY;
	}

	// Propose to the "world" to use this coordinates as reference
	// for opengl to work with very large coordinates (e.g. UTM)
	// Do only if strictly necessary. TODO: box2d fixtures for collisions need translation too!
	if (std::abs(corner_min_x) > 1e6f)
	{
		parent()->worldRenderOffsetPropose({-corner_min_x, -corner_min_y, .0});
	}

	// Save copy for calcs:
	meshCacheZ_ = elevation_data;
	meshMinX_ = corner_min_x;
	meshMinY_ = corner_min_y;
	meshMaxX_ = corner_min_x + LX;
	meshMaxY_ = corner_min_y + LY;

	// Build mesh:
	gl_mesh_ = mrpt::viz::CMesh::Create();
	gl_mesh_->enableTransparency(false);
	// Smooth (not blocky) texture close to the camera:
	gl_mesh_->enableTextureLinearInterpolation(true);

#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
	// The detail texture modulates the main one: without one, use the mesh
	// color, sRGB-encoded as textures are (unlike vertex colors), so it looks
	// the same.
	if (!mesh_image && !detail_.image.empty())
	{
		mesh_image.emplace(1, 1, mrpt::img::CH_RGB);
		mesh_image->setPixel(
			{0, 0}, mrpt::img::TColor(
						linearToSrgb(mesh_color.R), linearToSrgb(mesh_color.G),
						linearToSrgb(mesh_color.B)));
	}
#endif

	if (mesh_image)
	{
		gl_mesh_->assignImageAndZ(*mesh_image, elevation_data);
		gl_mesh_->setMeshTextureExtension(textureExtensionX_, textureExtensionY_);
		if (normal_map_image)
		{
			gl_mesh_->assignNormalMap(*normal_map_image);
		}
	}
	else
	{
		gl_mesh_->setZ(elevation_data);
		gl_mesh_->setColor_u8(mesh_color);
	}

	gl_mesh_->setGridLimits(corner_min_x, corner_min_x + LX, corner_min_y, corner_min_y + LY);

	if (!detail_.image.empty())
	{
#if defined(MRPT_VIZ_HAS_DETAIL_MAPS)
		// Oriented images, cached and shared by all the terrains using them:
		const bool flipRows = textureExtensionX_ < 0;
		const bool flipCols = textureExtensionY_ < 0;
		const auto oriented = [&](const std::string& file, bool isNormalMap)
		{
			return world_->getTextureImage(
				file,
				mrpt::format(
					"terrain_detail_%s_%d_%d", isNormalMap ? "normal" : "color", flipRows,
					flipCols),
				[&](const mrpt::img::CImage& im)
				{ return orientDetailImage(im, flipRows, flipCols, isNormalMap); });
		};
		gl_mesh_->assignDetailMap(oriented(detail_.image, false), detailUVScale());
		if (!detail_.normalMap.empty())
		{
			gl_mesh_->assignDetailNormalMap(oriented(detail_.normalMap, true));
		}
#else
		world_->logStr(
			mrpt::system::LVL_WARN,
			"[ElevationMap] <detail_texture> is ignored: it needs an MRPT version with detail "
			"maps (MRPT_VIZ_HAS_DETAIL_MAPS)");
#endif
	}
}

mrpt::math::TPoint2Df ElevationMap::detailUVScale() const
{
	// Meters covered by the main texture coordinates from 0 to 1, as in CMesh
	// (negative extensions reverse them, compensated in orientDetailImage()):
	const double mainX =
		textureExtensionX_ != 0 ? std::abs(textureExtensionX_) : meshMaxX_ - meshMinX_;
	const double mainY =
		textureExtensionY_ != 0 ? std::abs(textureExtensionY_) : meshMaxY_ - meshMinY_;
	return {static_cast<float>(mainY / detail_.sizeY), static_cast<float>(mainX / detail_.sizeX)};
}

void ElevationMap::internalGuiUpdate(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	const mrpt::optional_ref<mrpt::viz::Scene>& physical, [[maybe_unused]] bool childrenOnly)
{
	ASSERTMSG_(
		gl_mesh_,
		"ERROR: Can't render Mesh before loading it! Have you called "
		"loadConfigFrom() first?");

	// 1st time call?? -> Create objects
	if (firstSceneRendering_ && viz && physical)
	{
		firstSceneRendering_ = false;
		gl_mesh_->setPose(parent()->applyWorldRenderOffset(mrpt::poses::CPose3D::Identity()));

		insertIntoScene(viz->get(), gl_mesh_);
		insertIntoScene(physical->get(), gl_mesh_);
	}
}

void ElevationMap::simul_pre_timestep([[maybe_unused]] const TSimulContext& context)
{
	// Nothing special to do.
	// Since Sep-2024, this functionality has moved to
	// World::internal_simul_pre_step_terrain_elevation()
}

void ElevationMap::simul_post_timestep(const TSimulContext& context)
{
	Simulable::simul_post_timestep(context);

	// TODO: Think if this is still applicable:
	// Save all elements positions in prestep, then here scale their
	// movements * cos(angle)
}

namespace
{
double calcz(
	const mrpt::math::TPoint3D& p1, const mrpt::math::TPoint3D& p2, const mrpt::math::TPoint3D& p3,
	double x, double y)
{
	const double det = (p2.x - p3.x) * (p1.y - p3.y) +	//
					   (p3.y - p2.y) * (p1.x - p3.x);
	ASSERT_(det != 0.0);

	const double l1 = ((p2.x - p3.x) * (y - p3.y) + (p3.y - p2.y) * (x - p3.x)) / det;
	const double l2 = ((p3.x - p1.x) * (y - p3.y) + (p1.y - p3.y) * (x - p3.x)) / det;
	const double l3 = 1.0 - l1 - l2;

	return l1 * p1.z + l2 * p2.z + l3 * p3.z;
}
}  // namespace

std::optional<mrpt::math::TBoundingBox> ElevationMap::elevationBoundingBox() const
{
	return mrpt::math::TBoundingBox({meshMinX_, meshMinY_, .0}, {meshMaxX_, meshMaxY_, .0});
}

std::optional<float> ElevationMap::getElevationAt(const mrpt::math::TPoint2D& pt) const
{
	// mesh->getxMin();
	const double x0 = meshMinX_;
	const double y0 = meshMinY_;
	const double x1 = meshMaxX_;
	const double y1 = meshMaxY_;

	const size_t nCellsX = meshCacheZ_.rows();
	const size_t nCellsY = meshCacheZ_.cols();

	const double sCellX = (x1 - x0) / (nCellsX - 1);
	const double sCellY = (y1 - y0) / (nCellsY - 1);

	// Discretize:
	const int cx00 = ::floor((pt.x - x0) / sCellX);
	const int cy00 = ::floor((pt.y - y0) / sCellY);

	if (cx00 < 0 || cx00 >= int(nCellsX - 1) || cy00 < 0 || cy00 >= int(nCellsY - 1))  //
		return {};	// out of bounds!

	// Linear interpolation:
	const double z00 = meshCacheZ_(cx00, cy00);
	const double z01 = meshCacheZ_(cx00, cy00 + 1);
	const double z10 = meshCacheZ_(cx00 + 1, cy00);
	const double z11 = meshCacheZ_(cx00 + 1, cy00 + 1);

	//
	//   p01 ---- p11
	//    |        |
	//   p00 ---- p10
	//
	const mrpt::math::TPoint3D p00(.0, .0, z00);
	const mrpt::math::TPoint3D p01(.0, sCellY, z01);
	const mrpt::math::TPoint3D p10(sCellX, .0, z10);
	const mrpt::math::TPoint3D p11(sCellX, sCellY, z11);

	const double lx = pt.x - (x0 + cx00 * sCellX);
	const double ly = pt.y - (y0 + cy00 * sCellY);

	if (ly >= lx)
		return calcz(p00, p01, p11, lx, ly);
	else
		return calcz(p00, p10, p11, lx, ly);
}
