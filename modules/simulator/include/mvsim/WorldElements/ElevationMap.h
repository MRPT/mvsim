/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/img/CImage.h>
#include <mrpt/math/TPoint2D.h>
#include <mrpt/viz/CMesh.h>
#include <mvsim/WorldElements/WorldElementBase.h>

#include <string>
#include <vector>

namespace mvsim
{
/** Simulates a Digital Elevation Model (DEM) for a given terrain.
 *
 * Input data can be given from a fixed elevation matrix from the XML file,
 * an external image, etc. Refer to examples under mvsim_tutorials.
 *
 * \ingroup world_elements_module
 */
class ElevationMap : public WorldElementBase
{
	DECLARES_REGISTER_WORLD_ELEMENT(ElevationMap)
   public:
	ElevationMap(World* parent, const rapidxml::xml_node<char>* root);
	virtual ~ElevationMap();

	ElevationMap(const ElevationMap&) = delete;
	ElevationMap& operator=(const ElevationMap&) = delete;
	ElevationMap(ElevationMap&&) = delete;
	ElevationMap& operator=(ElevationMap&&) = delete;

	virtual void loadConfigFrom(const rapidxml::xml_node<char>* root) override;

	virtual void simul_pre_timestep(const TSimulContext& context) override;
	virtual void simul_post_timestep(const TSimulContext& context) override;

	std::optional<float> getElevationAt(const mrpt::math::TPoint2D& pt) const override;
	std::optional<mrpt::math::TBoundingBox> elevationBoundingBox() const override;
	bool isSolidGround() const override { return true; }

	/** Read-only access to the elevation grid, for exact (non-visual)
	 * consumers such as the offline ray tracer. `meshZ()(row,col)` gives
	 * the elevation at world point `(minX() + row*(maxX()-minX())/(rows-1),
	 * minY() + col*(maxY()-minY())/(cols-1))`, i.e. rows run along world X
	 * and columns along world Y; matches getElevationAt()'s own indexing. */
	const mrpt::math::CMatrixDouble& meshZ() const { return meshCacheZ_; }
	double meshMinX() const { return meshMinX_; }
	double meshMaxX() const { return meshMaxX_; }
	double meshMinY() const { return meshMinY_; }
	double meshMaxY() const { return meshMaxY_; }

	/** Optional detail texture (visual only): a small image tiled over the
	 * terrain that modulates its main texture (needs MRPT_VIZ_HAS_DETAIL_MAPS,
	 * otherwise it is ignored with a warning). */
	struct DetailTexture
	{
		std::string image;	//!< <detail_texture> image file (empty: none)
		std::string normalMap;	//!< <detail_normal_map> (optional)
		double sizeX = 1.0;	 //!< <detail_texture_size_x>: meters per repeat along world X
		double sizeY = 1.0;	 //!< <detail_texture_size_y>: meters per repeat along world Y
	};
	const DetailTexture& detailTexture() const { return detail_; }

	/** Scale from the main texture coordinates (u along world Y, v along world
	 * X, as mrpt::viz::CMesh lays them out) to those of the detail texture, so
	 * that each repeat of the detail covers its size in meters. */
	mrpt::math::TPoint2Df detailUVScale() const;

   protected:
	virtual void internalGuiUpdate(
		const mrpt::optional_ref<mrpt::viz::Scene>& viz,
		const mrpt::optional_ref<mrpt::viz::Scene>& physical, bool childrenOnly) override;

	/** This object holds both, the mesh data, and is in charge of 3D rendering.
	 */
	mrpt::viz::CMesh::Ptr gl_mesh_;
	bool firstSceneRendering_ = true;
	double resolution_ = 1.0f;

	double textureExtensionX_ = 0;	//!< 0=auto
	double textureExtensionY_ = 0;	//!< 0=auto

	DetailTexture detail_;

	/** A copy of elevation data in gl_mesh_. Coordinate order is (x,y) */
	mrpt::math::CMatrixDouble meshCacheZ_;
	double meshMinX_ = 0, meshMaxX_ = 0, meshMinY_ = 0, meshMaxY_ = 0;
};
}  // namespace mvsim
