/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/img/TColor.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/CSetOfTexturedTriangles.h>
#include <mvsim/WorldElements/WorldElementBase.h>

namespace mvsim
{
/** A horizontal plane, can be used as ground floor, etc.
 * \ingroup world_elements_module
 */
class HorizontalPlane : public WorldElementBase
{
	DECLARES_REGISTER_WORLD_ELEMENT(HorizontalPlane)
   public:
	HorizontalPlane(World* parent, const rapidxml::xml_node<char>* root);

	virtual void loadConfigFrom(const rapidxml::xml_node<char>* root) override;
	// ------- Interface with "World" ------
	void simul_pre_timestep(const TSimulContext& context) override;
	void simul_post_timestep(const TSimulContext& context) override;

	std::optional<float> getElevationAt(const mrpt::math::TPoint2D& worldXY) const override;
	std::optional<mrpt::math::TBoundingBox> elevationBoundingBox() const override;

	/** Read-only access to the plane's finite extent, for exact
	 * (non-visual) consumers such as the offline ray tracer. */
	float xMin() const { return x_min_; }
	float xMax() const { return x_max_; }
	float yMin() const { return y_min_; }
	float yMax() const { return y_max_; }
	float z() const { return z_; }

   protected:
	virtual void internalGuiUpdate(
		const mrpt::optional_ref<mrpt::viz::Scene>& viz,
		const mrpt::optional_ref<mrpt::viz::Scene>& physical, bool childrenOnly) override;

	float x_min_ = -10, x_max_ = 10, y_min_ = -10, y_max_ = 10;
	mrpt::img::TColor color_ = {0xa0, 0xa0, 0xa0, 0xff};
	bool enableShadows_ = true;

	/** If defined, it overrides the plain color in color_ */
	std::string textureFileName_;
	double textureSizeX_ = 1.0;
	double textureSizeY_ = 1.0;
	/** Optional normal map for the texture (OpenGL convention: green = up) */
	std::string normalMapFileName_;

	float z_ = .0f;
	std::string cull_faces_ = "NONE";
	/** The plane is drawn as a grid of cells of at most this size [m] (0: a
	 * single cell), and at most 256 cells per axis. */
	float gridCellSize_ = 10.0f;

	void notifySimulableSetPose(const mrpt::math::TPose3D& newPose) override;

	/** The plane pose and the world z of the plane, kept up to date with the
	 * object pose so elevation queries do not recompute them. */
	mrpt::poses::CPose3D cachedPose_;
	float cachedWorldZ_ = .0f;
	mutable std::shared_mutex cacheMtx_;
	void updateCachedPose(const mrpt::math::TPose3D& pose);

	/** Sets the plane extent from geodetic corners (see <geo_corner_sw>) */
	void setGeoreferencedCorners(const std::string& sw, const std::string& ne);
	bool georeferencedTexture_ = false;

	mrpt::viz::CSetOfTexturedTriangles::Ptr gl_plane_text_;
	mrpt::viz::CSetOfObjects::Ptr glGroup_;
};
}  // namespace mvsim
