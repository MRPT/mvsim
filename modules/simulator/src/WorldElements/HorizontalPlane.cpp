/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/system/filesystem.h>
#include <mrpt/topography/conversions.h>
#include <mrpt/version.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/HorizontalPlane.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <rapidxml.hpp>
#include <sstream>

#include "JointXMLnode.h"
#include "xml_utils.h"

using namespace rapidxml;
using namespace mvsim;
using namespace std;

HorizontalPlane::HorizontalPlane(World* parent, const rapidxml::xml_node<char>* root)
	: WorldElementBase(parent)
{
	// Create opengl object: in this class, we'll store most state data directly
	// in the mrpt::viz object.
	HorizontalPlane::loadConfigFrom(root);
}

void HorizontalPlane::loadConfigFrom(const rapidxml::xml_node<char>* root)
{
	if (!root) return;	// Assume defaults

	// Common setup for simulable objects:
	// -----------------------------------------------------------
	{
		ParseSimulableParams p;
		p.init_pose_mandatory = false;

		JointXMLnode<> jnode;
		jnode.add(root);
		parseSimulable(jnode, p);
	}

	TParameterDefinitions params;
	params["color"] = TParamEntry("%color", &color_);
	params["enable_shadows"] = TParamEntry("%bool", &enableShadows_);

	params["x_min"] = TParamEntry("%f", &x_min_);
	params["x_max"] = TParamEntry("%f", &x_max_);
	params["y_min"] = TParamEntry("%f", &y_min_);
	params["y_max"] = TParamEntry("%f", &y_max_);
	params["z"] = TParamEntry("%f", &z_);
	params["cull_face"] = TParamEntry("%s", &cull_faces_);

	params["texture"] = TParamEntry("%s", &textureFileName_);
	params["texture_size_x"] = TParamEntry("%lf", &textureSizeX_);
	params["texture_size_y"] = TParamEntry("%lf", &textureSizeY_);
	params["normal_map"] = TParamEntry("%s", &normalMapFileName_);
	params["grid_cell_size"] = TParamEntry("%f", &gridCellSize_);

	std::string geoCornerSW;
	std::string geoCornerNE;
	params["geo_corner_sw"] = TParamEntry("%s", &geoCornerSW);
	params["geo_corner_ne"] = TParamEntry("%s", &geoCornerNE);

	parse_xmlnode_children_as_param(*root, params, world_->user_defined_variables());

	if (!geoCornerSW.empty() || !geoCornerNE.empty())
	{
		setGeoreferencedCorners(geoCornerSW, geoCornerNE);
	}

	// The world z also depends on the plane z, parsed after the pose:
	updateCachedPose(getPose());
}

void HorizontalPlane::internalGuiUpdate(
	const mrpt::optional_ref<mrpt::viz::Scene>& viz,
	const mrpt::optional_ref<mrpt::viz::Scene>& physical, [[maybe_unused]] bool childrenOnly)
{
	using namespace mrpt::math;
	using namespace std::string_literals;

	if (!glGroup_) glGroup_ = mrpt::viz::CSetOfObjects::Create();

	// 1st call?
	if (!gl_plane_text_ && viz && physical)
	{
		// Images first: if one cannot be loaded, the next call tries again.
		const bool hasTexture = !textureFileName_.empty();
		mrpt::img::CImage texture;
		mrpt::img::CImage normalMap;
		if (hasTexture)
		{
			texture = world_->getTextureImage(textureFileName_);
			if (!normalMapFileName_.empty())
			{
				normalMap = world_->getTextureImage(normalMapFileName_);
			}
		}

		// Compute (U,V) texture coordinates. Seen from above, the image is
		// upright (its top towards +Y) and not mirrored, starting at
		// (x_min,y_min). The first image row is at v=0, so v decreases
		// towards +Y:
		const float u_min = 0;
		const float u_max = static_cast<float>((x_max_ - x_min_) / textureSizeX_);
		float v_min = 0;
		float v_max = static_cast<float>(-(y_max_ - y_min_) / textureSizeY_);
		if (georeferencedTexture_)
		{
			// The image covers the plane once: the same, shifted to [0,1]:
			v_min = -v_max;
			v_max = 0;
		}

		gl_plane_text_ = mrpt::viz::CSetOfTexturedTriangles::Create();
		gl_plane_text_->setName("HorizontalPlane_"s + getName());
		// Smooth (not blocky) texture close to the camera:
		gl_plane_text_->enableTextureLinearInterpolation(true);

		gl_plane_text_->enableLight(enableShadows_);

		// The plane is drawn as a grid of cells: very large triangles get
		// wrong shadows with some OpenGL implementations (e.g. Mesa's
		// software renderer). The texture coordinates are those of the
		// whole plane, so the grid does not show. At most kMaxCellsPerAxis
		// cells per axis, so that huge planes keep a bounded triangle count
		// (with larger cells).
		constexpr double kMaxCellsPerAxis = 256;
		bool capped = false;
		const auto cellCount = [&](float length)
		{
			const double cells = std::ceil(std::abs(length) / gridCellSize_);
			if (!(gridCellSize_ > 0) || !std::isfinite(cells) || cells <= 1)
			{
				return 1;
			}
			if (cells > kMaxCellsPerAxis)
			{
				capped = true;
				return static_cast<int>(kMaxCellsPerAxis);
			}
			return static_cast<int>(cells);
		};
		const int nx = cellCount(x_max_ - x_min_);
		const int ny = cellCount(y_max_ - y_min_);
		if (capped)
		{
			parent()->logFmt(
				mrpt::system::LVL_WARN,
				"[HorizontalPlane] '%s': more than %.0f cells of %.3f m per axis; drawn with %dx%d "
				"cells.",
				getName().c_str(), kMaxCellsPerAxis, gridCellSize_, nx, ny);
		}
		// Texture coordinates also without a texture, as for vertical planes.
		const auto vertex = [&](int ix, int iy)
		{
			const float fx = static_cast<float>(ix) / static_cast<float>(nx);
			const float fy = static_cast<float>(iy) / static_cast<float>(ny);
			mrpt::viz::TTriangle::Vertex v;
			v.xyzrgba.pt = {x_min_ + fx * (x_max_ - x_min_), y_min_ + fy * (y_max_ - y_min_), z_};
			v.uv = {u_min + fx * (u_max - u_min), v_min + fy * (v_max - v_min)};
			return v;
		};
		// White vertices with a texture, so it is not darkened:
		const auto vertexColor = hasTexture ? mrpt::img::TColor(0xff, 0xff, 0xff, 0xff) : color_;
		for (int ix = 0; ix < nx; ix++)
		{
			for (int iy = 0; iy < ny; iy++)
			{
				const auto c00 = vertex(ix, iy);
				const auto c10 = vertex(ix + 1, iy);
				const auto c11 = vertex(ix + 1, iy + 1);
				const auto c01 = vertex(ix, iy + 1);
				// Two triangles, counterclockwise seen from above:
				for (const auto& tri : {std::array{c00, c10, c11}, std::array{c00, c11, c01}})
				{
					mrpt::viz::CSetOfTexturedTriangles::TTriangle t;
					for (int i = 0; i < 3; i++)
					{
						t.vertices[i] = tri[i];
					}
					t.setColor(vertexColor);
					t.computeNormals();
					gl_plane_text_->insertTriangle(t);
				}
			}
		}

		if (hasTexture)
		{
			gl_plane_text_->assignImage(texture);

			if (!normalMapFileName_.empty())
			{
				gl_plane_text_->assignNormalMap(normalMap);
			}
		}

		gl_plane_text_->cullFaces(
			mrpt::typemeta::TEnumType<mrpt::viz::TCullFace>::name2value(cull_faces_));

		glGroup_->insert(gl_plane_text_);
		insertIntoScene(viz->get(), glGroup_);
		insertIntoScene(physical->get(), glGroup_);
	}

	// Update them:
	// If "viz" does not have a value, it's because we are already inside a
	// setPose() change event, so my caller already holds the mutex and we
	// don't need/can't acquire it again:
	const auto objectPoseOrg = viz.has_value() ? getPose() : getPoseNoLock();
	const auto objectPose = parent()->applyWorldRenderOffset(objectPoseOrg);

	glGroup_->setPose(objectPose);
}

void HorizontalPlane::simul_pre_timestep(const TSimulContext& context)
{
	Simulable::simul_pre_timestep(context);
}

void HorizontalPlane::simul_post_timestep(const TSimulContext& context)
{
	Simulable::simul_post_timestep(context);
}

std::optional<float> HorizontalPlane::getElevationAt(const mrpt::math::TPoint2D& worldXY) const
{
	std::shared_lock lck(cacheMtx_);

	const auto localPt =
		cachedPose_.inverseComposePoint(mrpt::math::TPoint3D(worldXY.x, worldXY.y, .0));

	if (localPt.x < x_min_ || localPt.x > x_max_ || localPt.y < y_min_ || localPt.y > y_max_)
	{
		// Out of the plane:
		return {};
	}
	return cachedWorldZ_;
}

std::optional<mrpt::math::TBoundingBox> HorizontalPlane::elevationBoundingBox() const
{
	std::shared_lock lck(cacheMtx_);

	auto bb = mrpt::math::TBoundingBox::PlusMinusInfinity();
	for (const double x : {x_min_, x_max_})
	{
		for (const double y : {y_min_, y_max_})
		{
			bb.updateWithPoint(cachedPose_.composePoint(mrpt::math::TPoint3D(x, y, z_)));
		}
	}
	return bb;
}

void HorizontalPlane::updateCachedPose(const mrpt::math::TPose3D& pose)
{
	std::unique_lock lck(cacheMtx_);
	cachedPose_ = mrpt::poses::CPose3D(pose);
	cachedWorldZ_ =
		static_cast<float>((cachedPose_ + mrpt::poses::CPose3D::FromTranslation(0, 0, z_)).z());
}

void HorizontalPlane::notifySimulableSetPose(const mrpt::math::TPose3D& newPose)
{
	updateCachedPose(newPose);
	WorldElementBase::notifySimulableSetPose(newPose);
}

void HorizontalPlane::setGeoreferencedCorners(const std::string& sw, const std::string& ne)
{
	const auto parseLatLon = [](const std::string& s, const char* name)
	{
		std::stringstream ss(s);
		double lat = 0;
		double lon = 0;
		ss >> lat >> lon;
		ASSERTMSG_(!ss.fail(), mrpt::format("<%s> must be 'latitude longitude' (degrees)", name));
		return std::make_pair(lat, lon);
	};
	const auto [latSW, lonSW] = parseLatLon(sw, "geo_corner_sw");
	const auto [latNE, lonNE] = parseLatLon(ne, "geo_corner_ne");

	const auto& g = world_->georeferenceOptions();
	ASSERTMSG_(
		!g.georefCoord.isClear(),
		"<geo_corner_sw>/<geo_corner_ne> require a world <georeference> tag, defined before "
		"this element");

	// The plane local frame is aligned with East-North, with its origin at the
	// south-west corner (kept in the pose, in double precision, since world
	// coordinates may be large, e.g. UTM), so a north-up image (e.g. an
	// orthophoto) covers exactly the rectangle between the corners:
	mrpt::math::TPose3D pose = getPose();
	double width = 0;
	double height = 0;
	if (g.world_is_utm)
	{
		// World coordinates are UTM coordinates:
		mrpt::math::TPoint2D cSW;
		mrpt::math::TPoint2D cNE;
		int zoneSW = 0;
		int zoneNE = 0;
		char band = 0;
		mrpt::topography::GeodeticToUTM(latSW, lonSW, cSW.x, cSW.y, zoneSW, band);
		mrpt::topography::GeodeticToUTM(latNE, lonNE, cNE.x, cNE.y, zoneNE, band);
		ASSERTMSG_(
			zoneSW == g.utm_zone && zoneNE == g.utm_zone,
			"<geo_corner_sw>/<geo_corner_ne> must be in the UTM zone of the world <georeference>");
		pose.x = cSW.x;
		pose.y = cSW.y;
		pose.yaw = 0;
		width = cNE.x - cSW.x;
		height = cNE.y - cSW.y;
	}
	else
	{
		mrpt::math::TPoint3D enuSW;
		mrpt::math::TPoint3D enuNE;
		mrpt::topography::geodeticToENU_WGS84(
			mrpt::topography::TGeodeticCoords(latSW, lonSW, g.georefCoord.height), enuSW,
			g.georefCoord);
		mrpt::topography::geodeticToENU_WGS84(
			mrpt::topography::TGeodeticCoords(latNE, lonNE, g.georefCoord.height), enuNE,
			g.georefCoord);
		// world = Rz(-world_to_enu_rotation) * ENU
		pose.yaw = -g.world_to_enu_rotation;
		pose.x = std::cos(pose.yaw) * enuSW.x - std::sin(pose.yaw) * enuSW.y;
		pose.y = std::sin(pose.yaw) * enuSW.x + std::cos(pose.yaw) * enuSW.y;
		width = enuNE.x - enuSW.x;
		height = enuNE.y - enuSW.y;
	}
	ASSERTMSG_(
		width > 0 && height > 0, "<geo_corner_ne> must be to the north-east of <geo_corner_sw>");

	x_min_ = 0;
	y_min_ = 0;
	x_max_ = static_cast<float>(width);
	y_max_ = static_cast<float>(height);
	// The texture image covers the whole plane once:
	textureSizeX_ = width;
	textureSizeY_ = height;
	georeferencedTexture_ = true;

	setPose(pose);
	updateCachedPose(getPose());
}
