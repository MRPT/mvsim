/*+-------------------------------------------------------------------------+
  |                       Multiblock simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <box2d/b2_fixture.h>
#include <box2d/b2_friction_joint.h>
#include <box2d/b2_polygon_shape.h>
#include <box2d/b2_world.h>
#include <mrpt/img/TColor.h>
#include <mrpt/math/TPolygon2D.h>
#include <mrpt/poses/CPose2D.h>
#include <mrpt/typemeta/TEnumType.h>
#include <mrpt/viz/CSetOfLines.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/CSetOfTexturedTriangles.h>
#include <mvsim/ClassFactory.h>
#include <mvsim/Sensors/SensorBase.h>
#include <mvsim/Simulable.h>
#include <mvsim/TParameterDefinitions.h>
#include <mvsim/VisualObject.h>
#include <mvsim/basic_types.h>

#include <cmath>
#include <mutex>
#include <optional>

namespace mvsim
{
/** Geometry types for usage within the optional <geometry> XML tag of blocks \sa Block
 * \ingroup mvsim_simulator_module
 */
enum class GeometryType : int32_t
{
	Invalid = -1,
	// ----------------
	Cylinder = 0,
	Sphere,
	Box,
	Ramp,
	SemiCylinderBump,
};

/** A non-vehicle "actor" for the simulation, typically obstacle blocks.
 * \ingroup mvsim_simulator_module
 */
class Block : public CVisualObject, public Simulable
{
   public:
	using Ptr = std::shared_ptr<Block>;

	/** Class factory: Creates a block from XML description of type
	 * "<block>...</block>".  */
	static Ptr factory(World* parent, const rapidxml::xml_node<char>* xml_node);
	/// \overload
	static Ptr factory(World* parent, const std::string& xml_text);

	/** Register a new class of blocks from XML description of type
	 * "<block:class name='name'>...</block:class>".  */
	static void register_block_class(const World& parent, const rapidxml::xml_node<char>* xml_node);

	// ------- Interface with "World" ------
	virtual void simul_pre_timestep(const TSimulContext& context) override;
	virtual void simul_post_timestep(const TSimulContext& context) override;
	virtual void apply_force(
		const mrpt::math::TVector2D& force,
		const mrpt::math::TPoint2D& applyPoint = mrpt::math::TPoint2D(0, 0)) override;

	/** Create bodies, fixtures, etc. for the dynamical simulation. May be
	 * overrided by derived classes */
	virtual void create_multibody_system(b2World& world);

	/** Get (an approximation of) the max radius of the block, from its point of
	 * reference (in meters) */
	virtual double getMaxBlockRadius() const { return maxRadius_; }

	/** Get the block mass */
	virtual double getMass() const { return mass_; }
	b2Body* getBox2DBlockBody() { return b2dBody_; }
	mrpt::math::TPoint2D getBlockCenterOfMass() const
	{
		return block_com_;
	}  //!< In local coordinates

	/** Get the 2D shape of the block, as set from the config file (only used
	 * for collision detection) */
	const mrpt::math::TPolygon2D& blockShape() const { return block_poly_; }

	void blockShape(const mrpt::math::TPolygon2D& p)
	{
		block_poly_ = p;
		updateMaxRadiusFromPoly();
		gl_block_.reset();	// regenerate 3D view
	}

	/** Set the block index in the World */
	void setBlockIndex(size_t idx) { blockIndex_ = idx; }

	/** Type of the `<geometry>` tag, if any (GeometryType::Invalid
	 * otherwise). \sa geometryRadius(), geometryLength(), geometryLx(),
	 * geometryLy(), geometryLz(), geometryVertexCount() */
	GeometryType geometryType() const { return geomParams_.type; }
	float geometryRadius() const { return geomParams_.radius; }
	float geometryLength() const { return geomParams_.length; }
	float geometryLx() const { return geomParams_.lx; }
	float geometryLy() const { return geomParams_.ly; }
	float geometryLz() const { return geomParams_.lz; }
	/** Number of sides of the polygons of curved geometries (cylinder, sphere,
	 * semi_cylinder_bump) */
	int geometryVertexCount() const { return geomParams_.vertex_count; }
	/** Get the block index in the World */
	size_t getBlockIndex() const { return blockIndex_; }

	Block(World* parent);

	double ground_friction() const { return groundFriction_; }
	void ground_friction(double newValue) { groundFriction_ = newValue; }

	double mass() const { return mass_; }
	void mass(double newValue) { mass_ = newValue; }

	bool isStatic() const;
	void setIsStatic(bool b);

	const mrpt::img::TColor block_color() const { return block_color_; }
	void block_color(const mrpt::img::TColor& c)
	{
		block_color_ = c;
		gl_block_.reset();	// regenerate 3D view
	}

	double block_z_min() const { return block_z_min_; }
	double block_z_max() const { return block_z_max_; }
	void block_z_min(double v)
	{
		block_z_min_ = v;
		gl_block_.reset();	// regenerate 3D view
	}
	void block_z_max(double v)
	{
		block_z_max_ = v;
		gl_block_.reset();	// regenerate 3D view
	}

	/// Per-instance (x,y,z) scale override of the visual model, if set.
	std::optional<mrpt::math::TPoint3D> visual_scale() const
	{
		if (std::isnan(visual_scale_.x) || std::isnan(visual_scale_.y) ||
			std::isnan(visual_scale_.z))
		{
			return {};
		}
		return visual_scale_;
	}
	void visual_scale(const mrpt::math::TPoint3D& v)
	{
		visual_scale_ = v;
		gl_block_.reset();	// regenerate 3D view
	}
	void visual_scale(double v) { visual_scale({v, v, v}); }

	/// returns true if none of the min/max block z limits has been set
	/// explicitly yet. Used while parsing the shape_from_visual tag.
	bool default_block_z_min_max() const;

	CVisualObject* meAsCVisualObject() override { return this; }

	std::optional<float> getElevationAt(const mrpt::math::TPoint2D& worldXY) const override;

	/** If true, this block is rendered, so 3D lidars and cameras see it, but
	 * 2D (Box2D-based) sensors don't. It neither collides nor acts as terrain
	 * elevation. */
	bool isIntangible() const { return intangible_; }

	void destroyBox2DBodies(b2World& world) override
	{
		friction_joints_.clear();  // destroyed with the body
		Simulable::destroyBox2DBodies(world);
	}

   protected:
	virtual void internalGuiUpdate(
		const mrpt::optional_ref<mrpt::viz::Scene>& viz,
		const mrpt::optional_ref<mrpt::viz::Scene>& physical, bool childrenOnly) override;

	/** user-supplied index number: must be set/get'ed with setblockIndex()
	 * getblockIndex() (default=0) */
	size_t blockIndex_ = 0;

	std::vector<b2FrictionJoint*> friction_joints_;

	// Block info:
	double mass_ = 30.0;
	bool isStatic_ = false;
	mrpt::math::TPolygon2D block_poly_;

	/// Automatically computed from block_poly_ upon each change via
	/// updateMaxRadiusFromPoly()
	double maxRadius_;

	double block_z_min_ = std::numeric_limits<double>::quiet_NaN(),
		   block_z_max_ = std::numeric_limits<double>::quiet_NaN();

	mrpt::img::TColor block_color_{0x00, 0x00, 0xff};
	mrpt::math::TPoint2D block_com_{.0, .0};  //!< In local coordinates

	/** Optional texture image file. Visual only: neither the physics nor the
	 * ray tracer of mvsim-dataset-gen use it. */
	std::string textureFileName_;
	double textureSizeX_ = 1.0;	 //!< Meters per texture repeat along U
	double textureSizeY_ = 1.0;	 //!< Meters per texture repeat along V

	/** Optional textures of the top and bottom faces of boxes, cylinders and
	 * prisms, instead of `textureFileName_` (which they require); cleared at
	 * load time for other geometries. Sizes of 0: those of the main texture. */
	std::string textureTopFileName_;
	double textureTopSizeX_ = 0;
	double textureTopSizeY_ = 0;
	std::string textureBottomFileName_;
	double textureBottomSizeX_ = 0;
	double textureBottomSizeY_ = 0;

	/** Optional normal maps of the textures above (OpenGL convention: green
	 * points to the image top), tiled as their texture. */
	std::string normalMapFileName_;
	std::string normalMapTopFileName_;
	std::string normalMapBottomFileName_;

	double lateral_friction_ = 0.5;	 //!< Default: 0.5
	double groundFriction_ = 0.5;  //!< Default: 0.5
	double restitution_ = 0.01;	 //!< Default: 0.01

	/** Damping ("c" viscous friction coefficient) for linear velocities of the chassis on world */
	float linear_damping_ = 0.1;

	/** Damping ("c" viscous friction coefficient) for angular velocities of the chassis on world */
	float angular_damping_ = 0.1;

	/** If intangible, a block is rendered, so 3D lidars and cameras see it,
	 * but it neither collides nor acts as terrain elevation (e.g. branches a
	 * robot can push through). 2D (Box2D-based) sensors don't see it. */
	bool intangible_ = false;

	/** Per-instance visual scale override, per axis (x,y,z). If NaN, uses the
	 * scale from the visual model definition */
	mrpt::math::TPoint3D visual_scale_ = {
		std::numeric_limits<double>::quiet_NaN(), std::numeric_limits<double>::quiet_NaN(),
		std::numeric_limits<double>::quiet_NaN()};

	const TParameterDefinitions params_ = {
		{"mass", {"%lf", &mass_}},
		{"zmin", {"%lf", &block_z_min_}},
		{"zmax", {"%lf", &block_z_max_}},
		{"ground_friction", {"%lf", &groundFriction_}},
		{"lateral_friction", {"%lf", &lateral_friction_}},
		{"restitution", {"%lf", &restitution_}},
		{"color", {"%color", &block_color_}},
		{"intangible", {"%bool", &intangible_}},
		{"static", {"%bool", &isStatic_}},
		{"visual_scale", {"%scale3d", &visual_scale_}},
		{"linear_damping", {"%f", &linear_damping_}},
		{"angular_damping", {"%f", &angular_damping_}},
		{"texture", {"%s", &textureFileName_}},
		{"texture_size_x", {"%lf", &textureSizeX_}},
		{"texture_size_y", {"%lf", &textureSizeY_}},
		{"texture_top", {"%s", &textureTopFileName_}},
		{"texture_top_size_x", {"%lf", &textureTopSizeX_}},
		{"texture_top_size_y", {"%lf", &textureTopSizeY_}},
		{"texture_bottom", {"%s", &textureBottomFileName_}},
		{"texture_bottom_size_x", {"%lf", &textureBottomSizeX_}},
		{"texture_bottom_size_y", {"%lf", &textureBottomSizeY_}},
		{"normal_map", {"%s", &normalMapFileName_}},
		{"normal_map_top", {"%s", &normalMapTopFileName_}},
		{"normal_map_bottom", {"%s", &normalMapBottomFileName_}}
		//
	};

	void updateMaxRadiusFromPoly();

	// Box2D elements:
	b2Fixture* fixture_block_;

   private:
	void internal_internalGuiUpdate_forces(mrpt::viz::Scene& scene);

	void internal_parseGeometry(const rapidxml::xml_node<char>& xml_geom_node);

	/** Adds the visual model of a <geometry> tag. With a texture, it is
	 * replaced by its textured version when first rendered, but the
	 * collision shape still comes from the untextured one, so textures never
	 * change the physics. */
	void addGeometryVisual(
		const mrpt::viz::CVisualObject::Ptr& glModel, const mrpt::poses::CPose3D& modelPose = {});

	/** The textured triangles of this block geometry (or prism, if it has
	 * no <geometry>): one object per texture image, or none if it has no
	 * texture. */
	std::vector<mrpt::viz::CVisualObject::Ptr> createTexturedVisual() const;

	/** With a texture: the group with the untextured <geometry> model, until
	 * it is replaced by the textured one (only if it is ever rendered, so the
	 * texture file is not read otherwise). */
	mrpt::viz::CSetOfObjects::Ptr glGeometryGroup_;

	/// Params for the <geometry> XML tag:
	struct GeometryParams
	{
		GeometryParams() = default;

		std::string typeStr;  // cylinder, sphere, etc.
		GeometryType type = GeometryType::Invalid;

		float radius = 0;
		float length = 0, lx = 0, ly = 0, lz = 0;
		int vertex_count = 0;

		const TParameterDefinitions params = {
			{"type", {"%s", &typeStr}},
			{"radius", {"%f", &radius}},
			{"length", {"%f", &length}},
			{"lx", {"%f", &lx}},
			{"ly", {"%f", &ly}},
			{"lz", {"%f", &lz}},
			{"vertex_count", {"%i", &vertex_count}},
		};
	};

	GeometryParams geomParams_;

	mrpt::viz::CSetOfObjects::Ptr gl_block_;
	mrpt::viz::CSetOfLines::Ptr gl_forces_;
	std::mutex force_segments_for_rendering_cs_;
	std::vector<mrpt::math::TSegment3D> force_segments_for_rendering_;

};	// end Block

/** An invisible block which can be used as an auxiliary anchor object.
 * \ingroup mvsim_simulator_module
 *
 */
class DummyInvisibleBlock : public CVisualObject, public Simulable
{
   public:
	using Ptr = std::shared_ptr<DummyInvisibleBlock>;

	DummyInvisibleBlock(World* parent);

	/** Class factory: Creates a block from XML description of type
	 * "<block>...</block>".  */
	static Ptr factory(World* parent, const rapidxml::xml_node<char>* xml_node);
	/// \overload
	static Ptr factory(World* parent, const std::string& xml_text);

	// ------- Interface with "World" ------
	virtual void simul_pre_timestep(const TSimulContext& context) override
	{
		Simulable::simul_pre_timestep(context);
		for (auto& s : sensors_)
		{
			s->simul_pre_timestep(context);
		}
	}
	virtual void simul_post_timestep(const TSimulContext& context) override
	{
		Simulable::simul_post_timestep(context);
		for (auto& s : sensors_)
		{
			s->simul_post_timestep(context);
		}
	}

	virtual void apply_force(
		[[maybe_unused]] const mrpt::math::TVector2D& force,
		[[maybe_unused]] const mrpt::math::TPoint2D& applyPoint) override
	{
	}

	virtual void create_multibody_system(b2World&) {}

	virtual double getMaxBlockRadius() const { return 0; }

	/** Get the block mass */
	virtual double getMass() const { return 0; }

	void add_sensor(const SensorBase::Ptr& sensor) { sensors_.push_back(sensor); }
	const TListSensors& getSensors() const { return sensors_; }

   protected:
	void internalGuiUpdate(
		const mrpt::optional_ref<mrpt::viz::Scene>& viz,
		const mrpt::optional_ref<mrpt::viz::Scene>& physical,
		[[maybe_unused]] bool childrenOnly) override;

	void registerOnServer(mvsim::Client& c) override
	{
		// register myself, and my children objects:
		Simulable::registerOnServer(c);
		for (auto& sensor : sensors_)
		{
			sensor->registerOnServer(c);
		}
	}

   private:
	TListSensors sensors_;	//!< Sensors aboard

};	// end Block

}  // namespace mvsim

// TTypeEnum macros:
MRPT_ENUM_TYPE_BEGIN_NAMESPACE(mvsim, mvsim::GeometryType)
MRPT_FILL_ENUM_CUSTOM_NAME(GeometryType::Cylinder, "cylinder");
MRPT_FILL_ENUM_CUSTOM_NAME(GeometryType::Sphere, "sphere");
MRPT_FILL_ENUM_CUSTOM_NAME(GeometryType::Box, "box");
MRPT_FILL_ENUM_CUSTOM_NAME(GeometryType::Ramp, "ramp");
MRPT_FILL_ENUM_CUSTOM_NAME(GeometryType::SemiCylinderBump, "semi_cylinder_bump");
MRPT_ENUM_TYPE_END()
