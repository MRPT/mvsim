/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// Texture coordinates of vertical and horizontal planes, textured or plain
// (no GPU): every triangle must be wound outwards, have texture coordinates
// giving a shading tangent not parallel to its normal (MRPT falls back to
// (1,0,0) for degenerate ones, and lit faces along +-X then render black), in
// meters divided by the meters per texture repeat, with the image upright and
// not mirrored seen from outside and starting at the documented corner of
// each face.

#include <box2d/b2_body.h>
#include <box2d/b2_fixture.h>
#include <box2d/b2_world.h>
#include <mrpt/img/CImage.h>
#include <mrpt/system/filesystem.h>
#include <mrpt/viz/CSetOfTexturedTriangles.h>
#include <mrpt/viz/Scene.h>
#include <mvsim/World.h>
#include <mvsim/WorldElements/HorizontalPlane.h>
#include <mvsim/WorldElements/VerticalPlane.h>

#include <algorithm>
#include <cmath>
#include <exception>
#include <iostream>
#include <map>
#include <string>

#include "test_utils.h"

int g_failures = 0;

namespace
{
using mrpt::math::TPoint3Df;
using mrpt::math::TVector3Df;

// Meters per texture repeat: different along U and V to catch swapped axes.
constexpr float kSizeX = 0.5f;
constexpr float kSizeY = 2.0f;

std::string makeTexture()
{
	mrpt::img::CImage img(16, 16, mrpt::img::CH_RGB);
	img.filledRectangle({0, 0}, {15, 15}, mrpt::img::TColor(0x80, 0x80, 0x80));
	const auto file = mrpt::system::getTempFileName() + ".png";
	ASSERT_(img.saveToFile(file));
	return file;
}

// Walls along +Y, -X and a diagonal, thin and thick, plain and textured, all
// with a door and a window; a raised wall with a door, a window, windows past
// its top and its bottom, and one above it; and a textured floor:
std::string worldXml(const std::string& tex)
{
	const std::string sizes = mrpt::format(
		"<texture_size_x>%f</texture_size_x><texture_size_y>%f</texture_size_y>", kSizeX, kSizeY);
	const std::string texTag = "<texture>" + tex + "</texture>";
	const char* ends[] = {
		"<x0>6</x0><y0>-10</y0><x1>6</x1><y1>10</y1>", "<x0>5</x0><y0>3</y0><x1>-5</x1><y1>3</y1>",
		"<x0>-8</x0><y0>-2</y0><x1>-3</x1><y1>-8</y1>"};

	std::string xml = R"(<mvsim_world version="1.0">
<georeference><latitude>36.0</latitude><longitude>-2.0</longitude><height>0</height></georeference>)";
	for (const char* e : ends)
	{
		for (const char* thickness : {"", "<thickness>0.2</thickness>"})
		{
			for (const bool textured : {false, true})
			{
				xml += std::string("\n<element class=\"vertical_plane\">") + e +
					   "<z>0</z><height>3</height>" + thickness +
					   (textured ? texTag : "<color>#c0c0c0</color>") + sizes +
					   R"(<door position="0.3" width="1.0"/>
					   <window position="0.7" width="1.5" z_min="1.0" z_max="2.0"/></element>)";
			}
		}
	}
	xml += R"(
<element class="vertical_plane"><x0>-2</x0><y0>8</y0><x1>2</x1><y1>9</y1><z>1.2</z><height>1.7</height>
  <thickness>0.3</thickness>)" +
		   texTag + sizes + R"(<door position="0.3" width="0.8" z_max="1.2"/>
  <window position="0.7" width="1.0" z_min="0.5" z_max="1.3"/>
  <window position="0.06" width="0.3" z_min="1.0" z_max="2.5"/>
  <window position="0.16" width="0.2" z_min="2.0" z_max="2.5"/>
  <window position="0.9" width="0.4" z_min="-0.5" z_max="0.6"/></element>
<element class="horizontal_plane"><x_min>-3</x_min><y_min>1</y_min><x_max>5</x_max><y_max>4.5</y_max>
  <z>0.1</z><grid_cell_size>2</grid_cell_size>)" +
		   texTag + sizes + R"(</element>
<element class="horizontal_plane"><geo_corner_sw>35.9999 -2.0001</geo_corner_sw>
  <geo_corner_ne>36.0001 -1.9998</geo_corner_ne>)" +
		   texTag + R"(</element>
<element class="horizontal_plane"><x_min>-4</x_min><y_min>-9</y_min><x_max>23</x_max><y_max>3</y_max>
  <z>-0.2</z><color>#806040</color></element>
</mvsim_world>)";
	return xml;
}

/** Whether the tangent MRPT derives from the texture coordinates (or its
 * (1,0,0) fallback) is parallel to the triangle normal. */
bool degenerateTangent(const mrpt::viz::TTriangle& t)
{
	const auto& p0 = t.vertices[0].xyzrgba.pt;
	const auto e1 = t.vertices[1].xyzrgba.pt - p0;
	const auto e2 = t.vertices[2].xyzrgba.pt - p0;
	const float du1 = t.u(1) - t.u(0);
	const float dv1 = t.v(1) - t.v(0);
	const float du2 = t.u(2) - t.u(0);
	const float dv2 = t.v(2) - t.v(0);
	const float det = du1 * dv2 - du2 * dv1;
	TVector3Df tangent(1.0f, 0.0f, 0.0f);
	if (std::abs(det) > 1e-12f)
	{
		tangent = (e1 * dv2 - e2 * dv1) * (1.0f / det);
	}
	const auto n = e1.cross(e2);
	return n.cross(tangent).norm() < 1e-3 * n.norm() * tangent.norm();
}

/** Gradients of the texture coordinates (u,v) along the triangle plane. */
void uvGradients(const mrpt::viz::TTriangle& t, TVector3Df& gradU, TVector3Df& gradV)
{
	const auto& p0 = t.vertices[0].xyzrgba.pt;
	const auto e1 = t.vertices[1].xyzrgba.pt - p0;
	const auto e2 = t.vertices[2].xyzrgba.pt - p0;
	// grad = a e1 + b e2, with grad . e1 = d1 and grad . e2 = d2. In double
	// precision, since the determinant cancels out for long and thin triangles:
	const auto dot = [](const TVector3Df& a, const TVector3Df& b)
	{ return double(a.x) * b.x + double(a.y) * b.y + double(a.z) * b.z; };
	const double g11 = dot(e1, e1);
	const double g12 = dot(e1, e2);
	const double g22 = dot(e2, e2);
	const double det = g11 * g22 - g12 * g12;
	const auto grad = [&](double d1, double d2)
	{
		const double a = (g22 * d1 - g12 * d2) / det;
		const double b = (g11 * d2 - g12 * d1) / det;
		return TVector3Df(
			static_cast<float>(a * e1.x + b * e2.x), static_cast<float>(a * e1.y + b * e2.y),
			static_cast<float>(a * e1.z + b * e2.z));
	};
	gradU = grad(t.u(1) - t.u(0), t.u(2) - t.u(0));
	gradV = grad(t.v(1) - t.v(0), t.v(2) - t.v(0));
}

/** Expected outward normal and rightwards direction seen from outside of a
 * face, and the point where its texture starts (u=v=0). */
struct Expected
{
	std::string face;
	TVector3Df normal;
	TVector3Df right;
	TPoint3Df origin;
};

/** Expected values for a triangle of a wall, from its position. */
Expected expectedForWall(const mvsim::VerticalPlane& w, const mrpt::viz::TTriangle& t)
{
	const TPoint3Df p0(w.x0(), w.y0(), w.z());
	const TPoint3Df p1(w.x1(), w.y1(), w.z());
	const float len = (p1 - p0).norm();
	const TVector3Df d = (p1 - p0) * (1.0f / len);
	const TVector3Df left(-d.y, d.x, 0);  // Normal of the face on the left of p0->p1
	const TVector3Df up(0, 0, 1);
	const float halfT = 0.5f * w.thickness();

	// Centroid, its coordinates along the wall and towards its left, and the
	// span of the triangle along the wall:
	TPoint3Df c(0, 0, 0);
	float sMin = len;
	float sMax = 0;
	for (int i = 0; i < 3; i++)
	{
		const auto& p = t.vertices[i].xyzrgba.pt;
		c = c + p * (1.0f / 3);
		sMin = std::min(sMin, (p - p0).dot(d));
		sMax = std::max(sMax, (p - p0).dot(d));
	}
	const float s = (c - p0).dot(d);
	const float l = (c - p0).dot(left);
	const auto near = [](float a, float b) { return std::abs(a - b) < 1e-3f; };

	if (near(l, halfT))
	{
		return {"left face", left, d * -1.0f, p1 + left * halfT};
	}
	if (near(l, -halfT))
	{
		return {"right face", left * -1.0f, d, p0 - left * halfT};
	}
	if (near(c.z, w.z() + w.height()))
	{
		return {"top", up, d, p0 - left * halfT + up * w.height()};
	}
	for (const auto& o : w.openings())
	{
		const float o0 = o.position * len - 0.5f * o.width;
		const float o1 = o.position * len + 0.5f * o.width;
		if (sMin < o0 - 1e-3f || sMax > o1 + 1e-3f)
		{
			continue;
		}
		// Textures continue those of the wall: heights from its bottom,
		// lengths along it from p0:
		if (near(s, o0))
		{
			return {"left jamb", d, left, p0 + d * o0 - left * halfT};
		}
		if (near(s, o1))
		{
			return {"right jamb", d * -1.0f, left * -1.0f, p0 + d * o1 + left * halfT};
		}
		if (near(c.z, w.z() + o.z_max))
		{
			return {"lintel", up * -1.0f, d, p0 + left * halfT + up * o.z_max};
		}
		if (near(c.z, w.z() + o.z_min))
		{
			return {"sill", up, d, p0 - left * halfT + up * o.z_min};
		}
	}
	if (near(c.z, w.z()))
	{
		return {"bottom", up * -1.0f, d, p0 + left * halfT};
	}
	if (near(s, 0))
	{
		return {"start cap", d * -1.0f, left * -1.0f, p0 + left * halfT};
	}
	if (near(s, len))
	{
		return {"end cap", d, left, p1 - left * halfT};
	}
	return {"unknown", {0, 0, 0}, {0, 0, 0}, {0, 0, 0}};
}

/** Every triangle of a wall is within its height, none of its two faces
 * covers an opening (whose heights are above the wall base), and there is
 * nothing at the wall base under openings that reach it, such as doors: it
 * would be coplanar with the floor. */
bool checkOpeningsCut(const mrpt::viz::CSetOfTexturedTriangles& obj, const mvsim::VerticalPlane& w)
{
	const TPoint3Df p0(w.x0(), w.y0(), w.z());
	const TPoint3Df p1(w.x1(), w.y1(), w.z());
	const float len = (p1 - p0).norm();
	const TVector3Df d = (p1 - p0) * (1.0f / len);
	const TVector3Df left(-d.y, d.x, 0);
	const float halfT = 0.5f * w.thickness();
	const float tol = 1e-4f;
	bool ok = true;
	for (size_t i = 0; i < obj.getTrianglesCount(); i++)
	{
		const auto& t = obj.getTriangle(i);
		float sMin = len;
		float sMax = 0;
		float zMin = w.z() + w.height();
		float zMax = w.z();
		bool onFace = true;
		for (int k = 0; k < 3; k++)
		{
			const auto& p = t.vertices[k].xyzrgba.pt;
			sMin = std::min(sMin, (p - p0).dot(d));
			sMax = std::max(sMax, (p - p0).dot(d));
			zMin = std::min(zMin, p.z);
			zMax = std::max(zMax, p.z);
			onFace = onFace && std::abs(std::abs((p - p0).dot(left)) - halfT) < tol;
		}
		ok = ok && zMin > w.z() - tol && zMax < w.z() + w.height() + tol;
		const bool atBase = zMax < w.z() + tol;
		for (const auto& o : w.openings())
		{
			const float o0 = o.position * len - 0.5f * o.width;
			const float o1 = o.position * len + 0.5f * o.width;
			const bool under =
				atBase && o.z_min <= 0 && o.z_max > 0 && sMin < o1 - tol && sMax > o0 + tol;
			ok = ok && !under;
		}
		if (!onFace)
		{
			continue;
		}
		for (const auto& o : w.openings())
		{
			const float o0 = o.position * len - 0.5f * o.width;
			const float o1 = o.position * len + 0.5f * o.width;
			const bool covers = sMin < o1 - tol && sMax > o0 + tol &&
								zMin < w.z() + o.z_max - tol && zMax > w.z() + o.z_min + tol;
			ok = ok && !covers;
		}
	}
	return ok;
}

/** Checks a triangle against its expected orientation and origin. */
bool checkTriangle(const mrpt::viz::TTriangle& t, const Expected& e)
{
	const auto& p0 = t.vertices[0].xyzrgba.pt;
	const auto n = (t.vertices[1].xyzrgba.pt - p0).cross(t.vertices[2].xyzrgba.pt - p0).unitarize();
	TVector3Df gu;
	TVector3Df gv;
	uvGradients(t, gu, gv);
	// Seen from outside, u increases rightwards and, for an upright and
	// unmirrored image, its top (the first image row is at v=0) is up:
	const auto right = gu.unitarize();
	const auto up = (gv * -1.0f).unitarize();
	const auto expectedUp = e.normal.cross(e.right);
	const float tol = 1e-3f;
	bool ok =
		n.dot(e.normal) > 1 - tol && right.dot(e.right) > 1 - tol && up.dot(expectedUp) > 1 - tol;
	ok = ok && std::abs(gu.norm() * kSizeX - 1) < tol && std::abs(gv.norm() * kSizeY - 1) < tol;
	// The texture coordinates extrapolated to the face origin:
	const auto toOrigin = e.origin - p0;
	ok = ok && std::abs(t.u(0) + gu.dot(toOrigin)) < tol &&
		 std::abs(t.v(0) + gv.dot(toOrigin)) < tol;
	ok = ok && !degenerateTangent(t);
	return ok;
}

/** A horizontal plane is a grid of ceil(size / cellSize) cells per axis, of
 * two triangles each, counterclockwise seen from above, that covers it exactly
 * once: sample points off the cell edges are each in one triangle. */
bool checkGrid(
	const mrpt::viz::CSetOfTexturedTriangles& obj, const mvsim::HorizontalPlane& hp, float cellSize)
{
	const float w = hp.xMax() - hp.xMin();
	const float h = hp.yMax() - hp.yMin();
	const auto nx = static_cast<size_t>(std::ceil(w / cellSize));
	const auto ny = static_cast<size_t>(std::ceil(h / cellSize));
	bool ok = obj.getTrianglesCount() == 2 * nx * ny;
	const auto side = [](const TPoint3Df& a, const TPoint3Df& b, float x, float y)
	{ return (b.x - a.x) * (y - a.y) - (b.y - a.y) * (x - a.x); };
	constexpr int kSamples = 23;
	for (int i = 0; i < kSamples; i++)
	{
		for (int j = 0; j < kSamples; j++)
		{
			const float x = hp.xMin() + w * (static_cast<float>(i) + 0.37f) / kSamples;
			const float y = hp.yMin() + h * (static_cast<float>(j) + 0.61f) / kSamples;
			int inside = 0;
			for (size_t k = 0; k < obj.getTrianglesCount(); k++)
			{
				const auto& t = obj.getTriangle(k);
				const auto& a = t.vertices[0].xyzrgba.pt;
				const auto& b = t.vertices[1].xyzrgba.pt;
				const auto& c = t.vertices[2].xyzrgba.pt;
				if (side(a, b, x, y) > 0 && side(b, c, x, y) > 0 && side(c, a, x, y) > 0)
				{
					inside++;
				}
			}
			ok = ok && inside == 1;
		}
	}
	for (size_t k = 0; k < obj.getTrianglesCount(); k++)
	{
		const auto& t = obj.getTriangle(k);
		for (int v = 0; v < 3; v++)
		{
			ok = ok && t.vertices[v].xyzrgba.pt.z == hp.z();
		}
	}
	return ok;
}

/** A georeferenced plane covers its image once, north up, with the same
 * texture coordinates as before planes were fixed: v from 1 to 0 northwards.
 * It is larger than a grid cell (10 m), so it is a grid of cells. */
bool checkGeoreferenced(
	const mrpt::viz::CSetOfTexturedTriangles& obj, const mvsim::HorizontalPlane& hp)
{
	bool ok = checkGrid(obj, hp, 10.0f) && obj.getTrianglesCount() > 2;
	for (size_t i = 0; i < obj.getTrianglesCount(); i++)
	{
		const auto& t = obj.getTriangle(i);
		for (int k = 0; k < 3; k++)
		{
			const auto& p = t.vertices[k].xyzrgba.pt;
			const float u = (p.x - hp.xMin()) / (hp.xMax() - hp.xMin());
			const float v = (hp.yMax() - p.y) / (hp.yMax() - hp.yMin());
			ok = ok && std::abs(t.u(k) - u) < 1e-6f && std::abs(t.v(k) - v) < 1e-6f;
		}
	}
	return ok;
}

/** A plain (untextured) plane: its color at every vertex. */
bool checkPlain(const mrpt::viz::CSetOfTexturedTriangles& obj, const mvsim::HorizontalPlane& hp)
{
	bool ok = checkGrid(obj, hp, 10.0f) && obj.getTrianglesCount() == 12;
	for (size_t i = 0; i < obj.getTrianglesCount(); i++)
	{
		const auto& t = obj.getTriangle(i);
		for (int k = 0; k < 3; k++)
		{
			const auto& p = t.vertices[k].xyzrgba;
			ok = ok && p.r == 0x80 && p.g == 0x60 && p.b == 0x40 && p.a == 0xff;
		}
	}
	return ok;
}

void test_planes()
{
	mvsim::World world;
	world.load_from_XML(worldXml(makeTexture()));
	int walls = 0;
	int floors = 0;
	size_t triangles = 0;
	int bad = 0;
	std::map<std::string, int> faces;
	for (const auto& e : world.getListOfWorldElements())
	{
		auto vp = std::dynamic_pointer_cast<mvsim::VerticalPlane>(e);
		auto hp = std::dynamic_pointer_cast<mvsim::HorizontalPlane>(e);
		if (!vp && !hp)
		{
			continue;
		}
		mrpt::viz::Scene viz;
		mrpt::viz::Scene physical;
		e->guiUpdate(viz, physical);
		auto obj = viz.getByClass<mrpt::viz::CSetOfTexturedTriangles>();
		EXPECT_TRUE(obj != nullptr);
		if (!obj)
		{
			continue;
		}
		walls += vp ? 1 : 0;
		floors += hp ? 1 : 0;
		if (vp)
		{
			EXPECT_TRUE(checkOpeningsCut(*obj, *vp));
		}
		if (hp && floors == 1)
		{
			// 8 x 3.5 m in cells of 2 m:
			EXPECT_TRUE(checkGrid(*obj, *hp, 2.0f) && obj->getTrianglesCount() == 16);
		}
		if (hp && floors == 2)
		{
			EXPECT_TRUE(checkGeoreferenced(*obj, *hp));
			continue;
		}
		if (hp && floors == 3)
		{
			EXPECT_TRUE(checkPlain(*obj, *hp));
			continue;
		}
		for (size_t i = 0; i < obj->getTrianglesCount(); i++)
		{
			const auto& t = obj->getTriangle(i);
			const Expected exp =
				vp ? expectedForWall(*vp, t)
				   : Expected{"floor", {0, 0, 1}, {1, 0, 0}, {hp->xMin(), hp->yMin(), hp->z()}};
			triangles++;
			faces[exp.face]++;
			if (!checkTriangle(t, exp))
			{
				bad++;
				std::cerr << "Wrong triangle on the " << exp.face << " of " << e->getName() << "\n";
			}
		}
	}
	EXPECT_TRUE(walls == 13);
	EXPECT_TRUE(floors == 3);
	EXPECT_TRUE(bad == 0);
	EXPECT_TRUE(faces.count("unknown") == 0);
	// All kinds of faces were checked:
	EXPECT_TRUE(faces.size() == 11);
	std::cout << "Planes: " << triangles << " triangles, " << bad << " wrong. Per face:";
	for (const auto& [face, count] : faces)
	{
		std::cout << " " << face << "=" << count;
	}
	std::cout << "\n";
}

/** The error message of loading a world, if any */
std::string loadError(const std::string& xml)
{
	try
	{
		mvsim::World world;
		world.load_from_XML(xml);
	}
	catch (const std::exception& e)
	{
		return e.what();
	}
	return {};
}

void test_too_thin_or_short_wall()
{
	const std::string thin = loadError(R"(<mvsim_world version="1.0">
  <element class="vertical_plane"><x0>0</x0><y0>0</y0><x1>2</x1><y1>0</y1>
    <thickness>0.001</thickness></element>
</mvsim_world>)");
	EXPECT_TRUE(thin.find("<thickness> must be at least") != std::string::npos);

	const std::string shortWall = loadError(R"(<mvsim_world version="1.0">
  <element class="vertical_plane"><x0>0</x0><y0>0</y0><x1>0.001</x1><y1>0.0015</y1>
  </element>
</mvsim_world>)");
	EXPECT_TRUE(shortWall.find("length must be at least") != std::string::npos);
}

/** Doors leaving wall pieces too short for Box2D (1 mm) do not abort: those
 * pieces get no collision shape. */
void test_door_slivers()
{
	mvsim::World world;
	world.load_from_XML(R"(<mvsim_world version="1.0">
  <element class="vertical_plane"><x0>0</x0><y0>0</y0><x1>2</x1><y1>0</y1>
    <door position="0.5" width="1.998"/></element>
  <element class="vertical_plane"><x0>0</x0><y0>5</y0><x1>4</x1><y1>5</y1>
    <door position="0.25" width="1.0"/><door position="0.50025" width="1.0"/></element>
</mvsim_world>)");
	// Only the pieces [0,0.5] and [2.501,4] of the second wall:
	int fixtures = 0;
	for (const b2Body* b = world.getBox2DWorld()->GetBodyList(); b; b = b->GetNext())
	{
		for (const b2Fixture* f = b->GetFixtureList(); f; f = f->GetNext())
		{
			fixtures++;
		}
	}
	EXPECT_TRUE(fixtures == 2);
	std::cout << "Collision pieces of walls with door slivers: " << fixtures << "\n";
}
}  // namespace

int main()
{
	try
	{
		test_planes();
		test_too_thin_or_short_wall();
		test_door_slivers();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << "\n";
		return 1;
	}
	if (g_failures == 0)
	{
		std::cout << "All plane texture tests passed.\n";
		return 0;
	}
	std::cerr << g_failures << " test(s) FAILED.\n";
	return 1;
}
