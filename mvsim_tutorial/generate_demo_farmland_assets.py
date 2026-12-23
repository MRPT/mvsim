#!/usr/bin/env python3
"""Generates the assets of demo_farmland.world.xml from public, georeferenced data.

The world is a real 700 x 610 m area of olive and almond groves, farmhouses and
local roads near Velez-Rubio (Almeria, Spain), rebuilt from:

- Terrain: PNOA-LiDAR ground points (class 2), as a 1 m DTM in a 16-bit PNG,
  graded flat across the drivable roads.
- Ground texture: PNOA orthophoto (IGN WMS, 0.25 m/pixel), resampled to 0.1 m/pixel with
  sharp road edges: the road surfaces are fitted to the orthophoto along the known roads, and
  get a different fine texture (asphalt, gravel with wheel ruts) than the soil around them.
  A detail texture for MVSim (a CC0 soil photo) gives grain close to the cameras.
- Trees: crowns found in the orthophoto, heights from the LiDAR canopy model.
- Buildings: Spanish Cadastre footprints (INSPIRE WFS), heights from the LiDAR
  building points (or from the number of floors), roofs textured with the orthophoto
  (its patches packed in a small atlas).
- Roads: OpenStreetMap (plus lanes missing there, traced on the orthophoto), with
  their centerlines moved to the road surfaces found in the orthophoto, saved as a
  route graph (GeoJSON, nav2_route format) in geodetic coordinates (WGS84
  [longitude, latitude], as RFC 7946), consistent with the simulated GNSS.

World frame: X/Y along the UTM zone 30N (ETRS89, EPSG:25830) grid axes, origin
at ORIGIN_UTM, in true meters (UTM grid distances times the grid and height
scale factor). Its rotation to the local ENU frame (minus the grid convergence) is
printed at the end, together with the rest of the <georeference> values.

Data licenses: IGN/CNIG data (orthophoto, PNOA-LiDAR) are CC BY 4.0
"(c) Instituto Geografico Nacional" (PNOA-LiDAR in Andalucia, also Junta de
Andalucia, REDIAM); Cadastre data: "(c) Direccion General del Catastro";
OpenStreetMap data: ODbL, "(c) OpenStreetMap contributors"; the detail texture:
CC0, cgbookcase.com (from the mvsim-models repository). They are listed in the
README.txt written with the assets.

Usage:
  pip install numpy scipy pillow pyproj "laspy[lazrs]"
  ./generate_demo_farmland_assets.py --laz PNOA_2020_AND-NE_582-4168_ORT-CLA-EDIT-IRC_h30.laz \\
      --cache /tmp/farmland_cache --out /tmp/farmland_velez_rubio

The LAZ tile (2x2 km, PNOA-LiDAR) can be downloaded from the CNIG download center
(https://centrodedescargas.cnig.es, "LiDAR"), or for Andalucia from the REDIAM
portal. Any PNOA LAZ tile covering BOX_UTM works (the 3rd coverage is denser).

For another area, change the constants below: BOX_UTM, ORIGIN_UTM, UTM_EPSG (if in
another UTM zone), GEOID_UNDULATION, EXTRA_LANES, ROUTE, the names and the LiDAR
credit; then paste the printed values into the world XML.
"""

import argparse
import hashlib
import json
import math
import os
import shutil
import urllib.parse
import urllib.request
import xml.etree.ElementTree as ET

import numpy as np
from PIL import Image, ImageDraw
from pyproj import Transformer
from scipy import ndimage
from scipy.interpolate import griddata
from scipy.spatial import cKDTree

# Area, in UTM coordinates of this EPSG code (ETRS89 / UTM zone 30N):
UTM_EPSG = 25830
BOX_UTM = (582000.0, 4166240.0, 582700.0, 4166850.0)  # xmin, ymin, xmax, ymax
ORIGIN_UTM = (582350.0, 4166545.0)
ORTHO_RES = 0.25  # [m/pixel]
TEXTURE_RES = 0.1  # [m/pixel] of the ground texture
DTM_RES = 1.0  # [m] (UTM grid units)
# Geoid undulation at the site [m] (EGM08, ellipsoidal minus LiDAR heights); it
# changes from place to place:
GEOID_UNDULATION = 50.0
# Maximum fraction of the area without LiDAR points (e.g. beyond the LAZ tiles):
MAX_UNCOVERED = 0.01
USER_AGENT = "mvsim-world-generator/1.0"
# Names in the output files, and the credit of the LiDAR data:
WORLD_NAME = "demo_farmland"  # mvsim_tutorial/<WORLD_NAME>.world.xml
AREA_NAME = "Farmland near Velez-Rubio (Almeria, Spain)"
LIDAR_CREDIT = "Instituto Geografico Nacional - CNIG / Junta de Andalucia (REDIAM)"

# Lanes missing in OpenStreetMap, traced on the orthophoto (UTM). The first point
# is an OSM node of the road it starts from, so it becomes a junction.
EXTRA_LANES = [
    {
        "name": "paved lane",
        "type": "unclassified",
        "utm": [
            (582301, 4166454), (582320, 4166460), (582350, 4166462.5),
            (582380, 4166472.5), (582402, 4166481), (582425, 4166489),
            (582450, 4166492), (582470, 4166485), (582495, 4166465),
            (582520, 4166447), (582545, 4166432), (582565, 4166412),
            (582585, 4166390), (582610, 4166367), (582630, 4166355),
            (582650, 4166345), (582667, 4166335), (582700, 4166318),
        ],
    },
]

# Demo loop for the "trajectory" controller: (road id, from, to), UTM points near
# vertices of each road. Driving on the right, at a constant speed.
ROUTE = [
    ("osm_508034754", (582116, 4166509), (582514, 4166284)),
    ("osm_508034763", (582514, 4166284), (582116, 4166509)),
]
ROUTE_SPEED = 4.0  # [m/s]
LANE_OFFSET = {"track": 0.6}  # [m] to the right of the centerline (default below)
LANE_OFFSET_DEFAULT = 1.3

# Half width of the band kept free of trees around each road type [m]:
ROAD_HALF_WIDTH = {
    "motorway": 14.0, "trunk": 8.0, "primary": 6.0, "secondary": 5.0,
    "tertiary": 4.5, "unclassified": 3.5, "residential": 3.5,
    "service": 3.0, "track": 2.5,
}
DRIVABLE = {"tertiary", "unclassified", "residential", "service", "track"}
# Tree crowns end at least this far outside the tree-free band of drivable roads [m]
# (a vehicle a few meters off its lane must not drive its sensors into them):
TREE_ROAD_CLEARANCE = 1.0
# Crown rings of the tree meshes reach up to this times the crown radius:
CROWN_MAX_SCALE = 1.15
# Roads are graded flat across their half width (above), then blended back into
# the natural terrain over this distance [m]; their longitudinal profile is the
# terrain under the centerline, smoothed with this sigma [m]:
ROAD_GRADE_BLEND = 3.0
ROAD_GRADE_SMOOTH = 3.0

# Roads without asphalt (by type, or by the OSM "surface" tag), and the distance from
# their center to the wheel ruts [m]:
UNPAVED_TYPES = {"track"}
UNPAVED_SURFACES = {"unpaved", "gravel", "fine_gravel", "compacted", "dirt", "earth", "ground", "sand"}
WHEEL_RUT_OFFSET = 0.8

# Detail texture tiled by MVSim over the terrain (CC0, cgbookcase.com), its tile size [m]
# and its gray level standard deviation (around 128):
DETAIL_TEXTURE_URL = "https://mrpt.github.io/mvsim-models/textures-cgbookcase/Dirt02_1K_BaseColor.png"
DETAIL_NORMAL_URL = "https://mrpt.github.io/mvsim-models/textures-cgbookcase/Dirt02_1K_NormalGL.png"
DETAIL_TEXTURE_SIZE = 1.5
DETAIL_TEXTURE_STD = 20.0

WALL_COLORS = {  # by cadastral use
    "1_residential": (0.94, 0.92, 0.88),
    "2_agriculture": (0.85, 0.82, 0.76),
    "3_industrial": (0.75, 0.75, 0.74),
}


# ---------------------------------------------------------------------------
# Downloads
# ---------------------------------------------------------------------------
def fetch(url, cache, name, xml_root=None):
    """Downloads url once into the cache directory, as `name` plus a hash of the URL.

    The response must be an image or, if `xml_root` is given, XML with that root element,
    so that service errors (e.g. an XML exception report with HTTP 200) are not cached.
    """
    base, ext = os.path.splitext(name)
    path = os.path.join(cache, "%s_%s%s" % (base, hashlib.sha256(url.encode()).hexdigest()[:16], ext))
    if os.path.exists(path):
        return path
    print("Downloading:", url)
    req = urllib.request.Request(url, headers={"User-Agent": USER_AGENT})
    with urllib.request.urlopen(req, timeout=300) as r:
        content_type = r.headers.get("Content-Type", "")
        data = r.read()
    if xml_root is None:
        ok = content_type.startswith("image/")
    else:
        try:
            ok = ET.fromstring(data).tag.split("}")[-1] == xml_root
        except ET.ParseError:
            ok = False
    if not ok:
        raise RuntimeError("Unexpected response (%s) from %s:\n%s" % (
            content_type, url, data[:1000].decode(errors="replace")))
    tmp = path + ".part"
    with open(tmp, "wb") as f:
        f.write(data)
    os.replace(tmp, path)
    return path


def download_all(cache):
    os.makedirs(cache, exist_ok=True)
    xmin, ymin, xmax, ymax = BOX_UTM
    w = int(round((xmax - xmin) / ORTHO_RES))
    h = int(round((ymax - ymin) / ORTHO_RES))
    ortho = fetch(
        "https://www.ign.es/wms-inspire/pnoa-ma?SERVICE=WMS&VERSION=1.3.0&REQUEST=GetMap"
        f"&LAYERS=OI.OrthoimageCoverage&STYLES=&CRS=EPSG:{UTM_EPSG}"
        f"&BBOX={xmin},{ymin},{xmax},{ymax}&WIDTH={w}&HEIGHT={h}&FORMAT=image/jpeg",
        cache, "ortho.jpg")
    cat = "https://ovc.catastro.meh.es/INSPIRE/wfsBU.aspx?service=wfs&version=2.0.0" \
          "&request=GetFeature&srsname=EPSG::%d&bbox=%f,%f,%f,%f&typenames=" % ((UTM_EPSG,) + BOX_UTM)
    parts = fetch(cat + "BU:BuildingPart", cache, "building_parts.gml", "FeatureCollection")
    buildings = fetch(cat + "BU:Building", cache, "buildings.gml", "FeatureCollection")
    to_ll = Transformer.from_crs(UTM_EPSG, 4326, always_xy=True)
    lon0, lat0 = to_ll.transform(xmin - 50, ymin - 50)
    lon1, lat1 = to_ll.transform(xmax + 50, ymax + 50)
    osm = fetch(
        "https://api.openstreetmap.org/api/0.6/map?bbox=%.5f,%.5f,%.5f,%.5f"
        % (lon0, lat0, lon1, lat1), cache, "osm.xml", "osm")
    detail = fetch(DETAIL_TEXTURE_URL, cache, "detail_texture.png")
    detail_normal = fetch(DETAIL_NORMAL_URL, cache, "detail_normal.png")
    return ortho, parts, buildings, osm, detail, detail_normal


# ---------------------------------------------------------------------------
# Georeference: UTM grid -> world (true meters, grid axes) -> ENU
# ---------------------------------------------------------------------------
def georeference(height):
    to_ll = Transformer.from_crs(UTM_EPSG, 4326, always_xy=True)
    to_ecef = Transformer.from_crs(4979, 4978, always_xy=True)
    lon0, lat0 = to_ll.transform(*ORIGIN_UTM)
    la, lo = math.radians(lat0), math.radians(lon0)
    rot = np.array([
        [-math.sin(lo), math.cos(lo), 0],
        [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
        [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]])
    p0 = np.array(to_ecef.transform(lon0, lat0, height))
    scales = []
    angles = []
    for dx, dy in ((300, 0), (0, 300), (-300, 0), (0, -300)):
        lon, lat = to_ll.transform(ORIGIN_UTM[0] + dx, ORIGIN_UTM[1] + dy)
        e = rot @ (np.array(to_ecef.transform(lon, lat, height)) - p0)
        scales.append(math.hypot(e[0], e[1]) / math.hypot(dx, dy))
        angles.append(math.atan2(e[1], e[0]) - math.atan2(dy, dx))
    angles = [(a + math.pi) % (2 * math.pi) - math.pi for a in angles]
    return lat0, lon0, float(np.mean(scales)), math.degrees(float(np.mean(angles)))


def world_to_lonlat(points, lat0, lon0, height, rot_deg):
    """Geodetic [lon, lat] of world (x, y) points, as the mvsim GNSS sensor computes them:
    ENU = Rz(world_to_enu_rotation) * world, relative to the <georeference> datum."""
    to_ecef = Transformer.from_crs(4979, 4978, always_xy=True)
    to_geo = Transformer.from_crs(4978, 4979, always_xy=True)
    la, lo = math.radians(lat0), math.radians(lon0)
    enu_to_ecef = np.array([
        [-math.sin(lo), math.cos(lo), 0],
        [-math.sin(la) * math.cos(lo), -math.sin(la) * math.sin(lo), math.cos(la)],
        [math.cos(la) * math.cos(lo), math.cos(la) * math.sin(lo), math.sin(la)]]).T
    p0 = np.array(to_ecef.transform(lon0, lat0, height))
    c = math.cos(math.radians(rot_deg))
    s = math.sin(math.radians(rot_deg))
    out = []
    for x, y in points:
        ecef = p0 + enu_to_ecef @ np.array([c * x - s * y, s * x + c * y, 0.0])
        lon, lat, _ = to_geo.transform(*ecef)
        out.append([round(lon, 10), round(lat, 10)])
    return out


# ---------------------------------------------------------------------------
# LiDAR: DTM, canopy height and building height grids
# ---------------------------------------------------------------------------
def grid_reduce(x, y, z, res, x0, y0, nx, ny, how):
    ix = np.floor((x - x0) / res).astype(int)
    iy = np.floor((y - y0) / res).astype(int)
    ok = (ix >= 0) & (ix < nx) & (iy >= 0) & (iy < ny)
    idx = ix[ok] * ny + iy[ok]
    if how == "mean":
        s = np.bincount(idx, weights=z[ok], minlength=nx * ny)
        c = np.bincount(idx, minlength=nx * ny)
        g = np.full(nx * ny, np.nan)
        g[c > 0] = s[c > 0] / c[c > 0]
    else:
        g = np.full(nx * ny, -np.inf)
        np.maximum.at(g, idx, z[ok])
        g[np.isinf(g)] = np.nan
    return g.reshape(nx, ny)  # [ix, iy]


def fill_holes(g):
    ii, jj = np.nonzero(~np.isnan(g))
    mi, mj = np.nonzero(np.isnan(g))
    if mi.size:
        v = griddata((ii, jj), g[ii, jj], (mi, mj), method="linear")
        bad = np.isnan(v)
        if bad.any():
            v[bad] = griddata((ii, jj), g[ii, jj], (mi[bad], mj[bad]), method="nearest")
        g[mi, mj] = v
    return g


class LidarGrids:
    """dtm[i, j]: ground at (xmin + i, ymin + j); chm, bh: 0.5 m cells."""

    def __init__(self, laz_files):
        import laspy

        xmin, ymin, xmax, ymax = BOX_UTM
        parts = {k: [] for k in ("x", "y", "z", "c")}
        for f in laz_files:
            las = laspy.read(f)
            x = np.asarray(las.x)
            y = np.asarray(las.y)
            m = (x > xmin - 10) & (x < xmax + 10) & (y > ymin - 10) & (y < ymax + 10)
            parts["x"].append(x[m])
            parts["y"].append(y[m])
            parts["z"].append(np.asarray(las.z)[m])
            parts["c"].append(np.asarray(las.classification, dtype=np.uint8)[m])
        x, y, z, c = (np.concatenate(parts[k]) for k in ("x", "y", "z", "c"))
        print("LiDAR points in the area:", x.size)
        # Cells of 5 m without any point (fill_holes() would make them flat terrain):
        cov = grid_reduce(x, y, np.ones(x.size), 5.0, xmin, ymin, int(np.ceil((xmax - xmin) / 5.0)),
                          int(np.ceil((ymax - ymin) / 5.0)), "mean")
        uncovered = float(np.isnan(cov).mean())
        if uncovered > MAX_UNCOVERED:
            raise SystemExit("The LAZ files cover only %.1f%% of the area: pass all the tiles of BOX_UTM"
                             % (100 * (1 - uncovered)))
        self.nx = int(round((xmax - xmin) / DTM_RES)) + 1
        self.ny = int(round((ymax - ymin) / DTM_RES)) + 1
        g = c == 2
        dtm = grid_reduce(x[g], y[g], z[g], DTM_RES, xmin - 0.5 * DTM_RES,
                          ymin - 0.5 * DTM_RES, self.nx, self.ny, "mean")
        print("DTM cells without ground points: %.1f%%" % (100 * np.isnan(dtm).mean()))
        self.dtm = ndimage.gaussian_filter(fill_holes(dtm), 1.0)
        self.r2 = 0.5
        mx = int(round((xmax - xmin) / self.r2))
        my = int(round((ymax - ymin) / self.r2))
        ground = self.ground_at(*np.meshgrid(
            xmin + (np.arange(mx) + 0.5) * self.r2,
            ymin + (np.arange(my) + 0.5) * self.r2, indexing="ij"))
        v = (c >= 3) & (c <= 5)
        top = grid_reduce(x[v], y[v], z[v], self.r2, xmin, ymin, mx, my, "max")
        self.chm = np.nan_to_num(top - ground, nan=0.0).clip(0, None)
        b = c == 6
        btop = grid_reduce(x[b], y[b], z[b], self.r2, xmin, ymin, mx, my, "max")
        self.bh = np.nan_to_num(btop - ground, nan=0.0).clip(0, None)

    def ground_at(self, x, y):
        """Bilinear DTM interpolation at UTM coordinates."""
        x = np.asarray(x, dtype=float)
        y = np.asarray(y, dtype=float)
        z = ndimage.map_coordinates(
            self.dtm, [np.atleast_1d(x - BOX_UTM[0]) / DTM_RES, np.atleast_1d(y - BOX_UTM[1]) / DTM_RES],
            order=1, mode="nearest")
        return z.reshape(x.shape)

    def cell(self, x, y, grid):
        i = np.clip(((np.asarray(x) - BOX_UTM[0]) / self.r2).astype(int), 0, grid.shape[0] - 1)
        j = np.clip(((np.asarray(y) - BOX_UTM[1]) / self.r2).astype(int), 0, grid.shape[1] - 1)
        return grid[i, j]


# ---------------------------------------------------------------------------
# Roads
# ---------------------------------------------------------------------------
def load_roads(osm_file):
    to_utm = Transformer.from_crs(4326, UTM_EPSG, always_xy=True)
    root = ET.parse(osm_file).getroot()
    nodes = {}
    for n in root.iter("node"):
        nodes[n.get("id")] = to_utm.transform(float(n.get("lon")), float(n.get("lat")))
    roads = []
    for w in root.iter("way"):
        tags = {t.get("k"): t.get("v") for t in w.iter("tag")}
        if "highway" not in tags:
            continue
        pts = [nodes[nd.get("ref")] for nd in w.findall("nd") if nd.get("ref") in nodes]
        # One-way roads: 1 along the OSM way, -1 against it, 0 two-way (roundabouts are one-way
        # unless tagged otherwise):
        implied = "yes" if tags.get("junction") in ("roundabout", "circular") else ""
        oneway = {"yes": 1, "true": 1, "1": 1, "-1": -1, "reverse": -1}.get(tags.get("oneway", implied), 0)
        roads.append({"id": "osm_" + w.get("id"), "type": tags["highway"],
                      "name": tags.get("name", ""), "surface": tags.get("surface", ""), "utm": pts,
                      "oneway": oneway})
    for k, lane in enumerate(EXTRA_LANES):
        roads.append({"id": "lane_%d" % k, "type": lane["type"], "name": lane["name"],
                      "surface": lane.get("surface", ""),
                      "utm": [tuple(map(float, p)) for p in lane["utm"]], "oneway": lane.get("oneway", 0)})
    return roads


def clip_polyline(pts, box):
    """Pieces of a polyline inside the box, cut at its edges."""
    xmin, ymin, xmax, ymax = box
    pieces = []
    cur = []
    for (x0, y0), (x1, y1) in zip(pts, pts[1:]):
        # Liang-Barsky: the part t0..t1 of the segment inside the box
        dx = x1 - x0
        dy = y1 - y0
        t0 = 0.0
        t1 = 1.0
        for p, q in ((-dx, x0 - xmin), (dx, xmax - x0), (-dy, y0 - ymin), (dy, ymax - y0)):
            if p == 0:
                if q < 0:
                    t0 = 2.0  # parallel to that edge, and outside
            elif p < 0:
                t0 = max(t0, q / p)
            else:
                t1 = min(t1, q / p)
        if t0 >= t1:
            if cur:
                pieces.append(cur)
                cur = []
            continue
        if not cur:
            cur.append((x0 + t0 * dx, y0 + t0 * dy))
        cur.append((x0 + t1 * dx, y0 + t1 * dy))
        if t1 < 1.0:
            pieces.append(cur)
            cur = []
    if cur:
        pieces.append(cur)
    return [p for p in pieces if len(p) >= 2]


def dist_to_polylines(px, py, roads):
    """Distance from points to each road, minus the half width of the road."""
    d = np.full(px.size, np.inf)
    for r in roads:
        hw = ROAD_HALF_WIDTH.get(r["type"], 3.0)
        p = np.asarray(r["utm"])
        for a, b in zip(p[:-1], p[1:]):
            ab = b - a
            t = np.clip(((px - a[0]) * ab[0] + (py - a[1]) * ab[1]) / max(ab @ ab, 1e-9), 0, 1)
            dd = np.hypot(px - a[0] - t * ab[0], py - a[1] - t * ab[1]) - hw
            d = np.minimum(d, dd)
    return d


def closest_on_polyline(q, poly):
    """Closest point to q on a polyline, and its distance."""
    best = (np.inf, None)
    for a, b in zip(poly[:-1], poly[1:]):
        ab = b - a
        t = np.clip((q - a) @ ab / max(ab @ ab, 1e-9), 0, 1)
        c = a + t * ab
        d = float(np.hypot(*(q - c)))
        if d < best[0]:
            best = (d, c)
    return best


def grade_roads(grids, roads):
    """Flattens the terrain across the drivable roads, as real roads are graded.

    A 1 m terrain model blurs the cuts and banks of a road into lateral slopes
    that tilt (and in the simulator, push) the vehicles driving on it.
    """
    samples = []
    for r in roads:
        if r["type"] not in DRIVABLE:
            continue
        p = np.asarray(r["utm"], dtype=float)
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        if s[-1] < 1.0:
            continue
        ss = np.linspace(0, s[-1], int(np.ceil(s[-1] / 0.5)) + 1)
        q = np.c_[np.interp(ss, s, p[:, 0]), np.interp(ss, s, p[:, 1])]
        zc = ndimage.gaussian_filter1d(grids.ground_at(q[:, 0], q[:, 1]),
                                       ROAD_GRADE_SMOOTH / 0.5, mode="nearest")
        samples.append(np.c_[q, zc, np.full(len(q), ROAD_HALF_WIDTH[r["type"]])])
    q = np.concatenate(samples)
    gx, gy = np.meshgrid(BOX_UTM[0] + np.arange(grids.nx) * DTM_RES,
                         BOX_UTM[1] + np.arange(grids.ny) * DTM_RES, indexing="ij")
    d, k = cKDTree(q[:, :2]).query(np.c_[gx.ravel(), gy.ravel()],
                                   distance_upper_bound=q[:, 3].max() + ROAD_GRADE_BLEND)
    near = np.isfinite(d)
    t = np.clip((d[near] - q[k[near], 3]) / ROAD_GRADE_BLEND, 0.0, 1.0)
    w = 1.0 - t * t * (3.0 - 2.0 * t)
    dtm = grids.dtm.ravel()
    dtm[near] += w * (q[k[near], 2] - dtm[near])
    grids.dtm = dtm.reshape(grids.dtm.shape)
    print("Graded road cells: %d" % int(np.count_nonzero(w > 0)))


def road_graph(roads, to_world, snap=3.0, merge=6.0):
    """Drivable roads in world coordinates, and the junctions between them.

    A junction is a vertex shared by two roads, or a road end on (or near) another
    road; junctions closer than `merge` meters are merged (e.g. in roundabouts).
    """
    pieces = []
    for r in roads:
        if r["type"] not in DRIVABLE:
            continue
        for k, piece in enumerate(clip_polyline(r["utm"], BOX_UTM)):
            rid = r["id"] if k == 0 else "%s_%d" % (r["id"], k)
            pieces.append((rid, r, np.asarray(piece)))
    found = []  # (point, {road ids})
    for i, (rid, _, p) in enumerate(pieces):
        for q in (p[0], p[-1]):
            for j, (rid2, _, p2) in enumerate(pieces):
                if i == j:
                    continue
                d, c = closest_on_polyline(q, p2)
                if d < snap:
                    found.append((c, {rid, rid2}))
        for j in range(i + 1, len(pieces)):
            rid2, _, p2 = pieces[j]
            dd = np.hypot(p[:, None, 0] - p2[None, :, 0], p[:, None, 1] - p2[None, :, 1])
            for a, b in zip(*np.nonzero(dd < 0.5)):
                found.append((p[a], {rid, rid2}))
    junctions = []
    for c, ids in found:
        for jn in junctions:
            if np.hypot(*(jn["utm"] - c)) < merge:
                jn["roads"] |= ids
                break
        else:
            junctions.append({"utm": np.asarray(c), "roads": set(ids)})
    out = []
    for rid, r, p in pieces:
        pts = [to_world(x, y) for x, y in p]
        out.append({"id": rid, "type": r["type"], "name": r["name"], "oneway": r.get("oneway", 0),
                    "points": [[round(x, 2), round(y, 2)] for x, y in pts]})
    jout = []
    for jn in junctions:
        wx, wy = to_world(*jn["utm"])
        jout.append({"point": [round(wx, 2), round(wy, 2)], "roads": sorted(jn["roads"])})
    return out, jout


def route_graph_geojson(graph, junctions, to_lonlat):
    """The road graph as a route graph file in the GeoJSON format of nav2_route, read by
    mrpt_route_planner: a node at every polyline vertex and junction, and an edge for
    each direction of every road segment (only the allowed one on one-way roads), with
    metadata: the road id and type, the width of its tree-free band (twice ROAD_HALF_WIDTH,
    wider than the road surface) and the lane offset (to the right of the travel
    direction; 0 on one-way roads) [m].
    Coordinates are geodetic (frame "wgs84"), from world ones with to_lonlat()."""
    polylines = {r["id"]: [tuple(p) for p in r["points"]] for r in graph}
    # A junction which is not a vertex of one of its roads splits it there:
    for jn in junctions:
        p = tuple(jn["point"])
        for rid in jn["roads"]:
            pts = polylines[rid]
            if any(math.dist(p, q) < 0.02 for q in pts):
                continue
            d = [closest_on_polyline(np.array(p), np.array([a, b]))[0] for a, b in zip(pts, pts[1:])]
            pts.insert(int(np.argmin(d)) + 1, p)
    node_ids = {}
    nodes = []
    edges = []
    for r in graph:
        ids = []
        for p in polylines[r["id"]]:
            key = (round(p[0], 2), round(p[1], 2))
            if key not in node_ids:
                node_ids[key] = len(nodes)
                nodes.append(key)
            ids.append(node_ids[key])
        oneway = r.get("oneway", 0)
        meta = {"road": r["id"], "type": r["type"],
                "width": 2 * ROAD_HALF_WIDTH.get(r["type"], 3.0),
                "lane_offset": 0.0 if oneway else LANE_OFFSET.get(r["type"], LANE_OFFSET_DEFAULT)}
        for a, b in zip(ids, ids[1:]):
            if a == b:
                continue
            if oneway >= 0:
                edges.append((a, b, meta))
            if oneway <= 0:
                edges.append((b, a, meta))
    ll = to_lonlat(nodes)
    features = [{"type": "Feature", "properties": {"id": i, "frame": "wgs84"},
                 "geometry": {"type": "Point", "coordinates": p}} for i, p in enumerate(ll)]
    for k, (a, b, meta) in enumerate(edges):
        features.append({"type": "Feature",
                         "properties": {"id": len(nodes) + k, "startid": a, "endid": b, "metadata": meta},
                         "geometry": {"type": "MultiLineString", "coordinates": [[ll[a], ll[b]]]}})
    return features


def write_route_graph(features, path):
    """Writes a GeoJSON feature collection, one feature per line."""
    with open(path, "w") as f:
        f.write('{"type": "FeatureCollection",\n'
                ' "description": "Drivable road graph of %s.world.xml, WGS84 [lon, lat]; edge metadata [m]:'
                ' width of the tree-free band of the road, lane_offset to the right",\n'
                ' "license": "ODbL-1.0 (derived from OpenStreetMap data)",\n'
                ' "source": "(c) OpenStreetMap contributors (ODbL), plus lanes traced on the PNOA orthophoto;'
                ' centerlines fitted to the PNOA orthophoto",\n'
                ' "features": [\n' % WORLD_NAME)
        f.write(",\n".join(json.dumps(ft, separators=(",", ":")) for ft in features))
        f.write("\n]}\n")


def route_waypoints(roads, to_world):
    """(t, x, y) waypoints along ROUTE, in world coordinates, closed (first = last)."""
    by_id = {r["id"]: r for r in roads}
    pts = []
    for rid, a, b in ROUTE:
        r = by_id[rid]
        p = np.asarray(r["utm"])
        ia = int(np.argmin(np.hypot(*(p - a).T)))
        ib = int(np.argmin(np.hypot(*(p - b).T)))
        seg = p[ia:ib + 1] if ia <= ib else p[ib:ia + 1][::-1]
        # resample every 1 m, then shift to the right lane
        d = np.r_[0, np.cumsum(np.hypot(*np.diff(seg, axis=0).T))]
        s = np.arange(0, d[-1], 1.0)
        seg = np.c_[np.interp(s, d, seg[:, 0]), np.interp(s, d, seg[:, 1])]
        tang = np.gradient(seg, axis=0)
        tang /= np.maximum(np.linalg.norm(tang, axis=1, keepdims=True), 1e-9)
        off = 0.0 if r.get("oneway") else LANE_OFFSET.get(r["type"], LANE_OFFSET_DEFAULT)
        seg = seg + off * np.c_[tang[:, 1], -tang[:, 0]]
        pts.append(seg)
    p = np.concatenate(pts)
    # smooth the joints, closing the loop, and decimate:
    k = 7
    p = np.c_[ndimage.uniform_filter1d(p[:, 0], k, mode="wrap"), ndimage.uniform_filter1d(p[:, 1], k, mode="wrap")]
    p = p[::4]
    p = np.vstack([p, p[:1]])
    # (times from the positions as written, so the speed is constant along the file)
    w = np.round(np.array([to_world(x, y) for x, y in p]), 2)
    t = np.r_[0, np.cumsum(np.hypot(*np.diff(w, axis=0).T))] / ROUTE_SPEED
    return t, w


def write_trajectory(path, t, w):
    with open(path, "w") as f:
        f.write(
            "<!--\n"
            "  Exactly-reproducible trajectory for mvsim_tutorial/%s.world.xml: a closed\n"
            "  loop of %.0f m at %.1f m/s along the right lane of farm roads and tracks, generated by\n"
            "  mvsim_tutorial/generate_demo_farmland_assets.py from OpenStreetMap data\n"
            "  ((c) OpenStreetMap contributors, ODbL). Intended to be <include>d inside a\n"
            "  <controller class=\"trajectory\"> node, with loop=\"true\" (the default).\n"
            "-->\n" % (WORLD_NAME, t[-1] * ROUTE_SPEED, ROUTE_SPEED))
        f.write("<lookahead_distance>4.0</lookahead_distance>\n")
        f.write("<max_angular_speed>0.8</max_angular_speed>\n")
        for ti, (x, y) in zip(t, w):
            f.write('<waypoint t="%.3f" x="%.2f" y="%.2f" />\n' % (ti, x, y))


# ---------------------------------------------------------------------------
# Ground texture
# ---------------------------------------------------------------------------
def road_ribbons(ortho, roads, footprints):
    """The surface of the drivable roads, fitted to the orthophoto: for every road, its
    class (1: paved, 2: unpaved), and the center (UTM) and half width [m] of its surface
    every 1 m along it ("s": distance along the original centerline).

    OSM centerlines can be 1-2 m off the road seen in the orthophoto. Pixels near each
    road are classified by their color, as the road (the color at its center) or not (the
    color beyond its edges, without trees or buildings). The road surface is then the band
    where most of the pixels in its lateral profile are road ones, smoothed along the road.
    This is done twice: first around the OSM centerline, then around the band found.
    """
    f = ortho.astype(np.float32)
    rows, cols = f.shape[:2]
    colors = ndimage.gaussian_filter(f, (1.0, 1.0, 0)).reshape(-1, 3)
    img = Image.new("L", (cols, rows), 0)
    draw = ImageDraw.Draw(img)
    for fp in footprints:
        draw.polygon([((x - BOX_UTM[0]) / ORTHO_RES, (BOX_UTM[3] - y) / ORTHO_RES) for x, y in fp["ring"]], fill=1)
    other = ndimage.binary_dilation(vegetation_mask(f) | (np.asarray(img) > 0), iterations=2).ravel()

    # Samples every 1 m along each road, with their left normal and tree-free half width:
    pieces = []
    for r in roads:
        if r["type"] not in DRIVABLE:
            continue
        p = np.asarray(r["utm"], dtype=float)
        s = np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]
        if s[-1] < 2.0:
            continue
        ss = np.linspace(0, s[-1], int(np.ceil(s[-1])) + 1)
        q = np.c_[np.interp(ss, s, p[:, 0]), np.interp(ss, s, p[:, 1])]
        t = np.gradient(q, axis=0)
        t /= np.maximum(np.linalg.norm(t, axis=1, keepdims=True), 1e-9)
        pieces.append((r, q, np.c_[-t[:, 1], t[:, 0]], ss))
    q = np.concatenate([pc[1] for pc in pieces])
    normal = np.concatenate([pc[2] for pc in pieces])
    hw = np.concatenate([np.full(len(pc[1]), ROAD_HALF_WIDTH[pc[0]["type"]]) for pc in pieces])
    piece_of = np.concatenate([np.full(len(pc[1]), i) for i, pc in enumerate(pieces)])
    n = len(q)

    def window_sum(v, half):
        """Sums of per-sample values over the samples within `half` of each, along its road."""
        out = np.empty_like(v, dtype=float)
        for i in range(len(pieces)):
            sel = piece_of == i
            out[sel] = ndimage.uniform_filter1d(
                v[sel].astype(float), 2 * half + 1, axis=0, mode="constant") * (2 * half + 1)
        return out

    # Pixels near the roads, with their lateral coordinate from the closest sample:
    margin = 4.0
    yy, xx = np.mgrid[0:rows, 0:cols]
    px = np.c_[BOX_UTM[0] + (xx.ravel() + 0.5) * ORTHO_RES, BOX_UTM[3] - (yy.ravel() + 0.5) * ORTHO_RES]
    d, k = cKDTree(q).query(px, distance_upper_bound=hw.max() + margin)
    idx = np.nonzero(np.isfinite(d))[0]
    k = k[idx]
    lat = ((px[idx] - q[k]) * normal[k]).sum(axis=1)
    keep = np.abs(lat) < hw[k] + margin
    idx = idx[keep]
    k = k[keep]
    lat = lat[keep]
    c = colors[idx]
    usable = ~other[idx]
    near = np.abs(lat) < hw[k] + 1.5

    def mean_color(sel):
        """Local mean colors, over +-12 m along each road."""
        cnt = np.bincount(k[sel], minlength=n)
        sums = np.stack([np.bincount(k[sel], c[sel, j], minlength=n) for j in range(3)], axis=1)
        return window_sum(sums, 12) / np.maximum(window_sum(cnt[:, None], 12), 1)

    step = 0.25
    nb = int(np.ceil((hw.max() + 1.5) / step))
    b = np.clip(np.floor(lat / step).astype(int) + nb, 0, 2 * nb - 1)
    total = window_sum(np.bincount(k[near] * 2 * nb + b[near], minlength=n * 2 * nb).reshape(n, 2 * nb), 8)
    centers = (np.arange(2 * nb) - nb + 0.5) * step
    mid = np.zeros(n)  # band center, from the OSM centerline [m]
    half = hw.copy()  # band half width [m]
    found = np.zeros(len(pieces), bool)
    for _ in range(2):
        rel = np.abs(lat - mid[k])
        road_color = mean_color((rel < 0.75) & usable)
        soil_color = mean_color((rel > half[k] + 1.0) & usable)
        is_road = near & usable & (((c - road_color[k]) ** 2).sum(1) < ((c - soil_color[k]) ** 2).sum(1))
        # Lateral profiles of the fraction of road pixels (0.25 m bins, +-8 m along the road):
        road = np.bincount(k[is_road] * 2 * nb + b[is_road], minlength=n * 2 * nb).reshape(n, 2 * nb)
        frac = window_sum(road, 8) / np.maximum(total, 1)
        lo = np.full(n, np.nan)
        hi = np.full(n, np.nan)
        for i in range(n):
            fi = frac[i]
            # the band must cross the OSM centerline, give or take 2.5 m:
            b0 = int(np.argmax(np.where(np.abs(centers) <= 2.5, fi, -1.0)))
            if fi[b0] < 0.5:
                continue
            b1 = b0
            while b0 > 0 and fi[b0 - 1] >= 0.5:
                b0 -= 1
            while b1 < 2 * nb - 1 and fi[b1 + 1] >= 0.5:
                b1 += 1
            lo[i] = centers[b0] - 0.5 * step
            hi[i] = centers[b1] + 0.5 * step
        # Smoothing along each road; roads not found in the orthophoto keep their OSM
        # centerline, with the typical width of their type:
        widths = {}
        for i, (r, _, _, _) in enumerate(pieces):
            sel = piece_of == i
            a = lo[sel]
            z = hi[sel]
            good = np.isfinite(a) & (z - a >= 2.0) & (z - a <= 2.0 * ROAD_HALF_WIDTH[r["type"]])
            found[i] = good.sum() >= max(0.3 * good.size, 5)
            if found[i]:
                s = np.arange(good.size)
                a = ndimage.gaussian_filter1d(ndimage.median_filter(np.interp(s, s[good], a[good]), 15), 2.0)
                z = ndimage.gaussian_filter1d(ndimage.median_filter(np.interp(s, s[good], z[good]), 15), 2.0)
                mid[sel] = 0.5 * (a + z)
                half[sel] = 0.5 * (z - a)
                widths.setdefault(r["type"], []).append(np.median(z - a))
        for i, (r, _, _, _) in enumerate(pieces):
            if not found[i]:
                w = widths.get(r["type"])
                mid[piece_of == i] = 0.0
                half[piece_of == i] = 0.5 * np.median(w) if w else 0.6 * ROAD_HALF_WIDTH[r["type"]]

    ribbons = []
    for i, (r, qq, nn, ss) in enumerate(pieces):
        sel = piece_of == i
        unpaved = r["type"] in UNPAVED_TYPES or r.get("surface") in UNPAVED_SURFACES
        ribbons.append({"road": r, "found": bool(found[i]), "s": ss, "class": 2 if unpaved else 1,
                        "center": qq + nn * mid[sel][:, None], "half_width": half[sel].copy()})
    print("Road surfaces fitted to the orthophoto: %d of %d roads; median width by type: %s" % (
        found.sum(), len(pieces), {t: round(float(np.median(w)), 1) for t, w in widths.items()}))
    return ribbons


def simplify_polyline(p, tolerance, keep):
    """Douglas-Peucker simplification of a polyline: the indices of the points to keep,
    always including those in `keep`."""
    keep = sorted(set(keep))
    out = set(keep)

    def split(a, b):
        if b <= a + 1:
            return
        ab = p[b] - p[a]
        if math.hypot(*ab) < 1e-6:
            # Closed piece (same end points): distances to that point
            d = np.hypot(p[a + 1:b, 0] - p[a, 0], p[a + 1:b, 1] - p[a, 1])
        else:
            d = np.abs(ab[0] * (p[a + 1:b, 1] - p[a, 1]) - ab[1] * (p[a + 1:b, 0] - p[a, 0]))
            d /= math.hypot(*ab)
        i = a + 1 + int(np.argmax(d))
        if d[i - a - 1] > tolerance:
            out.add(i)
            split(a, i)
            split(i, b)

    for a, b in zip(keep, keep[1:]):
        split(a, b)
    return sorted(out)


def snap_roads(ribbons, blend=5.0, tolerance=0.15):
    """Moves the centerline of the drivable roads to the center of their surface in the
    orthophoto (see road_ribbons()). A junction (a vertex shared by roads) moves to the mean
    of the fitted centers of the roads that go through it (or that end there, if none goes
    through), and the roads bend to it over `blend` meters."""
    def key(v):
        return (round(v[0], 2), round(v[1], 2))

    def arclength(p):
        return np.r_[0, np.cumsum(np.hypot(*np.diff(p, axis=0).T))]

    uses = {}
    for rb in ribbons:
        p = np.asarray(rb["road"]["utm"], dtype=float)
        for j, (v, sv) in enumerate(zip(p, arclength(p))):
            uses.setdefault(key(v), []).append((rb, sv, j in (0, len(p) - 1)))
    junctions = {}
    for kv, lst in uses.items():
        if len(lst) > 1:
            through = [u for u in lst if not u[2]] or lst
            junctions[kv] = np.mean([[np.interp(sv, rb["s"], rb["center"][:, d]) for d in (0, 1)]
                                     for rb, sv, _ in through], axis=0)
    moved = 0.0
    for rb in ribbons:
        orig = np.asarray(rb["road"]["utm"], dtype=float)
        sv = arclength(orig)
        # fitted centers, or the OSM vertices for roads not found in the orthophoto:
        pts, s = (rb["center"].copy(), rb["s"]) if rb["found"] else (orig.copy(), sv)
        ctrl = sorted(((sv[j], junctions[key(v)] - np.array([np.interp(sv[j], s, pts[:, d]) for d in (0, 1)]))
                       for j, v in enumerate(orig) if key(v) in junctions), key=lambda c: c[0])
        cs = []
        cd = []
        for i, (sk, dk) in enumerate(ctrl):
            if i == 0 or sk - blend > ctrl[i - 1][0]:
                cs.append(sk - blend)
                cd.append((0.0, 0.0))
            cs.append(sk)
            cd.append(dk)
            if i + 1 == len(ctrl) or sk + blend < ctrl[i + 1][0]:
                cs.append(sk + blend)
                cd.append((0.0, 0.0))
        keep = [0, len(pts) - 1]
        if cs:
            order = np.argsort(cs, kind="stable")
            cs = np.asarray(cs)[order]
            cd = np.asarray(cd)[order]
            pts += np.c_[np.interp(s, cs, cd[:, 0]), np.interp(s, cs, cd[:, 1])]
            for sk, _ in ctrl:
                k = int(np.argmin(np.abs(s - sk)))
                keep.append(k)
                pts[k] = junctions[key(orig[int(np.argmin(np.abs(sv - sk)))])]
        new = pts[simplify_polyline(pts, tolerance, keep)]
        moved = max(moved, float(np.max([closest_on_polyline(v, orig)[0] for v in new])))
        rb["road"]["utm"] = [tuple(v) for v in new]
    print("Road centerlines moved to the orthophoto: %d junctions, max shift %.1f m" % (len(junctions), moved))


def resample_ribbon(rb, step):
    c = rb["center"]
    s = np.r_[0, np.cumsum(np.hypot(*np.diff(c, axis=0).T))]
    ss = np.linspace(0, s[-1], max(int(np.ceil(s[-1] / step)), 1) + 1)
    return np.c_[np.interp(ss, s, c[:, 0]), np.interp(ss, s, c[:, 1])], np.interp(ss, s, rb["half_width"])


def smooth_noise(shape, scale, rng):
    """Unit variance noise with blobs of about `scale` meters, at TEXTURE_RES."""
    step = max(int(round(scale / TEXTURE_RES / 2)), 1)
    v = rng.standard_normal((shape[0] // step + 2, shape[1] // step + 2)).astype(np.float32)
    v = ndimage.gaussian_filter(v, 1.0)
    if step > 1:
        v = ndimage.zoom(v, step, order=1)
    v = v[: shape[0], : shape[1]]
    return (v - v.mean()) / v.std()


def ground_texture(ortho, ribbons, seed=1):
    """Ground texture at TEXTURE_RES (orthophoto pixel layout), and its classes (0: soil,
    1: paved road, 2: unpaved road).

    The orthophoto is upsampled; next to the road edges, its colors are replaced by the mean
    color of their side of the edge, so the edges are as sharp as the texture. Then each class
    gets its own fine brightness pattern: soil clods, asphalt, or gravel with wheel ruts.
    """
    rng = np.random.default_rng(seed)
    xmin, ymin, xmax, ymax = BOX_UTM
    shape = (int(round((ymax - ymin) / TEXTURE_RES)), int(round((xmax - xmin) / TEXTURE_RES)))

    # Road classes: disks along each ribbon (paved roads drawn last, on top)
    img = Image.new("L", (shape[1], shape[0]), 0)
    draw = ImageDraw.Draw(img)
    for cls in (2, 1):
        for rb in ribbons:
            if rb["class"] != cls:
                continue
            pts, half = resample_ribbon(rb, 0.25)
            for (x, y), h in zip(pts, half):
                u = (x - xmin) / TEXTURE_RES
                v = (ymax - y) / TEXTURE_RES
                rr = h / TEXTURE_RES
                draw.ellipse((u - rr, v - rr, u + rr, v + rr), fill=cls)
    cls = np.array(img)

    # Ragged edges on unpaved roads:
    inside = ndimage.distance_transform_edt(cls > 0) * TEXTURE_RES
    outside = ndimage.distance_transform_edt(cls == 0) * TEXTURE_RES
    edge = smooth_noise(shape, 0.4, rng) * 0.12
    unpaved_near = ndimage.binary_dilation(cls == 2, iterations=4)
    cls[(cls == 2) & (inside - edge < 0.05)] = 0
    cls[(cls == 0) & unpaved_near & (outside + edge < -0.05)] = 2
    to_edge = np.where(cls > 0, inside, outside)
    del inside, outside, edge, unpaved_near

    # Orthophoto, with the mean color of each side near the road edges:
    small = np.asarray(Image.fromarray(cls).resize((ortho.shape[1], ortho.shape[0]), Image.NEAREST))
    f = ortho.astype(np.float32)
    tex = np.asarray(Image.fromarray(ortho).resize((shape[1], shape[0]), Image.LANCZOS)).astype(np.float32)
    w = np.clip(1.0 - to_edge / 0.5, 0.0, 1.0)[..., None]
    for c in range(3):
        m = (small == c).astype(np.float32)
        mean = ndimage.gaussian_filter(f * m[..., None], (3.0, 3.0, 0)) / np.maximum(
            ndimage.gaussian_filter(m, 3.0), 1e-3)[..., None]
        mean = np.asarray(Image.fromarray(np.clip(mean, 0, 255).astype(np.uint8)).resize(
            (shape[1], shape[0]), Image.BILINEAR)).astype(np.float32)
        sel = cls == c
        tex[sel] += w[sel] * (mean[sel] - tex[sel])
    del w, to_edge

    # Fine brightness patterns:
    fine = rng.standard_normal(shape).astype(np.float32)
    clods = smooth_noise(shape, 0.3, rng)
    patches = smooth_noise(shape, 1.5, rng)
    mod = 1.0 + 0.03 * fine + 0.06 * clods + 0.05 * patches  # soil
    sel = cls == 1  # asphalt: fine and uniform
    mod[sel] = 1.0 + 0.03 * fine[sel] + 0.02 * clods[sel] + 0.03 * patches[sel]
    sel = cls == 2  # gravel, compacted along the wheel ruts
    if sel.any():
        pts = np.concatenate([resample_ribbon(rb, 0.25)[0] for rb in ribbons if rb["class"] == 2])
        rr, cc = np.nonzero(sel)
        dist, _ = cKDTree(pts).query(np.c_[xmin + (cc + 0.5) * TEXTURE_RES, ymax - (rr + 0.5) * TEXTURE_RES])
        rut = np.exp(-(((dist - WHEEL_RUT_OFFSET) / 0.25) ** 2)).astype(np.float32)
        ridge = np.exp(-((dist / 0.35) ** 2)).astype(np.float32)
        mod[sel] = (1.0 + (0.08 - 0.05 * rut) * fine[sel] + 0.06 * clods[sel] + 0.04 * patches[sel]
                    + 0.07 * rut - 0.05 * ridge)
    tex = np.clip(tex * mod[..., None], 0, 255).astype(np.uint8)
    print("Ground texture: %d x %d px, %.1f%% paved roads, %.1f%% unpaved roads" % (
        shape[1], shape[0], 100 * np.mean(cls == 1), 100 * np.mean(cls == 2)))
    return tex, cls


def detail_texture(color_file, out_file):
    """MVSim detail texture: gray, mean 128 (keeps the brightness), DETAIL_TEXTURE_STD contrast."""
    g = np.asarray(Image.open(color_file).convert("L"), dtype=np.float32)
    g = 128.0 + (g - g.mean()) * (DETAIL_TEXTURE_STD / g.std())
    Image.fromarray(np.clip(np.round(g), 0, 255).astype(np.uint8)).save(out_file)


# ---------------------------------------------------------------------------
# Trees
# ---------------------------------------------------------------------------
def vegetation_mask(f):
    """Tree crowns in an RGB image (float): green, or clearly darker than the bare soil around them."""
    r, g, b = f[..., 0], f[..., 1], f[..., 2]
    s = r + g + b + 1.0
    exg = (2 * g - r - b) / s
    lum = s / 3.0
    bg = ndimage.zoom(ndimage.median_filter(lum[::8, ::8], size=7), 8, order=1)
    bg = np.pad(bg, ((0, max(0, lum.shape[0] - bg.shape[0])), (0, max(0, lum.shape[1] - bg.shape[1]))),
                mode="edge")[: lum.shape[0], : lum.shape[1]]
    return ((exg > 0.035) & (lum < 125)) | ((lum < 0.72 * bg) & (exg > -0.02) & (b <= g + 4))


def detect_trees(ortho_rgb, grids, roads, footprints):
    """Tree tops: local maxima of the distance to the crown edge, in a vegetation mask."""
    mask = vegetation_mask(ortho_rgb.astype(np.float32))
    mask = ndimage.binary_closing(ndimage.binary_opening(mask, iterations=1), iterations=1)
    dt = ndimage.distance_transform_edt(mask) * ORTHO_RES
    dts = ndimage.gaussian_filter(dt, 1.0)
    peak = (dts == ndimage.maximum_filter(dts, size=int(2.2 / ORTHO_RES))) & (dt >= 0.7)
    rows, cols = np.nonzero(peak)
    x = BOX_UTM[0] + (cols + 0.5) * ORTHO_RES
    y = BOX_UTM[3] - (rows + 0.5) * ORTHO_RES
    radius = dt[rows, cols] + 0.3
    # Height from the LiDAR canopy model where it saw the tree, else from the crown size:
    h_lidar = grids.cell(x, y, ndimage.maximum_filter(grids.chm, size=5))
    h_fit = 1.0 + 1.6 * radius
    height = np.where(h_lidar > 1.2, np.minimum(h_lidar, 2.5 * h_fit), h_fit)
    keep = grids.cell(x, y, ndimage.maximum_filter(grids.bh, size=3)) < 2.0
    keep &= dist_to_polylines(x, y, roads) > radius * 0.5
    drivable = [r for r in roads if r["type"] in DRIVABLE]
    keep &= dist_to_polylines(x, y, drivable) > CROWN_MAX_SCALE * radius + TREE_ROAD_CLEARANCE
    keep &= ~points_in_any_polygon(x, y, footprints, margin=1.0)
    return np.c_[x, y, height, radius][keep]


def tree_mesh(trees, grids, to_world, seed=0):
    """Low-poly trees: a 4-sided trunk and a crown with 3 rings, with vertex colors."""
    rng = np.random.default_rng(seed)
    verts = []
    colors = []
    faces = []
    nseg = 7
    rings = ((-0.6, 0.75), (0.05, 0.95), (0.65, 1.15))  # (elevation [rad], brightness)
    for x, y, h, r in trees:
        wx, wy = to_world(x, y)
        zg = float(grids.ground_at(x, y)) - grids.z_ref
        base = float(np.clip(0.3 * h, 0.5, 1.5))
        rz = max(0.5 * (h - base), 0.4)
        zc = zg + base + rz
        n0 = len(verts)
        # trunk:
        tr = 0.08 + 0.03 * r
        for k in range(4):
            a = k * math.pi / 2 + math.pi / 4
            verts.append((wx + tr * math.cos(a), wy + tr * math.sin(a), zg - 0.3))
            verts.append((wx + tr * math.cos(a), wy + tr * math.sin(a), zc))
            colors.extend([(70, 58, 46)] * 2)
        for k in range(4):
            a0 = n0 + 2 * k
            a1 = n0 + 2 * ((k + 1) % 4)
            faces.append((a0, a1, a1 + 1))
            faces.append((a0, a1 + 1, a0 + 1))
        # crown: bottom pole, rings, top pole
        c0 = len(verts)
        base_col = np.array([52, 64, 36]) * rng.uniform(0.8, 1.2)
        verts.append((wx, wy, zc - rz))
        colors.append(tuple(np.clip(base_col * 0.6, 0, 255).astype(int)))
        rot = rng.uniform(0, 2 * math.pi)
        for ring, (el, bright) in enumerate(rings):
            for k in range(nseg):
                a = rot + (k + 0.5 * ring) * 2 * math.pi / nseg
                rr = r * math.cos(el) * rng.uniform(2.0 - CROWN_MAX_SCALE, CROWN_MAX_SCALE)
                verts.append((wx + rr * math.cos(a), wy + rr * math.sin(a),
                              zc + rz * math.sin(el) * rng.uniform(0.85, 1.15)))
                colors.append(tuple(np.clip(base_col * bright, 0, 255).astype(int)))
        verts.append((wx, wy, zc + rz))
        colors.append(tuple(np.clip(base_col * 1.3, 0, 255).astype(int)))
        top = len(verts) - 1
        for k in range(nseg):
            k1 = (k + 1) % nseg
            faces.append((c0, c0 + 1 + k1, c0 + 1 + k))
            for ring in range(len(rings) - 1):
                lo = c0 + 1 + ring * nseg
                hi = lo + nseg
                # each ring is rotated by half a segment from the one below:
                faces.append((lo + k, lo + k1, hi + k))
                faces.append((hi + k, lo + k1, hi + k1))
            hi = c0 + 1 + (len(rings) - 1) * nseg
            faces.append((top, hi + k, hi + k1))
    return np.asarray(verts, np.float32), np.asarray(colors, np.uint8), np.asarray(faces, np.int32)


def write_ply(path, verts, colors, faces):
    with open(path, "wb") as f:
        f.write((
            "ply\nformat binary_little_endian 1.0\n"
            f"element vertex {len(verts)}\n"
            "property float x\nproperty float y\nproperty float z\n"
            "property uchar red\nproperty uchar green\nproperty uchar blue\n"
            f"element face {len(faces)}\n"
            "property list uchar int vertex_indices\nend_header\n").encode())
        v = np.zeros(len(verts), dtype=[("p", "<f4", 3), ("c", "u1", 3)])
        v["p"] = verts
        v["c"] = colors
        f.write(v.tobytes())
        fc = np.zeros(len(faces), dtype=[("n", "u1"), ("i", "<i4", 3)])
        fc["n"] = 3
        fc["i"] = faces
        f.write(fc.tobytes())


# ---------------------------------------------------------------------------
# Buildings
# ---------------------------------------------------------------------------
GML = "{http://www.opengis.net/gml/3.2}"


def load_footprints(parts_gml, buildings_gml):
    use = {}
    for b in ET.parse(buildings_gml).getroot().iter():
        if b.tag.endswith("}Building"):
            lid = next((e.text for e in b.iter() if e.tag.endswith("}localId")), None)
            cu = next((e.text for e in b.iter() if e.tag.endswith("}currentUse")), None)
            if lid:
                use[lid] = cu
    xmin, ymin, xmax, ymax = BOX_UTM
    out = []
    outside = 0
    for p in ET.parse(parts_gml).getroot().iter():
        if not p.tag.endswith("}BuildingPart"):
            continue
        lid = next(e.text for e in p.iter() if e.tag.endswith("}localId"))
        floors = next((e.text for e in p.iter() if e.tag.endswith("}numberOfFloorsAboveGround")), None)
        if not floors or int(floors) < 1:
            continue
        # Only the outer ring (inner courtyards are rare here):
        ext = next(p.iter(GML + "exterior"))
        c = [float(v) for v in next(ext.iter(GML + "posList")).text.split()]
        ring = list(zip(c[0::2], c[1::2]))
        if ring[0] == ring[-1]:
            ring = ring[:-1]
        if polygon_area(ring) < 0:
            ring = ring[::-1]
        # Only those inside the area, with terrain, orthophoto and LiDAR heights:
        if not all(xmin <= x <= xmax and ymin <= y <= ymax for x, y in ring):
            outside += 1
            continue
        out.append({"id": lid, "floors": int(floors), "ring": ring,
                    "use": use.get(lid.split("_")[0]) or "1_residential"})
    if outside:
        print("Building parts not inside the area, skipped: %d" % outside)
    return out


def polygon_area(ring):
    a = 0.0
    for (x0, y0), (x1, y1) in zip(ring, ring[1:] + ring[:1]):
        a += x0 * y1 - x1 * y0
    return 0.5 * a


def points_in_polygon(px, py, ring):
    inside = np.zeros(px.size, bool)
    n = len(ring)
    for k in range(n):
        x0, y0 = ring[k]
        x1, y1 = ring[(k + 1) % n]
        cond = (y0 > py) != (y1 > py)
        xi = x0 + (py - y0) * (x1 - x0) / ((y1 - y0) if y1 != y0 else 1e-12)
        inside ^= cond & (px < xi)
    return inside


def points_in_any_polygon(px, py, footprints, margin=0.0):
    out = np.zeros(px.size, bool)
    for fp in footprints:
        ring = np.asarray(fp["ring"])
        lo = ring.min(axis=0) - margin
        hi = ring.max(axis=0) + margin
        cand = (px >= lo[0]) & (px <= hi[0]) & (py >= lo[1]) & (py <= hi[1])
        if not cand.any():
            continue
        idx = np.nonzero(cand)[0]
        inside = points_in_polygon(px[idx], py[idx], fp["ring"])
        if margin > 0:
            for (x0, y0), (x1, y1) in zip(fp["ring"], fp["ring"][1:] + fp["ring"][:1]):
                ab = np.array([x1 - x0, y1 - y0])
                t = np.clip(((px[idx] - x0) * ab[0] + (py[idx] - y0) * ab[1]) / max(ab @ ab, 1e-9), 0, 1)
                inside |= np.hypot(px[idx] - x0 - t * ab[0], py[idx] - y0 - t * ab[1]) < margin
        out[idx] |= inside
    return out


def triangulate(ring):
    """Ear clipping of a simple counterclockwise polygon; returns index triples."""
    idx = list(range(len(ring)))
    tris = []

    def cross(o, a, b):
        return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])

    guard = 0
    while len(idx) > 3 and guard < 10000:
        guard += 1
        for k in range(len(idx)):
            i0 = idx[k - 1]
            i1 = idx[k]
            i2 = idx[(k + 1) % len(idx)]
            a, b, c = ring[i0], ring[i1], ring[i2]
            if cross(a, b, c) <= 1e-9:
                continue
            if any(cross(a, b, ring[j]) >= 0 and cross(b, c, ring[j]) >= 0 and cross(c, a, ring[j]) >= 0
                   for j in idx if j not in (i0, i1, i2)):
                continue
            tris.append((i0, i1, i2))
            idx.pop(k)
            break
        else:
            break  # degenerate polygon: fan the rest
    for k in range(1, len(idx) - 1):
        tris.append((idx[0], idx[k], idx[k + 1]))
    return tris


def roof_atlas(ortho, footprints, width=1024, margin=2):
    """The orthophoto patch of each building part, packed in rows in one image, and the
    texture coordinates in it: uv(k, x, y) for the UTM point (x, y) of footprint k."""
    boxes = []
    for fp in footprints:
        ring = np.asarray(fp["ring"])
        c0 = int(np.clip(np.floor((ring[:, 0].min() - BOX_UTM[0]) / ORTHO_RES) - margin, 0, ortho.shape[1] - 1))
        c1 = int(np.clip(np.ceil((ring[:, 0].max() - BOX_UTM[0]) / ORTHO_RES) + margin, c0 + 1, ortho.shape[1]))
        r0 = int(np.clip(np.floor((BOX_UTM[3] - ring[:, 1].max()) / ORTHO_RES) - margin, 0, ortho.shape[0] - 1))
        r1 = int(np.clip(np.ceil((BOX_UTM[3] - ring[:, 1].min()) / ORTHO_RES) + margin, r0 + 1, ortho.shape[0]))
        boxes.append((r0, r1, c0, c1))
    place = {}
    x = 0
    y = 0
    row_h = 0
    for k in sorted(range(len(boxes)), key=lambda i: boxes[i][0] - boxes[i][1]):  # tallest first
        r0, r1, c0, c1 = boxes[k]
        if x + c1 - c0 > width:
            y += row_h
            x = 0
            row_h = 0
        place[k] = (y, x)
        x += c1 - c0
        row_h = max(row_h, r1 - r0)
    height = (y + row_h + 3) // 4 * 4
    atlas = np.zeros((height, width, 3), np.uint8)
    for k, (r0, r1, c0, c1) in enumerate(boxes):
        ay, ax = place[k]
        atlas[ay:ay + r1 - r0, ax:ax + c1 - c0] = ortho[r0:r1, c0:c1]

    def uv(k, ux, uy):
        r0, _, c0, _ = boxes[k]
        ay, ax = place[k]
        col = (ux - BOX_UTM[0]) / ORTHO_RES - c0 + ax
        row = (BOX_UTM[3] - uy) / ORTHO_RES - r0 + ay
        return col / width, 1.0 - row / height  # OBJ: v=0 at the image bottom

    return atlas, uv


def building_meshes(footprints, grids, to_world, roof_uv, out_dir, texture_name):
    """One OBJ with walls (color by use) and flat roofs textured with the orthophoto.
    roof_uv(k, x, y): texture coordinates of the UTM point (x, y) of footprint k."""
    v_lines = []
    vt_lines = []
    vn_lines = []
    groups = {}
    nv = 0
    nvt = 0
    nvn = 0
    heights = []
    for fk, fp in enumerate(footprints):
        ring = fp["ring"]
        rx = np.array([p[0] for p in ring])
        ry = np.array([p[1] for p in ring])
        zg = grids.ground_at(rx, ry) - grids.z_ref
        # LiDAR building height: upper quartile of the building returns inside
        lo = (np.min(rx), np.min(ry))
        hi = (np.max(rx), np.max(ry))
        i0 = max(int((lo[0] - BOX_UTM[0]) / grids.r2), 0)
        i1 = min(int((hi[0] - BOX_UTM[0]) / grids.r2) + 1, grids.bh.shape[0])
        j0 = max(int((lo[1] - BOX_UTM[1]) / grids.r2), 0)
        j1 = min(int((hi[1] - BOX_UTM[1]) / grids.r2) + 1, grids.bh.shape[1])
        h = 0.0
        if i1 > i0 and j1 > j0:
            gx, gy = np.meshgrid(BOX_UTM[0] + (np.arange(i0, i1) + 0.5) * grids.r2,
                                 BOX_UTM[1] + (np.arange(j0, j1) + 0.5) * grids.r2, indexing="ij")
            inside = points_in_polygon(gx.ravel(), gy.ravel(), ring)
            vals = grids.bh[i0:i1, j0:j1].ravel()[inside]
            vals = vals[vals > 1.5]
            if vals.size >= 4:
                h = float(np.percentile(vals, 75))
        if h < 2.2:
            h = 3.0 * fp["floors"] + 0.4
        heights.append(h)
        zb = float(zg.min()) - 0.5
        zt = float(zg.mean()) + h
        wall_use = fp["use"] if fp["use"] in WALL_COLORS else "1_residential"
        mat = "wall_" + wall_use.split("_")[-1]
        groups.setdefault(mat, [])
        groups.setdefault("roof", [])
        wpts = [to_world(x, y) for x, y in ring]
        n = len(wpts)
        for k in range(n):
            (x0, y0), (x1, y1) = wpts[k], wpts[(k + 1) % n]
            ln = math.hypot(x1 - x0, y1 - y0)
            if ln < 1e-3:
                continue
            v_lines += ["v %.3f %.3f %.3f" % (x0, y0, zb), "v %.3f %.3f %.3f" % (x1, y1, zb),
                        "v %.3f %.3f %.3f" % (x1, y1, zt), "v %.3f %.3f %.3f" % (x0, y0, zt)]
            vn_lines.append("vn %.4f %.4f 0" % ((y1 - y0) / ln, -(x1 - x0) / ln))
            nvn += 1
            a = nv + 1
            groups[mat].append("f %d//%d %d//%d %d//%d" % (a, nvn, a + 1, nvn, a + 2, nvn))
            groups[mat].append("f %d//%d %d//%d %d//%d" % (a, nvn, a + 2, nvn, a + 3, nvn))
            nv += 4
        # roof
        vn_lines.append("vn 0 0 1")
        nvn += 1
        base = nv
        for (x, y), (ux, uy) in zip(wpts, ring):
            v_lines.append("v %.3f %.3f %.3f" % (x, y, zt))
            u, v = roof_uv(fk, ux, uy)
            vt_lines.append("vt %.6f %.6f" % (u, v))
        nv += n
        tb = nvt
        nvt += n
        for a, b, c in triangulate(ring):
            groups["roof"].append("f %d/%d/%d %d/%d/%d %d/%d/%d" % (
                base + a + 1, tb + a + 1, nvn, base + b + 1, tb + b + 1, nvn,
                base + c + 1, tb + c + 1, nvn))
    with open(os.path.join(out_dir, "buildings.mtl"), "w") as f:
        f.write("newmtl roof\nKa 1 1 1\nKd 1 1 1\nmap_Kd %s\n\n" % texture_name)
        for use, col in WALL_COLORS.items():
            f.write("newmtl wall_%s\nKa %.2f %.2f %.2f\nKd %.2f %.2f %.2f\n\n" % (
                (use.split("_")[-1],) + col + col))
    with open(os.path.join(out_dir, "buildings.obj"), "w") as f:
        f.write("mtllib buildings.mtl\n")
        f.write("\n".join(v_lines + vt_lines + vn_lines) + "\n")
        for mat, fl in groups.items():
            f.write("g %s\nusemtl %s\n" % (mat, mat))
            f.write("\n".join(fl) + "\n")
    return heights


def write_readme(path):
    """The data sources and their attribution, next to the assets."""
    xmin, ymin, xmax, ymax = BOX_UTM
    with open(path, "w") as f:
        f.write(
            "%s, %.0f x %.0f m, for mvsim_tutorial/%s.world.xml.\n"
            "Generated by mvsim_tutorial/generate_demo_farmland_assets.py (MVSim repository) from:\n"
            "- Terrain (elevation.png, 16-bit, %g m, roads graded flat) and tree/building heights: PNOA-LiDAR,\n"
            "  (c) %s, CC BY 4.0.\n"
            "- Ground texture (texture.jpg, %g m/pixel, resampled from %g m) and roof textures (roofs.jpg):\n"
            "  PNOA orthophoto, (c) Instituto Geografico Nacional, CC BY 4.0. Road surfaces fitted to the\n"
            "  orthophoto along OpenStreetMap roads, (c) OpenStreetMap contributors, ODbL.\n"
            "- ground_classes.png: classes of texture.jpg pixels (0: soil, 1: paved road, 2: unpaved road).\n"
            "- Building footprints (buildings.obj, those inside the area): (c) Direccion General del Catastro.\n"
            "- Trees (trees.ply): crowns detected in the orthophoto, heights from PNOA-LiDAR; crowns end at\n"
            "  least %g m outside the tree-free band of the drivable roads.\n"
            "- Detail texture (detail_texture.png, detail_normal.png): \"Dirt02\" by cgbookcase.com, CC0 1.0.\n"
            % (AREA_NAME, xmax - xmin, ymax - ymin, WORLD_NAME, DTM_RES, LIDAR_CREDIT, TEXTURE_RES, ORTHO_RES,
               TREE_ROAD_CLEARANCE))


# ---------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--laz", nargs="+", required=True, help="PNOA-LiDAR LAZ tile(s) covering the area")
    ap.add_argument("--cache", required=True, help="Directory for the downloaded data")
    ap.add_argument("--out", required=True, help="Output directory for the world assets")
    ap.add_argument("--roads-out", help="Output road route graph GeoJSON (default: in --out)")
    ap.add_argument("--trajectory-out", help="Output demo loop trajectory (default: in --out)")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    ortho_file, parts_gml, buildings_gml, osm_file, detail_file, detail_normal_file = download_all(a.cache)
    grids = LidarGrids(a.laz)
    ortho = np.asarray(Image.open(ortho_file).convert("RGB"))
    footprints = load_footprints(parts_gml, buildings_gml)
    roads = load_roads(osm_file)
    ribbons = road_ribbons(ortho, roads, footprints)
    snap_roads(ribbons)
    grade_roads(grids, roads)

    z_ref = round(float(grids.ground_at(*ORIGIN_UTM)))
    grids.z_ref = z_ref
    lat0, lon0, scale, rot_deg = georeference(z_ref + GEOID_UNDULATION)

    def to_world(x, y):
        return (x - ORIGIN_UTM[0]) * scale, (y - ORIGIN_UTM[1]) * scale

    xmin, ymin, xmax, ymax = BOX_UTM

    # Terrain: image(row, col) = world(x, y), 16-bit
    z = grids.dtm - z_ref
    zmin = float(z.min())
    zmax = float(z.max())
    img = np.round((z - zmin) / (zmax - zmin) * 65535).astype(np.uint16)
    Image.fromarray(img).save(os.path.join(a.out, "elevation.png"))

    # Ground texture and its classes: same pixel layout as the elevation image (rows along +X)
    tex, classes = ground_texture(ortho, ribbons)
    Image.fromarray(np.ascontiguousarray(np.rot90(tex, k=-1))).save(
        os.path.join(a.out, "texture.jpg"), quality=90)
    Image.fromarray(np.ascontiguousarray(np.rot90(classes, k=-1))).save(
        os.path.join(a.out, "ground_classes.png"), optimize=True)
    del tex, classes
    detail_texture(detail_file, os.path.join(a.out, "detail_texture.png"))
    shutil.copyfile(detail_normal_file, os.path.join(a.out, "detail_normal.png"))

    # A mesh without faces cannot be loaded: none is written, and the world XML must not use it
    if footprints:
        atlas, roof_uv = roof_atlas(ortho, footprints)
        Image.fromarray(atlas).save(os.path.join(a.out, "roofs.jpg"), quality=90)
        heights = building_meshes(footprints, grids, to_world, roof_uv, a.out, "roofs.jpg")
        print("Building parts: %d, height p10/50/90: %s" % (
            len(footprints), np.percentile(heights, [10, 50, 90]).round(1)))
    else:
        print("No buildings in the area: remove the \"buildings\" block from the world XML")

    trees = detect_trees(ortho, grids, roads, footprints)
    if len(trees):
        verts, colors, faces = tree_mesh(trees, grids, to_world)
        write_ply(os.path.join(a.out, "trees.ply"), verts, colors, faces)
        print("Trees: %d, height p10/50/90: %s" % (len(trees), np.percentile(trees[:, 2], [10, 50, 90]).round(1)))
    else:
        print("No trees in the area: remove the \"trees\" block from the world XML")
    write_readme(os.path.join(a.out, "README.txt"))

    graph, junctions = road_graph(roads, to_world)
    roads_file = a.roads_out or os.path.join(a.out, "roads.geojson")
    features = route_graph_geojson(
        graph, junctions, lambda pts: world_to_lonlat(pts, lat0, lon0, z_ref + GEOID_UNDULATION, rot_deg))
    write_route_graph(features, roads_file)
    print("Roads: %d, junctions: %d, route graph features: %d -> %s" % (
        len(graph), len(junctions), len(features), roads_file))

    t, w = route_waypoints(roads, to_world)
    traj_file = a.trajectory_out or os.path.join(a.out, "farmland_loop.trajectory.xml")
    write_trajectory(traj_file, t, w)
    print("Demo loop: %.0f m, %.0f s -> %s" % (t[-1] * ROUTE_SPEED, t[-1], traj_file))

    print("\nWorld XML values:")
    print("  <georeference> latitude=%.9f longitude=%.9f height=%.2f world_to_enu_rotation_deg=%.4f"
          " (minus the grid convergence)" % (lat0, lon0, z_ref + GEOID_UNDULATION, rot_deg))
    print("  scale (true m per UTM m) = %.6f, z_ref = %d m" % (scale, z_ref))
    print("  <elevation_map> resolution=%.6f corner_min_x=%.3f corner_min_y=%.3f min_z=%.3f max_z=%.3f"
          " texture_extension_x=%.3f texture_extension_y=%.3f"
          % (DTM_RES * scale, to_world(xmin, ymin)[0], to_world(xmin, ymin)[1], zmin, zmax,
             (xmax - xmin) * scale, (ymax - ymin) * scale))
    yaw = math.degrees(math.atan2(w[1, 1] - w[0, 1], w[1, 0] - w[0, 0]))
    print("  vehicle <init_pose3d> %.2f %.2f <z> %.1f 0 0 (start of the demo loop)" % (w[0, 0], w[0, 1], yaw))


if __name__ == "__main__":
    main()
