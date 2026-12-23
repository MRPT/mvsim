.. _world_elements:

==============
World Elements
==============

World elements define the static and dynamic components of the simulation environment in MVSim.
These elements provide visual references, terrain data, collision geometry, and logical regions
for robot simulation scenarios.

.. note::
   Texture and normal map images are read once per file (and again if the file changes), and
   their pixel data is shared by all the world elements and blocks using them, so MRPT uploads
   each file to the GPU once per OpenGL context and texture options, instead of once per element
   (details in :ref:`block textures <world_blocks_textures>`).


.. contents::
   :depth: 1
   :local:
   :backlinks: none


Occupancy Grid Map
~~~~~~~~~~~~~~~~~~

**<element class="occupancy_grid">** represents an MRPT occupancy map that defines occupied
and free space in the simulation world. This element supports collision detection with robots
and other dynamic objects.

The map can be specified using:

* A black-and-white image file (where black represents occupied cells)
* An MRPT grid map file format

**XML Configuration:**

.. code-block:: xml

   <element class="occupancy_grid">
       <file>path/to/map_image.png</file>
   </element>

**Subtags:**

* **<file>** - Specifies the file path to the image or MRPT map file


-------

|

Ground Grid
~~~~~~~~~~~

**<element class="ground_grid">** displays a metric grid overlay for visual reference in the
simulation. This element has no physical properties and serves purely for visualization purposes.

**XML Configuration:**

.. code-block:: xml

   <element class="ground_grid">
       <!-- Optional: make grid float and follow a vehicle -->
       <floating>true</floating>
       <float_center_at_vehicle_name>r1</float_center_at_vehicle_name>
   </element>

-------

|

Horizontal Plane
~~~~~~~~~~~~~~~~

**<element class="horizontal_plane">** defines a flat horizontal surface that can serve as
ground floor or ceiling. Supports textures, collision detection, and shadow rendering.

**XML Configuration:**

.. code-block:: xml

   <element class="horizontal_plane">
       <cull_face>BACK</cull_face>
       <x_min>-20</x_min>
       <y_min>-20</y_min>
       <x_max>20</x_max>
       <y_max>20</y_max>
       <z>0.0</z>
       <texture>path/to/texture.png</texture>
       <texture_size_x>2.0</texture_size_x>
       <texture_size_y>2.0</texture_size_y>
   </element>

**Subtags:**

* **<x_min>, <x_max>** - Minimum and maximum X coordinates (world units)
* **<y_min>, <y_max>** - Minimum and maximum Y coordinates (world units)
* **<z>** - Height of the plane (world units)
* **<cull_face>** - Face culling mode: NONE, FRONT, or BACK. The front face is the top one: BACK
  hides the plane seen from below (e.g. a floor), FRONT seen from above (e.g. a ceiling).
* **<grid_cell_size>** - The plane is drawn as a grid of cells of at most this size, in meters
  (default: 10; 0 draws it as a single quad; at most 256 cells per axis, larger for huge planes).
  Very large triangles get wrong shadows with some OpenGL implementations (e.g. Mesa's software
  renderer, llvmpipe); the texture is continuous across cells.
* **<texture>** - Optional texture image path (local or remote URL)
* **<normal_map>** - Optional normal map for the texture (OpenGL convention: green points to the image top)
* **<texture_size_x>, <texture_size_y>** - Meters per texture repeat along X and Y. Seen from above,
  the image is upright and not mirrored: its width along +X and its top towards +Y, repeated from
  ``(x_min, y_min)`` (the bottom-left corner of a repeat). Seen from below, the plane shows the
  mirrored image.
* **<geo_corner_sw>, <geo_corner_ne>** - Optional ``latitude longitude`` (degrees) of the
  south-west and north-east corners of a **north-up** texture image, such as an orthophoto. They
  replace ``x_min``... ``y_max``, the texture sizes and the plane horizontal position and
  orientation (only its height is kept): the image covers the plane exactly once,
  aligned with East-North, so it is correctly placed for GNSS-based localization. Requires a
  :ref:`georeference <world-georeference>` tag before the element (also supports
  ``world_to_enu_rotation`` and UTM worlds).

.. code-block:: xml

   <element class="horizontal_plane">
       <texture>orthophoto.jpg</texture>
       <geo_corner_sw>36.8630 -2.2840</geo_corner_sw>
       <geo_corner_ne>36.8642 -2.2826</geo_corner_ne>
   </element>

-------

|

Vertical Plane
~~~~~~~~~~~~~~

**<element class="vertical_plane">** creates a vertical wall defined by two endpoints. Useful
for perimeter walls, barriers, and indoor partitions.

**XML Configuration:**

.. code-block:: xml

   <element class="vertical_plane">
       <cull_face>BACK</cull_face>
       <x0>-15</x0>
       <y0>13</y0>
       <x1>-15</x1>
       <y1>-13</y1>
       <z>0.0</z>
       <height>3.0</height>
       <texture>wall_texture.png</texture>
       <texture_size_x>3.0</texture_size_x>
       <texture_size_y>3.0</texture_size_y>
   </element>

**Subtags:**

* **<x0>, <y0>** - Starting point coordinates
* **<x1>, <y1>** - Ending point coordinates
* **<z>** - Base height of the wall
* **<height>** - Wall height above the base
* **<thickness>** - Wall thickness (default: 0.02, at least 0.005, as the wall length). Walls
  thicker than 5 cm also get end caps, top and bottom faces, and reveals (jambs, lintels and sills)
  around doors and windows. Openings that start at the wall base (``z_min`` 0, as most doors) have
  no sill: the floor is seen through them, so it must also cover the wall thickness there. Wall
  pieces shorter than 5 mm left by doors have no collision shape.
* **<door>, <window>** - Optional openings, with the attributes ``position`` (of their center,
  from 0 at ``(x0, y0)`` to 1 at ``(x1, y1)``; default: 0.5), ``width`` (default: 1.0), ``z_min``
  and ``z_max`` (default: 0 and 2.1), heights above the wall base ``<z>``. Windows keep their
  collision shape. Older versions drew openings at absolute heights: to convert such a wall,
  subtract its ``<z>`` from both (e.g. with ``<z>`` 1.2, a window from 1.3 to 2.1 becomes 0.1 to
  0.9); walls at ``<z>`` 0 need no change.
* **<cull_face>** - Face culling mode: BACK (default), NONE, or FRONT. Every face is a front face
  seen from outside the wall, so BACK only skips hidden faces (and avoids flickering between the
  two sides of very thin walls seen from far away), while FRONT shows each side through the other
  one, mirrored (a warning is logged).
* **<texture>** - Optional texture image path
* **<normal_map>** - Optional normal map for the texture (OpenGL convention: green points to the image top)
* **<texture_size_x>, <texture_size_y>** - Meters per texture repeat, horizontally and vertically.
  Every face, seen from outside (from the side it faces), shows the image upright (its top up)
  and not mirrored. On the two sides of the wall, the texture repeats from their bottom-left
  corner as seen from outside, at height ``z``: at ``(x1, y1)`` on the side to the left of the
  segment from ``(x0, y0)`` to ``(x1, y1)``, and at ``(x0, y0)`` on its right side. The other
  faces continue those textures: heights also count from ``z`` (end caps and jambs), and lengths
  from ``(x0, y0)`` along the wall (top, bottom, sills and lintels), while across the thickness
  each face starts at its own edge. On horizontal faces, the image width runs from ``(x0, y0)``
  towards ``(x1, y1)``, and its top towards the left side of the wall on upward faces (top and
  sills), or towards its right side on downward faces (bottom and lintels).

-------

|

Elevation Map
~~~~~~~~~~~~~

**<element class="elevation_map">** creates a Digital Elevation Model (DEM) representing
terrain with varying heights. The mesh-based map is built from an elevation bitmap where
lighter pixels represent higher elevations and darker pixels represent lower elevations.


**XML Configuration:**

.. code-block:: xml

   <element class="elevation_map">
       <resolution>4.0</resolution>
       <elevation_image>path/to/elevation.png</elevation_image>
       <elevation_image_min_z>0.0</elevation_image_min_z>
       <elevation_image_max_z>10.0</elevation_image_max_z>
       <texture_image>path/to/texture.png</texture_image>
       <mesh_color>#808080</mesh_color>
       <corner_min_x>-24</corner_min_x>
       <corner_min_y>-2</corner_min_y>
       <texture_extension_x>8.0</texture_extension_x>
       <texture_extension_y>4.0</texture_extension_y>
   </element>

**Subtags:**

* **<elevation_image>** - Path to the elevation bitmap (grayscale image, 8 or 16 bits per pixel; use
  16-bit PNGs for real terrain models, since 256 levels give visible steps)
* **<elevation_data_matrix>** - Alternative to image: inline elevation matrix data
* **<elevation_image_min_z>** - Minimum height in world units (the darkest pixel of the image)
* **<elevation_image_max_z>** - Maximum height in world units (the lightest pixel of the image)
* **<texture_image>** - Path to texture image for the elevation mesh
* **<normal_map_image>** - Optional normal map for the texture image (rotated together with it)
* **<mesh_color>** - Mesh color in HEX RGB format (e.g., #FF0000)
* **<resolution>** - Mesh XY resolution/scale in world units
* **<corner_min_x>, <corner_min_y>** - World coordinates of the map corner
* **<texture_extension_x>, <texture_extension_y>** - Texture size in world units (0=auto)
* **<texture_image_rotate>** - Rotation angle for texture in degrees: 0, 90, -90 or 180 (clockwise for positive values)
* **<detail_texture>** - Optional detail texture: a small, high resolution image tiled over the
  terrain, which modulates the main texture (or the ``mesh_color``, if there is no main texture)
  to give sharp ground images close to cameras. The main color is multiplied by
  ``2 * value / 255`` for each detail pixel value (used as a linear factor), so a pixel value
  of 128 keeps the brightness. Visual only (it changes neither the physics nor the ray tracing
  of ``mvsim-dataset-gen``). Requires MRPT >= 3.8.0 (detail maps); with older versions it is
  ignored with a warning (and the file is not read).
* **<detail_texture_size_x>, <detail_texture_size_y>** - Meters per repeat of the detail texture
  along world X and Y (default: 1; values <= 0 are a load error). The repeats start at the
  terrain corner and do not depend on the main texture mapping (``texture_extension_x/y``,
  also negative, and ``texture_image_rotate``). Seen from above with +X to the right and +Y
  up, the detail image is upright and unmirrored.
* **<detail_normal_map>** - Optional normal map for the detail texture, tiled like it (OpenGL
  convention: green points to the image top). Giving it without ``<detail_texture>`` is a load
  error.

.. code-block:: xml

   <element class="elevation_map">
       <!-- ... -->
       <texture_image>terrain_texture.jpg</texture_image>
       <detail_texture>gravel.png</detail_texture>
       <detail_texture_size_x>0.5</detail_texture_size_x>
       <detail_texture_size_y>0.5</detail_texture_size_y>
       <detail_normal_map>gravel_normal.png</detail_normal_map>
   </element>

The main texture (``<texture_image>``) is mapped like the pixels of ``<elevation_image>``: its
rows run along +X (the first one at ``corner_min_x``) and its columns along +Y (the first one at
``corner_min_y``). Seen from above, the image is therefore rotated 90 degrees counterclockwise (its
top towards -X), but not mirrored; ``<texture_image_rotate>90</texture_image_rotate>`` shows it
upright (its top towards +Y), but no longer aligned with the pixels of ``<elevation_image>``.

.. warning::
   Do not use both **<texture_image>** and **<mesh_color>** simultaneously. Choose one method
   for coloring the elevation mesh.

-------

|

Point Cloud
~~~~~~~~~~~

**<element class="point_cloud">** allows simulating a world defined by a 3D point cloud.
Useful for loading scanned environments or LiDAR data.

**XML Configuration:**

.. code-block:: xml

   <element class="point_cloud">
       <file>path/to/pointcloud.pcd</file>
       <render_points_size>3.0</render_points_size>
   </element>

-------

|

Property Region
~~~~~~~~~~~~~~~

**<element class="property_region">** defines a non-visual world element that assigns named
properties within a 3D axis-aligned bounding box. This is useful for simulating GPS-denied
areas, zones with different friction coefficients, or other logical regions that affect
robot behavior.

Properties can have any of these types: ``bool``, ``string``, or ``double``.

**XML Configuration:**

.. code-block:: xml

   <element class="property_region">
       <property_name>gps_no_coverage</property_name>
       <value_bool>true</value_bool>
       <x_min>-5.0</x_min>
       <x_max>5.0</x_max>
       <y_min>10.0</y_min>
       <y_max>20.0</y_max>
       <!-- z limits default to [-1000, 1000] if not specified -->
       <z_min>-10.0</z_min>
       <z_max>10.0</z_max>
   </element>

**Subtags:**

* **<property_name>** - Name identifier for the property
* **<value_bool>** - Boolean property value
* **<value_string>** - String property value
* **<value_double>** - Double precision floating point value
* **<x_min>, <x_max>** - X-axis bounds of the region
* **<y_min>, <y_max>** - Y-axis bounds of the region
* **<z_min>, <z_max>** - Z-axis bounds (default: [-1000, 1000])

The bounds are in world coordinates, also in georeferenced worlds rotated wrt ENU (and they are
UTM coordinates in UTM worlds, see :ref:`world-georeference`).

**Well-Defined Properties:**

The following property names have special meanings in the simulator:

* **gps_no_coverage** (bool) - Defines zones without GPS coverage where GNSS sensors will not function

**Example - GPS-Denied Zone:**

.. code-block:: xml

   <element class="property_region">
       <property_name>gps_no_coverage</property_name>
       <value_bool>true</value_bool>
       <x_min>-5.0</x_min>
       <x_max>5.0</x_max>
       <y_min>10.0</y_min>
       <y_max>20.0</y_max>
   </element>

-------

|

SkyBox
~~~~~~

**<element class="skybox">** adds a skybox visual decoration to the simulation environment.
Provides an immersive background using six texture images representing the sky in all directions.

.. note::
   This element requires MVSim to be built against MRPT >= 2.7.0

**XML Configuration:**

.. code-block:: xml

   <element class="skybox">
       <textures>https://example.com/skybox_%s.jpg</textures>
   </element>

**Subtags:**

* **<textures>** - URI pattern with ``%s`` placeholder that will be replaced with:
  "Up", "Right", "Left", "Front", "Down", "Back" to locate the six texture files

