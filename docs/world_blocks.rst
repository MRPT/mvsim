.. _world_blocks:

Definition of blocks
--------------------------------------------

Blocks are non-vehicle objects in the simulation world, typically representing obstacles, 
furniture, buildings, or any static or dynamic object that is not a controllable robot/vehicle.

An XML block with tag name ``<block:class>`` *can* be provided for each
block *class*, then each ``<block>`` will *instantiate* a block of a particular *class*.

.. note:: 
   Blocks and vehicles share the common :ref:`Simulable <world_simulable>` and 
   :ref:`VisualObject <world_visual_object>` interfaces.


Block classes
=======================

Block classes are reusable templates defined with ``<block:class>`` tags. They allow you to
define a block type once and instantiate it multiple times with different poses or parameters.

.. code-block:: xml

    <block:class name="wooden_box">
        <mass>50.0</mass>
        <zmin>0.0</zmin>
        <zmax>1.0</zmax>
        <color>#8B4513</color>
        <ground_friction>0.8</ground_friction>
        
        <shape>
            <pt>-0.5 -0.5</pt>
            <pt>-0.5  0.5</pt>
            <pt> 0.5  0.5</pt>
            <pt> 0.5 -0.5</pt>
        </shape>
        
        <visual>
            <model_uri>https://example.com/models/box.dae</model_uri>
            <model_scale>1.0</model_scale>
        </visual>
    </block:class>


Block parameters
=======================

Blocks support the following parameters, which can be defined either in the ``<block:class>``
definition or in individual ``<block>`` instances:

Physical properties
^^^^^^^^^^^^^^^^^^^^^

- **mass**: Mass of the block in kilograms (Default: 30.0)
- **static**: Boolean indicating if the block is fixed in place (Default: false)
- **ground_friction**: Friction coefficient with the ground (Default: 0.5)
- **lateral_friction**: Lateral friction coefficient (Default: 0.5)
- **restitution**: Coefficient of restitution for collisions (Default: 0.01)
- **intangible**: If true, the block is rendered (so 3D lidars and cameras see it) but it neither collides nor acts as terrain elevation; 2D laser scanners don't see it (Default: false)

Geometry properties
^^^^^^^^^^^^^^^^^^^^^

- **zmin**: Distance from bottom of the block to ground [meters]
- **zmax**: Distance from top of the block to ground [meters]
- **color**: Block color (see :ref:`color formatting <world_value_parsing>`). With a texture, it
  multiplies the texture colors (Default: blue; white for textured blocks)
- **texture**: Optional texture image file (see :ref:`below <world_blocks_textures>`)
- **texture_size_x**, **texture_size_y**: Meters per texture repeat, horizontally and vertically
  on each face (Default: 1.0)
- **texture_top**, **texture_bottom**: Optional texture images of the top and bottom faces of
  boxes, cylinders and prisms, instead of ``texture`` (which they require), e.g. a floor and a
  ceiling on a slab, or a roof on a building
- **texture_top_size_x**, **texture_top_size_y**, **texture_bottom_size_x**,
  **texture_bottom_size_y**: Meters per repeat of those textures (Default, or 0: those of
  ``texture``)
- **normal_map**, **normal_map_top**, **normal_map_bottom**: Optional normal maps of
  ``texture``, ``texture_top`` and ``texture_bottom`` (which they require), tiled as their
  texture (OpenGL convention: green points to the image top), for relief under the lights:
  brick joints, tile grout, screw heads...

Visual properties
^^^^^^^^^^^^^^^^^^^^^

All parameters from the :ref:`VisualObject <world_visual_object>` interface apply, including:

- **visual_scale**: Per-instance override for 3D model scale, either one number or three
  (``SX SY SZ``, per axis). If specified, this overrides the ``model_scale`` defined in the
  visual model. Useful for creating size variations of the same block class. The collision
  shape of each block follows its own scale.

Example:

.. code-block:: xml

    <block class="tree" name="small_tree">
        <init_pose>10 20 0</init_pose>
        <visual_scale>0.5</visual_scale>  <!-- This tree is half size -->
    </block>
    
    <block class="tree" name="large_tree">
        <init_pose>15 25 0</init_pose>
        <visual_scale>2.0</visual_scale>  <!-- This tree is double size -->
    </block>


Block shape definition
=======================

Blocks can define their 2D collision shape in three ways:

1. Explicit polygon shape
^^^^^^^^^^^^^^^^^^^^^^^^^^^

Define the block's footprint as a polygon using ``<shape>`` tag:

.. code-block:: xml

    <shape>
        <pt>-1.0 -0.5</pt>
        <pt>-1.0  0.5</pt>
        <pt> 1.0  0.5</pt>
        <pt> 1.0 -0.5</pt>
    </shape>

2. Automatic shape from visual model
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Use ``<shape_from_visual/>`` to automatically derive the collision shape from the 3D model's 
bounding box:

.. code-block:: xml

    <block class="building">
        <visual>
            <model_uri>building.dae</model_uri>
        </visual>
        <shape_from_visual/>
    </block>

.. note::
   When using ``<shape_from_visual/>``, the ``zmin`` and ``zmax`` values are also 
   automatically extracted from the 3D model.

3. Geometric primitives
^^^^^^^^^^^^^^^^^^^^^^^^^

Use simple geometric shapes with the ``<geometry>`` tag:

.. code-block:: xml

    <!-- Cylinder -->
    <geometry type="cylinder" radius="0.5" length="2.0" vertex_count="16"/>
    
    <!-- Sphere -->
    <geometry type="sphere" radius="0.5" vertex_count="16"/>
    
    <!-- Box -->
    <geometry type="box" lx="2.0" ly="1.0" lz="1.5"/>
    
    <!-- Ramp -->
    <geometry type="ramp" lx="2.0" ly="1.0" lz="0.5"/>
    
    <!-- Semi-cylinder bump -->
    <geometry type="semi_cylinder_bump" lx="1.0" ly="0.5" lz="0.2" vertex_count="10"/>

Supported geometry types:

- **cylinder**: Requires ``radius``, ``length``, optional ``vertex_count`` (default: 10)
- **sphere**: Requires ``radius``, optional ``vertex_count`` (default: 10)
- **box**: Requires ``lx`` (length), ``ly`` (width), ``lz`` (height)
- **ramp**: Requires ``lx``, ``ly``, ``lz``
- **semi_cylinder_bump**: Requires ``lx``, ``ly``, ``lz``, optional ``vertex_count``


.. _world_blocks_textures:

Textures
=======================

Blocks with a ``<geometry>`` tag, or none (a prism from their ``<shape>``, ``zmin`` and ``zmax``),
can be textured. Like other block parameters, these tags can be given in the block class and
overridden in each block:

.. code-block:: xml

    <block:class name="brick_pillar">
        <geometry type="cylinder" radius="0.3" length="2.5" vertex_count="24"/>
        <texture>textures/bricks.png</texture>  <!-- relative to the world XML file -->
        <texture_size_x>0.5</texture_size_x>    <!-- meters per texture repeat -->
        <texture_size_y>0.5</texture_size_y>
    </block:class>

    <block name="pillar1" class="brick_pillar"> <init_pose>2 0 0</init_pose> </block>
    <block name="pillar2" class="brick_pillar"> <init_pose>4 0 0</init_pose>
        <color>#ffc0c0</color>  <!-- reddish tint -->
    </block>

Texture coordinates are in meters, so a texture keeps its physical size on blocks of any size.
Seen from outside, images on vertical faces are upright and not mirrored; on top faces, the image
top points towards +Y (block frame). Bottom faces are mapped as top faces, so they look mirrored
from below (as horizontal planes do).

- **box**: each face by its own two dimensions, starting at its corner.
- prisms (no ``<geometry>``): sides by the length along the perimeter (continuous around corners)
  and the height.
- **cylinder**: side by the arc length and the height.
- Top and bottom of boxes, prisms and cylinders: X and Y.
- **semi_cylinder_bump**: curved side by the length along its cross section and along its axis
  (the image top towards +X); ends by their width and height.
- **ramp**: the slope by its width and its length up the incline; sides and back by their width
  and height.
- **sphere**: by the arc lengths along the equator and the meridians (so the texture shrinks
  horizontally towards the poles).

Where the texture wraps around (the perimeter of prisms and cylinders, and longitude 0 of spheres,
on their +X side), a seam is visible unless the length is a multiple of ``texture_size_x``.

The top and bottom faces (those at the highest and lowest z of the block frame) can have their own
images, ``texture_top`` and ``texture_bottom``, mapped in the same way with their own sizes and
tinted by the same ``color``. They are ignored, with a warning, in spheres, ramps and
semi-cylinder bumps. If one of them cannot be decoded, its faces use ``texture``. For example:

.. code-block:: xml

    <block:class name="slab">
        <geometry type="box" lx="20" ly="10" lz="0.3"/>
        <texture>textures/concrete.png</texture>              <!-- sides -->
        <texture_top>textures/floor.png</texture_top>
        <texture_top_size_x>4</texture_top_size_x>
        <texture_top_size_y>4</texture_top_size_y>
        <texture_bottom>textures/ceiling.png</texture_bottom>  <!-- same size as <texture> -->
    </block:class>

Textures are visual only: they change neither the collision shapes and the physics, nor the
ray-traced LiDARs of ``mvsim-dataset-gen``. Sensors rendered with OpenGL do see them: cameras (in
the simulator and in ``mvsim-dataset-gen``), and in the simulator, the intensity or color of 3D
LiDARs with ``generate_intensity`` or ``generate_rgb`` (not their ranges). Untextured blocks are
rendered as before. Textures are ignored, with a warning, on blocks drawn by a ``<visual>`` 3D
model (without ``<geometry>``), which have their own materials. A missing texture file is an
error when loading the world, but the image is only decoded when the block is first rendered (if
it cannot be decoded, the block is drawn without it and the error is logged). As in untextured
blocks, the top and bottom faces of prisms are triangulated as convex polygons.

Texture images are read once per file (and again if the file changes), and all the blocks, planes
and elevation maps using a file share its pixel data, so MRPT uploads it to the GPU once per OpenGL
context (e.g. the GUI window, or the off-screen context of headless sensors) and texture options,
instead of once per object. Normal maps are shared in the same way among the objects using the
same normal map file, but not with the same file used as a color texture. Once an object using a
shared GPU texture is released (e.g. an entity removed at runtime), objects created later upload
their own copy. Images stay in memory until another world is loaded, also those of entities
removed at runtime (runtime decals do not use this cache).


Block instances
=======================

Each block class can be instantiated multiple times with the ``<block>`` tag:

.. code-block:: xml

    <block name="box1" class="wooden_box">
        <init_pose>5.0 3.0 0</init_pose>
    </block>
    
    <block name="box2" class="wooden_box">
        <init_pose>8.0 3.0 45</init_pose>
        <mass>75.0</mass>  <!-- Override class default -->
    </block>

Parameters in block instances
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

- **name**: Unique identifier for the block (required if not auto-generated)
- **class**: Reference to a ``<block:class>`` definition
- **init_pose**: Initial position in global coordinates: ``x y yaw_deg``
- Any parameter from the class definition can be overridden in the instance (instance values
  take precedence)


Blocks without classes
========================

Blocks can also be defined inline without a class:

.. code-block:: xml

    <block name="standalone_obstacle">
        <init_pose>12.0 8.0 0</init_pose>
        <mass>100.0</mass>
        <static>true</static>
        <zmin>0.0</zmin>
        <zmax>2.5</zmax>
        
        <shape>
            <pt>-2.0 -1.0</pt>
            <pt>-2.0  1.0</pt>
            <pt> 2.0  1.0</pt>
            <pt> 2.0 -1.0</pt>
        </shape>
        
        <geometry type="box" lx="4.0" ly="2.0" lz="2.5"/>
    </block>


Complete example
=======================

.. code-block:: xml

    <?xml version="1.0"?>
    <world>
        <!-- Define a reusable block class -->
        <block:class name="pallet">
            <mass>25.0</mass>
            <zmin>0.0</zmin>
            <zmax>0.15</zmax>
            <color>#A0522D</color>
            <ground_friction>0.6</ground_friction>
            
            <visual>
                <model_uri>https://mrpt.github.io/mvsim-models/pallet.dae</model_uri>
                <model_scale>0.01</model_scale>
            </visual>
            
            <shape_from_visual/>
        </block:class>
        
        <!-- Create several instances with different poses and scales -->
        <for var="i" from="0" to="4">
            <block class="pallet" name="pallet_${i}">
                <init_pose>$f{i*2.0} 5.0 0</init_pose>
                <visual_scale>$f{0.8 + i*0.1}</visual_scale>
            </block>
        </for>
        
        <!-- Static barrier -->
        <block name="barrier" static="true">
            <init_pose>0 0 0</init_pose>
            <zmin>0.0</zmin>
            <zmax>1.2</zmax>
            <color>#FF0000</color>
            <geometry type="box" lx="10.0" ly="0.2" lz="1.2"/>
        </block>
    </world>


Advanced features
=======================

Dynamic blocks
^^^^^^^^^^^^^^^^^

Blocks with ``static="false"`` (the default) participate in the physics simulation 
and can be pushed, moved, or affected by forces:

.. code-block:: xml

    <block name="movable_crate" static="false">
        <init_pose>3.0 2.0 0</init_pose>
        <mass>50.0</mass>
        <ground_friction>0.7</ground_friction>
        <geometry type="box" lx="1.0" ly="1.0" lz="1.0"/>
    </block>

Intangible blocks
^^^^^^^^^^^^^^^^^^^

Blocks with ``intangible="true"`` are rendered visually but don't collide, nor act as
terrain elevation under the wheels of vehicles:

.. code-block:: xml

    <block name="hologram" intangible="true">
        <init_pose>0 0 0</init_pose>
        <visual>
            <model_uri>ghost.dae</model_uri>
        </visual>
    </block>

This is useful for decorative elements, visual markers, or semi-transparent objects.
Since 3D lidars and cameras render the scene, they do see intangible blocks, which also
makes them a simple model of obstacles a robot can push through, like plant branches.


Tips and best practices
=========================

1. **Use classes for reusability**: Define common obstacles as classes and instantiate them multiple times
2. **Leverage** ``visual_scale`` for variety: Create size variations without defining new classes
3. **Use** ``shape_from_visual`` when possible: Automatically derive collision shapes from 3D models
4. **Combine with loops**: Use ``<for>`` loops (see :ref:`flow control <world-flow-control>`) to create patterns of blocks
5. **Minimize collision complexity**: Use simple shapes when possible for better performance
6. **Mark decorative objects** as ``intangible`` to avoid unnecessary collision checks