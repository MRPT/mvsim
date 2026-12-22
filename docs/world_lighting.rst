.. _world_lighting:

Light and shadows configuration
--------------------------------------------


The lighting model uses MRPT's multi-light rendering pipeline with
**hemisphere ambient lighting**, a **directional light source** (placed at infinity)
that casts shadows, and optional **point** and **spot** light sources.
See `mrpt::viz::TLightParameters <https://docs.mrpt.org/reference/latest/struct_mrpt_viz_TLightParameters.html>`_
and `mrpt-viz <https://docs.mrpt.org/reference/latest/group_mrpt_viz_grp.html>`_ for further details.

MVSim offers a number of parameters under the global ``<lights> ... </lights>`` tag
to tune the performance and appearance of lights and shadows (all are optional).

Directional light
===================

The primary directional light (sun-like, infinitely far away, parallel rays) is always present.
Its direction is controlled via azimuth and elevation angles, and it always casts shadows
(if ``enable_shadows`` is true).

- ``<light_color>#ffffff</light_color>``: The light color (see formatting for :ref:`%color <world_value_parsing>`).

- ``<light_diffuse>0.8</light_diffuse>``: Diffuse intensity of the directional light (0 to 1).

- ``<light_specular>0.6</light_specular>``: Specular intensity of the directional light (0 to 1).

- ``<light_azimuth_deg>45.0</light_azimuth_deg>`` and ``<light_elevation_deg>70.0</light_elevation_deg>``:
  The orbit-like azimuth and elevation angles (in **degrees**) of the directional light source.
  For example, an elevation of ``90`` means a pure vertical (downwards) light.

The GUI "Lighting" panel has controls for shadows,
the point and spot lights (on/off), the light azimuth and elevation, its intensity (a factor from 0 to 2 applied to
``light_diffuse`` and ``light_specular``), and the ambient light intensity.

.. raw:: html

   <video controls autoplay loop muted> <source src="https://mrpt.github.io/videos/mvsim-docs-light-direction.mp4" type="video/mp4"> </video>


Ambient lighting
=================

MVSim uses **hemisphere ambient lighting**: surfaces facing up receive the sky ambient color,
surfaces facing down receive the ground ambient color, with smooth interpolation for
surfaces at intermediate angles. This produces a much more natural look than flat ambient,
especially for outdoor scenes.

- ``<light_ambient>0.4</light_ambient>``: Overall ambient intensity scale (0 to 1).

- ``<ambient_sky_color>#e0e8ff</ambient_sky_color>``: The ambient color for upward-facing surfaces.
  Default is a slight blue tint (``#e0e8ff``), simulating sky light.

- ``<ambient_ground_color>#403a30</ambient_ground_color>``: The ambient color for downward-facing surfaces.
  Default is a dark warm brown (``#403a30``), simulating ground-bounce light.

To get flat (non-hemisphere) ambient lighting, set both colors to the same value (e.g. ``#ffffff``).


Point lights
=============

Point lights emit in all directions from a position in world coordinates.
By default they do **not** cast shadows (see ``cast_shadows`` below). Multiple point lights
can be defined by adding ``<point_light>`` child elements inside ``<lights>``.

Each ``<point_light>`` supports the following child tags (all optional, shown with defaults):

- ``<position>X Y Z</position>``: Position in world coordinates (default: ``0 0 3``).
- ``<color>#ffffff</color>``: Light color in ``#RRGGBB[AA]`` format (default: white).
- ``<diffuse>0.8</diffuse>``: Diffuse intensity (0 to 1).
- ``<specular>0.5</specular>``: Specular intensity (0 to 1).
- ``<attenuation_constant>1.0</attenuation_constant>``: Constant attenuation factor.
- ``<attenuation_linear>0.09</attenuation_linear>``: Linear attenuation factor.
- ``<attenuation_quadratic>0.032</attenuation_quadratic>``: Quadratic attenuation factor.
- ``<range>0</range>``: Maximum reach of the light, in meters. The intensity fades smoothly to
  exactly zero at this distance. ``0`` (default) means unlimited reach.
- ``<cast_shadows>false</cast_shadows>``: Whether the light casts shadows.
  Up to 7 point/spot lights can cast shadows (8 lights in total, including the
  directional one). Each one renders the scene six more times
  (a cube shadow map) whenever something within its reach moves, so enable it only for
  the lights that matter, and give them a ``range``. Lamp models enclosing the light must
  not cast shadows themselves: use ``<cast_shadows>false</cast_shadows>`` in their
  :ref:`visual <world_visual_object>`.

The light intensity at distance *d* is: ``1 / (constant + linear*d + quadratic*d²)``,
multiplied by ``(1 - (d/range)⁴)²`` if a ``range`` is given.

Point and spot lights without shadows light through walls.
Set ``range`` to about the size of the room a lamp is in, so it does not light
neighboring rooms. To make the lamp model itself glow, use ``<model_emissive>`` in its
:ref:`visual <world_visual_object>`.


Spot lights
============

Spot lights emit in a cone from a position along a direction.
By default they do **not** cast shadows. Multiple spot lights can be defined by adding
``<spot_light>`` child elements inside ``<lights>``.

Each ``<spot_light>`` supports the following child tags (all optional, shown with defaults):

- ``<position>X Y Z</position>``: Position in world coordinates (default: ``0 0 3``).
- ``<direction>X Y Z</direction>``: Direction vector the spot points towards (default: ``0 0 -1``).
- ``<color>#ffffff</color>``: Light color in ``#RRGGBB[AA]`` format (default: white).
- ``<diffuse>0.8</diffuse>``: Diffuse intensity (0 to 1).
- ``<specular>0.5</specular>``: Specular intensity (0 to 1).
- ``<inner_cutoff_deg>12.5</inner_cutoff_deg>``: Inner cone half-angle in degrees (full intensity).
- ``<outer_cutoff_deg>17.5</outer_cutoff_deg>``: Outer cone half-angle in degrees (light fades to zero).
- ``<attenuation_constant>1.0</attenuation_constant>``: Constant attenuation factor.
- ``<attenuation_linear>0.09</attenuation_linear>``: Linear attenuation factor.
- ``<attenuation_quadratic>0.032</attenuation_quadratic>``: Quadratic attenuation factor.
- ``<range>0</range>``: Maximum reach in meters, as for point lights (``0``: unlimited).
- ``<cast_shadows>false</cast_shadows>``: Whether the light casts shadows, as for point lights.

.. note::

   Up to 8 simultaneous light sources are supported (including the primary directional light).
   This limit is defined by the shader pipeline. More lights can be defined: each rendered view
   (the GUI or a camera sensor) uses the directional light and the point/spot lights closest
   to its camera.

Point and spot lights, mostly those casting shadows, are the most expensive part of rendering.
If the simulation is slower than real time during its first seconds (the "CPU usage" in the GUI
status bar is above 100%), MVSim turns them off, with a warning in the console.
They can be turned on again with the "Point and spot lights" checkbox of the GUI "Lighting" panel.
To disable this check, use:

- ``<disable_lights_on_high_cpu_usage>false</disable_lights_on_high_cpu_usage>``
  (default: ``true``), under ``<lights>``.


Switchable lights (light groups)
=================================

Vehicles and blocks can carry their own point and spot lights, e.g. headlights, which move
with the object and can be switched on and off while the simulation runs. Each
``<light_group>`` tag, inside a vehicle or block (class or instance) definition, defines a
group of lights switched together:

.. code-block:: xml

    <light_group name="headlights" initially_on="${headlights_on|true}">
      <spot_light>
        <position>0.26 0.11 0.17</position> <direction>1 0 -0.25</direction>
        <range>12</range>
      </spot_light>
      <spot_light> ... </spot_light>
    </light_group>

    <!-- A lamp model that glows while the group is on: -->
    <visual light_group="headlights">
      <model_uri>headlight.obj</model_uri>
    </visual>

- The ``name`` attribute is required. ``initially_on`` (default: ``true``) sets the state
  at load time, and accepts :ref:`variables <world_value_parsing>`.
- ``<point_light>`` and ``<spot_light>`` take the same tags as above, with positions and
  directions given in the **object frame**.
- ``<visual>`` models with a ``light_group`` attribute keep their emissive materials
  (from the model file, or ``model_emissive``) only while the group is on.

Light groups can be switched:

- From the GUI: the "Lighting" panel has a checkbox per light group, and the "Inspector"
  panel those of the selected object.
- Via ZMQ, with the services ``set_light_state`` (``SrvSetLightState``: ``objectId``,
  ``lightGroup``, ``on``) and ``get_light_state`` (``SrvGetLightState``).
  See ``examples_python/toggle-lights.py``.
- From C++, with ``World::setLightGroupState()``.

The lights are also seen by camera sensors. The Jackal vehicle definition has headlights,
enabled with the include variable ``headlights="true"`` (see the warehouse demo world).


Shadows control
================

- ``<enable_shadows>true</enable_shadows>``. Can be used to disable casting shadows (enabled by default).
  Note that shadows may not be visible on certain ground objects, most notably, occupancy grid maps, so
  shadows not being visible on grids is not a bug.

.. raw:: html

   <video controls autoplay loop muted> <source src="https://mrpt.github.io/videos/mvsim-docs-shadows-on-off.mp4" type="video/mp4"> </video>

|


- ``<shadow_map_size>2048</shadow_map_size>``. The resolution of the `shadow map texture <https://en.wikipedia.org/wiki/Shadow_mapping>`_ in pixels.
  Larger values will give more well-defined shadow borders, at the cost of higher GPU usage. Smaller values may slightly improve speed.

.. list-table::

    * - .. figure:: https://mrpt.github.io/mvsim-models/screenshots/shadow_map_size-512.png

           shadow_map_size=512

      - .. figure:: https://mrpt.github.io/mvsim-models/screenshots/shadow_map_size-2048.png

           shadow_map_size=2048 (Default)


|


- ``<shadow_cascades>4</shadow_cascades>``. Number of `cascaded shadow maps <https://en.wikipedia.org/wiki/Shadow_mapping#Cascaded_shadow_maps>`_ (1 to 4)
  for the GUI view. More cascades give sharper shadows near the camera, but each one is an additional shadow map rendering pass.

- ``<sensor_shadow_cascades>1</sensor_shadow_cascades>``. Like ``shadow_cascades``, but for camera sensors (RGB cameras and the RGB
  part of RGBD cameras). The default of one cascade makes camera images several times faster to render. Increase it if
  sharp shadows close to the cameras are important. Depth images and LiDARs never render shadows.

- ``<shadow_max_distance>0</shadow_max_distance>`` and ``<sensor_shadow_max_distance>0</sensor_shadow_max_distance>``.
  Maximum distance from the camera, in meters, at which the shadows of the directional light are drawn, for the GUI view
  and for camera sensors, respectively. The shadow maps are spread over this distance, so shorter values give sharper shadows
  at no cost. The default of 0 is automatic: 40 m for camera sensors, and proportional to the zoom for the GUI view.
  For cameras in a house, 15 m is enough.

- ``<irradiance_volume>FILE</irradiance_volume>``. File (or URL) with the precomputed indirect light of the world, for the
  images of camera sensors, created with :doc:`mvsim-bake-light`. Default: none, with ``light_ambient`` everywhere.



- ``<light_clip_plane_min>0.1</light_clip_plane_min>`` and ``<light_clip_plane_max>900</light_clip_plane_max>``.
  The unidirectional light source is not actually placed at the infinity, but at a **large-enough distance**, defined by the ``light_clip_plane_max``
  parameter (in meters), measured from the camera look-at point. There is also a minimum distance from the light source from which to start computing
  shadows, defined by ``light_clip_plane_min``. Ideally, the smaller the range between these two numbers, the more accurate shadows will be.


- ``<shadow_bias>1e-5</shadow_bias>``, ``<shadow_bias_cam2frag>1e-5</shadow_bias_cam2frag>``, and
  ``<shadow_bias_normal>1e-4</shadow_bias_normal>`` are all ``mrpt-opengl`` heuristic parameters to
  fight the "Peter-Panning" and "shadow acne" artifacts in shadow casting [Microsoft_Shadows]_.

- ``<eye_distance_to_shadow_map_extension>2.0</eye_distance_to_shadow_map_extension>``: This unitless (meter/meter)
  scale factor determines the extension (in meters) of the light shadow-generation square fructum.

- ``<minimum_shadow_map_extension_ratio>0.005</minimum_shadow_map_extension_ratio>``: Unitless (meter/meter)
  ratio of ``light_clip_plane_max`` that determines the minimum size of the shadow map area. Larger values
  are required for larger contiguous volumes of the world are visible at once, e.g. larger rooms.


|


.. code-block:: xml
   :caption: Complete lighting configuration example

   <mvsim_world version="1.0">
    ...
    <lights>
      <!-- Primary directional light (sun) -->
      <light_azimuth_deg>160.0</light_azimuth_deg>
      <light_elevation_deg>40.0</light_elevation_deg>
      <light_color>#ffffff</light_color>
      <light_diffuse>0.8</light_diffuse>
      <light_specular>0.6</light_specular>

      <!-- Hemisphere ambient lighting -->
      <light_ambient>0.4</light_ambient>
      <ambient_sky_color>#e0e8ff</ambient_sky_color>
      <ambient_ground_color>#403a30</ambient_ground_color>

      <!-- Shadow settings -->
      <enable_shadows>true</enable_shadows>
      <!-- <shadow_map_size>4096</shadow_map_size> -->
      <!-- <sensor_shadow_cascades>2</sensor_shadow_cascades> -->

      <!-- Point light: overhead lamp -->
      <point_light>
        <position>5.0 3.0 4.0</position>
        <color>#ffe0a0</color>
        <diffuse>0.6</diffuse>
        <specular>0.3</specular>
        <attenuation_quadratic>0.05</attenuation_quadratic>
        <range>6.0</range>
      </point_light>

      <!-- Spot light: ceiling spotlight -->
      <spot_light>
        <position>0.0 0.0 5.0</position>
        <direction>0.0 0.0 -1.0</direction>
        <color>#ffffff</color>
        <diffuse>0.7</diffuse>
        <inner_cutoff_deg>15.0</inner_cutoff_deg>
        <outer_cutoff_deg>25.0</outer_cutoff_deg>
      </spot_light>
    </lights>
    ...
   </mvsim_world>


.. [Microsoft_Shadows] Common Techniques to Improve Shadow Depth Maps, Microsoft, https://learn.microsoft.com/en-us/windows/win32/dxtecharts/common-techniques-to-improve-shadow-depth-maps
