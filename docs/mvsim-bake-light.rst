.. _mvsim-bake-light:

mvsim-bake-light
================

``mvsim-bake-light`` is a command-line tool that computes the indirect light of the static objects
of a world: that of the sky coming in through windows, and all the reflections between walls, floors
and furniture. Camera sensors then use it instead of the constant ``<light_ambient>``, so indoor
images look much more realistic, at almost no cost while simulating.

It requires MRPT >= 3.9.0.

.. contents::
   :depth: 1
   :local:
   :backlinks: none

Usage
-----

1. Add the name of the file to create to the ``<lights>`` of the world. Paths are relative to the
   world file:

   .. code-block:: xml

      <lights>
         <light_azimuth_deg>30</light_azimuth_deg>
         <light_elevation_deg>40</light_elevation_deg>
         <light_diffuse>2.5</light_diffuse>
         <irradiance_volume>my_house.light</irradiance_volume>
      </lights>

2. Compute it. It takes from seconds for a room, to tens of minutes for large buildings, using all CPU
   cores, but no GPU:

   .. code-block:: bash

      mvsim-bake-light my_house.world.xml

3. Use the world as usual, in the simulator or with :doc:`mvsim-dataset-gen`. Indoors, use it together
   with the high dynamic range of cameras (``hdr``, see :doc:`sensors`), since the sun is much brighter
   than the light in a room.

The file can also be a URL, which is downloaded only once, while loading the world, and kept with the 3D models
and textures: publish new versions under a new name. If it cannot be downloaded, the simulator uses
``<light_ambient>`` instead, and :doc:`mvsim-dataset-gen` stops with an error. The worlds ``demo_home`` and ``demo_warehouse`` are examples of it. In that case, use
``--output`` to compute a new file.

Run it again after changing the static objects or the lights of the world. MVSim shows a warning if the
lights in ``<lights>`` are not those the file was computed for, but it does not check the objects, nor
their light groups.

Options
-------

- ``--output FILE``: instead of the file in the world.
- ``--step METERS`` (default: 0.15): distance between the points of the 3D grid where light is
  computed. Smaller values give more detail, e.g. below tables, but take more time and memory.
- ``--rays N`` (default: 512): minimum number of rays from each point.
- ``--noise RATIO`` (default: 0.05): where the relative error of the light is larger, more rays are
  used, up to ``--max-rays N`` (default: 4096). Use smaller values if walls look blotchy.
- ``--bounces N`` (default: 10): how many times light is reflected again, after its first reflection.
- ``--bounds X_MIN Y_MIN Z_MIN X_MAX Y_MAX Z_MAX``: region to compute. By default, that of all
  static objects, except horizontal planes, such as the ground. Out of it, the light is
  ``<light_ambient>``. It must cover whole buildings: any surface out of it is taken as outdoors.
- ``--sky RATIO`` (default: 0.4): light of the sky, relative to ``<light_diffuse>``. Its color is
  ``<ambient_sky_color>``.
- ``--threads N``: by default, all CPU cores.

What it includes
----------------

- Static objects are world elements and blocks, including 3D models, as they are at the beginning.
  They are opaque and matte, with the mean color of their texture; those which are mostly transparent
  are ignored.
- Lights: the sky, the sun (``<light_diffuse>``), ``<point_light>`` and ``<spot_light>``, light
  groups of blocks, and the objects that emit light. The file only has the reflections of the sun and
  the lamps: their direct light is added while rendering, with its shadows.
- Vehicles and actors receive this light, but they do not change it.
- All blocks are included where they are at the beginning, even those that can move. If one moves
  later, its shadow remains, and the place where it was gets ``<light_ambient>``.
- The light does not change while simulating: if a lamp is switched off, its reflections remain.
- Only the images of cameras use it: not the MVSim window, nor depth images or LiDARs.
