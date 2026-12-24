Demo worlds
===================

This page describes the worlds provided as examples ready to run within
MVSim.

.. note::
   The 3D models used in these demos belong to either the `MVSim main repository <https://github.com/MRPT/mvsim>`_
   or the `mvsim-models <https://github.com/MRPT/mvsim-models>`_ repository (and downloaded automatically 
   via :ref:`world_remote-resources`). In any case, each model is accompanied by
   its corresponding LICENSE and attribution to the author(s).

.. contents:: List of demos
   :depth: 1
   :local:
   :backlinks: none


demo_friction_zones
---------------------

Demonstrates per-region friction overrides using ``PropertyRegion`` elements.
A flat open area contains two zones with different ground properties:

- **Ice patch** (left): Very low friction coefficient (``friction_mu = 0.15``), causing the robot to slip.
- **Sand patch** (right): High rolling resistance (``friction_C_rr = 0.08``), causing the robot to decelerate.

Each zone is visually marked with a distinct ground texture. Drive the Jackal robot over
the patches to observe the effects.

.. tab-set::
    .. tab-item:: Standalone MVSim build

        .. code-block:: bash

            mvsim launch mvsim_tutorial/demo_friction_zones.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_friction_zones.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_friction_zones.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_friction_zones.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_friction_zones.world.xml
      :language: xml


demo_suspension
----------------------

A Scania truck with :ref:`chassis suspension <vehicles-suspension>` on a flat area with two
speed bumps: one across the lane, and one only under the left wheels. Drive it to see the
chassis pitch when accelerating and braking, roll in turns, and bounce over the bumps.

.. tab-set::
    .. tab-item:: Standalone MVSim build

        .. code-block:: bash

            mvsim launch mvsim_tutorial/demo_suspension.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_suspension_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_suspension.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_suspension.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_suspension.world.xml
      :language: xml


.. _demo-mecanum:

demo_mecanum
---------------------

A holonomic robot with four :ref:`mecanum wheels <vehicles-mecanum>`
(``definitions/mecanum_robot.vehicle.xml``), next to a narrow slot between two boxes, only
reachable moving sideways, and a 10 deg ramp. Drive it with the keyboard (``w/s``
forward/backward, ``q/e`` sideways, ``a/d`` turn, space to stop), a joystick, or the
``cmd_vel`` topic in ROS 2 (``linear.y`` moves it sideways): it moves in any direction while
turning, and it holds still when stopped on the ramp. The video shows a scripted drive:
forward, sideways into and out of the slot, diagonal, a straight line while turning a full
circle, up the ramp, and stopped on it.

.. tab-set::
    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_mecanum.world.xml

    .. tab-item:: ROS 2

        .. code-block:: bash

            ros2 launch mvsim launch_world.launch.py \
              world_file:=$(ros2 pkg prefix mvsim)/share/mvsim/mvsim_tutorial/demo_mecanum.world.xml

For ``ros2_control`` (``mecanum_drive_controller``), see :ref:`ros2_control`
(``vehicle:=mecanum_robot``).

.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_mecanum.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_mecanum.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_mecanum.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_mecanum.world.xml
      :language: xml


demo_warehouse
---------------------

Example of a 3D Lidar Jackal robot in a warehouse with several spaces: a storage hall with racks and a
pallet staging area, a loading dock with two dock doors (a truck parked at one of them), a robot charging
and maintenance bay, and an office. Floors have markings (aisle lines, a walkway, pallet bays, hazard
stripes), and the hall is lit by hanging lamps. The XML also illustrates how to animate an object to make it
follow a given trajectory in a loop, and a walking person.

.. tab-set::
    .. tab-item:: ROS 1

        .. code-block:: bash

            roslaunch mvsim ros1_warehouse.launch

    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_warehouse.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_warehouse.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_warehouse_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_warehouse.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_warehouse.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_warehouse.world.xml
      :language: xml

demo_road_circuit1
---------------------

Example of two Jackal robots with cameras and 3D LiDARs in a 2.5 world, including ramps, road bumps, and a bridge.
For ROS, note that having multiple robots uses namespaces even for ``/tf``, hence the ``remappings`` (see the launch file)
needed for RViz to show the sensors and send ``/cmd_vel`` commands.

.. tab-set::
    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_road_circuit1.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_road_circuit1.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim-demo-road-circuit1_world_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_road_circuit1.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_road_circuit1.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_road_circuit1.world.xml
      :language: xml


demo_indoor_outdoor
---------------------

Example of a 3D Lidar Jackal robot in a world mixing indoor and outdoor scenarios. The GNSS sensor only works while outdoors.

.. tab-set::
    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_indoor_outdoor.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_indoor_outdoor.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_indoor_outdoor_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_indoor_outdoor.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_indoor_outdoor.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_indoor_outdoor.world.xml
      :language: xml

demo_home
---------------------

A single-storey home with five rooms (living room, kitchen with a dining area,
hallway, bedroom and bathroom) connected in two loops, with photorealistic
furniture and textures with normal maps. A ceiling blocks the sun, so daylight
only enters through windows, and each room has its own lamps. The robot is a
Jackal with a 3D lidar, an RGB-D camera and an IMU.

.. tab-set::
    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_home.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_home.world.xml


.. image:: https://mrpt.github.io/mvsim-models/screenshots/mvsim-screenshot-demo-home.jpg
   :width: 100%

.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_home_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_home.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_home.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_home.world.xml
      :language: xml


demo_walls
---------------------

Example of how to define textured walls, with doors and windows.

.. tab-set::
    .. tab-item:: Standalone MVSim build

        .. code-block:: bash

            mvsim launch mvsim_tutorial/demo_walls.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_walls_v3.mp4" type="video/mp4">
     </video>
   </div>

.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_walls.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_walls.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_walls.world.xml
      :language: xml


demo_1robot
------------------

A simple 2D world defined via an occupancy grid map and a robot equipped with 2D lidars.

.. tab-set::
    .. tab-item:: ROS 1

        .. code-block:: bash

            roslaunch mvsim ros1_1robot.launch

    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_1robot.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_1robot.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_1robot_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_1robot.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_1robot.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_1robot.world.xml
      :language: xml


demo_2robots
------------------

A world with 2 simple robots and a couple of custom "blocks" (furniture).

.. tab-set::
    .. tab-item:: ROS 1

        .. code-block:: bash

            roslaunch mvsim ros1_2robots.launch

    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_2robots.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_2robots.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_2robots_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_2robots.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_2robots.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_2robots.world.xml
      :language: xml



demo_camera
------------------

Example of a robot with a camera sensor (RGB).

.. tab-set::
    .. tab-item:: ROS 1

        .. code-block:: bash

            roslaunch mvsim ros1_camera.launch

    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_camera.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_camera.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_camera_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_camera.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_camera.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_camera.world.xml
      :language: xml



demo_depth_camera
------------------

Example of a robot with a depth camera sensor (RGB+D).

.. tab-set::
    .. tab-item:: ROS 1

        .. code-block:: bash

            roslaunch mvsim ros1_depth_camera.launch

    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_depth_camera.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_depth_camera.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_depth_camera_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_depth_camera.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_depth_camera.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_depth_camera.world.xml
      :language: xml


demo_elevation_map
---------------------

Example of a 3D Lidar robot in a "2.5D" world defined by an elevation map.

.. tab-set::
    .. tab-item:: ROS 1

        .. code-block:: bash

            roslaunch mvsim ros1_elevation_map.launch

    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_elevation_map.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_elevation_map.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_elevation_map_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_elevation_map.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_elevation_map.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_elevation_map.world.xml
      :language: xml


demo_greenhouse
---------------------

Example of a 3D Lidar robot in a greenhouse. The XML illustrates features
such as XML-level variables, XML-for loops for repetitive patterns of objects,
slightly randomized-perturbations in plant poses, etc.

.. tab-set::
    .. tab-item:: ROS 1

        .. code-block:: bash

            roslaunch mvsim ros1_greenhouse.launch

    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_greenhouse.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_greenhouse.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_greenhouse_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_greenhouse.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_greenhouse.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_greenhouse.world.xml
      :language: xml


demo_turtlebot_world
---------------------

The MVSim port of the classic ROS "turtlebot world" scenario. 
The XML illustrates how to define obstacle blocks with basic geometric shapes without
external ``.dae`` or ``.stl`` files.

.. tab-set::
    .. tab-item:: ROS 1

        .. code-block:: bash

            roslaunch mvsim ros1_turtlebot_world.launch

    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_turtlebot_world.launch.py

    .. tab-item:: Standalone MVSim build

        Assuming you compiled MVSim in the directory ``MVSIM_ROOT``,
        with cmake build directory ``build-Release``, run:

        .. code-block:: bash

            cd MVSIM_ROOT
            build-Release/bin/mvsim launch mvsim_tutorial/demo_turtlebot_world.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_turtlebot_world_v3.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_turtlebot_world.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_turtlebot_world.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_turtlebot_world.world.xml
      :language: xml


.. _demo-ouster-rev8:

demo_ouster_rev8
---------------------

A Jackal robot with an Ouster Rev8 RGB 3D LiDAR (``definitions/ouster-rev8.sensor.xml``),
an IMU and a GNSS sensor, in a 160x160 m outdoor scenario intended for collecting
datasets: a village with houses, a paved square, parked cars and three people walking
in closed loops (one of them on a hill, following the terrain), surrounded by hills with
trees, a ring road and a road up to a hilltop.

The robot is teleoperated by default. To drive it unattended along a fixed loop through
the village (``definitions/trajectories/village_loop.trajectory.xml``), set the
environment variable ``MVSIM_DEMO_TRAJECTORY=1``. The terrain height map and texture are
generated by ``mvsim_tutorial/generate_demo_ouster_rev8_terrain.py``.

.. tab-set::
    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_ouster_rev8.launch.py

    .. tab-item:: Standalone MVSim build

        .. code-block:: bash

            mvsim launch mvsim_tutorial/demo_ouster_rev8.world.xml

            # Unattended, along a fixed loop:
            MVSIM_DEMO_TRAJECTORY=1 mvsim launch mvsim_tutorial/demo_ouster_rev8.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_ouster_rev8.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_ouster_rev8.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_ouster_rev8.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_ouster_rev8.world.xml
      :language: xml


.. _demo-farmland:

demo_farmland
---------------------

A real place: 700x610 m of olive and almond groves, farmhouses, local roads and dirt tracks
near Velez-Rubio (Almeria, Spain), rebuilt from public, georeferenced data: the terrain from
PNOA-LiDAR (1 m, as a 16-bit elevation image), the PNOA orthophoto as its texture (0.25 m per
pixel, resampled to 0.1 m with sharp road edges, plus a detail texture for close views), about
5000 trees at their real positions and heights, and the buildings from the Spanish Cadastre
footprints. The class of each texture pixel (soil, paved or unpaved road) is also saved, e.g. as
ground truth for road segmentation. The world X/Y axes follow the UTM zone 30N grid, so GNSS
readings match the real place (e.g. on any web map). The trees and buildings are intangible
blocks: the simulated cameras and 3D LiDARs see them, but ``mvsim-dataset-gen`` does not
ray-trace them.

A pickup with a 64-ring 3D LiDAR, a front camera, an IMU, a low-cost GNSS receiver (meters of
slowly varying error, no RTK) and wheel odometry with systematic errors drives a 1.1 km loop of farm roads
unattended (``definitions/trajectories/farmland_loop.trajectory.xml``); set
``MVSIM_DEMO_TRAJECTORY=0`` to teleoperate it instead. A second, ideal GNSS sensor
(``gps_ground_truth``) publishes its true position. Other environment variables:

- ``MVSIM_GNSS_WHITE_STD`` (default 0.5 m), ``MVSIM_GNSS_CORRELATED_STD`` (2.0 m) and
  ``MVSIM_GNSS_CORRELATED_TIME`` (120 s): GNSS errors.
- ``MVSIM_ODOM_X_MULTIPLIER`` (1.02) and ``MVSIM_ODOM_YAW_MULTIPLIER`` (0.97): wheel odometry errors.
- ``MVSIM_RANDOM_SEED`` (1): seed of the sensor noise, for reproducible runs.
- ``MVSIM_FARMLAND_CAMERA_DEPTH`` (0): set to 1 to add a depth camera aligned with the front camera
  (``camera_front_depth``), e.g. to label its pixels.
- ``MVSIM_FARMLAND_ASSETS``: a local directory with the world assets, instead of downloading them.

``mvsim_tutorial/demo_farmland_roads.geojson`` has the drivable road network as a route graph
(GeoJSON format of nav2_route), e.g. for autonomous driving experiments. Its nodes are in WGS84
longitude/latitude (frame ``wgs84``, as the simulated GNSS), understood by ``mrpt_route_planner``
(nav2_route itself expects nodes in TF frames). Each edge has the lane offset of its road (0 on
one-way roads) and, as ``width``, the width of the band kept free of trees around it (9 m for
tertiary roads, 5 m for tracks), wider than the road surface.

The assets are generated by ``mvsim_tutorial/generate_demo_farmland_assets.py`` from public data,
and downloaded on first use (a zip in the mvsim-models repository). For another place in Spain,
edit the constants at its top: the area (``BOX_UTM``, ``ORIGIN_UTM``, and ``UTM_EPSG`` in other
UTM zones), the geoid undulation of the site (``GEOID_UNDULATION``), the lanes missing in
OpenStreetMap (``EXTRA_LANES``) and the demo loop (``ROUTE``); then pass it the PNOA-LiDAR tiles
of the area, and paste the values it prints into the world XML.

Data: (c) Instituto Geografico Nacional (PNOA orthophoto and LiDAR, CC BY 4.0; PNOA-LiDAR also
(c) Junta de Andalucia, REDIAM), (c) Direccion General del Catastro, (c) OpenStreetMap
contributors (ODbL); detail texture: cgbookcase.com (CC0).

.. tab-set::
    .. tab-item:: ROS 2
        :selected:

        .. code-block:: bash

            ros2 launch mvsim demo_farmland.launch.py

    .. tab-item:: Standalone MVSim build

        .. code-block:: bash

            mvsim launch mvsim_tutorial/demo_farmland.world.xml


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_farmland.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_farmland.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_farmland.world.xml
      :language: xml


demo_trajectory
---------------------

Demonstrates the :ref:`exactly reproducible trajectories <exactly-reproducible-trajectories>`
feature: a differential-drive robot is driven along a closed-form, time-parameterized
``(t, x, y)`` polyline given directly in the XML, instead of being teleoperated or
controlled by a planner. A ``<controller class="trajectory">`` reads the waypoint list
and drives the vehicle with a pure-pursuit strategy, so the same path is reproduced
exactly every run -- useful for offline experiments that need repetitive or predefined
motion (e.g. benchmarking a perception/SLAM pipeline, or regression-testing sensor data).

The world file uses an ``<include>`` to select, at the top via a ``TRAJECTORY`` variable,
between three predefined trajectory snippets under ``definitions/trajectories/``:

- ``square_loop`` (default): an 8x8m square, repeating forever.
- ``figure_eight``: a smooth lemniscate, repeating forever.
- ``point_to_point``: a single S-curve run, then the vehicle stops.

The vehicle carries a 3D LiDAR (Velodyne VLP-16) and a GNSS/GPS sensor.

.. tab-set::
    .. tab-item:: Standalone MVSim build

        .. code-block:: bash

            mvsim launch mvsim_tutorial/demo_trajectory.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_trajectory.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_trajectory.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_trajectory.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_trajectory.world.xml
      :language: xml


demo_trajectory_ackermann
---------------------------

Same :ref:`exactly reproducible trajectories <exactly-reproducible-trajectories>` demo as
``demo_trajectory``, but for a car-like (Ackermann) vehicle instead of a differential-drive
one, showing that the ``<controller class="trajectory">`` pure-pursuit driver works for any
non-holonomic vehicle type in MVSim.

.. tab-set::
    .. tab-item:: Standalone MVSim build

        .. code-block:: bash

            mvsim launch mvsim_tutorial/demo_trajectory_ackermann.world.xml


.. raw:: html

   <div style="width: 100%; overflow: hidden;">
     <video controls autoplay loop muted style="width: 100%;">
       <source src="https://mrpt.github.io/videos/mvsim_demo_trajectory_ackermann.mp4" type="video/mp4">
     </video>
   </div>


.. dropdown:: World XML code

   File: `mvsim_tutorial/demo_trajectory_ackermann.world.xml <https://github.com/MRPT/mvsim/blob/develop/mvsim_tutorial/demo_trajectory_ackermann.world.xml>`_

   .. literalinclude:: ../mvsim_tutorial/demo_trajectory_ackermann.world.xml
      :language: xml


