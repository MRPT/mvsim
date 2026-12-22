Sensors
===================

This page describes the predefined sensors and their parameters.

.. contents::
   :depth: 2
   :local:
   :backlinks: none

Sensor definition and common parameters
-----------------------------------------

A sensor is attached to a vehicle by adding an XML block with the 
tag name ``<sensor>.... </sensor>`` inside:

- the ``<vehicle>...</vehicle>`` that instantiates a particular robot, or
- the ``<vehicle:class>`` to have *all* vehicles of that type with the same sensors installed.

All sensors, via the common base C++ class ``mvsim::SensorBase``, have the 
common parameters below, with their meaning explained in the XML comments.

.. code-block:: xml

	<!-- 
	 ``class``: One of the registered sensor classes.
	 ``name``: A name for the sensor, must be unique for each robot. If not provided,
	           an automatic name will be generated. The name is important since it is
	           used when publishing the sensor ROS or ZMQ topics.
	-->
	<sensor class="camera" name="camera1">
		<!-- Period (in seconds) between each sensor observation.
		     Mathematical expressions can be used with $f{} to specify rates in Hz.
		 -->
		<sensor_period>0.1</sensor_period>
		<!-- <sensor_period>$f{1/20.0}</sensor_period> -->

		<!-- See notes below -->
		<visual>
			...
		</visual>

		<!-- Publish sensor on MVSIM ZMQ topic? (Note, **not** related to ROS at all) -->
		<!-- <publish>
			<publish_topic>/${PARENT_NAME}/${NAME}</publish_topic>
		</publish> -->
	</sensor>

The ``<visual>`` tag is explained in the :ref:`world_visual_object`, and
the ``<publish>`` tag in :ref:`world_simulable`, since those tags are common
to sensors and many other entities.

Also, note that you can use the XML-level variables ``${PARENT_NAME}`` and 
``${NAME}`` anywhere inside the sensor definition tag to refer to the parent vehicle and own sensor names,
respectively.

Each sensor ``class`` has its own additional parameters, listed in the next sections.


3D LiDARs
-----------------------------------------

HELIOS 32 (26 deg FOV)
##########################

.. image:: https://mrpt.github.io/imgs/mvsim-lidar-helios32-26.png
   :width: 100%
   :alt: sensor preview in MVSim

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/helios-32-FOV-26.sensor.xml"
		  sensor_x="0.10" sensor_z="0.30"
		  sensor_std_noise="0.005"
		  sensor_name="lidar1"
		  sensor_rate="10.0"
		/>


.. dropdown:: All parameters available in helios-32-FOV-26.sensor.xml

   File: `mvsim_tutorial/definitions/helios-32-FOV-26.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/helios-32-FOV-26.sensor.xml>`_

   .. literalinclude:: ../definitions/helios-32-FOV-26.sensor.xml
      :language: xml

|

HELIOS 32 (31 deg FOV)
##########################

.. image:: https://mrpt.github.io/imgs/mvsim-lidar-helios32-31.png
   :width: 100%
   :alt: sensor preview in MVSim

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/helios-32-FOV-31.sensor.xml"
		  sensor_x="0.10" sensor_z="0.30"
		  sensor_std_noise="0.005"
		  sensor_name="lidar1"
		  sensor_rate="10.0"
		/>


.. dropdown:: All parameters available in helios-32-FOV-31.sensor.xml

   File: `mvsim_tutorial/definitions/helios-32-FOV-31.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/helios-32-FOV-31.sensor.xml>`_

   .. literalinclude:: ../definitions/helios-32-FOV-31.sensor.xml
      :language: xml

|

HELIOS 32 (70 deg FOV)
##########################

.. image:: https://mrpt.github.io/imgs/mvsim-lidar-helios32-70.png
   :width: 100%
   :alt: sensor preview in MVSim

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/helios-32-FOV-70.sensor.xml"
		  sensor_x="0.10" sensor_z="0.30"
		  sensor_std_noise="0.005"
		  sensor_name="lidar1"
		  sensor_rate="10.0"
		/>

.. dropdown:: All parameters available in helios-32-FOV-70.sensor.xml

   File: `mvsim_tutorial/definitions/helios-32-FOV-70.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/helios-32-FOV-70.sensor.xml>`_

   .. literalinclude:: ../definitions/helios-32-FOV-70.sensor.xml
      :language: xml

|

OUSTER OS1
##########################

.. image:: https://mrpt.github.io/imgs/mvsim-lidar-ouster-os1.png
   :width: 100%
   :alt: sensor preview in MVSim

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/ouster-os1.sensor"
		  sensor_x="0.10" sensor_z="0.30"
		  sensor_std_noise="0.005"
		  sensor_name="lidar1"
		  sensor_period_sec="0.10"
		/>

.. dropdown:: All parameters available in ouster-os1.sensor.xml

   File: `mvsim_tutorial/definitions/ouster-os1.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/ouster-os1.sensor.xml>`_

   .. literalinclude:: ../definitions/ouster-os1.sensor.xml
      :language: xml

|


OUSTER Rev8 (RGB)
##########################

Ouster Rev8 3D LiDAR with per-point RGB color, as the "native color" models of
that sensor family. Default: OS1 (45 deg vertical FOV), 128 channels, 1024 columns
at 10 Hz. Other models and modes are set with the include variables (e.g.
``vert_fov_degrees="90"`` for an OS0, ``vert_nrays="256" sensor_horz_nrays="4096"
sensor_period_sec="0.2"`` for the 4096x256 at 5 Hz mode).

Each point has the fields ``x y z intensity t ring color_r color_g color_b``,
with the color (uint8) of the rendered scene where the ray hits, from the same
render used for the ranges. The ROS 2 node publishes them as a ``PointCloud2``
with a packed ``rgb`` float32 field (as PCL and ``ouster-ros`` with
``point_type: xyzrgb`` do), so RViz shows it with the ``RGB8`` color transformer.
See the :ref:`demo_ouster_rev8 <demo-ouster-rev8>` demo world.

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/ouster-rev8.sensor.xml"
		  sensor_x="0.0" sensor_z="0.55"
		  sensor_name="lidar1"
		/>

.. dropdown:: All parameters available in ouster-rev8.sensor.xml

   File: `mvsim_tutorial/definitions/ouster-rev8.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/ouster-rev8.sensor.xml>`_

   .. literalinclude:: ../definitions/ouster-rev8.sensor.xml
      :language: xml

|

**Per-point RGB in any 3D LiDAR:** add ``<generate_rgb>true</generate_rgb>`` to any
``lidar3d`` sensor. It requires reading back the rendered color image, so it is
slower than a depth-only lidar (as ``<generate_intensity>``, which takes the
intensity from the grayscale of the same image). Lidars without these options
render depth only. The color is taken without shadows. The offline ray tracer
``mvsim-dataset-gen`` has no colors and ignores ``generate_rgb``.

|


RoboSense Airy (dome)
##########################

A dome LiDAR: 96 channels from the horizontal (1.3 deg) up to the zenith
(88.7 deg), 360 deg around in 900 steps, 10 Hz, with the per-beam elevations of
a production unit. Its rays reach the zenith, so it uses ``<render_mode>cubemap</render_mode>``
(see below).

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/robosense-airy.sensor.xml"
		  sensor_x="0.0" sensor_z="0.55"
		  sensor_name="lidar1"
		/>

.. dropdown:: All parameters available in robosense-airy.sensor.xml

   File: `mvsim_tutorial/definitions/robosense-airy.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/robosense-airy.sensor.xml>`_

   .. literalinclude:: ../definitions/robosense-airy.sensor.xml
      :language: xml

|

**Render modes of 3D LiDARs:** ``<render_mode>`` selects how the scan is
rendered with OpenGL. ``cylinder`` (default): three depth images of 120 deg
around the vertical axis; their height grows with the tangent of the largest
elevation, so rays 85 deg or more above or below the horizontal are refused (and
beyond 75 deg a warning suggests the cubemap).
``cubemap``: one square depth image per face of a cube around the sensor (only
the faces some ray goes through, e.g. 5 for a dome), for any ray direction;
each face is sized so that its pixels, at its center, are at most as wide as
the azimuth step at the horizon and the closest rings (``horz_resolution_factor``
and ``vert_resolution_factor`` scale it), and they only get finer towards its
edges. Faces are limited to 8192 pixels: e.g. rings 0.01 deg apart are refused.
In this mode the points of a scan come grouped by cube face (front, left,
back, right, up, down), not in azimuth order: use their ``ring`` field and
azimuth to organize them.

These render limits are checked at the first scan, not when loading the world,
since ``mvsim-dataset-gen`` (exact ray tracing, no rendering) accepts any ray
angles; the simulator then logs the error and closes.
Whatever ``min_range``, the renders do not see surfaces closer than 1 cm to
their image plane (a closer near clip plane would make all ranges coarser), so
the shortest possible return is 1 cm along the axis of a render, and for its
most oblique rays up to 1.8 cm (cubemap) or 2 cm / cos(largest elevation)
(cylinder: 2 cm for horizontal rays, 8 cm at 75 deg, 23 cm close to 85 deg).

|


Velodyne VLP-16
##########################

.. image:: https://mrpt.github.io/imgs/mvsim-lidar-velodyne-vlp16.png
   :width: 100%
   :alt: sensor preview in MVSim

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/velodyne-vlp16.sensor"
		  sensor_x="0.10" sensor_z="0.30"
		  sensor_std_noise="0.005"
		  sensor_name="lidar1"
		  sensor_rpm="600"
		/>

.. dropdown:: All parameters available in velodyne-vlp16.sensor.xml

   File: `mvsim_tutorial/definitions/velodyne-vlp16.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/velodyne-vlp16.sensor.xml>`_

   .. literalinclude:: ../definitions/velodyne-vlp16.sensor.xml
      :language: xml

----

.. _sensors-rgb-camera:

RGB camera
------------------

A regular RGB (color) pin-hole camera, with optional lens distortion and pixel noise.
The user must provide the camera intrinsic and extrinsic parameters:

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/camera.sensor.xml"
			sensor_x="0.1" sensor_y="0.0" sensor_z="0.8"
			ncols="800"    nrows="600"
			cx="$f{800/2}" cy="$f{600/2}"
			fx="800" fy="800"
			sensor_period_sec="$f{1/20.0}"
			clip_min="0.02" clip_max="300"
			sensor_visual_scale="0.2"
		/>

Optional **lens distortion** (``distortion_model=plumb_bob`` with ``k1``, ``k2``, ``p1``, ``p2``,
``k3``, as in OpenCV and ROS ``camera_info``, or ``distortion_model=kannala_brandt`` for fisheye
lenses, with ``k1``, ``k2``, ``k3``, ``k4``) and Gaussian **pixel noise** (``image_noise_std``, in
intensity levels), both applied on the GPU while rendering. The published ``camera_info`` includes
the distortion model and coefficients, so standard rectification gives back the pinhole image.
They require MRPT >= 3.6.0 (loading a world that uses them fails with older versions).

Both are disabled by default. To quickly try them in all the tutorial worlds and vehicle
definitions with an RGB or RGB-D camera, set the environment variables ``MVSIM_CAMERA_DISTORTION=plumb_bob`` (with
``k1=-0.25``, ``k2=0.07``) and/or ``MVSIM_CAMERA_NOISE_STD=2.0`` (any noise std):

.. code-block:: bash

	MVSIM_CAMERA_DISTORTION=plumb_bob mvsim launch mvsim_tutorial/demo_camera.world.xml

Example: a camera with barrel distortion and some pixel noise:

.. code-block:: xml

	<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/camera.sensor.xml"
		sensor_x="0.1" sensor_y="0.0" sensor_z="0.8"
		ncols="800"    nrows="600"
		cx="$f{800/2}" cy="$f{600/2}"
		fx="500" fy="500"
		distortion_model="plumb_bob"
		k1="-0.25" k2="0.07" p1="0" p2="0" k3="0"
		image_noise_std="2.0"
	/>

.. dropdown:: All parameters available in camera.sensor.xml

   File: `mvsim_tutorial/definitions/camera.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/camera.sensor.xml>`_

   .. literalinclude:: ../definitions/camera.sensor.xml
      :language: xml

High dynamic range and exposure
###############################

By default, all light above 1 is clipped to white, and there is no exposure. With ``hdr`` set to
``true``, camera images keep the light of the whole scene, and convert it into an image as a real
camera does. Use it in worlds with much brighter areas than others, e.g. sunlit windows seen from
inside a room, with the ``light_diffuse`` of the sun well above 1. It requires MRPT >= 3.9.0: with
older versions, the simulator ignores it with a warning, and :doc:`mvsim-dataset-gen` stops with an
error.

- ``hdr_auto_exposure``: ``true`` (default) for an automatic exposure, which makes the average
  (logarithmic) luminance of each image ``hdr_auto_key`` (default: 0.24), changing the light by
  ``hdr_auto_min_ev`` to ``hdr_auto_max_ev`` stops (default: -5 to 5).
- ``hdr_auto_adaptation``: how much the automatic exposure and white balance move towards those of
  each new image, from 0 (never, after the first image) to 1 (default: at once). Use lower values to
  simulate a camera with a slow reaction.
- ``hdr_exposure_ev``: exposure in stops, if not automatic: the light is multiplied by
  ``2^hdr_exposure_ev``. Larger is brighter.
- ``hdr_white_balance``: automatic white balance, from 0 (default: colors are kept) to 1 (the average
  color becomes gray).
- ``hdr_glow``: fraction of the light spread by the lens around bright areas (default: 0.05).
- ``hdr_tone_curve``: ``filmic`` (default) for a gradual saturation of the bright areas, or ``clip``.

For RGB-D cameras, tags have the prefix ``rgb_`` (e.g. ``rgb_hdr``), and the depth image does not
change. The exposure does not depend on ``exposure_time``, which only sets the motion blur.
:doc:`mvsim-dataset-gen` gives the same images, with these differences: an image made of several
renders (rolling shutter, motion blur) has one exposure only; blur, vignetting and gray images are
computed from the light before it is clipped; and fisheye lenses have no glow. The exposure of
images formed on the GPU and on the CPU may differ slightly.

To make the shadows of indoor scenes sharper, see ``sensor_shadow_max_distance`` in
:doc:`world_lighting`.

.. code-block:: xml

	<include file="definitions/camera.sensor.xml"
		hdr="true" hdr_auto_max_ev="3" hdr_white_balance="0.5"
	/>

Antialiasing
############

The edges of objects are smooth in the images of ``camera`` sensors, as each pixel averages the light of
``antialiasing_samples`` points: 4 by default, or 1 to disable it, for faster images. For RGB-D cameras the
tag is ``rgb_antialiasing_samples``, 1 by default: the depth image does not change, but it then needs a render
of its own, so images take almost twice as long. The number of samples is
limited to what the graphics driver supports. It requires MRPT >= 3.9.0: with older versions, the
default is 1, and for other values the simulator shows a warning, and :doc:`mvsim-dataset-gen` stops with an
error.

With ``hdr``, edges next to very bright areas are smoother in images formed on the GPU than in those
formed on the CPU (see below), which average the light of all samples before the exposure.

Exposure, vignetting, camera response and gray images (offline datasets)
########################################################################

Only simulated by :doc:`mvsim-dataset-gen`, for ``camera`` sensors (all off
by default). Images are then formed on the CPU in linear light: the sRGB
renders are decoded to irradiance, averaged, vignetted, saturated at 1 and
encoded by the camera response, and the pixel noise is added last. With
``hdr``, the exposure and tone curve go before the saturation.

- ``exposure_time`` [s]: motion blur. Each image is formed from the mean
  irradiance over ``[t - exposure_time/2, t + exposure_time/2]`` around its
  time ``t`` (of each row band, with a rolling shutter), from at most
  ``exposure_max_samples`` (default 8) renders: fewer when the camera barely
  moves, all of them if any block moves (``--moving-block``). It must not
  exceed the sensor period.
- ``vignetting_v1``, ``vignetting_v2``, ``vignetting_v3``: the irradiance is
  multiplied by ``1 + v1 r^2 + v2 r^4 + v3 r^6``, with ``r`` the distance to
  the principal point (OpenCV convention) divided by half the image
  diagonal.
- ``response_gamma``: 0 (default) for the sRGB response of the renders;
  otherwise an irradiance ``E`` in [0, 1] gives the intensity
  ``255 E^(1 / response_gamma)``.
- ``grayscale``: ``true`` for a monochrome sensor (default ``false``):
  8-bit gray images (``mono8``) of the luminance of the irradiance,
  ``Y = 0.2126 R + 0.7152 G + 0.0722 B`` (Rec. 709), taken before the
  vignetting, saturation and response, with one noise draw per pixel, so
  the noise std is ``image_noise_std`` (converting RGB images to gray would
  average the noise of the channels). It works with the rolling shutter,
  the exposure and fisheye lenses. The interactive simulator renders RGB
  images instead, with a warning when it creates the camera renderer.

----

IMU
------------------

An inertial sensor that measures (in the current version of MVSim):

- 3D linear proper acceleration.
- 3D angular velocity.
- (Optionally) 3D orientation as a quaternion.

They are given in the frame of the sensor, as mounted with its ``pose_3d``: an IMU rolled 180
deg reads gravity along its -Z axis. The acceleration is that of the vehicle origin, plus the
lever arm terms of the suspension's roll and pitch, if any (no centripetal or tangential terms
of the yaw rate at the sensor position).

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/imu.sensor.xml"
			sensor_x="0.0" sensor_y="0.0" sensor_z="0.0"
			sensor_period_sec="$f{1/200.0}"
		/>

.. dropdown:: All parameters available in imu.sensor.xml

   File: `mvsim_tutorial/definitions/imu.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/imu.sensor.xml>`_

   .. literalinclude:: ../definitions/imu.sensor.xml
      :language: xml


IMU noise model
##########################

The IMU sensor implements the standard continuous-time stochastic error model
described in [Forster2016]_, with two independent noise components per axis
for both the gyroscope and accelerometer channels:

**White noise** (measurement noise).
  Zero-mean Gaussian noise added to every sample. Configured via the
  ``*_white_noise_std_noise`` parameters (standard deviation in the channel
  units: ``rad/s`` for gyroscope, ``m/s²`` for accelerometer).

**Bias random walk** (in-run stability / drift).
  A slowly-varying bias modelled as a Wiener process (integral of white
  noise). Configured via the ``*_random_walk_std_noise`` parameters
  (units: ``rad/s/√s`` for gyroscope, ``m/s²/√s`` for accelerometer).
  Set to ``0`` (default) to disable bias drift.

The discrete-time update at each simulation step of duration :math:`\Delta t` is:

.. math::

   \mathbf{b}_{k} = \mathbf{b}_{k-1}
       + \mathcal{N}\!\bigl(\mathbf{0},\;\sigma_{\mathrm{rw}}^{2}\,\Delta t\;\mathbf{I}\bigr)

.. math::

   \tilde{\mathbf{m}}_{k} = \mathbf{m}_{k}
       + \mathbf{b}_{k}
       + \mathcal{N}\!\bigl(\mathbf{0},\;\sigma_{w}^{2}\;\mathbf{I}\bigr)

The four XML parameters are:

.. list-table::
   :header-rows: 1
   :widths: 55 15 30

   * - Parameter
     - Default
     - Description
   * - ``angular_velocity_white_noise_std_noise``
     - ``2e-4``
     - Gyroscope white noise σ (rad/s)
   * - ``linear_acceleration_white_noise_std_noise``
     - ``0.017``
     - Accelerometer white noise σ (m/s²)
   * - ``angular_velocity_random_walk_std_noise``
     - ``0``
     - Gyroscope bias random walk σ (rad/s/√s)
   * - ``linear_acceleration_random_walk_std_noise``
     - ``0``
     - Accelerometer bias random walk σ (m/s²/√s)

.. note::

   The legacy parameter names ``angular_velocity_std_noise`` and
   ``linear_acceleration_std_noise`` are still accepted and map to the
   corresponding ``*_white_noise_std_noise`` parameters.

**Deterministic errors** (all off by default): a constant (turn-on) bias,
which is the initial value of :math:`\mathbf{b}`, and per-axis scale factors
and axis misalignment, which multiply the true value:

.. math::

   \tilde{\mathbf{m}}_{k} = \mathrm{diag}(\mathbf{s})\,(\mathbf{I} + \mathbf{M})\,\mathbf{m}_{k}
       + \mathbf{b}_{k}
       + \mathcal{N}\!\bigl(\mathbf{0},\;\sigma_{w}^{2}\;\mathbf{I}\bigr)

where :math:`\mathbf{M}` has a zero diagonal and six off-diagonal terms (small
angles, rad), given in row-major order ``xy xz yx yz zx zy``; ``xy`` is the
sensitivity of the x axis to the true value along y.

.. list-table::
   :header-rows: 1
   :widths: 55 15 30

   * - Parameter
     - Default
     - Description
   * - ``angular_velocity_bias``, ``linear_acceleration_bias``
     - ``0 0 0``
     - Constant bias (rad/s, m/s²)
   * - ``angular_velocity_scale``, ``linear_acceleration_scale``
     - ``1 1 1``
     - Scale factors: one value for all axes, or three
   * - ``angular_velocity_misalignment``, ``linear_acceleration_misalignment``
     - ``0 0 0 0 0 0``
     - Off-diagonal terms of :math:`\mathbf{M}` (rad)

**Example** — a noisy tactical-grade IMU with bias drift:

.. code-block:: xml

     <include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/imu.sensor.xml"
       sensor_x="0.0" sensor_y="0.0" sensor_z="0.0"
       sensor_period_sec="$f{1/200.0}"
       sensor_angular_velocity_white_noise_std_noise="1.7e-4"
       sensor_linear_acceleration_white_noise_std_noise="5.88e-3"
       sensor_angular_velocity_random_walk_std_noise="1.0e-5"
       sensor_linear_acceleration_random_walk_std_noise="3.0e-4"
     />

.. [Forster2016] C. Forster, L. Carlone, F. Dellaert, D. Scaramuzza,
   "On-Manifold Preintegration for Real-Time Visual-Inertial Odometry",
   *IEEE Transactions on Robotics*, vol. 33, no. 1, pp. 1-21, 2016.

----

2D laser scanner
------------------

.. image:: https://mrpt.github.io/imgs/mvsim-2d-lidar.png
   :width: 100%
   :alt: sensor preview in MVSim

"Classical" lidars that scan obstacles in a plane only.
These includes are available for these sensors:

Generic 2D LIDAR
##########################

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   Important parameters:
   
   - ``raytrace_3d=false`` (**DEFAULT**),  Very fast simulation using approximate 2D shapes of world elements.
   - ``raytrace_3d=true``: It uses GPU-based raytracing for exact distance calculation to world elements of arbitrary 3D shapes.
   - A **tilted** scan plane (``sensor_pitch``, ``sensor_roll``, e.g. a LiDAR looking down to see
     ground-level structures) requires ``raytrace_3d=true``: the 2D mode ignores pitch and roll
     (a warning is printed).

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/lidar2d.sensor.xml"
			sensor_x="0.2" sensor_y="0" sensor_z="0.50" sensor_yaw="0"
			sensor_period_sec="0.10"
			sensor_nrays="181"
			raytrace_3d="true"
			fov_degrees="270"
			sensor_name="scanner1"
		>

   Example of a scanner tilted 20 degrees downward (positive pitch points it down), so its
   scan plane hits the ground about 1.4 m ahead:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/lidar2d.sensor.xml"
			sensor_x="0.2" sensor_y="0" sensor_z="0.50"
			sensor_yaw="0" sensor_pitch="20" sensor_roll="0"
			sensor_period_sec="0.10"
			raytrace_3d="true"
			fov_degrees="120"
			sensor_name="ground_scanner"
		/>

.. dropdown:: All parameters available in lidar2d.sensor.xml

   File: `mvsim_tutorial/definitions/lidar2d.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/lidar2d.sensor.xml>`_

   .. literalinclude:: ../definitions/lidar2d.sensor.xml
      :language: xml

|

RPLidar A2
##########################

Just like the generic Lidar above, but with a custom visualization for this particular commercial model.

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   Important parameter: See notes on ``raytrace_3d`` above.
   
   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/rplidar-a2.sensor.xml"
			sensor_x="0.2" sensor_y="0" sensor_z="0.50" sensor_yaw="0"
			sensor_period_sec="0.10"
			sensor_nrays="181"
			raytrace_3d="true"
			fov_degrees="270"
			sensor_name="scanner1"
		>

.. dropdown:: All parameters available in rplidar-a2.sensor.xml

   File: `mvsim_tutorial/definitions/rplidar-a2.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/rplidar-a2.sensor.xml>`_

   .. literalinclude:: ../definitions/rplidar-a2.sensor.xml
      :language: xml

----

Depth (RGBD) camera
---------------------

.. image:: https://mrpt.github.io/imgs/mvsim-rgbd-camera.png
   :width: 100%
   :alt: sensor preview in MVSim

An RGB+D (color plus depth) camera sensor, similar to an Intel RealSense or
ASUS Xtion / Astra. It simulates both the RGB and depth channels independently
(each with its own intrinsics and clip distances) and can optionally publish to
ROS the following topics:

.. list-table:: ROS topics published by the RGBD sensor
   :header-rows: 1
   :widths: 40 20 40

   * - Topic
     - Type
     - Notes
   * - ``<label>_image``
     - ``sensor_msgs/Image``
     - RGB image (always published when ``sense_rgb=true``)
   * - ``<label>_points``
     - ``sensor_msgs/PointCloud2``
     - XYZ pointcloud, or **XYZRGB** if ``publish_ros_colored_pointcloud=true``
   * - ``<label>_depth/image_raw``
     - ``sensor_msgs/Image``
     - Depth image, ``16UC1`` in millimeters (0 = invalid, as REP 118) or ``32FC1`` in meters (NaN = invalid), see ``ros_depth_image_encoding``. Its frame ``<label>_depth`` is a camera optical frame (+Z forward). Published when ``publish_ros_depth_image=true``
   * - ``<label>_depth/camera_info``
     - ``sensor_msgs/CameraInfo``
     - Depth camera intrinsics. Published when ``publish_ros_depth_image=true``

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/rgbd_camera.sensor.xml"
		  sensor_x="0.2" sensor_y="0"  sensor_z="0.29"
		  sensor_period_sec="0.10"
		  show_3d_pointcloud="true"
		  publish_ros_depth_image="true"
		  publish_ros_colored_pointcloud="false"
		/>

The RGB image supports the same optional lens distortion and pixel noise as the
:ref:`RGB camera <sensors-rgb-camera>`, with the same include parameters (``distortion_model``,
``k1``, ..., ``image_noise_std``, which set the ``rgb_*`` tags). The depth image is not distorted.
The colors of the 3D point cloud are taken ignoring the distortion, so they are slightly
misregistered near the image borders when it is enabled.

.. dropdown:: All parameters available in rgbd_camera.sensor.xml

   File: `mvsim_tutorial/definitions/rgbd_camera.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/rgbd_camera.sensor.xml>`_

   .. literalinclude:: ../definitions/rgbd_camera.sensor.xml
      :language: xml


ROS publishing options
##########################

``publish_ros_depth_image`` (default: ``true``)
  When enabled, the sensor publishes the depth channel as a separate
  ``sensor_msgs/Image`` message (see ``ros_depth_image_encoding``) on the topic
  ``<label>_depth/image_raw``, together with a matching
  ``sensor_msgs/CameraInfo`` on ``<label>_depth/camera_info``.
  This matches the topic layout of real RGBD cameras such as the
  ASUS Xtion / Astra (``/depth/image_raw``).

``ros_depth_image_encoding`` (default: ``16UC1``)
  ``16UC1``: depth in millimeters, 0 for invalid pixels. ``32FC1``: depth in meters, NaN for
  invalid pixels. Valid depths are limited to ``[depth_clip_min, depth_clip_max]``.

  Example: depth images in meters, as floats:

  .. code-block:: xml

     <include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/rgbd_camera.sensor.xml"
       sensor_name="camera1"
       publish_ros_depth_image="true"
       ros_depth_image_encoding="32FC1"
     />

  .. code-block:: bash

     # Check the encoding and the optical frame of the depth images:
     ros2 topic echo --once /camera1_depth/image_raw --field encoding
     ros2 topic echo --once /camera1_depth/image_raw --field header.frame_id

``publish_ros_colored_pointcloud`` (default: ``false``)
  When enabled **and** the sensor has ``sense_rgb=true``, the pointcloud
  published on ``<label>_points`` will include per-point RGB color
  (``XYZRGB`` fields) instead of plain ``XYZ``.

Depth errors
##########################

Besides the Gaussian ``depth_noise_sigma``, depth images can have systematic
errors (all off by default): a depth ``d`` along the optical axis is
measured as ``d * (scale + radial_k1 * r^2 + radial_k2 * r^4) + offset``,
where ``r`` is the distance of the pixel to the principal point in
normalized image coordinates (a "bowl" that grows towards the image
borders), with the tags ``depth_error_scale`` (default 1),
``depth_error_offset`` [m], ``depth_error_radial_k1`` and
``depth_error_radial_k2``. Depths that become non-positive are invalid, and
depths beyond ``depth_clip_max`` stay invalid.

Rolling shutter (offline datasets)
##################################

``rolling_shutter_line_time`` (``camera``) or
``rgb_rolling_shutter_line_time`` (``rgbd_camera``): the time between the
exposures of consecutive image rows [s], 0 (default) for a global shutter,
with ``rolling_shutter_bands`` render bands. Only simulated by
:doc:`mvsim-dataset-gen`.

Fisheye lenses (offline datasets)
#################################

The interactive simulator renders a ``kannala_brandt`` lens through one
enlarged pinhole view, so its field of view is limited (about 150 deg
across). :doc:`mvsim-dataset-gen` renders ``camera`` sensors with this model
from the faces of a cube, so they can see 180 deg and more. There,
``image_circle_fov_deg`` (0 by default: none) sets the field of view of the
lens image circle: pixels beyond it are black.

----


.. _sensors-gps:

GNSS sensor ("GPS")
---------------------
A "GPS sensor" can be attached to a robot with the code shown below. 
For it to work, the ``world`` XML needs to have a :ref:`georeference tag <world-georeference>`.

.. dropdown:: To use in your robot, copy and paste this inside a ``<vehicle>`` or ``<vehicle:class>`` tag.
   :open:

   .. code-block:: xml

		<include file="$(ros2 pkg prefix mvsim)/share/mvsim/definitions/gnss.sensor.xml"
		  sensor_x="0.0"  sensor_y="0.0" sensor_z="0.50"
		  sensor_period_sec="1.0"
		  sensor_name="gps"
		  sensor_horizontal_std_noise="1.5"
		  sensor_vertical_std_noise="2.5"
		  />

The published ``sensor_msgs/NavSatFix`` has a ``position_covariance`` from the noise parameters,
and a status from ``fix_type``. For robustness tests, quality changes, outages and position jumps
can be scheduled in simulation time with ``<event>`` tags inside the ``<sensor>`` tag (all
attributes but ``start``/``end`` are optional):

.. code-block:: xml

    <!-- Change fix type and noise: -->
    <event start="10" end="20" fix_type="rtk_float" horizontal_std_noise="0.3" vertical_std_noise="0.5" />
    <!-- No data at all: -->
    <event start="30" end="35" outage="true" />
    <!-- Data without a valid fix: -->
    <event start="40" end="45" fix_type="no_fix" />
    <!-- Larger time-correlated error (see below): -->
    <event start="45" end="50" correlated_horizontal_std="3.0" correlated_vertical_std="5.0" />
    <!-- Position jump (East, North, Up offset, in meters): -->
    <event start="50" end="60" offset="2.0 -1.0 0" />

An event with only an ``offset`` keeps the fix type and the reported covariance: with
``rtk_fixed``, it is a "false fix", reported as fixed but meters off.

Outages can also be defined by world regions, with the ``gps_no_coverage`` property of
property regions.

Real GNSS errors are correlated in time (atmosphere, multipath, ephemeris), so averaging
many readings does not remove them as it does with white noise. On top of the white noise, a
time-correlated error can be enabled: a first-order Gauss-Markov process per ENU axis, with
stationary standard deviations ``correlated_horizontal_std`` and ``correlated_vertical_std``
[m] (0 by default: disabled) and time constant ``correlated_time_constant`` :math:`\tau` [s]
(default 60). It is exact for any time :math:`\Delta t` between readings: on each axis,

.. math::

   e_k = \sigma \, z_k, \qquad z_{k+1} = \phi \, z_k + \sqrt{1 - \phi^2} \, w_k, \qquad
   \phi = e^{-\Delta t / \tau}

with :math:`z_0` and :math:`w_k` standard normal (it starts from its stationary distribution).
The sensor keeps :math:`z` between readings, and :math:`\sigma` is the one in effect at each
reading, so events that change it (``correlated_horizontal_std``, ``correlated_vertical_std``
attributes) scale the error at once. The reported covariance is that of the white plus the
correlated error.

.. code-block:: xml

    <correlated_horizontal_std>1.0</correlated_horizontal_std>
    <correlated_vertical_std>2.0</correlated_vertical_std>
    <correlated_time_constant>60</correlated_time_constant>

A ``<sky_visibility>`` tag (quality from the visible fraction of the sky, by ray casting) is
only used by :doc:`mvsim-dataset-gen`; the interactive simulator ignores it.

.. dropdown:: All parameters available in gnss.sensor.xml

   File: `mvsim_tutorial/definitions/gnss.sensor.xml <https://github.com/MRPT/mvsim/blob/develop/definitions/gnss.sensor.xml>`_

   .. literalinclude:: ../definitions/gnss.sensor.xml
      :language: xml