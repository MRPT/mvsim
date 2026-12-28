^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package mvsim
^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.3.4 (2026-12-28)
------------------
* Docs: mecanum demo world video, and mecanum robots in the README (`#227 <https://github.com/MRPT/mvsim/issues/227>`_)
  - demo_worlds: new demo_mecanum section (standalone and ROS 2), with a
  video of a scripted drive.
  - vehicles: the same video and a link to the demo in the mecanum section.
  - README: "mecanum" in the vehicle dynamics table.
* Mecanum vehicles: wheels with rollers and a "mecanum" dynamics class (`#222 <https://github.com/MRPT/mvsim/issues/222>`_)
  - Wheel: optional roller_angle_deg (mecanum/omni wheels) and roller_damping.
  - Default friction: wheels with rollers are pushed along the roller axis
  only (implicit wheel spin, motor model and chassis reaction), with passive
  roller damping; wheels at rest are held unless their motor drives them.
  Other friction models reject them when loading.
  - New "mecanum" vehicle class: kinematics from wheel poses and roller
  angles; raw, twist_ideal, twist_pid (optional slope feedforward) and
  ros2_control controllers.
  - Shipped mecanum_robot, demo_mecanum.world.xml and a
  mecanum_drive_controller demo; default 3D model with rollers.
  - mvsim-pid-tuner and mvsim-urdf2xml support mecanum vehicles.
  - mvsim_node: in real time, run whole time steps only (never zero-length).
  - Tests and docs.
* Merge pull request `#226 <https://github.com/MRPT/mvsim/issues/226>`_ from MRPT/fix/door-sill-z-fighting
  Vertical planes: no sill at doors (z-fighting with the floor)
* Vertical planes: no sill at doors, coplanar with the floor
  - Openings that start at the wall base (z_min=0, as most doors) got a sill
  at the same height as the floor, which flickered (z-fighting) in all
  doorways of walls thicker than 5 cm. Now neither the sill nor the bottom
  cap of the wall are drawn there. Windows keep their sills.
  - demo_home, demo_warehouse: floors also cover the wall thickness at the
  exterior doors, where the sill hid a strip of grass.
  - Test: nothing is drawn at the wall base under openings that reach it;
  texture gradients in double precision, for long and thin triangles.
* Merge pull request `#224 <https://github.com/MRPT/mvsim/issues/224>`_ from MRPT/feat/demo-farmland
  New demo world demo_farmland: real, georeferenced farmland near Velez-Rubio (Spain)
* Merge branch 'develop' into feat/demo-farmland
* Merge pull request `#225 <https://github.com/MRPT/mvsim/issues/225>`_ from MRPT/fix/gnss-world-is-utm
  UTM worlds: exact UTM to geodetic conversion for GNSS, grid convergence for IMU orientations
* docs: meaning of utm_grid_to_enu_rotation_deg in the dataset ground truth
* demo_farmland docs: environment variables, route graph frame and widths, how to adapt it
  - docs: all the environment variables of the world, the "wgs84" node frame
  of the route graph (understood by mrpt_route_planner, not by nav2_route),
  edge widths as the tree-free band of each road, the steps to adapt the
  generator to another place, and the REDIAM credit.
  - agents.md: shorter paragraph on worlds of real places.
* demo_farmland: one-way roads in the route graph, constant-speed loop, start pose on it
  - demo_farmland_roads.geojson: the OSM extract of the area has one-way
  roads (a roundabout, its approach carriageways and some service roads),
  which now have only the edges along their direction, with lane offset 0
  (84 reverse edges removed, edge ids renumbered as the generator does).
  Nodes and geometry are unchanged.
  - farmland_loop.trajectory.xml: times from its own waypoints with 1 ms
  resolution (the 0.1 s rounding made segment speeds vary from 3.1 to
  4.4 m/s); waypoints unchanged.
  - World: the vehicle starts at the first waypoint, heading along the first
  segment. Comments: the rotation is minus the grid convergence, the grid
  scale, ETRS89 used as WGS84, REDIAM credit, the LiDAR vertical FOV, and
  intangible blocks are not ray-traced by mvsim-dataset-gen.
* Farmland generator from review: one-way roads kept, exact loop times, safer downloads and cache
  - One-way roads (also implied by roundabouts) keep their direction through
  the road graph, with a single edge and no lane offset in the route graph.
  - Trajectory times from the waypoints as written, with 1 ms resolution, so
  the speed is constant along the loop.
  - Downloads are cached by a hash of their URL, written once complete, and
  rejected unless they are an image or XML with the expected root (service
  errors with HTTP 200 are not cached). Cadastre over https.
  - Building parts not fully inside the area are skipped; areas without
  buildings or trees write no empty mesh.
  - The run aborts if the LAZ tiles leave part of the area without points.
  - Roads leaving the area are cut at its edge; equal arc lengths at junctions
  no longer break the centerline snapping.
  - The EPSG code, world and area names and LiDAR credit are constants; it
  writes a README.txt with the data attribution, and prints the texture
  extension and the start pose of the vehicle.
* UTM worlds from review: southern hemisphere test, grid convergence in the ground truth YAML, scale factor documented
  - Test also South/West of a central meridian, checked with the forward UTM
  projection.
  - mvsim-dataset-gen writes utm_zone and utm_grid_to_enu_rotation_deg in UTM
  worlds, so the ENU orientation of the IMU can be reproduced.
  - Docs: distances of range sensors and odometry are UTM grid distances; the
  meaning of <height> in UTM worlds.
* UTM worlds: exact UTM to geodetic conversion for GNSS readings, grid convergence for ENU orientations
  GNSS readings in worlds with <world_is_utm> took the UTM offsets from the
  reference as ENU coordinates, which ignores the grid convergence and the scale
  factor: meters of error a few hundred meters away from the reference, unless it
  is on the central meridian. World::GeoreferenceOptions::worldToEnu() now does the
  exact conversion, and worldToEnuRotation() gives the yaw of the world axes in ENU
  (the grid convergence in UTM worlds) for IMU orientations. Test away from the
  central meridian.
* Farmland generator from review: one-way roads, closed polylines, crown extent, areas without buildings
  - One-way OSM roads get a single edge in the route graph.
  - Douglas-Peucker on closed road pieces measures distances to their end point.
  - The road clearance of trees uses the full crown extent of their meshes.
  - Buildings without a cadastral use, or an unknown one, get the residential
  walls; an area without buildings gets a small empty roof atlas.
* New demo world demo_farmland: 700 x 610 m of real farmland near Velez-Rubio (Spain), georeferenced
  - Rebuilt from public data by mvsim_tutorial/generate_demo_farmland_assets.py:
  PNOA-LiDAR terrain (16-bit, 1 m, roads graded flat), PNOA orthophoto texture
  (0.1 m, sharp road edges, pixel classes saved), ~5000 trees at their real
  positions and heights (crowns kept 1 m clear of the drivable roads), Cadastre
  buildings; assets downloaded from mvsim-models (farmland_velez_rubio.zip).
  - World X/Y along the UTM 30N grid (true meters), with its georeference, so
  GNSS readings match the real place.
  - A pickup with a 64-ring LiDAR, IMU, front camera, a low-cost GNSS (meters of
  time-correlated error) and wheel odometry with systematic errors drives a
  1.1 km loop (definitions/trajectories/farmland_loop.trajectory.xml), or is
  teleoperated (MVSIM_DEMO_TRAJECTORY=0).
  - demo_farmland_roads.geojson: the drivable road graph (nav2_route format,
  WGS84 lon/lat, width and lane offset per edge; ODbL, from OpenStreetMap).
  - Docs: demo_worlds.rst; agents.md: how to rebuild the world for another place.
* Merge pull request `#223 <https://github.com/MRPT/mvsim/issues/223>`_ from MRPT/feat/terrain-16bit-ground-slopes
  Terrain: 16-bit elevation maps, solid ground, slope obstacles; IMU/GNSS published in order
* Two-wheel vehicles: height at the origin along the axle, roll from the rigid axle length
* Terrain obstacles from review: sample the ground right above the contour on the wheels plane
  - The ground under each chassis contour point is searched vertically above
  its point on the wheels plane, and compared with the plane height there, so
  a pitched vehicle neither samples it behind the contour nor biases it; the
  Box2D obstacle fixtures are placed at the 2D chassis contour.
  - Two-wheel vehicles without a joint take their height and roll from the
  wheels (their pose was not updated when the wheels were at different
  heights).
  - Non-finite elevations are ignored; a constant elevation image is flat at
  min_z.
  - HumanActor: ground above its step height (a cliff) is not climbed.
  - isSolidGround() is the last virtual of WorldElementBase.
  - Tests: a step on a 20 deg ramp, a wall taller than the chassis, a two-wheel
  robot crossing a ramp, a vehicle under the terrain at run time, finite
  16-bit elevations. Docs and agents.md.
* ROS 2 node: publish IMU and GNSS in order; more parameters in the rgbd_camera and pickup definitions
  - IMU and GNSS observations are published from their own single thread, so
  consumers get them in order.
  - rgbd_camera.sensor.xml: image sizes and intrinsics are parameters.
  - pickup.vehicle.xml: optional trajectory file for controller="trajectory".
* Terrain: 16-bit elevation images, solid ground under the terrain, slope obstacles relative to the wheels
  - elevation_image: 16-bit PNGs keep their resolution (decoded from memory,
  since CImage::loadFromFile() decodes to 8 bits); image and DEM paths
  accept remote URIs.
  - getHighestElevationUnder(): with nothing below the query point, the lowest
  solid ground (elevation map) above it, so a vehicle created or pushed under
  the terrain goes back onto it.
  - Steep-slope obstacles: the ground under each chassis contour point is
  compared with the plane of the wheels there, not with their mean height,
  so uniform ramps no longer act as walls.
* Merge pull request `#220 <https://github.com/MRPT/mvsim/issues/220>`_ from MRPT/light-defaults
  [develop] Better default light and antialiasing for camera sensors
* Merge branch 'develop' into light-defaults
* Merge pull request `#221 <https://github.com/MRPT/mvsim/issues/221>`_ from MRPT/demo-baked-light
  [develop] Indoor demo worlds with precomputed light and HDR cameras
* Unique names for downloads in progress, and a stricter test
* Downloads replace existing empty files also on Windows
* Fix the folder of precomputed light files in included worlds
* Precomputed light from URLs: downloaded while loading the world
  - The simulation does not wait for the download, which made it look too slow
  and turned the lamps off. Without network, it works without that light, and
  mvsim-dataset-gen stops with an error.
  - Two processes can download the same file at once.
  - demo_home and demo_warehouse: walls reach the upper side of the ceilings.
* Interrupted downloads of remote resources are not used later
* mvsim-dataset-gen: automatic antialiasing also in RGB-D cameras
* Indoor demo worlds with precomputed light and HDR cameras
  - <irradiance_volume> can be a URL, downloaded once and cached, as the 3D
  models. mvsim-bake-light then asks for --output.
  - demo_home and demo_warehouse use it, with a slab with thickness as ceiling
  so no light leaks along the top of the walls, and with hdr cameras.
  - The Jackal has the hdr and hdr_white_balance options for its camera.
* Better default light and antialiasing for camera sensors
  - RGB cameras use 4 samples per pixel by default, if MRPT supports it.
  RGB-D cameras do not, since they would need another render for the depth.
  - Two shadow cascades instead of one for camera sensors.
  - The sun is lower (45 deg), warmer and less glossy by default.
* Merge pull request `#218 <https://github.com/MRPT/mvsim/issues/218>`_ from MRPT/irradiance-volume
  mvsim-bake-light: realistic indirect light for camera sensors
* Ground truth: exposure adaptation also with manual exposure, since white balance uses it
* Reset all invalid shadow distances, and stricter comparison of images in tests
* mvsim-bake-light: exact number of rays, and checks on tiny steps and light parameters
* mvsim-bake-light: lamp models do not hide their own light, and other fixes from review
  - Objects that do not cast shadows do not block the direct light of lamps.
  - The alpha channel of opaque textures is ignored.
  - Volumes are exact in worlds with large coordinates.
  - The warning on outdated files checks all the parameters of the lights.
  - More reflections by default, and earlier or clearer errors.
* mvsim-bake-light: new tool to precompute the indirect light of a world
  It computes the light of the sky through windows, and that reflected by walls,
  floors, and objects, for the images of camera sensors: see <irradiance_volume>
  in <lights>.
* Camera sensors: a single render of RGB-D images also with antialiasing
  Their depth is then exactly the same as without it.
* Camera sensors: antialiasing
* dataset-gen: do not develop the pixels out of the image circle of fisheye cameras
* Fix a compiler warning in tests
* Camera sensors: measure the exposure of HDR images in the same way on the CPU and the GPU
  Also forget invalid shadow distances, and do not report options without effect in the ground truth of datasets.
* Camera sensors: high dynamic range images, and maximum shadow distance
* agents.md: document scripts/release.py
* Contributors: Jose Luis Blanco-Claraco, Rafael Carbonell Lázaro

2.3.3 (2026-12-21)
------------------
* Merge pull request `#215 <https://github.com/MRPT/mvsim/issues/215>`_ from MRPT/fix/collision-flag-and-gil
  Collision flag of get_pose, and GIL in the Python client
* Python bindings: don't hold the GIL while waiting for client threads
  Closing a client with a topic subscription could hang forever: shutdown()
  and the destructor join the client threads, which may be waiting for the
  GIL to run a Python callback. Now shutdown(), the destructor,
  callService() and subscribeTopic() release the GIL, and the C++ copies
  of a callback share one Python object, released with the GIL (or left
  alone if Python is gone).
  Test: test-simulation-control.py closes clients with slow topic
  callbacks, by shutdown() and by del, in a child process with a timeout.
* get_pose: report each collision once, and none from before a new state
  The collision flag returned by "get_pose" was never cleared once set, so
  it kept reporting a collision forever after the first one. Now it tells
  whether the object collided since the last "get_pose" for it:
  - The copy of the flag read by the services follows the object flag in
  each time step, and "get_pose" clears it once read.
  - The object flag reset requested by "get_pose" is applied at the start
  of the next step, under the same lock, so a collision in that step is
  not lost and an old one is not reported twice.
  - World::setObjectState() ("set_pose", "set_pose_twist", ROS 2
  "set_entity_state") clears it: a new state has had no collisions.
  "set_pose" still answers with the flag from before the change.
* Merge pull request `#214 <https://github.com/MRPT/mvsim/issues/214>`_ from MRPT/feat/simulation-control-services
  Simulation control: pause, steps and set_pose_twist services
* Simulation control: more fixes from review
  - step_simulation: each step is admitted atomically, so none starts once
  the call has answered with a failure.
  - runSimulationSteps() counts only the steps that ran.
  - Objects without a Box2D body keep their velocity in global coordinates
  also when set from <init_vel>, so it reads back as given.
  - comms: no wait for an unanswered unregister request when closing.
* Simulation control: fixes from review
  - Object states are available to the services before the first step
  (e.g. with <start_paused>) and right after inserting entities.
  - step_simulation: no more steps run after a failure answer (timeout),
  and an interrupted batch is reported as a failure.
  runSimulationSteps() returns the number of steps run.
  - set_pose_twist on objects without a Box2D body stores the velocity in
  global coordinates, as for the others.
  - mvsim_node: after a step while paused, TF, odometry and ground truth
  are published at once, regardless of their rates.
  - CPU usage accounting uses the time actually simulated when a pause
  ends a run_simulation() call earlier.
  - comms: bounded wait for the answer to the unregister request.
  - Test: portable choice of the server port.
* Simulation control: pause, steps and full state reset of objects
  For clients that drive a simulation from outside (e.g. reinforcement
  learning environments or automated tests):
  - World: setPaused()/isPaused() and runSimulationSteps(). While paused,
  run_simulation() only runs the tasks of runInSimulationThread() (a
  pause takes effect after the current step). New world tag
  <start_paused>.
  - Simulable::setPoseAndVelocity(): sets the pose and velocity at once,
  with no acceleration spike; vehicles also make their wheels roll at
  that velocity and leave the jump out of their odometry and suspension.
  - World::setObjectState(): also updates the object states read by the
  services, so get_pose sees changes before the next step (e.g. paused).
  - New ZMQ services: set_pose_twist (its request message existed, unused),
  get_simulation_state, set_simulation_state and step_simulation.
  - mvsim_node: simulation_interfaces services get_simulation_state,
  set_simulation_state and step_simulation. While paused, only /clock is
  published until a step runs. set_entity_state now rotates the velocity
  with the new heading when both are set.
  - mvsim launch: keeps running requests while paused, and does not catch
  up with the wall clock when resumed.
  - GUI: pause/resume and single step buttons in the status bar.
  - Tests: every ZMQ service through an in-process server and client, and
  a Python test through "mvsim launch". New docs page, with the list of
  all ZMQ services, and a Python example.
* comms: Client::shutdown() does not wait for a server that is gone
  A client destroyed after the server had closed (e.g. after calling its
  "shutdown" service) blocked forever waiting for the answer to its
  unregistration request. Only unregister while connected.
* CI: don't apt-get upgrade the Linux runners
  Upgrading the preinstalled packages of the runner images fails randomly
  (e.g. a dbus upgrade breaks later service restarts), and apt install
  already upgrades whatever the build dependencies need.
* package.xml: use the SPDX license identifier BSD-3-Clause
* Contributors: Jose Luis Blanco-Claraco

2.3.2 (2026-12-16)
------------------
* Lidar3D: cubemap render mode for dome LiDARs (`<render_mode>cubemap</render_mode>`), and a RoboSense Airy sensor definition (`#212 <https://github.com/MRPT/mvsim/issues/212>`_)
* Blocks: optional normal maps for their textures (`#213 <https://github.com/MRPT/mvsim/issues/213>`_)
* mvsim-dataset-gen: `--noise-key-file`, a secret key for every noise stream (requires MRPT >= 3.8.2) (`#210 <https://github.com/MRPT/mvsim/issues/210>`_)
* Python packages (mvsim_comms, mvsim_msgs): installed with plain CMake into a directory in the ROS 2 PYTHONPATH, without setup.py, pip or PyPI downloads (`#211 <https://github.com/MRPT/mvsim/issues/211>`_)
* Fix: camera, RGB-D and 3D LiDAR renders were half a pixel off their camera_info pixel convention (`#212 <https://github.com/MRPT/mvsim/issues/212>`_)
* Fix: the IMU ignored the rotation of its own pose_3d; periodic sensors ran below their rate with irregular time steps (`#212 <https://github.com/MRPT/mvsim/issues/212>`_)
* Contributors: Jose Luis Blanco-Claraco

2.3.1 (2026-12-11)
------------------
* GNSS sky visibility: partly transparent world objects (`<gnss_transmission>`) (`#205 <https://github.com/MRPT/mvsim/issues/205>`_)
* HorizontalPlane: drawn as a grid of cells of at most grid_cell_size (default 10 m) (`#204 <https://github.com/MRPT/mvsim/issues/204>`_)
* Vertical planes: doors and windows drawn at their heights above the wall base, including openings past the wall top or bottom (`#206 <https://github.com/MRPT/mvsim/issues/206>`_, `#207 <https://github.com/MRPT/mvsim/issues/207>`_)
* mvsim-dataset-gen: robust OpenGL context for the cameras; EGL optional at build time (`#208 <https://github.com/MRPT/mvsim/issues/208>`_)
* Remove MRPT 2.x and MRPT < 3.6.0 code paths, and the tf2_geometry_msgs.h fallback: requires MRPT >= 3.6 (`#209 <https://github.com/MRPT/mvsim/issues/209>`_)
* Contributors: Jose Luis Blanco-Claraco

2.3.0 (2026-12-01)
------------------
* mvsim-dataset-gen: RGB and depth cameras rendered at the exact trajectory times, with optional rolling shutter and ground truth of their poses and intrinsics (`#190 <https://github.com/MRPT/mvsim/issues/190>`_)
* mvsim-dataset-gen: fisheye cameras of any field of view (`kannala_brandt` model, optional image circle) (`#193 <https://github.com/MRPT/mvsim/issues/193>`_)
* mvsim-dataset-gen: camera exposure time (motion blur), vignetting and response curve (`#195 <https://github.com/MRPT/mvsim/issues/195>`_)
* mvsim-dataset-gen: optional grayscale (mono8) camera images (`#203 <https://github.com/MRPT/mvsim/issues/203>`_)
* mvsim-dataset-gen: calibration ground truth file (`<output>.gt.yaml`), per-stream clock offsets (`--clock-offset`), and GNSS sensors with events (`#188 <https://github.com/MRPT/mvsim/issues/188>`_)
* mvsim-dataset-gen: LiDAR beam model with sub-rays and merged echoes (`echo_separation`), and a detection range (`#185 <https://github.com/MRPT/mvsim/issues/185>`_)
* IMU: optional constant bias, scale factors and axis misalignment (`#188 <https://github.com/MRPT/mvsim/issues/188>`_)
* GNSS: optional time-correlated error; sky visibility by ray tracing in mvsim-dataset-gen (`#196 <https://github.com/MRPT/mvsim/issues/196>`_)
* RGB-D cameras: optional systematic depth errors (`#190 <https://github.com/MRPT/mvsim/issues/190>`_)
* Blocks: optional visual textures, also separate ones for top and bottom faces; texture images are shared across the world (`#197 <https://github.com/MRPT/mvsim/issues/197>`_, `#202 <https://github.com/MRPT/mvsim/issues/202>`_)
* Elevation maps: optional tiled detail texture and detail normal map (requires MRPT >= 3.8.0) (`#199 <https://github.com/MRPT/mvsim/issues/199>`_)
* Fix: block instance parameters now override those of their class, as documented (`#197 <https://github.com/MRPT/mvsim/issues/197>`_)
* Fix: texture orientation and normals of vertical and horizontal planes; asymmetric textures (text, signs) now appear upright and unmirrored, and vertical planes default to `cull_face` BACK (`#201 <https://github.com/MRPT/mvsim/issues/201>`_)
* Fix: plain-color vertical planes along Y rendered black (`#194 <https://github.com/MRPT/mvsim/issues/194>`_)
* Fix: red and blue channels swapped in elevation maps loaded from DEM files (`#200 <https://github.com/MRPT/mvsim/issues/200>`_)
* Fix: odometry multipliers ignored, and chassis damping values parsed with the wrong format from XML (`#189 <https://github.com/MRPT/mvsim/issues/189>`_)
* Fix: GNSS `gps_no_coverage` regions tested in the wrong frame in rotated or UTM worlds (`#191 <https://github.com/MRPT/mvsim/issues/191>`_)
* Fix: mvsim-dataset-gen ray tracing of `semi_cylinder_bump` blocks did not match their visual model (`#198 <https://github.com/MRPT/mvsim/issues/198>`_)
* Build with newer protobuf versions that return string_view (`#186 <https://github.com/MRPT/mvsim/issues/186>`_)
* Silence the CMake deprecation warning about cmake_minimum_required()
* Contributors: Dhruv Patel, Jose Luis Blanco-Claraco

2.2.0 (2026-11-14)
------------------
* mvsim-dataset-gen: per-point semantic and instance labels in LiDAR observations.
* mvsim-dataset-gen: blocks that move along their own trajectory (--moving-block).
* mvsim-dataset-gen: IMU observations carry their sensor pose.
* Contributors: Jose Luis Blanco-Claraco

2.1.0 (2026-11-11)
------------------
* ros2_control for Ackermann vehicles: per-wheel spin joints and per-wheel or central steering joints (ackermann), or a traction joint (ackermann_drivetrain), with demos for the steering controllers (`#169 <https://github.com/MRPT/mvsim/issues/169>`_)
* Vehicles: optional <base_frame_id> to use the URDF frame on the ground (e.g. base_footprint) in all TFs and frame_ids
* twist_pid compensates the turn slip of skid-steer robots, also in the odometry twist; tests for the controllers of all shipped vehicles, and four of them retuned (`#176 <https://github.com/MRPT/mvsim/issues/176>`_, `#177 <https://github.com/MRPT/mvsim/issues/177>`_, `#178 <https://github.com/MRPT/mvsim/issues/178>`_)
* Slopes load the motors of rolling wheels, while vehicles stopped on a slope do not creep (`#175 <https://github.com/MRPT/mvsim/issues/175>`_)
* Reproducible simulations: new world <random_seed> for XML random functions and all sensor noise; vehicle <log_period>; wheel logs with the friction parameters in effect (`#175 <https://github.com/MRPT/mvsim/issues/175>`_)
* 3D LiDAR: optional per-point RGB (<generate_rgb>, packed "rgb" field in ROS), new Ouster Rev8 definition and an outdoor village demo world (`#172 <https://github.com/MRPT/mvsim/issues/172>`_)
* HumanActor: <follow_terrain> so actors walk on hills
* mvsim-dataset-gen: realistic per-column rotating LiDAR by default, optional realistic LiDAR error model (also in the stock 3D LiDAR definitions), and correct IMU kinematics and timestamps at the IMU mounting pose (`#166 <https://github.com/MRPT/mvsim/issues/166>`_, `#170 <https://github.com/MRPT/mvsim/issues/170>`_, `#171 <https://github.com/MRPT/mvsim/issues/171>`_, `#174 <https://github.com/MRPT/mvsim/issues/174>`_)
* raytracer: much faster ray casting on large heightfields (`#168 <https://github.com/MRPT/mvsim/issues/168>`_)
* mvsim-urdf2xml: Ackermann vehicles, base_frame_id, optional sensors and sensor link masses, and a skid-steer example (`#169 <https://github.com/MRPT/mvsim/issues/169>`_, `#180 <https://github.com/MRPT/mvsim/issues/180>`_)
* World files can include complete world files; collision shapes for flat and long, thin visual models (`#180 <https://github.com/MRPT/mvsim/issues/180>`_)
* mvsim_node warns if another node publishes map->odom while fake localization is enabled (`#173 <https://github.com/MRPT/mvsim/issues/173>`_, `#179 <https://github.com/MRPT/mvsim/issues/179>`_)
* Duplicated sensor names are rejected
* mvsim_version.h is generated in the build tree, so package.xml is the only place holding the version (`#181 <https://github.com/MRPT/mvsim/issues/181>`_)
* Contributors: Jose Luis Blanco-Claraco

2.0.0 (2026-11-01)
------------------
* GUI: ported from nanogui to Dear ImGui, with dockable panels, custom application panels and a lights window
* Vehicle dynamics overhaul: friction circle and Ellipse static grip, wheel loads from force and moment balance, vehicles stop on zero twist, stable wheel control
* Ackermann: Torsen differentials, steering rate limit; differential: swiveling caster, wheel_separation_multiplier
* Optional chassis suspension, with vehicle definitions, demo world and docs
* Ideal and new trajectory controllers follow the commanded twist exactly (exactly reproducible trajectories)
* ros2_control integration for differential vehicles (Humble and Jazzy)
* Insert and remove entities at runtime from world XML (C++, ZMQ and ROS 2 simulation_interfaces services); runtime visual objects and ground decals
* Video recording of the 3D view, in simulation time
* As fast as possible simulation mode (realtime_factor <= 0); performance diagnostics (per-sensor time and rate, physics time, achieved RTF)
* Camera: plumb_bob lens distortion and pixel noise, also for RGB-D cameras (MRPT >= 3.6.0)
* RGB-D in ROS: depth image in the optical frame, millimeters, optional 32FC1; faster RGB-D and 3D LiDAR simulation
* 2D LiDAR: fix 3D ray tracing for apertures under 150 deg, support tilted scans
* GNSS fix type and degradation events; IMU covariances in ROS
* Lights: switchable light groups, shadow-casting point/spot lights, per-light range, emissive models
* Horizontal plane: north-up texture placed by geodetic corners
* New tools: mvsim-urdf2xml (vehicle XML from a URDF, `#136 <https://github.com/MRPT/mvsim/issues/136>`_), mvsim-pid-tuner (closed-loop tuning), mvsim slice (2D occupied cells at a height)
* mvsim_node: fake localization publishes map->odom from the ground truth
* XML: <include> and <if> at any depth inside vehicles, blocks and actors; empty default values in ${var|}; per-axis model scale
* Headless rendering with one EGL context per World; docs for EGL and Xvfb
* Faster world loading and physics steps with many static blocks
* Demos: warehouse, home and greenhouse improvements; pickup with separate wheel models; retuned vehicle definitions
* Fix crashes and lost output when shutting down; fix builds without ZeroMQ or ros2_control
* CI: ROS 2 builds and tests for humble, jazzy and lyrical; release workflow
* Contributors: Jose Luis Blanco-Claraco

1.6.0 (2026-10-04)
------------------
* Demo worlds:
  - New ``demo_home`` world, and a much richer ``demo_warehouse`` (rooms, dock doors, floor markings, lamps and new props).
  - Normal maps for textured planes (``<normal_map>``) and elevation maps (``<normal_map_image>``). Demo worlds use official cgbookcase and Poly Haven normal maps.
  - Nicer default wheel and chassis visuals.
  - ``demo_elevation_map``: seeded random placement of trees and rocks.
  - New demo videos for all worlds in the docs and README.
* GUI:
  - New ``<gui>`` options ``show_gui_panels``, ``show_sensor_previews`` and ``shadow_cascades``, and per-sensor ``preview_depth``.
  - Honor ``<gui><headless>`` from the world file in ``mvsim launch`` and the ROS node.
* Performance:
  - Faster elevation queries, using a 2D spatial index of world elements.
  - Faster camera sensors: fewer shadow cascades (new ``<sensor_shadow_cascades>``, default 1), and no shadow pass for depth images.
  - Remove ``model_split_size``, no longer needed with alpha cutout rendering. Elevation maps are now a single mesh.
* Communications: fail fast if the ZMQ port is busy. ``mvsim launch`` falls back to a free port, the port can be set with the new ``MVSIM_SERVER_PORT`` env var, and ``mvsim topic``/``mvsim node`` honor ``--port``.
* World variables are now expanded in ``<visual>`` parameters.
* Fixes: texture rotation of elevation maps, ``Block::getElevationAt()`` quick discard of far points, camera viewport shadow settings restored if rendering throws, RViz camera image topics, floating boxes in the warehouse demo, and mismatched XML tags.
* CI: Linux jobs moved to MRPT 3.x PPAs (Ubuntu 24.04 and 26.04).
* Contributors: Jose Luis Blanco-Claraco

1.5.0 (2026-09-25)
------------------
* Fix walls loaded from model files having no segments
* Fix Still2DLidarRanges test hanging forever
* Merge pull request `#112 <https://github.com/MRPT/mvsim/issues/112>`_ from MRPT/feature/lidar-raytracer-dataset-gen: LiDAR raytracer dataset generator CLI
* Make TBB an optional dependency of mvsim-dataset-gen
* fix formatting
* mvsim-dataset-gen: show progress bar with ETA during simulation
* address review comments; add TBB parallelization
* redone generator for ouster-64 as default
* fix sensorPose
* remove unused headers
* fix mrpt3 deprecated API
* demo lidar odom benchmark
* mvsim-dataset-gen: implement 2D+terrain-following trajectory input
* tests: fix -Wshadow warnings in dataset-gen e2e test
* docs: add mvsim-dataset-gen page, sync agents.md
* mvsim-dataset-gen: add IMU and wheel-odometry generation
* mvsim-dataset-gen: new CLI tool for ray-traced LiDAR dataset generation
* simulator: expose read-only geometry accessors for SceneBuilder
* raytracer: fix HeightField to match ElevationMap's row=X/col=Y convention
* raytracer: Lidar3DModel ray-generation model (Phase 2)
* raytracer: exact analytic ray casting library (Phase 1)
* Merge branch 'mrpt3' into develop: port the whole codebase to MRPT 3.x
* Address CodeRabbit review findings (thread safety, XML validation, mrpt-viz docs)
* Update version.h
* Port to mrpt3: fix getSensorPose() and WorldElementBase includes
* Support for multiple lights of the different types
* Fix build with mrpt_viz API changes
* tune jackal PID for better rotations
* FIX: race in actors
* Fix camera sensor pose bug
* Safer multhreads
* Fix bug in collision shape port to mrpt3
* port tclap ->cli11; pid tuner for rotations too
* All lib port done
* Progress porting opengl to mrpt3
* Port code to mrpt3
* Contributors: Jose Luis Blanco-Claraco

1.4.0 (2026-07-17)
------------------
* fix(ros): populate twist in /odom topic
* add custom icon
* feat(ros): add disable_sim_time_clock param to opt out of sim clock
* ci: add ubuntu-26.04 build matrix jobs (gcc, clang)
* feat(ros): use simulation time for stamps and publish /clock; show achieved real-time factor in GUI
* feat: allow sensors' GUI preview subwindow to start minimized
* fix: GNSS ROS publisher never set NavSatFix.status.status
* feat: add exactly reproducible trajectories controller for offline experiments
* feat: visualize trajectory paths in 3D GUI
* fix: avoid duplicated text when rebuilding mixed-content XML nodes
* build: auto-enable ccache when available
* fix: improve robustness of remote resource downloads
* docs: fix Lyrical arm64 binary badge URL; update ROS 2 build status and EOL distro info
* fix: XYZ wheel-corner markers must not be visible to camera/lidar sensors
* fix: robust against corrupted downloads
* fix: visual artifacts in wheel positions with custom viz
* cmake minimum version: bump to 3.22 in examples
* Add configurable maximum joystick speed via XML params
* Add agents.md file
* Contributors: Jose Luis Blanco-Claraco

1.3.0 (2026-03-17)
------------------
* docs: add logo to web
* Modernize README
* Clean up leftovers from temporary benchmark code
* Creation of .rawlog files use ZStd if available
* walls demo world: make all walls same thickness, and expose optional env var
* Add MVSIM_SAVE_RAWLOG_FILENAME env var to some demo worlds
* XML parser: env vars now can have a default value
* docs: fix wrong referenc for {} usage
* remove leftover dep
* Merge pull request `#95 <https://github.com/MRPT/mvsim/issues/95>`_ from MRPT/nav-benchmark-greenhouse
  Nav benchmark greenhouse
* Merge branch 'develop' into nav-benchmark-greenhouse
* Add auto_start_recording property to vehicles
* logistic center demo: add lidar sensors
* Remove temporary adaptative friction class
* remove temporary deps
* Refactoring to use CsvLogger (by Claude Opus)
* Refactor torque calculation by removing comments and logger
  Removed logging and comments related to torque calculation.
* Changes for control benchmark paper
* Contributors: Fernando Cañadas Aránega, Jose Luis Blanco-Claraco

1.2.0 (2026-02-24)
------------------
* Merge pull request `#94 <https://github.com/MRPT/mvsim/issues/94>`_ from MRPT/feat/tune-pid
  Feature: tune pid
* Support zones with different friction and rolling resistance
* Better docs, expose more params
* FIX: sliding bug on slopes
* Add new unit test for ramps bug
* fix stop exactly with any controller. Add rolling resistance
* new PID tuning tool
* add backwards compat method
* Merge pull request `#93 <https://github.com/MRPT/mvsim/issues/93>`_ from MRPT/feat/add-trajectory-tests
  Add unit test for vehicle trajectory
* CsvLogger: feature not to write to disk
* minor edits in demo world
* Fix bug in velocity composition
* Clearer distinction between COM and REF point velocities
* Add unit test for vehicle trajectory
* Merge pull request `#92 <https://github.com/MRPT/mvsim/issues/92>`_ from MRPT/feat/truck-trailer-demo
  Feat/truck-trailer-demo
* DefaultFriction: fix missing logged variables
* Add new Ackermann ideal twist controller
* Revert "fix bug in setTwist()": it was actually a serious regression
  This reverts commit 07a9fd2a0ab5b4665a4f2d07638f75c1737dbdec.
* clang-tidy warning fixes
* Add env var MVSIM_COLLISION_SHAPE_CACHE_VERBOSE
* Contributors: Jose Luis Blanco-Claraco

1.1.0 (2026-02-16)
------------------
* Merge pull request `#91 <https://github.com/MRPT/mvsim/issues/91>`_ from MRPT/fix/lidar-3d
  Lidar3D: fix min clip bug; add real intensity color
* Lidar3D: fix min clip bug; add real intensity color
* Contributors: Jose Luis Blanco-Claraco

1.0.0 (2026-02-08)
------------------
* Merge pull request `#89 <https://github.com/MRPT/mvsim/issues/89>`_ from MRPT/fix/elevation-2-wheels
  Fix elevation maps for 2-wheels vehicles
* Merge pull request `#88 <https://github.com/MRPT/mvsim/issues/88>`_ from MRPT/feat/human-actors
  Add: human actors
* Merge pull request `#86 <https://github.com/MRPT/mvsim/issues/86>`_ from MRPT/feat/publish-log-to-ros
  Optional publish to ROS2 all CsvLogger entries
* Merge pull request `#85 <https://github.com/MRPT/mvsim/issues/85>`_ from MRPT/feat/per-block-scale
  Feat/per-block-scale
* Implement per block scale (Fixes `#38 <https://github.com/MRPT/mvsim/issues/38>`_)
* Merge pull request `#84 <https://github.com/MRPT/mvsim/issues/84>`_ from MRPT/fix/box2d-bugs
  Fix/box2d-bugs
* docs: add ROS2 topics
* fix bug in setTwist()
* Fix wrong collision detection (Fixes `#42 <https://github.com/MRPT/mvsim/issues/42>`_)
* Fix linear acceleration
* Merge pull request `#83 <https://github.com/MRPT/mvsim/issues/83>`_ from MRPT/feat/new-joints
  Implement joints between archors
* Demo worlds: update to add RGBD camera in greenhouse
* ROS node: fix missing publication of RGBD CameraInfo for RGB channel
* Merge pull request `#82 <https://github.com/MRPT/mvsim/issues/82>`_ from MRPT/feat/rgbd-publish-new-types
  RGBD cameras: implement publishing depth and RGB clouds
* RGBD cameras: implement publishing depth and RGB clouds
* Merge pull request `#81 <https://github.com/MRPT/mvsim/issues/81>`_ from MRPT/fix/py-bytes
  Fix: use py-bytes
* Fix trying to decode strings as utf-8 (Closes `#62 <https://github.com/MRPT/mvsim/issues/62>`_)
* Merge pull request `#80 <https://github.com/MRPT/mvsim/issues/80>`_ from MRPT/feat/imu-noise
  IMU: add random walk and fix bug in acceleration
* Fix g sign
* Bump copyright year
* BUG FIX: Fix wrong linear acceleration in IMU readings
* Implement IMU noise model with random walk biases
* Rename ROS1 launch files so they don't interfere with autocomplete for ROS2
* indoor_outdoor demo: add IMU to robot
* Contributors: Jose Luis Blanco-Claraco

0.16.0 (2026-01-29)
-------------------
* docs: add new demo worlds
* Remove debian leftover
* Merge pull request `#78 <https://github.com/MRPT/mvsim/issues/78>`_ from MRPT/feat/new-indoor-outdoor-world
  Feat/new-indoor-outdoor-world
* fix: ros node didn't publish CGenericPointsMap
* Functional walls with doors and windows with thickness
* Update vertical plane to have doors, windows, and thickness
* fix: lidar3d error with latest mrpt api
* docs: improve vehicles and physics docs
* CircleCI: update to build for u22.04
* Remove #if pragmas for too old mrpt versions
* Implement GNSS honor 'gps_no_coverage' property
* Add new world element: PropertyRegion
* misc clang-tidy fixes
* fix warnings for deprecated mrpt classes
* Merge pull request `#70 <https://github.com/MRPT/mvsim/issues/70>`_ from MRPT/feature/noisy-odometry
  Implement noisy odometry
* Implement noisy odometry
* Contributors: Jose Luis Blanco-Claraco

0.15.0 (2025-12-29)
-------------------
* Fix build against upcoming mrpt 2.15.4
* Implement missing visualization of 3D LiDAR FOV 'frustrum'
* Merge pull request `#69 <https://github.com/MRPT/mvsim/issues/69>`_ from MRPT/feat/imu-with-heading
  IMU sensor: add support for optional global heading sensor
* Implement IMU sensor orientation mode
* Fix clang-tidy style warnings
* Fix misused get parameter API usage for use_sim_time
* cmake now builds embedded box2d using --parallel
* Contributors: Jose Luis Blanco-Claraco

0.14.2 (2025-11-10)
-------------------
* Fix cmake requested mrpt 2.5.6, made version-less for forward compatibility
* Contributors: Jose Luis Blanco-Claraco

0.14.1 (2025-11-01)
-------------------
* Fix build against mrpt >2.15.0
* Remove dead code used for very old MRPT versions
* Clarify docs on session logging
* Contributors: Jose Luis Blanco-Claraco

0.14.0 (2025-07-06)
-------------------
* Merge pull request `#67 <https://github.com/MRPT/mvsim/issues/67>`_ from MRPT/wip/fpi
  Add Tire-Force Ellipse (Friction Ellipse) method (Student Project by Francisco Pérez Ibáñez)
  Co-authored-by: Francisco Pérez Ibáñez <fpi684@inlumine.ual.es>
* scripts: better force plots
* fix: build against later tf2
* Update README.md: Mark Noetic as EOL
* better integration with VSCode and colcon
* Modernize the CsvLogger interface: more efficient, better log file names, does log more details on each wheel
* Copyright notices: update year
* Update CI to use u24.04, remove obsolete u20.04
* Contributors: Jose Luis Blanco-Claraco, Francisco Pérez Ibáñez

0.13.3 (2025-05-28)
-------------------
* Readme: add new demo video and add Kilted badges
* Format: space indentation in main cmake file
* Fix build after deprecation of ament_target_dependencies()
* Update broken link to ROS Index
* Contributors: Jose Luis Blanco-Claraco

0.13.2 (2025-02-05)
-------------------
* FIX: another missing if() protecting access to uninitialized js data
* Contributors: Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco

0.13.1 (2025-02-04)
-------------------
* Merge pull request `#65 <https://github.com/MRPT/mvsim/issues/65>`_ from MRPT/fix/no-joystick-crash
  BUGFIX: Crash due to access uninitialized memory when no joystick is …
* BUGFIX: Crash due to access uninitialized memory when no joystick is found
* Merge pull request `#64 <https://github.com/MRPT/mvsim/issues/64>`_ from MRPT/feature/new-dem-param
  New offset parameters for DEM XYZRGB files
* New offset parameters for DEM XYZRGB files
* greenhouse demo world: add ROS 1 launch file too
* version.h
* Contributors: Jose Luis Blanco-Claraco

0.13.0 (2024-12-24)
-------------------
* Add ROS1 generic launcher
* Port demos to the generic ros2 launch file so all rosargs are now exposed in all demos
* create generic launch_world ros2 file
* ROS node: new param "publish_tf_odom2baselink"
* ROS2 warehouse demo launch: add use_rviz argument
* Update README.md: Mark ROS2 Iron as EOL
* Readme: remove obsolete ROS1 wiki link
* ElevationMap from XML: Ensure trimmed input string in kernel
* Alternative reference method for UTM world coordinates
* Implement world georeferenciation via UTM zone number
* Fix targets order for prev commit
* Fix build without ZMQ
* Contributors: Jose Luis Blanco-Claraco

0.12.1 (2024-12-04)
-------------------
* Merge pull request `#58 <https://github.com/MRPT/mvsim/issues/58>`_ from MichaelGrupp/fix-navsatfix-ros1
  Fix ROS1 build
* Merge pull request `#59 <https://github.com/MRPT/mvsim/issues/59>`_ from MichaelGrupp/fix-segfault
  Fix segfault caused by uninitialized publisher
* Fix segfault caused by uninitialized publisher
  Crash occurs for example when running the demo_warehouse.launch with
  ROS 1. Debug build + gdb revealed that the issue was this publisher.
* Contributors: Jose Luis Blanco-Claraco, Michael Grupp

0.12.0 (2024-12-04)
-------------------
* DEM: add optional kernel filtering
* document GPS sensors
* Add new <marker> tag
* Update README.md: Add link to ROSCon video
* Fix loss of precision in box2d due to float in case of UTM coordinates
* Merge pull request `#57 <https://github.com/MRPT/mvsim/issues/57>`_ from MRPT/wip/support_utm_coords
  Support UTM coords
* Elevation queries: port float->double
* Support world-wise coordinates offset for rendering
* Elevation map: new input mode from DEM XYZRGB files
* Moved Python and C++ tutorials directory to root level
* Logger: show active logging status in GUI; better reordering of csv columns
* Fix doxygen docs generation on RTD
* ROS node: new argument "force_publish_vehicle_namespace"
* Allow vehicle names to be parameterizable via expressions, environment variables, etc.
* FIX: Wrong sensor pose rendering
* Elevation map demo world: add GNSS sensor
* LiDAR3D sensor: generate per-point timestamp (constants)
* FIX: cmake export dependency on mrpt-topography
* ROS node: publish NavSatFix messages
* Add missing build dependency
* Fix clang-format
* Add new sensor: GNSS (GPS) devices
* IMU C++ class: fix interface to replace the sensor with the GUI
* imu.sensor.xml: Add a simple 3D model to visualize the sensor
* Contributors: Jose Luis Blanco-Claraco

0.11.2 (2024-10-20)
-------------------
* Fix FTBFS in ROS 1
* Contributors: Jose Luis Blanco-Claraco

0.11.1 (2024-10-17)
-------------------
* Great performance improvement for worlds with many (>100) block objects.
  Terrain elevation query function has been refactored to use a 2D hash-map instead of naively visiting all objects.
* ROS node: use correct QoS for gridmap publication, and ensure it is published only once.
* ROS 2: turtlebot demo: Fix RViz wrong camera topic name
* ROS 2 1robot demo: update rviz config
* ROS 2: Use correct QoS for (possibly namespaced) /tf & /tf_static
* FIX: demo_1robot ROS2 launch error (wrong order in listing ros launch arguments)
* version.h
* Contributors: Jose Luis Blanco-Claraco

0.11.0 (2024-10-12)
-------------------
* docs: add new demo world
* Add ros2 launch for new demo world
* Colission fixed for elevation meshes at high speed
* New world demo: road circuit
* ElevationMap: Add option for rotating texture images
* Implement cylinder ground bumps
* demo_1robot: add launch arguments headless and use_rviz
* HorizontalPlane: also supports elevation API now
* Implement moving vehicles over ramps and blocks in general
* Remove #if for older mrpt versions
* FIXBUG: 2D LaserScanner sensor wouldn't render custom visuals correctly if robot moves in 3D
* Jackal robot model: Add new param "lidar2d_raytrace"
* Finish texture partition of split meshes
* Fix correct query point for determining elevation offset for blocks and vehicles
* Automatically correct elevation of objects initialized on elevation maps
* Move vehicle tilt calculation from ElevationMesh outside to World so it works with many other object types
* source files: split simulation-related stuff into a new World_simul.cpp
* CMake: prefer explicit file lists instead of file(GLOB ...)
* Add getElevationAt() virtual interface for all Simulable objects
* Update README.md
* Fix headless ros param name in demo params YAML file
* Use new assimp feature to improve rendering of transparent meshes
* elevation map demo: add trees
* docs: add link to 3D objects repository
* fix build for ROS 1
* ROS: publish camera_info too for each camera sensor
  **Backwards-incompatible change**: Camera topics now are named as: `veh/camera_name/image_raw`
  instead of `veh/camera_name`, so the corresponding `camera_info` exists within its same namespace: `veh/camera_name/camera_info`.
* Contributors: Jose Luis Blanco-Claraco

0.10.0 (2024-08-28)
-------------------
* Depend on new mrpt_lib packages (deprecate mrpt2)
* Merge pull request `#52 <https://github.com/MRPT/mvsim/issues/52>`_ from finani/fix-fake-amcl
  Fix fake amcl topic (QoS Durability)
* Update outdated copyright years in source files
* Merge pull request `#51 <https://github.com/MRPT/mvsim/issues/51>`_ from finani/nav2-compatible
  Nav2 compatible
* Update codebase to new clang-format style
* Merge pull request `#48 <https://github.com/MRPT/mvsim/issues/48>`_ from finani/refactoring-node
  Refactoring node
* Merge pull request `#45 <https://github.com/MRPT/mvsim/issues/45>`_ from finani/develop
  Add tf pub for each robot (support namespace)
* Merge pull request `#43 <https://github.com/MRPT/mvsim/issues/43>`_ from kr-jschoi/fix-bug
  Fix namespace switching bug between mvsim.chassis_shape and mvsim.chassis_shape.wheel3 in /chassis_markers
* Contributors: Inhwan Wee, Jose Luis Blanco-Claraco, finani, kr-jschoi

0.9.4 (2024-05-08)
------------------
* Better detection of "in collision" flag.
* Update to clang-format-14
* Upgrade Joystick API so it works correctly with an arbitrary number of axes
* ROS nodes: add collision state publishers for each vehicle
* remove dead code
* Contributors: Jose Luis Blanco-Claraco

0.9.3 (2024-04-24)
------------------
* Fix usage of (new explicit) TPoint3D constructors
* Contributors: Jose Luis Blanco-Claraco

0.9.2 (2024-03-21)
------------------
* BUG FIX: 3D lidars should not 'see' XYZ corners of wheels
* BUG FIX: gridmaps were published at a too high rate in the ROS 2 node
* remove dead code
* update header version
* Contributors: Jose Luis Blanco-Claraco

0.9.1 (2024-03-05)
------------------
* Fix use of mrpt bridge to publish XYZIRT point clouds too for ROS 1
* Contributors: Jose Luis Blanco-Claraco

0.9.0 (2024-03-02)
------------------
* Do not publish tf world->map
* Expose do_fake_localization as ROS 2 launch file argument
* fix build with older mrpt
* 3D Lidar: also generate "ring" ID per point
* Contributors: Jose Luis Blanco-Claraco

0.8.3 (2023-12-05)
------------------
* Generate ground truth trajectory files in the TUM format
* ROS nodes: add a timeout for cmd_vel commands, so the robots stop if input messages stop
* Add rviz_plugin_tutorials dependency for ROS1
* Contributors: Jose Luis Blanco-Claraco, Michael Grupp

0.8.2 (2023-10-06)
------------------
* 3D LIDARs: Bilinear interpolation (when it makes sense) to obtain much smoother point cloud simulations
* Add missing build dep on python3-pip.
  This was triggering errors on ROS 1 build farm dev builds.
* Contributors: Jose Luis Blanco-Claraco

0.8.1 (2023-09-07)
------------------
* Move the rawlog-generation option to the World global options instead of sensor-wise.
* Create CITATION.cff
* helios 32fov70 sensor.xml: Fix missing MVSIM_CURRENT_FILE_DIRECTORY tag
* Fix crash in edge case with world file path in the current directory
* Contributors: Jose Luis Blanco-Claraco

0.8.0 (2023-09-02)
------------------
* Recursive "include"s are now possible.
* All vehicle and sensor definitions are now exposed in public directory 'definitions' and are safe to be included from user worlds
* ROS warehouse demos: fix wrong camera topicn ame in rviz
* Add missing ROS 2 launch demo for greenhouse world
* Add new variable: MVSIM_CURRENT_FILE_DIRECTORY
* BUGFIX: In parseVars() in the XML parser
* Debugging feature: MVSIM_VERBOSE_PARSE now also traces <variable> definitions
* Contributors: Jose Luis Blanco-Claraco

0.7.4 (2023-08-30)
------------------
* Add new LIDAR 3D models: Helios 32.
* Removed LIDAR3D fbo_nrows parameter, automatically computed now from geometry solutions.
* More optimal simulation of asymmetric 3D lidars.
* Progress with RTD documentation.
* Add proper bibliography; fix all docs warnings
* ROS 2 warehouse demo: show 2D lidar in RVIZ too; add headless launch argument
* New GUI editor feature: move sensor poses
* Contributors: Jose Luis Blanco-Claraco

0.7.3 (2023-08-23)
------------------
* Update python module install method to pip (fixes deprecation)
* Improved docs
* Contributors: Jose Luis Blanco-Claraco

0.7.2 (2023-08-12)
------------------
* Joystick driving: added support for direct driving the vehicles with a joystick.
* Fix rviz for ros1 demo
* Better docs and more modern RST style.
* More shadow tuning parameters.
* IMU sensor now reads real vehicle linear acceleration.
* Contributors: Jose Luis Blanco-Claraco

0.7.1 (2023-06-11)
------------------
* ROS node: fix potential race condition creating publisher for highrate sensors
* Add IMU sensors
* New property <visual enabled='true|false'>
* lidar2d xml: add option "sensor_custom_visual"
* FIX: Crash if launching an empty world
* Trigger an error if using use_sim_time to avoid mistakes
* Add new (fake) controller: twist_ideal
* ROS 1: don't enforce /use_sim_time
* Add ROS 2 launch for the 2-robot demo
* Fix cmake leftover
* Contributors: Jose Luis Blanco-Claraco

0.7.0 (2023-04-21)
------------------
* Automatic detection of collision shapes
* Add turtlebot world demo
* Rely on custom build of Box2D to increase the maximum polygon vertices count (8 to 12).
* fix inconsistent use_sim_time value for ROS 2 (it should be false)
* Expose shadow rendering parameters in the XML world file
* Abort simulation on exceptions in headless mode too
* ROS 1 and 2 nodes now quit cleanly and quickly with SIGINT
* Add ros2 launch for turtlebot world demo
* Automatic determination of zmin/zmax for blocks if not explicitly set in XML
* Force c++17 for python module
* Exit simulator on exceptions in GUI-related threads
* More automated testing
* Add unit tests in C++ too
* Refactor collision shape determination
* New UI checkbox: show collision shapes
* Allow simply geometry definitions without external 3D model file for "blocks"
* Light options are now under <light> XML tag.
* Largest default physics simulation timestep changed from 50ms to 5ms
* GUI: change light direction
* Add GUI checkbox to enable/disable shadows
* Add rplidar A2 sensor model
* Contributors: Jose Luis Blanco-Claraco

0.6.1 (2023-03-04)
------------------
* New XML parameters to enable and tune shadowmap generation
* Use finer timestep for prevent wrong simulation of ramp sliding
* Fix code notation
* Temporary workaround to GH CI problem
* Contributors: Jose Luis Blanco-Claraco

0.6.0 (2023-02-26)
------------------
* Support for SkyBox rendering (requires MRPT >=2.7.0)
* More camera options in world.xml files (initial azimuth, elevation, etc.)
* Terrain elevation models now support repeated textures (requires MRPT >=2.7.0)
* Faster 3D Lidar rendering (Requires MRPT >=2.7.0)
* Add Ouster OS1 sensor file
* Fix default friction coefficients; draw motor torques too
* More accurate Velodyne simulation based on sensor_rpm parameter
* Clearer code and code style conventions
* Add "<static>" XML tag for large, static world objects
* Support for XML tag <if ...>
* Refactor xml parser as a registry of tag->function
* Examples renamed for conciseness: 'mvsim_demo\_*' to 'demo\_*'
* Added a "greenhouse" example world
* Wheels: allow linked-yaw-objects in vehicle viz
* Support several <visual> tags in custom visualization models
* pybind11 sources simplification.
  Simplify into one single source tree with conditional compilation for different pybind versions.
* Emit clearer warnings and earlier detection of wrong bounding boxes
* Add reference to (preprint) paper
* Controllers: Made threadsafe
* Contributors: Fernando Cañadas, Jose Luis Blanco-Claraco
* BUGFIX: program did not quit if using a non-existing launch file.
* BUGFIX: unneeded friction coefficient for chassis body
* BUGFIX: bbox for compound vehicle models
* BUGFIX: <for> loops ignored more than one inner tag
* BUGFIX: Add epsilon value for bbox determination in 3D models

0.5.2 (2023-01-27)
------------------
* FIX build farm errors in armhf builds
* Contributors: Jose Luis Blanco-Claraco

0.5.1 (2023-01-26)
------------------
* FIX: Stuck unit test runs in armhf build farms
* Add demo with a large number of robots (100) in a simple setup
* Support <for> loops in world definition files
* Contributors: Jose Luis Blanco-Claraco

0.5.0 (2023-01-09)
------------------
* New warehouse demo world file, including ros2 launch.
* New feature: download models from remote servers.
* Add 3D Lidar sensor.
* Add support for headless simulations (mvsim launch --headless), suitable for running inside docker containers
* New world element: vertical planes.
* Add <for /> loops in XML world files
* Support for formulas in XML files via  exprtk expressions
* Fix naming convention; fix warnings
* Move to clang-format-11
* More consistent class member naming convention
* Add simple Velodyne sensor DAE model
* Add wget as build and runtime dep
* PubSub system: Implemented the feature to notify subscribed clients about a new publisher for a topic
* New 3D model: pioneer3
* ROS: Add build and test dep python3-protobuf
* Added unit tests
* mvsim cli: add the --realtime-factor flag
* more topic echo types
* publish 2D lidar observations as custom protobuf msgs too
* Add new protobuf msg type ObservationLidar2D.proto
* add shutdown service
* Fixed Python topic subscription and parsing
* avoid potential crash during shutdown
* FIX: Timelogger verbosity level is now copied from the main World object.
* BUGFIX: Lidar sensors with ignore_parent_body=true should neither see the wheels
* Tune PID parameters of examples
* Refactoring and simplification of mutexes
* cache GetServiceInfoRequest() calls (more efficient service calls in comms::Client)
* factorize World services into its own .cpp file for clarity
* Contributors: Jose Luis Blanco-Claraco

0.4.3 (2022-11-14)
------------------
* add names to gl objects (useful to debug)
* configurable gui open timeout
* GUI: new button Editor->Export 3Dscene file
* Add a warning if using a physics timestep is incompatible with the sensor periods
* FIX: more accurate simulation of timesteps; more mutexes
* automatic determination of timestep; FIX bug: constant offset in simul time
* fix FBO api for mrpt 2.5.6
* fix build against mrpt 2.5.6; fix infinite loop while hitting quit button
* refactor TCLAP objects to avoid global object initialization fiasco crashes
* handle old and new versions of tf_geometry_msgs
* mvsim cli new command: topic hz
* Fix ROS2 obsolete header
* fix build for u18.04
* fix for older zmq versions
* fix newest zmq deprecated warnings
* FIX: DAE file error to load on newer version of assimp
* provide cmake config types for gcc sanitizers
* fix zmq API in bionic
* avoid zmq_message_t ctor; more parallel threads for ZMQ
* make the get_pose() service to answer immediately without needing to acquire the main simulation mutex
* fix escaping
* more portable makefile comparison for libbox2d version
* d/rules: auto detection of system libbox2d version
* Contributors: Jose Luis Blanco-Claraco

0.4.2 (2022-10-19)
------------------
* Disable Python wrappers for python <3.8
* Honor DESTDIR when building and installing
* Honor cli-provided PYTHON_INSTALL_DIRECTORY via cmake flags
* Fix protobuf-generated broken Python3 imports (using protoletariat)
* Add new WorldElement type: pointcloud
* Add Python3 example for teleop twist
* Contributors: Jose Luis Blanco-Claraco

0.4.1 (2022-10-13)
------------------
* Add more documentation, demo files, and screenshots
* Support animations from keyframe list for blocks and vehicles
* Refactor common xml params in Simulable interface
* Support PARENT_NAME usage in sensor definition files; add "<publish>" tags to tutorial sensors
* 2D lidar sensor: new XML parameter maxRange
* change threshold to decimate sensors preview subwindows
* BUGFIX: Uninitialized quaternion in rviz marker (Closes `#14 <https://github.com/MRPT/mvsim/issues/14>`_)
* Allow expressions in include tags
* Expose more lidar params in its XML
* Contributors: Jose Luis Blanco-Claraco

0.4.0 (2022-09-27)
------------------
* Major new release with tons of new features.
* New sensors: RGB, depth, RGB+D cameras
* Support for ROS1 and ROS2.
* Sensors now can have 3D models.
* New GUI controls to customize visualization.
* New 3 and 4 wheels differential kinematic models.
* Allow "include"s in XML files.
* Add 3D Jackal robot model.
* ROS nodes: publishers in parallel thread
* mvsim-cli new flag to enable full profiling
* Use new nanogui feature to limit GUI refresh rate
* Fix running faster than real-time
* More consistent timestamping of simulated sensors
* mvsim now shows program version info
* get_pose() service now also gets twist
* Fix elevation maps
* pybind11 per-version directory
* Remove trailing '/' in tf frame names for consistency with modern conventions.
* Rename COPYING -> LICENSE
* Contributors: Jose Luis Blanco-Claraco

0.3.2 (2022-06-21)
------------------
* Install models/ subdirectory too
* Changes towards building for both ros1 & ros2
* Copyright date bump
* Fix build and dependencies for ROS1.
* Fix build w/o python
* Fix consistent include path for installed targets
* BUGFIX: Fix random SIGSEGV due to unsafe shared global object for random number generation
* Fix no installation of mvsim_msgs python module
* Fix demo robot starts out of the map
* Contributors: Jose Luis Blanco-Claraco

0.3.1 (2022-04-25)
------------------
* update 2 robots demo
* Add pybind11 as build dep
* fix ros node compilation
* fix build w/o ros
* Fix compilation of the ROS1 node against the latest mvsim libraries
* Fix cmake policy error in pybind11
* Add missing ros deps
* Add missing build dep box2d-dev
* Update README.md
* Contributors: Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco

0.3.0 (2022-03-04)
------------------
* RGBD camera simulation
* MRPT 2.x is now required to build mvsim.
* Update build dep to mrpt2
* License changed to 3-clause BSD.
* Merge pull request `#11 <https://github.com/ual-arm-ros-pkg/mvsim/issues/11>`_ from SRai22/patch-1
  Update install.rst: needs libprotobuf-dev and libpython3-dev for building from source
* New checkboxes to see sensor poses and FOVs
* Lidar: ignore parent body option
* Lidar: realistic 3D raytrace mode
* enable textures in planes
* add support for ground and ceiling planes
* clean elevation mesh code
* save_to_rawlog option
* register callbacks instead of virtual functions
* New command "topic echo NAME"
* Add support for intangible blocks; publish relative poses
* Add support and example for standalone sensors
* allow changing the server IP or address
* add optional profiler to Client
* Protect main socket with mutex
* fix walls rendering; add new walls demo xml
* allow custom user 3D objects
* timelog format fix
* show class name in timelogger
* World: expose GUI object
* GUI and minor tweaks
* much faster models loading
* fix wrong collision resetting
* safer report collisions
* Fix usage of the update_fps parameter
* Fix build against mrpt 2.1.8
* force build against python3
* more standard python3 deb pkg generation
* solved python pkg problem in bionic
* fix python in bionic
* debian: fix python3 install dir
* add missing python3 dep
* fix deb python packaging
* remove useless cmake include
* first fully-working set_pose from python
* Progress with python wrappers
* Enhance python wrapper
* Document a minimum size limitation in box2d.
* small preliminary test for camera sensor
* Use newer mrpt-gui window manager
* Fix wallHeight wall parameter correct usage
* editor: basic rotate and move objects
* refactor gui code into smaller methods
* fix rendering of non-custom objects
* functional replace by coordinates
* Progress with replace GUI
* progress with bbox rendering
* progress with mouse move UI
* refactor: unify all simulable objects in one list
* update asserts to latest mrpt2 names
* Better service response
* safer multithread gui
* avoid possible exception in serialization
* Return collision state
* Detect and report collisions
* add setStatic method
* progress debugging ramps
* Add incremental set_pose srv
* add get_pose() service
* Import walls working
* walls progress
* progress loading wall models
* Start doxygen integration in docs
* fix not seeing the robot owns body
* subscription works; example updated
* Feature: XML variables parsing
* update pybind11
* done topic subscriptions; fix proper thread joinable checks.
* basic subscription works
* progress subscribe topics
* fix crash upon exit due to unjoined threads
* use -dbg postfix for debug libraries
* implemented command topic list
* docs on world xml parameters
* fix visualization of sensors in custom viz models
* add missing file
* Add ZMQ monitor to connections
* fix install include dir
* fix copy pb hdr files
* clear leftover traces
* auto bbox from visuals
* More modular debian packaging
* services and set_pose() is working
* progress implementing services
* Blocks and vehicles publishes their pose
* Large code refactor:
  - Use mrpt::math types for twist and points
  - Use smart pointers
  - Remove duplicated code via new methods in base class Simulable
* done with publishTopic()
* advertise topics
* done list nodes command
* implement query node list
* refactor Client without parallel thread
* refactor mvsim-cli sources
* progress server
* fix cmake exported targets
* fix install
* unregister nodes
* basic python bindings
* refactor into modules
* progress with server parsing messages
* verbosity levels in client
* ignore files
* refactor into one main cli tool: mvsim
* zmq forwards header
* add thread names
* fix build against zmq<4.4
* First zmq message interchanges
* basic server thread infraestructure
* progress defining client/server protocol
* Add alternative 3D visualization to blocks and vehicles
* start refactor for visual objects
* fix -Werror error in u18.04
* Add zmq and protobuf
* prefer std::move
* Enforce override keyword
* use system logger instead of cout
* avoid raw pointer for box2d instance
* refactor param structures
* fix opengl memory leak
* Port to nanogui
* done port to mrpt2
* prefer nullptr
* narrower mrpt dependencies
* port docs to sphinx
* add circle-ci
* reorganize badges
* fix main doc file
* fix debian installed files path
* use system libbox2d
* add debian packaging files
* modernize: cmake exported targets
* show box2d system library version
* cmake commands to lower case
* Contributors: Jose Luis Blanco-Claraco, Shravan S Rai

0.2.1 (2019-04-12)
------------------
* Fix build against latest mrpt-master & 1.5.x versions.
* add ROS build farm badges
* Contributors: Jose Luis Blanco Claraco, Jose Luis Blanco-Claraco, Julian Lopez Velasquez

0.2.0 (2018-06-28)
------------------
* fix build against mrpt1
* update to package XML format 2
* fix build in mrpt 2.0
* use docker in travis
* Allow mvsim to be built w/o ROS again
* Merge pull request `#10 <https://github.com/ual-arm-ros-pkg/mvsim/issues/10>`_ from spsancti/master
  GSoC contribution to mvsim
  See discussion thread: https://github.com/MRPT/GSoC2017-discussions/issues/2
* Added description of world files
* Added description of loggers and Ward-Iagnemma friction model
* Added refernce to Torsen-defferntial
* Added desctiption of Ackermann-drivetrain dynamics
* Added Doxyfile
* Added user manual with basic friction model described
* Added text logger for CSV format
* Add mvsim slam demo.
* fix catkin deps: it now requires mrpt_bridge
* LaserScanner: new option to make all fixtures invisible
* Contributors: Borys Tymchenko, Jose Luis Blanco Claraco, Logrus

0.1.2 (2015-05-24)
------------------
* Cleaner build against mrpt 1.3.0
* Fix build against mrpt 1.3.0
* Contributors: Jose Luis Blanco

0.1.1 (2014-12-28)
------------------
* First public release.
* Contributors: Jose Luis Blanco
