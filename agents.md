# MVSim — AI Agent Context

> **Maintenance rule:** Any change to the project (new class, new module, new sensor, refactor, dependency change, etc.) must be reflected in this file to keep it accurate for future AI tools.

---

## Project overview

**MultiVehicle Simulator (MVSim)** is a lightweight, realistic 2.5D dynamics simulator for mobile robots and multi-agent research. It runs standalone, as a ROS 2 node, or embedded in C++/Python applications. Worlds are fully configured via XML files.

- License: BSD 3-Clause
- Language: C++17 (minimum CMake 3.9)
- Repo: https://github.com/MRPT/mvsim

---

## Repository layout

```
mvsim/
├── modules/               # Core C++ library
│   ├── simulator/         # Main simulation engine (libmvsim)
│   ├── comms/             # ZMQ/Protobuf pub-sub communications layer
│   ├── msgs/              # Protobuf message definitions (.proto files)
│   └── raytracer/         # Exact analytic ray casting (no Box2D/GUI/ZMQ)
├── mvsim_node_src/        # ROS 2 node wrapper
├── mvsim-cli/             # Command-line tool (mvsim launch/topic/node/server)
├── mvsim-pid-tuner/       # CLI tool: tunes twist PID gains by simulation (grid search)
├── mvsim-dataset-gen/     # Offline ray-traced LiDAR/IMU/odometry dataset generator
├── mvsim-bake-light/      # CLI tool: precomputed indirect light (`<irradiance_volume>`) for camera sensors
├── mvsim-urdf2xml/        # Standalone Python tool: URDF -> MVSim vehicle XML (and --check)
├── mvsim_tutorial/        # Demo world XML files + launch files + RViz configs
├── definitions/           # Reusable vehicle and sensor XML definitions
├── examples_cpp/          # C++ subscriber and service-caller examples
├── examples_python/       # Python API examples
├── docs/                  # Sphinx + RST documentation
├── scripts/               # release.py: version check and release notes
├── cmake/                 # CMake helpers and version template
├── .clang-format          # Code style (Google base, Allman braces, 4-space indent, tabs)
└── .clang-tidy            # Linter config (bugprone-*, selected cppcoreguidelines-*)
```

---

## Module: `modules/simulator` — `libmvsim`

The simulation engine. Headers live in `modules/simulator/include/mvsim/`.

### Key classes

| Class | Header | Role |
|---|---|---|
| `World` | `World.h` | Central simulation container. Owns all vehicles, blocks, world elements, Box2D physics world, GUI window, ZMQ comms client. Split across `World.cpp`, `World_gui.cpp` (GUI thread, main loop, scene update, lights), `World_gui_panels.cpp` (Dear ImGui panels), `World_load_xml.cpp`, `World_services.cpp`, `World_simul.cpp`, `World_video.cpp`, `World_walls.cpp`. `open_GUI_while_loading()` (used by mvsim-cli and the ROS node) shows the window with a "loading" message during `load_from_XML()` and the first frame. `cpu_usage()` (shown in the GUI) is smoothed over ~1 s from that point; above 100% after 5 s, the XML point/spot lights are turned off. The GUI thread sleeps in `glfwWaitEventsTimeout()` between frames (`refresh_fps`, 60 fps while the user interacts); sensors needing OpenGL wake it up via `internal_wake_up_gui_thread()`. Sensors have priority over frames: a frame that would not finish (measured CPU+GPU cost) before `next_opengl_sensor_time()` is postponed until after them, and while `simulation_busy_fraction()` > 0.9 the frame rate drops (min 5 fps) unless the user interacts. `close_GUI()` only hides the window. Applications add custom panels with `add_gui_panel()` (declarative `gui::WindowDescription` in `GUIPanel.h`, rendered in `World_gui_panels.cpp`) and get mouse events via `set_gui_mouse_callback()`; both run in the GUI thread. |
| `Simulable` | `Simulable.h` | Base interface for anything that steps through simulation time. Provides `simul_pre_timestep()`, `simul_post_timestep()`, pose access with shared mutex. Static Box2D bodies are only moved (`SetTransform()`) and redrawn when their pose changes, since doing it every step for hundreds of blocks dominated the physics time. |
| `VisualObject` | `VisualObject.h` | Base interface for anything renderable in the OpenGL GUI. |
| `VehicleBase` | `VehicleBase.h` | Abstract vehicle. Inherits `VisualObject` and `Simulable`. Holds wheels, sensors, friction model, controller, CSV logger. Created via `ClassFactory`. Wheel friction is solved wheel by wheel (sequential impulses, several sweeps per step), updating a chassis velocity estimate after each one and passing each wheel its effective chassis mass at the contact (`lateralMass`/`longitudinalMass`); solving them all from the same velocity made long vehicles jitter forever. `computeWheelLoads()` gives each wheel its normal force from the force/moment balance (COM, slope, filtered-acceleration load transfer; minimum norm with active set; jointed bodies that cannot stand on their wheels also rest on the joint anchors), see `getWheelLoads()`. Optional `<suspension>` (`Suspension.h`, disabled by default): linear heave/roll/pitch of the chassis on per-wheel springs/dampers, integrated exactly (matrix exponential, any dt), excited by inertia and terrain; it adds the load transfer to the static loads. Sensors and visuals use `Simulable::getChassisPose()` (pose + `chassisRelativePose()`); wheels do not move; IMU gets the chassis rates/accelerations. Tested in `tests/test_suspension.cpp`. |
| `Block` | `Block.h` | Static or dynamic rigid-body obstacle/object in the world. Instance parameters override those of its `<block:class>`. Optional visual-only `<texture>` (`texture_size_x/y`: meters per repeat; `<color>` tints it, white by default) for `<geometry>` and prism blocks, and `<texture_top>`/`<texture_bottom>` (own sizes, default those of `<texture>`, which they require) for the caps of boxes, cylinders and prisms, each with an optional `<normal_map>`/`<normal_map_top>`/`<normal_map_bottom>`: `createTexturedVisual()` builds one `CSetOfTexturedTriangles` per image with UVs in meters (never degenerate: MRPT derives shading tangents from them; images upright and unmirrored from outside), on first render only (the file is not decoded otherwise, but must exist at load time; if it cannot be decoded, the block is drawn untextured with an error log, or a cap with `<texture>`); geometry blocks compute their collision shape from the untextured model, swapped for the textured one in `internalGuiUpdate()`. Tested in `tests/test_block_textures.cpp` (no GPU; also the normal maps) and `tests/test_block_texture_render.cpp`. |
| `HumanActor` | `HumanActor.h` | Pedestrian/human agent with motion model. Optional `<follow_terrain>` (z from `World::getHighestElevationUnder()`, at most one step above the last one). Tested in `tests/test_actor_follow_terrain.cpp`. |
| `Wheel` | `Wheel.h` | Per-wheel physical state (torque, slip, contact). `getPhi()` is the spin angle, kept bounded by wrapping whole turns; `getPhiContinuous()` is the unwrapped angle (e.g. for joint positions). |
| `SensorBase` | `Sensors/SensorBase.h` | Base class for all sensors. `should_simulate_sensor()` keeps the sampling phase (`last += period`), so rates are exact with irregular time steps. |
| `WorldElementBase` | `WorldElements/WorldElementBase.h` | Base class for ground plane, grids, elevation maps, etc. |
| `ControllerBase` | `ControllerBase.h` | Abstract controller interface. |
| `FrictionBase` | `FrictionModels/FrictionBase.h` | Abstract friction model. `solveWheelSpin()` (shared by all models) integrates the wheel spin implicitly with the controller `MotorTorqueModel` (clamped linear torque law reported by PID controllers), so stiff wheel velocity loops are stable for any time step (bearing damping and rolling resistance slope too). `solveContact()` (default and Ward-Iagnemma) applies Coulomb's law on a friction circle: stick if the forces cancelling the slip fit, else slide opposing the slip velocity (never reversing the lateral slip within a step). Slopes: `contactHoldsWheel()`/`desiredWheelAlpha()`: a rolling wheel must follow the chassis velocity including its share of gravity, so slopes load the motors; a wheel at rest (< 1 cm/s) is held by the contact patch (no creep). |
| `ClassFactory` | `ClassFactory.h` | Template factory that maps XML type strings to C++ constructors. |
| `TParameterDefinitions` | `TParameterDefinitions.h` | Declares XML-readable parameters with `DECLARE_PARAMETER_*` macros. |
| `Shape2p5` | `Shape2p5.h` | 2.5D shape (2D footprint + height interval). |
| `RemoteResourcesManager` | `RemoteResourcesManager.h` | Downloads and caches remote assets (maps, meshes). |
| `CsvLogger` | `CsvLogger.h` | Per-vehicle time-series logging to CSV (`<log_path>` directory, created if needed; `<auto_start_recording>`; `<log_period>` decimates the rows of the CSV files and of the ROS 2 log topics). Wheel logs include the friction parameters in effect (`friction_mu`, `friction_C_rr`). |
| `PID_Controller` | `PID_Controller.h` | Generic discrete PID used by controllers. Also reports its last unsaturated output and its sensitivity, for the implicit wheel spin integration. |
| `CollisionShapeCache` | `CollisionShapeCache.h` | Caches Box2D collision shapes for mesh reuse, keyed by model file plus model pose, per-axis scale and z range (so per-instance `visual_scale` and offsets give each block its own footprint). `model_scale`/`visual_scale` accept `S` or `SX SY SZ` (`%scale3d`). Flat models get a minimal height, and degenerate contours (e.g. long, thin models) the model bounding box footprint. |
| `WheelJointsInterface` | `WheelJointsInterface.h` | ROS-agnostic, thread-safe joint commands and states for external joint-level controllers: a list of joints (`joints()`): one spin joint per wheel (index = wheel index; velocity with inner PID, or effort), and for Ackermann vehicles (`loadConfigAckermann()`) the drivetrain `traction_joint` (drivetrain only, then wheels are state only) and steering joints (`<steering_joints>`: `per_wheel` FL/FR position joints, each limited to its `wheelSteeringRange()` (inner angle toward its side, outer otherwise), or `central` equivalent-angle `steer_joint` with FL/FR state only). Exposed via `ControllerBaseInterface::wheelJointsInterface()`; implemented by the `ros2_control` controller class of `differential*`, `mecanum`, `ackermann` and `ackermann_drivetrain` (`ControllerJointCommands`). A NaN command leaves a wheel free or keeps a steering angle; a zero velocity command brakes with P only. Wheels have a `joint_name` (default `<wheel tag>_joint`). Tested in `tests/test_wheel_joints.cpp`, `tests/test_steering_joints.cpp`. |
| (World) | `World.h`, `World_runtime_entities.cpp` | Entities inserted/removed at runtime: `World::insertEntitiesFromXML()` (world XML fragment, same tags as world files; all-or-nothing; optional name/pose override via `InsertOptions`), `removeEntity()`, `registerCallbackOnEntityChange()`, `runInSimulationThread()` (the first two must run in the simulation thread). Visuals are inserted through `CVisualObject::insertIntoScene()`, so `removeFromScenes()` can undo them; removed entities release their 3D objects and OpenGL resources in the rendering thread. Docs: `docs/dynamic_worlds.rst`. |
| (World) | `World.h` | `getTextureImage()`: image files (textures, normal maps) loaded once per world (cached until another world is loaded), keyed by canonical path, and reloaded if their modification time or size change; planes, elevation maps and blocks get copies sharing the pixel data (never modify them in place), so MRPT uploads one GPU texture per file, OpenGL context and texture options. Transformed images (e.g. terrain detail textures) are cached per file and transformation name, computed again when the file is read again. Runtime decals load their files directly. |
| (World) | `World.h`, `World_simul.cpp` | Simulation control: `setPaused()` (`<start_paused>`, GUI status bar buttons): while paused, `run_simulation()` only runs `runInSimulationThread()` tasks (a pause takes effect after the current step); `runSimulationSteps()` (simulation thread). `setObjectState()`: pose, and optionally velocity via `Simulable::setPoseAndVelocity()` (vehicles: wheels rolling at it, jump left out of odometry/suspension), also in the state copies read by services; it clears the collision flag, which `get_pose` reports once per collision (reset requests applied at the start of the next step, under the copies mutex). Docs: `docs/simulation_control.rst`. Tested in `tests/test_simulation_control.cpp` (also every ZMQ service, in-process server and client) and `tests/test-simulation-control.py`. |
| `RuntimeObjects` | `RuntimeObjects.h` | Thread-safe container (`World::runtimeObjects()`) of visual-only objects spawned/moved/removed at runtime (boxes, cylinders, flat ground decals, meshes, lines; `RuntimeObjectDescription`), applied to the 3D scenes by the rendering thread before sensors render. Optionally GUI-only (not seen by sensors). Docs: `docs/runtime_objects.rst`. |
| `VideoRecorder` | `VideoRecorder.h` | Video of the 3D view (`World::videoRecorder()`), in simulation time: after each step (`internalPostSimulStepForVideo()`, under the physical objects lock) a due frame is marked as a pending OpenGL "sensor", so the simulation waits for it; the rendering thread renders `worldVisual_` off-screen (`CFBORender`, fixed size; camera = GUI view, `<gui>` options in headless, or an "orbit" camera following a vehicle) before running the sensors, and a writer thread pipes raw RGB to `ffmpeg` (`posix_spawnp`, own process group) or saves images (printf output pattern). Frames are repeated if dt > 1/fps. Controlled by the GUI (status bar button, File menu), `<video_recording>` XML (autostart, duration, `close_simulator_when_done`), ZMQ services and C++. Docs: `docs/video_recording.rst`. Tested in `tests/test_video_recorder.cpp`. |
| `PoseTrajectoryFollower` | `PoseTrajectoryFollower.h` | Standalone (no World/Box2D dependency) pure-pursuit tracker for the "exactly reproducible trajectories" feature: evaluates a time-parameterized `(t,x,y)` polyline and computes the `(vx,omega)` twist to follow it. Used by the `trajectory` controller class (differential and Ackermann). |

### Vehicle dynamics (`src/VehicleDynamics/`)

| File | Vehicle type |
|---|---|
| `VehicleDifferential.cpp` | Differential drive (TurtleBot, Jackal style) |
| `VehicleAckermann.cpp` | Ackermann (car-like) with kinematic/dynamic control |
| `VehicleAckermann_Drivetrain.cpp` | Ackermann + realistic mechanical differentials (open/Torsen, 2WD/4WD) |
| `VehicleMecanum.cpp` | Holonomic, 4 mecanum wheels (`mecanum`; `fl/fr/rl/rr_wheel`, default roller angles +45/-45/-45/+45 deg). Kinematics rows built from wheel poses and `Wheel::roller_angle` (`updateKinematics()`): inverse kinematics for `twist_pid` (one PID per wheel), least-squares forward kinematics for odometry. Controllers in `VehicleMecanum_Controllers.cpp`: `raw`, `twist_ideal`, `twist_pid` (optional slope feedforward through `rimForcesForWrench()`, minimum-norm rim forces; joystick: left stick moves, right stick X turns), `ros2_control`. Shipped: `definitions/mecanum_robot.vehicle.xml`, `mvsim_tutorial/demo_mecanum.world.xml`. Wheels with rollers get a default 3D model with rollers (`Wheel.cpp`). Tested in `tests/test_mecanum.cpp`. |

Each vehicle type has companion `*_Controller*.cpp` files for its controllers (Raw torque, Twist PID, Ideal twist, Front-steer PID, and — for `differential`/`ackermann` only — `trajectory`, the exactly-reproducible-trajectory controller built on `PoseTrajectoryFollower`).

Twist PID controllers measure the driven wheels own spin (Ackermann: each front wheel; drivetrain: `driveshaftSpeed()`), brake with proportional action only on a zero setpoint (full stop, no rebound), and report a `MotorTorqueModel`. Ideal/trajectory controllers set `idealControllerActive_` on every `control_step()` (the vehicle resets it before each call), so friction is not applied to the chassis. The gains in `definitions/*.vehicle.xml` were tuned for 1-5 ms time steps, with `max_torque` below the wheel traction limit (except skid-steer). `twist_pid` compensates the turn slip of skid-steer robots (`slip_compensation_tau`: multiplies the setpoint turn rate by the estimated wheels/gyro yaw rate ratio, measured while turning steadily; 1 for non-slipping vehicles), and also has `wheel_separation_multiplier` (as ROS diff_drive_controller). The `differential_3_wheels` caster swivels (aligned with its contact velocity each step). Ackermann classes have `max_steer_rate_deg`. Torsen differentials lock their outputs (stiffness inertia/dt, part of the wheel `MotorTorqueModel`) up to the bias ratio (`torsenLockTorque()`). `tests/test_shipped_vehicles.cpp` drives every shipped vehicle definition (its own gains, without sensors/3D models) with its twist PID: steady twist, rise time, overshoot, stop, travelled distance and turn; retune with `mvsim-pid-tuner` if it fails. Tested in `tests/test_vehicle_motion.cpp` (ideal circle, stopping, rolling resistance, stiff PID on low friction, skid-steer spin rate with and without slip compensation, caster, Torsen, steering rate, wheel loads).

### Sensors (`src/Sensors/`)

| File | Sensor |
|---|---|
| `LaserScanner.cpp` | 2D LiDAR (generic + RPLidar A2). 2D mode: planar ray tracing (ignores pitch/roll); `raytrace_3d=true`: OpenGL depth renders of up to 150 deg each, supports tilted scan planes |
| `Lidar3D.cpp` | 3D LiDAR (Velodyne VLP-16, Ouster OS1/Rev8, Hesai Helios-32, RoboSense Airy dome). `<render_mode>`: `cylinder` (3 renders of 120 deg; rays from 85 deg elevation refused, a warning beyond 75) or `cubemap` (cube faces some ray goes through; any direction; points come out grouped by face; faces up to 8192 px), both built as `RenderView`s (pose + precomputed rays) in `buildCylinderViews()`/`buildCubemapViews()` at the first scan, which also check these limits (not at load time: `mvsim-dataset-gen` worlds never render); the render camera is shifted half a pixel (`mrptRenderCamera()`, as all camera renders). Tested in `tests/test_lidar3d_cubemap.cpp` (ranges against a box room). Depth-only render unless `generate_intensity` (grayscale) or `generate_rgb` (uint8 `color_r/g/b` fields, as `mola_input_ouster`; ROS: packed `rgb`) need the color image; the per-ray loop is instantiated per combination of these channels. The GUI linearizes the sRGB point colors for display. Tested in `tests/test_lidar3d_rgb.cpp` |
| `CameraSensor.cpp` | RGB pinhole camera. Images follow the camera_info pixel convention: every camera render (RGB, RGBD, Lidar3D, LaserScanner `raytrace_3d`, `mvsim-dataset-gen`) gives MRPT `mrptRenderCamera()`, shifted half a pixel. Optional plumb_bob lens distortion and Gaussian pixel noise, applied by the MRPT GPU renderer; `camera_info` carries the distortion. `CameraHDROptions` (`hdr*` tags, needs `MRPT_OPENGL_HAS_HDR`, else ignored with a warning): exposure, white balance, glow and tone curve; `mvsim-dataset-gen` applies them on the CPU, once per image, if it averages several renders (`ImageFormation`, with a copy of the MRPT metering and tone curve: keep both the same; tested in `test_hdr()`). `antialiasing_samples` (needs `MRPT_OPENGL_HAS_ANTIALIASING`; 0, the default, is automatic: `effectiveAntialiasingSamples()`): with it, RGB-D cameras render depth apart, so theirs is 1 by default. `CameraDistortionOptions` is shared with `DepthCameraSensor` (`rgb_*` tags, RGB image only). Off by default; all tutorial worlds/vehicles with RGB or RGB-D cameras enable them with env vars `MVSIM_CAMERA_DISTORTION=plumb_bob` and `MVSIM_CAMERA_NOISE_STD` |
| `DepthCameraSensor.cpp` | RGBD depth + color camera. ROS depth image: optical frame `<label>_depth`, `16UC1` in mm or `32FC1` in m (`ros_depth_image_encoding`). Both images come from one render if the RGB camera has the depth intrinsics and pose, no distortion, the same near clip and a far clip >= the depth one (`single_render_pass_`); otherwise depth uses its own renderer. Optional systematic depth errors (`DepthErrorModel`: scale, offset, radial bowl) |
| `IMU.cpp` / `ImuNoiseModel.cpp` | IMU measuring in its own (mounted) frame: the vehicle angular velocity and acceleration (of the vehicle origin, plus the suspension's roll/pitch lever arm terms; no yaw lever arm) rotated by `pose_3d`; tested in `tests/test_imu_frame.cpp` (also the sensor rates). Forster 2016 noise model, plus optional constant bias, scale factors and axis misalignment (`diag(s) (I + M)`). The ROS node fills `sensor_msgs/Imu` covariances from its white noise (and orientation noise, if `measure_orientation`) |
| `GNSS.cpp` | GPS/GNSS with configurable noise, `fix_type`, and `<event>` tags (sim-time quality changes, outages, ENU position jumps). Optional time-correlated error (`correlated_*`: unit Gauss-Markov state per ENU axis kept in the sensor, times the sigmas in effect; 0 = off, no extra RNG draws). `<sky_visibility>` levels are parsed here but only used by `mvsim-dataset-gen` (`skyVisibilityQuality()`, passed as `baseQuality`). `GNSS::simulateReading()` is shared with `mvsim-dataset-gen` and reports the added errors (`ReadingError`); `gps_no_coverage` regions are tested in world coordinates. Tested in `tests/test_gnss_events.cpp`, `tests/test_gnss_correlated_error.cpp` |

Headless (`headless` world/CLI/ROS option): OpenGL sensors render off-screen through EGL, with no display needed (Mesa llvmpipe without GPU); each `World` creates its own EGL context (`sensor_has_to_create_egl_context()`). Cameras (`CameraSensor`, `DepthCameraSensor`) open one GUI preview window per sensor showing their live image(s) (RGB and depth side by side, uploaded as GL textures only while visible). The common `SensorBase` XML tag `<preview_win_visible>` (default `true`) controls whether that window starts opened or closed, without affecting the simulated sensor data itself.

### World elements (`src/WorldElements/`)

`OccupancyGridMap`, `ElevationMap` (`elevation_image` decoded from memory to keep 16-bit PNGs, since `CImage::loadFromFile()` decodes them to 8 bits in MRPT <= 3.8.1; pixel values map from the image min/max to `elevation_image_min_z/max_z`; image and DEM paths accept remote URIs; optional visual-only `<detail_texture>`, repeated every `detail_texture_size_x/y` m along world X/Y, and `<detail_normal_map>`: needs `MRPT_VIZ_HAS_DETAIL_MAPS`, else ignored with one warning per element; images rotated 90 deg (and flipped for negative texture extensions) to look upright from above, as CMesh lays image columns along +Y, and cached by `World::getTextureImage(file, transformName, transform)`; `detailUVScale()` = main texture extent / detail size, u along Y, v along X; no main texture: a 1x1 sRGB-encoded `mesh_color` one (textures are decoded as sRGB, vertex colors are not); tested in `tests/test_terrain_detail_texture.cpp` (no GPU) and `tests/test_terrain_detail_render.cpp`), `HorizontalPlane` (image upright seen from above, top towards +Y; optionally a north-up texture placed by geodetic corners, `geo_corner_sw`/`geo_corner_ne`; drawn as a grid of cells of at most `grid_cell_size` m, default 10, since huge triangles get wrong shadows with llvmpipe), `VerticalPlane` (faces wound outwards, so `cull_face` BACK by default; images upright and unmirrored from outside, from the bottom-left corner of each side, continued on caps and reveals; no sill nor bottom cap at openings with `z_min` <= 0, coplanar with the floor; every triangle gets texture coordinates, also plain walls; length and thickness >= 5 mm, and shorter collision pieces next to doors are skipped, for Box2D; door and window heights `z_min`/`z_max` are above `<z>`, as in the dataset generator's ray tracer; `tests/test_plane_textures.cpp`, `tests/test_plane_texture_render.cpp`), `GroundGrid`, `PointCloud`, `SkyBox`, `PropertyRegion` (friction zones, GNSS `gps_no_coverage`; bounds in world coordinates).

Elevation queries (`World::getHighestElevationUnder()`, run for every wheel and chassis contour point each step) use a 2D grid index: world elements providing elevation must override `elevationBoundingBox()` to be indexed (otherwise they are queried everywhere), and the index is rebuilt when elements are added or moved (`World::invalidateElevationIndex()`). If nothing at all is below the query point, the lowest solid ground above it (`WorldElementBase::isSolidGround()`, true for `ElevationMap`) is returned, else 0 (non-finite heights are ignored): a vehicle created or pushed under the terrain with nothing below goes back onto it, and `HumanActor`s ignore such ground higher than their step. Steep-slope obstacles (`World_simul.cpp`): a chassis contour point collides when the ground under it is more than `0.55` wheel diameters above the plane of the wheels at the same (x,y) (not their mean height, which made uniform ramps above ~10 deg act as walls); so a long overhang also scrapes at the bottom of a steep ramp, both ways. Two-wheel vehicles without a joint take height and roll from their wheels (no pitch); `tests/test_slope_obstacles.cpp`.

### Switchable lights

`<light_group name=".." initially_on="..">` tags (point/spot lights in the object frame) are parsed by `CVisualObject::parseVisual()`, so vehicles and blocks support them; `<visual light_group="..">` models (loaded unshared from `ModelsCache`) glow only while their group is on. Lights are `mrpt::viz::CLight` objects, and always go into the physical scene so camera sensors see them. Switched with `World::setLightGroupState()`, the ZMQ services `set_light_state`/`get_light_state`, or the GUI "Lighting"/"Inspector" panels. Point/spot XML parsing is shared with the world `<lights>` in `parse_light_xml_node()` (`xml_utils.h`).

### Friction models (`src/FrictionModels/`)

Default Coulomb, Ward-Iagnemma (off-road), Ellipse (slip angle + slip ratio; static lateral grip below 0.1 m/s; `friction_mu` regions scale its peak). `peakFrictionCoefficient()` gives each model's peak mu. Wheels with rollers (`Wheel::roller_angle` != 0, XML `roller_angle_deg`; mecanum/omni) are supported by the default model only: `FrictionBase::solveRollerContact()` solves the force along the roller axis that cancels the slip along it (implicit wheel spin and motor model, chassis reaction through the full inverse effective mass matrix: `TFrictionInput::crossInvMass` completes `longitudinalMass`/`lateralMass`), the perpendicular direction is free (optional `roller_damping`, solved together with it as a 2x2 implicit system, so it is passive; then scaled to the friction circle). A wheel with rollers at rest is held (spin stopped, force from the chassis motion only) unless its motor drives it, so the vehicle does not creep on slopes. Models declare support with `supportsRollers()`, checked when loading the vehicle.

---

## Module: `modules/comms` — ZMQ/Protobuf communications

Provides a language-agnostic pub-sub and service-call layer using ZeroMQ + Protobuf.

Key headers in `modules/comms/include/mvsim/Comms/`:
- `Server.h` — runs inside `World`, accepts registrations and forwards messages.
- `Client.h` — used by external processes (Python, C++ tools, ROS node) to connect.
- `common.h`, `ports.h` — shared constants and port numbers. Default server port is 23700, overridable with the `MVSIM_SERVER_PORT` env var (honored by `Server` and `Client`; `Client::serverPort()` sets it per instance).

`Server::start()` blocks until the port is bound and throws if it cannot be. `Client::shutdown()` only unregisters while connected (a server that is gone never answers). `mvsim launch` (via `commonLaunchServer()`) falls back to the next free port (23701..23709) when the default is busy and no port was forced with `--port`/`MVSIM_SERVER_PORT`.

---

## Module: `modules/msgs` — Protobuf message definitions

`.proto` files under `modules/msgs/proto/`. Key messages:

- `RegisterNodeRequest/Answer` — node registration handshake
- `AdvertiseTopicRequest` / `SubscribeRequest` — pub-sub setup
- `CallService` / `GenericAnswer` — RPC
- `ObservationLidar2D` / `GenericObservation` — sensor data
- `Pose` / `TimeStampedPose` — pose data
- `SrvGetPose` / `SrvSetPose` / `SrvSetControllerTwist` / `SrvShutdown` / `SrvSetLightState` / `SrvGetLightState` — services
- `SrvSetPoseTwist` (service `set_pose_twist`: pose and velocity at once; `set_pose` keeps the velocity), `SrvGetSimulationState` / `SrvSetSimulationState` / `SrvStepSimulation` (services `get_simulation_state`, `set_simulation_state` (pause), `step_simulation`). All services are listed in `docs/simulation_control.rst`
- `SrvSpawnObjects` (`RuntimeObject`) / `SrvRemoveObjects` — runtime visual objects (services `spawn_objects`, `remove_objects`; `set_pose`/`get_pose` also accept them)
- `SrvInsertEntities` / `SrvRemoveEntities` — insert world XML entities / remove entities at runtime (services `insert_entities`, `remove_entities`, run in the simulation thread)
- `SrvGetAllPoses` — ground truth of all named objects (service `get_all_poses`, from `World::getGroundTruthSnapshot()`)
- `SrvStartVideoRecording` / `SrvStopVideoRecording` / `SrvGetVideoRecordingStatus` — video recording (services `start_video_recording`, `stop_video_recording`, `get_video_recording_status`)

---

## Module: `modules/raytracer` — `mvsim::rt`

Exact analytic ray casting, no Box2D/GUI/ZMQ dependency (only `mrpt-math`, `mrpt-poses`), used by `mvsim-dataset-gen/` and `mvsim-bake-light/`:

- `Primitive.h` — 6 primitives as a `std::variant`: `Plane` (finite rectangle), `Prism` (2D polygon extruded along world Z, possibly non-convex), `Cylinder` (exact quadric), `Sphere`, `Triangle`, `HeightField` (regular grid; `z(row,col)` with row along X, col along Y, mirroring `ElevationMap::meshCacheZ_`'s own indexing; its z bounds are cached by `RayScene::build()`, and cells the ray passes above or below are skipped).
- `BVH.h` / `RayScene.h` — median-split BVH over primitive AABBs; `RayScene::castRay()` is the single entry point.
- `SkyVisibility.h`: Fibonacci-spiral sky directions above an elevation mask, the open fraction of them from a point (GNSS sky visibility; a ray through partly transparent primitives counts the product of their `Primitive::gnssTransmission`, once per `source` entity, from the `<gnss_transmission>` tag parsed with the semantic labels in `Simulable::parseRayTracingTags()`), and `isAboveSurface()` (the point must be above all geometry). Tested in `tests/test_sky_visibility.cpp`.
- `Lidar3DModel.h` — ring/column ray-generation math for a rotating 3D LiDAR, mirroring `Lidar3D`'s own conventions (ascending ring order, `vertical_ray_angles` re-sorted the same way) so the same sensor XML describes both the interactive simulator and this ray tracer.

---

## ROS 2 node (`mvsim_node_src/`)

- `mvsim_node_main.cpp` — entry point
- `mvsim_node.cpp`: `MvSimNode` class wrapping `World`, publishing sensor observations as ROS topics (from a 4-thread pool; IMU and GNSS from their own single thread, so they keep their order), subscribing to `cmd_vel`, advertising TF transforms and ROS 2 parameters.
- `mvsim_node_src/include/` — node header

**As fast as possible:** `realtime_factor<=0` (node parameter and `launch_world.launch.py` argument) or `--realtime-factor 0` (`mvsim launch`) runs fixed chunks of physics steps back to back; OpenGL sensors already block the simulation until rendered, and the node also waits for its sensor publication queue (back-pressure), so no sensor data is skipped.

**Vehicle frame:** `VehicleBase::getBaseFrameId()` (XML `<base_frame_id>`, default `base_link`) names it in all TFs and message `frame_id`s; the static `base_link`->`base_footprint` TF is only published for the default name.

**Fake localization** (`do_fake_localization`): `<VEH>/amcl_pose`, `<VEH>/particlecloud` and a `map`->`odom` TF making `map`->`base_link` the ground truth pose (odometry starts at the origin, with noise). On ROS 2 it also subscribes to `<VEH>/tf` (ignoring its own messages) and warns if another node (SLAM, AMCL) publishes `map`->`odom` too.

**Performance diagnostics:** `World::getPerformanceStats()` (2 s windows of sim time: achieved RTF, physics time, OpenGL sensors wait, per-sensor `<veh>/<sensor>` processing time and observation rate), shown in the GUI status bar tooltip and published by the node (ROS 2) on `/diagnostics` at `diagnostics_rate` Hz.

**ros2_control (ROS 2, optional):** `mvsim_ros2_control.cpp/.h`, built only if `controller_manager` and `hardware_interface` are found (`MVSIM_HAS_ROS2_CONTROL`). Differential, mecanum and Ackermann vehicles (`ackermann_steering_controller`, `bicycle_steering_controller`; their odometry needs base_link at the rear axle). Two API flavors from the same sources: Jazzy and newer (`hardware_component_params.hpp` found), and Humble 2.x (`MVSIM_ROS2_CONTROL_LEGACY_API`: the systems are imported into a plain `ResourceManager` when the description arrives, then the CM is created). For each vehicle with `<controller class="ros2_control">` (also inserted at runtime), `Ros2ControlVehicle`, owned by its `TPubSubPerVehicle`, creates a `controller_manager::ControllerManager` (vehicle namespace if needed) with a custom `ResourceManager` that binds the `<ros2_control>` systems of the robot description (topic `robot_description`: generated from the vehicle, with steered wheels under their steering joints, or user URDF) to the vehicle joints by name, via an in-process `MvsimSystem` (no pluginlib). Lock-step: read/update/write run from `World::addPostStepCallback()` every N physics steps, in sim time. Such vehicles get no `cmd_vel` subscription, odometry or fake localization from MVSim. `terminateSimulation()` only `detach()`es them, since destroying a CM from an rclcpp on_shutdown callback deadlocks. Demo: `mvsim_tutorial/demo_ros2_control.launch.py` (`vehicle:=jackal|car_ackermann|agricobiot2|skid_steer_4wd|mecanum_robot`; `skid_steer_4wd` generated from its URDF by `mvsim-urdf2xml`). Tutorial controller YAMLs set both the Humble and Jazzy+ steering controller parameter names. Docs: `docs/ros2_control.rst`.
**Runtime objects and ground truth (ROS 2 only):** subscribes to `runtime_objects` / `runtime_overlays` (`visualization_msgs/MarkerArray`, world frame `world_frame_id`, default `map`) to spawn/remove runtime objects; publishes `objects_ground_truth` (`tf2_msgs/TFMessage`, all named objects) if `objects_ground_truth_rate` > 0.

**Runtime entities (ROS 2 only):** `simulation_interfaces` services (optional dependency, `mvsim_node_sim_interfaces.cpp`): `spawn_entity` (MVSim world XML), `delete_entity`, `get_entities`, `get_entity_state`, `set_entity_state` (`World::setObjectState()`), `get_simulation_state`, `set_simulation_state` (playing/paused), `step_simulation`, `get_simulator_features`. While paused, `spin()` publishes `/clock` only, and the rest after steps (no repeated TF stamps). Per-vehicle pubs/subs live in `pubsub_vehicles_` (by vehicle index, shared_ptr) and are created/removed on entity change callbacks; vehicles inserted at runtime always use their name as topic namespace.

**Simulation time:** the node is the ROS time source. It publishes `/clock` and stamps every header with *simulation* time (`World::get_simul_timestamp()`); sensor messages use the observation's own `obs.timestamp` so stamps are immune to publisher-thread latency. `myNow()`/`myNowSec()` return sim time (wall-clock fallback before the first step). Downstream nodes should set `use_sim_time:=true`; the node itself runs with `use_sim_time:=false` (only warns if set true). The `disable_sim_time_clock` parameter (default `false`) opts out of all of the above: no `/clock` publication, and every header stamp (via `myNow()`/`myObsStamp()`) uses wall-clock time instead, matching pre-simulation-clock behavior.

---

## CLI tool (`mvsim-cli/`)

`mvsim` binary with subcommands:
- `launch <world.xml>` — start simulator with GUI (while paused, it keeps calling `run_simulation()` every 1 ms, and resumes without catching up)
- `server` — start headless server
- `topic list/echo/pub` — inspect/inject ZMQ topics
- `node list` — list connected nodes
- `slice <world.xml>` — `mvsim-cli-slice.cpp`: loads a world (no simulation) and writes the 2D grid cells (`x y z` .txt) where the geometry sensors see (world elements and non-animated blocks; no vehicles/actors) crosses a height or band, by clipping the CPU-side triangle buffers of the physical scene (built with `guiUpdate()`), e.g. for static navigation maps.

---

## Dataset generator (`mvsim-dataset-gen/`)

`mvsim-dataset-gen` binary (CLI11): offline, ray-traced (no OpenGL) simulated dataset generator. Given a world XML restricted to analytic geometry and a prescribed ground-truth trajectory (`.tum` SE(3), or 2D `(t,x,y)` waypoints with terrain-following; no controller, no physics stepping: the trajectory *is* the pose), it writes an MRPT `.rawlog` with 3D LiDAR (rolling shutter by default: per-column firing time `t` and pose, points not de-skewed; or global), IMU, GNSS (events timed from the trajectory start) and wheel-odometry observations, plus companion `.gt.tum` ground-truth files and `<out>.gt.yaml` (`GroundTruthYaml.cpp`, format `mvsim/dataset_gt/1`: every sensor's pose, clock offset, rate, intrinsics and drawn errors, e.g. LiDAR per-beam errors; camera blocks reserved). `--clock-offset <label>=<s>` shifts the stamps of one stream (exact ticks; streams merged in stamp order). Cameras (`CameraSimulator.cpp`): `camera`/`rgbd_camera` sensors rendered off-screen (EGL: one `RenderContext`, robust if the driver allows it, shared by all `CFBORender`s, released last; a GPU reset of the context, checked after each frame, aborts the run instead of leaving silently corrupted images) from a `CameraScene` (world elements and blocks via `guiUpdate()`, lights via `World::applyLightOptionsTo()`), intrinsics in the OpenCV pixel convention (MRPT renders pixel centers at +0.5: the camera given to the renderer is shifted), raw depth linearized in double (MRPT's LUT reads short), noise from a per-camera seed, optional rolling shutter in bands, optional exposure (motion blur: mean irradiance of up to `exposure_max_samples` renders, adaptive count, all of them with moving blocks; frames scheduled so exposures stay within the trajectory), vignetting, response and `grayscale` (`CameraImageModel::needsCpuImageFormation()`: images formed in linear light from the sRGB renders by `ImageFormation`, rows in parallel with TBB, with hashed pixel noise; gray = mono8 Rec. 709 luminance, one noise draw per pixel, kept by `--noiseless`, `camera` sensors only, the live `CameraSensor` warns and renders RGB; off = bit-identical images); PNG / MRPT range-image `.bin` files in `<out>_Images/`, written by an `ImageWriter` thread pool; tested in `tests/test_dataset_gen_cameras.cpp`. See `docs/mvsim-dataset-gen.rst` and `~/plans/mvsim-lidar-simulator.md` for the full design. Optional realistic LiDAR error model (`Lidar3D::ErrorModel` XML params, all 0 = off and bit-identical output): range/incidence-dependent noise, grazing dropouts, mixed returns at depth edges, seeded per-beam calibration errors, or instead of the last three a beam model (`echo_separation`: sub-rays merged into echoes) and a detection range; applied in `LidarSimulator.cpp` only, tested in `tests/test_dataset_gen_e2e.cpp`. GNSS: optional sky visibility per epoch (`openSkyFraction()` on the static scene, selects a `<level>`), and `<out>.<label>.gnss.txt` with each epoch's sky fraction, quality and injected ENU error (with sky visibility, the YAML lists the raw `events` instead of the resolved `episodes`). Moving objects: `--moving-block <block name>=<trajectory.tum>` (repeatable) takes a block out of the static scene and makes it follow its own TUM trajectory; each one is a small `RayScene` in the block frame (`SceneBuilder::buildBlock()`, `MovingObject`), hit by rays transformed into that frame at the firing time of each LiDAR column; without the option the output is bit-identical. `--noise-key-file <hex file>`: a secret key (>= 128 bits) mixed into every noise stream seed (`streamKey()`), so the noise cannot be found by trying every 32-bit `--seed`; gated on `MIN_MRPT_VERSION_RANDOM_KEY` (`CRandomGenerator::randomize(std::vector<uint32_t>)`), refused with older MRPT.

- `SceneBuilder.h/.cpp` — converts a headless-loaded `World` into a `mvsim::rt::RayScene`.
- Ray-traced `<geometry>` blocks match their visual models (what LiDARs and cameras see), except cylinders and spheres: exact in the ray tracer, polygons with N = `vertex_count` sides (default 10) in the visuals, up to r(1 - cos(pi/N)) apart. Blocks without `<geometry>` are traced as their footprint prisms. `tests/test_dataset_gen_block_geometry.cpp` ray casts both for every block geometry type, in the world and block frames (it compiles `SceneBuilder.cpp` in). Intangible blocks are not ray-traced, but cameras render them.
- `TrajectorySource.h/.cpp` — `.tum` and 2D-waypoints-with-terrain-following loading via `CPose3DInterpolator`. All times go through `timeFromSeconds()` (`TimeUtils.h`), which rounds to the nearest 100 ns tick (`mrpt::Clock::fromDouble()` truncates); knots are stored relative to the first one, because `CPose3DInterpolator` works in double seconds since the clock epoch (about 2 us resolution with absolute times); and the IMU finite-difference stencil is evaluated at exact ticks (`poseAt(time_point)`).
- `LidarSimulator.h/.cpp`, `ImuSimulator.h/.cpp`, `OdometrySimulator.h/.cpp` — per-sensor observation generators. `ImuSimulator` differentiates the poses of the IMU frame itself, so an offset or rotated mounting gets its lever-arm terms and axes. `LidarSimulator` ray-casts each sweep's columns in parallel with TBB (`tbb::parallel_for`) when available, falling back to a serial `for` loop otherwise (`MVSIM_HAS_TBB` compile-time define); each column gets its own RNG stream, seeded up front from the caller's `std::mt19937`, so a given `--seed` produces a byte-identical `.rawlog` regardless of thread scheduling or TBB availability.
- `main.cpp` — CLI11 wiring and a min-heap scheduler merging all sensor streams into strict chronological order; prints a live progress bar with ETA (`mrpt::system::progress()` / `formatTimeInterval()`) while the merge loop runs.

---

## Precomputed light (`mvsim-bake-light/`)

`LightBaker.cpp` traces rays (`mvsim::rt`) against the triangles of the physical scene (static objects only) into a `mrpt::viz::CIrradianceVolume` (MRPT >= 3.9.0; all code under `MRPT_VIZ_HAS_IRRADIANCE_VOLUME`). Each bounce traces new rays and takes the reflected light from the volume of the former one. `directLight()` must match the light equations of the `mrpt_opengl` shaders. Its shadow rays skip objects with `castShadows(false)`, such as lamp models. The file is the volume (in rendering coordinates), the render offset, and a text with the lights it was computed for (`World::describeLights()`: only those in `<lights>`); a mismatch is a warning. `World::irradianceVolume()` loads it when the first camera image is rendered (if it is a URL, as in `demo_home` and `demo_warehouse`, `parse_tag_lights()` downloads it, and without network there is no volume; those files are in the `lights` directory of the `MRPT/mvsim-models` repository), and `ViewportShadowSettingsGuard::useCameraSensorSettings()` applies it, so the GUI view, depth images and LiDARs never use it.

---

## URDF to vehicle XML (`mvsim-urdf2xml/`)

`mvsim-urdf2xml` (single Python file, stdlib + PyYAML): generates a `<vehicle:class>` XML from an expanded URDF plus a YAML mapping file (dynamics class, wheel tag -> joint, chassis link, sensor link -> MVSim sensor include, optionally wrapped in an `<if>` condition), or `--check`s an existing XML against the URDF. Sensor poses come from the chain of joints from the mapped base frame (must be on the ground); if it is not `base_link`, it is written as the vehicle `<base_frame_id>`. The default chassis mass is that of all non-wheel links (sensors included). Ackermann classes: `f_wheels_x`/`f_wheels_d` from the front wheels, and steering limits from the optional `steering_joints`. The simulator never reads URDF. Tests: `tests/test_urdf2xml.py` (+ `tests/urdf2xml/` fixture). Example: `mvsim_tutorial/urdf2xml/`. Docs: `docs/mvsim-urdf2xml.rst`. Node param `publish_sensor_tf` (default true) disables MVSim sensor TFs when robot_state_publisher publishes them.

---

## World XML format

Worlds are XML files. Root element: `<mvsim_world>`. Key child elements:

- `<element class="...">` — world elements (occupancy grids, elevation maps, planes)
- `<vehicle class="..." name="...">` — vehicle instances; XML parsed by `VehicleBase::factory()`
- `<block class="..." name="...">` — rigid blocks
- `<actor class="..." name="...">` — actors (e.g., humans)
- `<include>` — file inclusion for reuse (at world level, a complete world file includes its contents)
- `<variable>` / `<for>` — flow-control / parameterization
- `<if>` / `<verbatim>` — conditional blocks
- `<random_seed>` — reproducible runs: seeds `$f{rand()}` etc. when parsed (put it first) and, per sensor (`World::noiseSeedFor()`, `SensorBase::seedNoiseGenerator()`), the noise of LiDARs, IMU, GNSS and cameras

Sensor and vehicle definitions can be split into reusable files under `definitions/`.

`<include>` resolution (`xml_to_str_solving_includes()` in `xml_utils.cpp`) is recursive at any nesting depth: nodes with no nested `<include>`/`<if>` are serialized verbatim (fast path), but a subtree containing one anywhere underneath (e.g. inside `<vehicle:class><dynamics><controller>`) is rebuilt node-by-node so the nested tag gets resolved too. This is what lets the `trajectory` controller pull in a waypoint list via a nested `<include>`. Instances (`VehicleBase::factory`, `Block::factory`, `HumanActor::factory`) go through the same resolver via `xml_node_solving_includes()`, which re-parses the resolved text (the returned `XML_Doc_Data` must outlive the node), so `<include>`/`<if>` work at any depth inside `<vehicle>`, `<block>` and `<actor>` too. `<for>` is only supported at world level.

---

## Reusable XML definitions (`definitions/`)

Ready-to-include vehicle and sensor snippets:

- Vehicles: `jackal.vehicle.xml`, `turtlebot3_burger.vehicle.xml`, `ackermann.vehicle.xml`, `small_robot.vehicle.xml`, `pickup.vehicle.xml`, `scania_truck.vehicle.xml`, `agricobiot2.vehicle.xml`, `jackal-ellipse.vehicle.xml`
- Sensors: `velodyne-vlp16.sensor.xml`, `ouster-os1.sensor.xml`, `ouster-rev8.sensor.xml` (RGB), `helios-32-FOV-{26,31,70}.sensor.xml`, `robosense-airy.sensor.xml` (dome, cubemap), `rplidar-a2.sensor.xml`, `camera.sensor.xml`, `rgbd_camera.sensor.xml`, `imu.sensor.xml`, `gnss.sensor.xml`
- Trajectories (`trajectories/` subdir, included inside a `<controller class="trajectory">` node): `square_loop.trajectory.xml`, `figure_eight.trajectory.xml`, `point_to_point.trajectory.xml`, `village_loop.trajectory.xml`. `jackal.vehicle.xml` includes one with `controller="trajectory" use_trajectory_file="true" trajectory_file="..."` (path relative to `definitions/`)

---

## Demo worlds (`mvsim_tutorial/`)

`demo_warehouse.world.xml`, `demo_2robots.world.xml`, `demo_greenhouse.world.xml`, `demo_elevation_map.world.xml`, `demo_road_circuit1.world.xml`, `demo_multistorey.world.xml`, `demo_logistics_center.world.xml`, `demo_articulated_vehicle.world.xml`, `demo_friction_zones.world.xml`, `demo_camera.world.xml`, `demo_depth_camera.world.xml`, `demo_jackal.world.xml`, `demo_many_robots.world.xml`, `demo_indoor_outdoor.world.xml`, `demo_outdoor.world.xml`, `demo_walls.world.xml`, `demo_turtlebot_world.world.xml`, `mvsim_slam.world.xml`, `demo_trajectory.world.xml`, `demo_trajectory_ackermann.world.xml`, `demo_ros2_control.world.xml`, `demo_ros2_control_ackermann.world.xml`, `demo_ros2_control_ackermann_drivetrain.world.xml`, `demo_ros2_control_skid_steer.world.xml` (+ `ros2_control/` controllers YAML and example URDFs), `demo_ouster_rev8.world.xml` (Jackal + RGB lidar in a village with hills, roads, people and parked cars; terrain images from `generate_demo_ouster_rev8_terrain.py`; `MVSIM_DEMO_TRAJECTORY=1` drives it along `village_loop`), `demo_farmland.world.xml` (georeferenced real place, see below).

**Worlds of real places** (`demo_farmland.world.xml`, 700x610 m near Velez-Rubio, Spain): `generate_demo_farmland_assets.py` rebuilds an area from PNOA-LiDAR LAZ tiles (passed by hand: CNIG, or REDIAM for Andalucia), the PNOA orthophoto (IGN WMS), Cadastre buildings (INSPIRE WFS by bbox) and OSM roads (main API). It writes a 16-bit DTM (drivable roads graded flat), the texture (road surfaces fitted to the orthophoto; classes in `ground_classes.png`), `trees.ply` and `buildings.obj` (one intangible block each), a route graph GeoJSON (`wgs84` nodes; `width` = tree-free band) and the demo loop. To adapt it: `BOX_UTM`, `ORIGIN_UTM`, `UTM_EPSG`, `GEOID_UNDULATION` (site-dependent), `EXTRA_LANES`, `ROUTE`, names; paste the printed `<georeference>` (rotation = minus the grid convergence), `<elevation_map>` and `init_pose3d` values. Assets: a zip in mvsim-models; `MVSIM_FARMLAND_ASSETS` points to a local copy.

**Exactly reproducible trajectories** (`trajectory` controller class, `PoseTrajectoryFollower`): drives a `differential`/`ackermann` vehicle along a closed-form, time-parameterized `(t,x,y)` polyline given directly in `<waypoint>` XML tags, using a pure-pursuit strategy (speed from waypoint distance/time, heading from a lookahead point, with `max_angular_speed` slowing `vx` down — not just capping `omega` — to round sharp corners realistically). Supports `loop="true"` (repeats forever) and `loop="false"` (runs once and stops). `demo_trajectory.world.xml`/`demo_trajectory_ackermann.world.xml` select between the 3 predefined `definitions/trajectories/*.trajectory.xml` presets via a top-level `TRAJECTORY` `<variable>` and `<include>`; both carry a 3D LiDAR + GNSS sensor. Tested in `tests/test_pose_trajectory_follower.cpp` (pure algorithm, no World) and `tests/test_trajectory_controller.cpp` (full World + Box2D). The path polyline can also be drawn in the 3D GUI (a `mrpt::viz::CSetOfLines` at a configurable `viz_height`, default 0.5m) via `ControllerBaseInterface::getTrajectoryPlotPoints()`, toggled by the "View > Trajectories" menu item / `<gui><show_trajectories>` option; both demo worlds enable it by default.

---

## Python API (`examples_python/`)

Uses ZMQ/Protobuf `Client`. Two packages, built and installed by plain CMake (no setup.py/pip): `mvsim_comms` (pybind11 module `pymvsim_comms`; bindings pre-generated with binder by `modules/generate-python.sh` into `modules/comms/python/generated-sources-pybind/`) and `mvsim_msgs` (protoc `*_pb2.py`, imports made package-relative by `cmake/fix-pb2-imports.cmake`). The generated `Client.cpp` has hand edits (bytes in `callService`/`subscribeTopic`; GIL released by `shutdown()`, `callService()`, `subscribeTopic()` and the destructor, which join or wait on threads that run Python callbacks). Staged in `<build>/python` (used by tests via `PYTHONPATH`), installed into `MVSIM_PYTHON_INSTALL_DIR` (default `lib/pythonX.Y/site-packages`, the dir colcon/ROS add to `PYTHONPATH`).

Examples: `subscriber-example.py`, `mvsim-teleop.py`, `simple-obstacle-avoidance.py`, `move-object-example.py`, `spawn-objects-example.py`, `insert-entities-example.py`, `call-shutdown.py`, `toggle-lights.py`, `step-simulation-example.py` (pause, steps, `set_pose_twist` resets), `plot-log-files-4-wheels.py`.

---

## Key external dependencies

| Library | Role |
|---|---|
| **MRPT** (>= 3.6) | Math, poses, observations. 3D scene graph lives in `mrpt/viz` (`mrpt::viz::Scene`, `CSetOfObjects`, ...); `mrpt/opengl` is used for offscreen FBO rendering (`CFBORender`) in sensors. |
| **mrpt_imgui / mrpt_imgui_vendor** | GUI: Dear ImGui (docking) + GLFW, linked privately to libmvsim. The world is drawn behind the dockspace with `mrpt::imgui::CImGuiSceneView::renderAsBackground()`. Layout autosaved in `~/.config/mvsim/imgui.ini`. |
| **Box2D** | 2D rigid-body physics engine |
| **ZeroMQ** (optional) | Pub-sub communications |
| **Protobuf** (optional) | Message serialization |
| **pybind11** (optional) | Python bindings |
| **ROS 2** (optional) | ROS node wrapper |
| **rapidxml** | XML parsing (header-only, bundled) |
| **CLI11** | Command-line parsing in `mvsim-cli/` and `mvsim-dataset-gen/` |
| **TBB** (oneTBB, optional) | Parallel `for` loops (e.g. per-column LiDAR ray casting in `mvsim-dataset-gen/LidarSimulator.cpp`); if not found, `mvsim-dataset-gen` builds with a serial fallback instead |

---

## Build system

- CMake 3.9+, C++17.
- No `file(GLOB)`: every source, header and `.proto` file is listed explicitly in its module `CMakeLists.txt`; add new files there.
- Detects ROS 2 via `$ROS_VERSION` env var; builds the ROS node and uses `ament_cmake` when present.
- Standalone build: `cmake .. && make`.
- ROS 2 build: `colcon build`.
- Version is read from `package.xml` (its only source) into `mvsim/mvsim_version.h`, generated in the build tree (`<build>/generated/include`) at configure time and installed with the headers.
- `scripts/release.py` (read only; the file is shared, identical, by all MOLAorg repositories): `check` verifies that all `package.xml` versions agree, `notes --version M.m.P` prints a `CHANGELOG.rst` entry as Markdown. It does not make releases: `.github/workflows/github-release.yml` uses it to create the GitHub release when a version tag is pushed. Release steps: `docs/release-checklist.md`.
- `cmake/mvsim_cmake_functions.cmake` contains helpers used across targets.
- Optional features guarded by `MVSIM_HAS_ZMQ` and `MVSIM_HAS_PROTOBUF` compile-time defines.
- Protobuf: found through its own CMake config first (protobuf >= 22 needs it to link Abseil), else FindProtobuf (distro 3.x packages), also in the exported `cmake/mvsim-config.cmake.in`; link `protobuf::libprotobuf`. Newer protobuf returns `absl::string_view` from `GetTypeName()`/`name()`/`full_name()`: wrap them in `std::string(...)` where a `std::string` or `char*` is needed.
- Linux CI (`.github/workflows/build-linux.yml`, `.circleci/config.yml`) installs MRPT 3.x from `ppa:joseluisblancoc/mrpt3-stable` (releases) and `ppa:joseluisblancoc/mrpt3-develop` (nightlies). Both PPAs only cover Ubuntu 24.04 and 26.04. GitHub runs both PPAs; CircleCI runs stable only. One GitHub job (`*-protobuf-upstream`) builds against a pinned upstream protobuf release (from source, cached) instead of the distro 3.x one.
- ROS 2 CI (`.github/workflows/ci-ros2.yml`): colcon build and tests in `ros:<distro>-ros-base` containers (humble, jazzy, lyrical), with dependencies from `package.xml` via rosdep and the `ros2-testing` apt repository (which carries MRPT 3).

---

## Code style

- **clang-format**: Google base style, Allman brace wrapping, 4-space indent width, **tabs for indentation**, column limit 100, `SortIncludes: true`. Run via `formatter.sh` or `.circleci/clang_format_codebase.sh`.
- **clang-tidy**: `bugprone-*`, selected `cppcoreguidelines-*`, `readability-braces-around-statements`, `readability-else-after-return`. Configured in `.clang-tidy`.
- **Always use braces** for all control-flow statements (`if`, `else`, `for`, `while`, `do`), even single-statement bodies. No brace-less single-line statements. This is enforced by `readability-braces-around-statements` in `.clang-tidy`.
- CI enforces clang-format via the `check-clang-format` GitHub Actions workflow.
- No trailing comments alignment (disabled in `.clang-format`).
- All new C++ code must pass both clang-format and clang-tidy without warnings.

---

## Namespace and conventions

- All simulator code lives in the `mvsim` namespace.
- Protobuf messages are in the `mvsim_msgs` namespace.
- Smart pointer alias `Ptr = std::shared_ptr<T>` defined in every major class.
- Factory-registered classes use `MVSIM_REGISTER_*` macros.
- XML-readable parameters declared with `DECLARE_PARAMETER_*` macros from `TParameterDefinitions.h`.
- File naming: `CamelCase.h` / `CamelCase.cpp` for classes; `lowercase-hyphenated.cpp` for CLI tool files.
- Header guard style: `#pragma once`.
