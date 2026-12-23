/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <box2d/b2_body.h>
#include <box2d/b2_distance_joint.h>
#include <box2d/b2_revolute_joint.h>
#include <box2d/b2_world.h>
#include <mrpt/core/bits_math.h>
#include <mrpt/core/format.h>
#include <mrpt/img/CImage.h>
#include <mrpt/img/TColor.h>
#include <mrpt/math/TLine3D.h>
#include <mrpt/math/TPoint3D.h>
#include <mrpt/obs/CObservation.h>
#include <mrpt/obs/CObservationImage.h>
#include <mrpt/obs/obs_frwds.h>
#include <mrpt/system/COutputLogger.h>
#include <mrpt/system/CTicTac.h>
#include <mrpt/system/CTimeLogger.h>
#include <mrpt/topography/data_types.h>
#include <mrpt/viz/CSetOfObjects.h>
#include <mrpt/viz/Scene.h>
#include <mrpt/viz/TLightParameters.h>
#include <mvsim/Block.h>
#include <mvsim/GUIPanel.h>
#include <mvsim/HumanActor.h>
#include <mvsim/Joystick.h>
#include <mvsim/RemoteResourcesManager.h>
#include <mvsim/RuntimeObjects.h>
#include <mvsim/TParameterDefinitions.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/VideoRecorder.h>
#include <mvsim/WorldElements/WorldElementBase.h>

//
#include <mrpt/io/CCompressedOutputStream.h>
#include <mrpt/version.h>

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
#include <mvsim/Comms/Client.h>
#endif

#include <any>
#include <atomic>
#include <filesystem>
#include <functional>
#include <future>
#include <list>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <set>
#include <shared_mutex>
#include <thread>
#include <unordered_map>

// forward declarations:
struct GLFWwindow;
namespace mrpt::imgui
{
class CImGuiSceneView;
}

#if MVSIM_HAS_ZMQ && MVSIM_HAS_PROTOBUF
namespace mvsim_msgs
{
class SrvGetPose;
class SrvGetPoseAnswer;
class SrvSetPose;
class SrvSetPoseAnswer;
class SrvSetControllerTwist;
class SrvSetControllerTwistAnswer;
class SrvShutdown;
class SrvShutdownAnswer;
class SrvSetLightState;
class SrvSetLightStateAnswer;
class SrvGetLightState;
class SrvGetLightStateAnswer;
class SrvSpawnObjects;
class SrvSpawnObjectsAnswer;
class SrvInsertEntities;
class SrvInsertEntitiesAnswer;
class SrvRemoveEntities;
class SrvRemoveEntitiesAnswer;
class SrvRemoveObjects;
class SrvRemoveObjectsAnswer;
class SrvGetAllPoses;
class SrvGetAllPosesAnswer;
class SrvStartVideoRecording;
class SrvStartVideoRecordingAnswer;
class SrvStopVideoRecording;
class SrvStopVideoRecordingAnswer;
class SrvGetVideoRecordingStatus;
class SrvGetVideoRecordingStatusAnswer;
class SrvSetPoseTwist;
class SrvSetPoseTwistAnswer;
class SrvGetSimulationState;
class SrvGetSimulationStateAnswer;
class SrvSetSimulationState;
class SrvSetSimulationStateAnswer;
class SrvStepSimulation;
class SrvStepSimulationAnswer;
}  // namespace mvsim_msgs
#endif

namespace mvsim
{
/** \defgroup mvsim_simulator_module mvsim-simulator
 *   The main module: vehicles, sensors, world objects, etc.
 */

/** \mainpage MVSim
 * This is the Doxygen-based C++ API documentation.
 * Use the links above to browse existing classes.
 *
 * Main documentation and tutorials live here: https://mvsimulator.readthedocs.io/
 */

/** Describes an inter-body joint parsed from the world XML.
 *  Supports distance (rope) and revolute (pin/hinge) joint types.
 *
 *  \ingroup mvsim_simulator_module
 */
struct WorldJoint
{
	enum class Type : uint8_t
	{
		Distance = 0,  ///< b2DistanceJoint (rope-like max length constraint)
		Revolute  ///< b2RevoluteJoint (pin/hinge)
	};

	Type type = Type::Distance;

	/// Names of the two connected Simulable objects (vehicles, blocks, etc.)
	std::string bodyA_name;
	std::string bodyB_name;

	/// Local anchor points on each body (in body-local coordinates)
	mrpt::math::TPoint2D anchorA{0, 0};
	mrpt::math::TPoint2D anchorB{0, 0};

	/// Distance joint parameters (only used when type == Distance):
	float maxLength = 5.0f;
	float minLength = 0.0f;
	float stiffness = 0.0f;
	float damping = 0.0f;

	/// Revolute joint parameters:
	bool enableLimit = false;
	float lowerAngle_deg = 0.0f;  ///< Parsed in degrees, converted to radians
	float upperAngle_deg = 0.0f;

	/// Runtime Box2D joint (owned by the b2World, do NOT delete manually)
	b2Joint* b2joint = nullptr;
};

/** Simulation happens inside a World object.
 * This is the central class for usage from user code, running the simulation,
 * loading XML models, managing GUI visualization, etc.
 * The ROS node acts as a bridge between this class and the ROS subsystem.
 *
 * See: https://mvsimulator.readthedocs.io/en/latest/world.html
 *
 * \ingroup mvsim_simulator_module
 */
class World : public mrpt::system::COutputLogger
{
   public:
	/** \name Initialization, simulation set-up
	  @{*/
	World();  //!< Default ctor: inits an empty world
	~World();  //!< Dtor.

	// Rule of Five: explicitly delete copy operations, allow move operations
	World(const World&) = delete;
	World& operator=(const World&) = delete;
	World(World&&) = delete;
	World& operator=(World&&) = delete;

	/** Resets the entire simulation environment to an empty world.
	 */
	void clear_all();

	/** Load an entire world description into this object from a specification
	 * in XML format.
	 * \param[in] xmlFileNamePath The relative or full path to the XML file.
	 * \exception std::exception On any error, with what() giving a descriptive
	 * error message
	 */
	void load_from_XML_file(const std::string& xmlFileNamePath);

	void internal_initialize();

	/** Load an entire world description into this object from a specification
	 * in XML format.
	 * \param[in] fileNameForPath Optionally, provide the full path to an XML
	 * file from which to take relative paths.
	 * \exception std::exception On any error, with what() giving a descriptive
	 * error message
	 */
	void load_from_XML(
		const std::string& xml_text, const std::string& fileNameForPath = std::string("."));
	/** @} */

	/** \name Simulation execution
	  @{*/

	/** Seconds since start of simulation. \sa get_simul_timestamp() */
	double get_simul_time() const
	{
		auto lck = mrpt::lockHelper(simul_time_mtx_);
		return simulTime_;
	}

	/// Normally should not be called by users, for internal use only.
	void force_set_simul_time(double newSimulatedTime)
	{
		auto lck = mrpt::lockHelper(simul_time_mtx_);
		simulTime_ = newSimulatedTime;
	}

	/** Get the current simulation full timestamp, computed as the
	 *  real wall clock timestamp at the beginning of the simulation,
	 *  plus the number of seconds simulation has run.
	 *  \sa get_simul_time()
	 */
	mrpt::Clock::time_point get_simul_timestamp() const
	{
		auto lck = mrpt::lockHelper(simul_time_mtx_);
		ASSERT_(simul_start_wallclock_time_.has_value());
		return mrpt::Clock::fromDouble(simulTime_ + simul_start_wallclock_time_.value());
	}

	/** Converts a simulation time (seconds since start) into a full
	 * timestamp, as in get_simul_timestamp() */
	mrpt::Clock::time_point simul_time_to_timestamp(double simulTime) const
	{
		auto lck = mrpt::lockHelper(simul_time_mtx_);
		ASSERT_(simul_start_wallclock_time_.has_value());
		return mrpt::Clock::fromDouble(simulTime + simul_start_wallclock_time_.value());
	}

	/** Returns true once the simulation has an established wall-clock time
	 *  origin (i.e. run_simulation() has been called at least once), so that
	 *  get_simul_timestamp() can be safely queried. */
	bool has_simul_timestamp() const
	{
		auto lck = mrpt::lockHelper(simul_time_mtx_);
		return simul_start_wallclock_time_.has_value();
	}

	/** Achieved real-time factor: smoothed ratio of simulated time advanced to
	 *  wall-clock time elapsed. 1.0 means real time; below 1.0 means the
	 *  simulation is running slower than real time. \sa run_simulation() */
	double get_realtime_factor_achieved() const { return achievedRealtimeFactor_.load(); }

	/** Smoothed fraction of the wall-clock time spent inside run_simulation().
	 * Close to 1.0 means the simulation can not keep up with the requested
	 * speed, e.g. because it waits for OpenGL sensors. */
	double simulation_busy_fraction() const;

	/** Simulation time of the next sensor reading that needs OpenGL
	 * rendering (cameras, 3D lidars...), or nullopt if there are none. */
	std::optional<double> next_opengl_sensor_time() const;

	/// Simulation fixed-time interval for numerical integration
	double get_simul_timestep() const;

	/// Simulation fixed-time interval for numerical integration
	/// `0` means auto-determine as the minimum of 50 ms and the shortest sensor
	/// sample period.
	void set_simul_timestep(double timestep) { simulTimestep_ = timestep; }

	/// Gravity acceleration (Default=9.8 m/s^2). Used to evaluate weights for
	/// friction, etc.
	double get_gravity() const { return gravity_; }

	/// Gravity acceleration (Default=9.8 m/s^2). Used to evaluate weights for
	/// friction, etc.
	void set_gravity(double accel) { gravity_ = accel; }

	/** Seed set with `<random_seed>` in the world XML file, or std::nullopt if
	 * none was given (non-deterministic random numbers).
	 * \sa noiseSeedFor() */
	std::optional<uint32_t> random_seed() const { return randomSeed_; }

	/** Returns a seed for the random noise generator of the object with the
	 * given name (e.g. a sensor), derived from `<random_seed>`, so that each
	 * object has its own reproducible random sequence. Returns std::nullopt if
	 * no `<random_seed>` was set in the world file. */
	std::optional<uint32_t> noiseSeedFor(const std::string& objectName) const;

	/** Runs the simulation for a given time interval (in seconds)
	 * \note The minimum simulation time is the timestep set (e.g. via
	 * set_simul_timestep()), even if time advanced further than the provided
	 * "dt".
	 */
	void run_simulation(double dt);

	/** Pauses or resumes the simulation. While paused, run_simulation() does
	 * not advance the simulation time, but still runs the tasks given to
	 * runInSimulationThread() (e.g. to call runSimulationSteps()). The world
	 * XML tag `<start_paused>` sets the initial state.
	 * \sa isPaused() */
	void setPaused(bool paused) { paused_ = paused; }

	/// \sa setPaused()
	bool isPaused() const { return paused_; }

	/** Runs `numSteps` time steps of get_simul_timestep() right away, also
	 * while paused (e.g. to advance a paused simulation step by step).
	 * It must not run concurrently with run_simulation(): call it from the
	 * thread that runs the simulation, or through runInSimulationThread().
	 * \return The number of steps run: fewer if the simulator is closing. */
	size_t runSimulationSteps(size_t numSteps);

	void insert_vehicle(const VehicleBase::Ptr& veh);

	/** For usage in TUpdateGUIParams and \a update_GUI() */
	struct GUIKeyEvent
	{
		/// Same value as GLFW_KEY_ESCAPE
		static constexpr int KEY_ESCAPE = 256;

		/// 0=no Key. Otherwise, the GLFW key code, which is the ASCII code
		/// for (uppercase) letters and digits.
		int keycode = 0;
		bool modifierShift = false;
		bool modifierCtrl = false;
		bool modifierAlt = false;
		bool modifierSuper = false;

		GUIKeyEvent() = default;
	};

	struct TUpdateGUIParams
	{
		GUIKeyEvent keyevent;  //!< Keystrokes in the window are returned here.
		std::string msg_lines;	//!< Messages to show

		TUpdateGUIParams() = default;
	};

	/** Updates (or sets-up upon first call) the GUI visualization of the scene.
	 * \param[inout] params Optional inputs/outputs to the GUI update process.
	 * See struct for details.
	 * \note This method is prepared to be called concurrently with the
	 * simulation, and doing so is recommended to assure a smooth
	 * multi-threading simulation.
	 */
	void update_GUI(TUpdateGUIParams* params = nullptr);

	/** Opens the GUI window right away, with a "loading" message until the
	 * world is loaded by load_from_XML() and its first frame is rendered.
	 * Otherwise, the window opens in the first call to update_GUI().
	 * Call it before load_from_XML(). It does nothing in headless mode.
	 */
	void open_GUI_while_loading();

	/** Smoothed ratio of the wall-clock time spent in run_simulation() to the
	 * simulated time: above 1.0, the simulation runs slower than real time.
	 * It is measured since the world is ready (loaded, and its first frame
	 * rendered), and mostly reflects the last couple of seconds. */
	double cpu_usage() const { return cpuUsage_.load(); }

	/// The GUI window, or nullptr if it is not open.
	GLFWwindow* gui_window() const { return gui_.window; }

	const mrpt::math::TPoint3D& gui_mouse_point() const { return gui_.clickedPt; }

	/** Adds a custom dockable panel to the GUI. It can be called from any
	 * thread, before or after the GUI window opens. Its callbacks run in the
	 * GUI thread. Panels are listed in the "Window" menu, and docked in the
	 * right column the first time the default layout is built. */
	void add_gui_panel(const gui::WindowDescription& panel);

	/** Sets a function called from the GUI thread once per GUI frame, with the
	 * state of the mouse over the 3D view. Replaces any previous one. */
	void set_gui_mouse_callback(const std::function<void(const gui::MouseState&)>& callback);

	/** If !=null, a set of objects to be rendered merged with the default
	 * visualization. Lock the mutex guiUserObjectsMtx_ while writing to these
	 * objects or their children: the GUI and sensors hold it while rendering.
	 * There are two sets of objects: "viz" for visualization only, "physical"
	 * for objects which should be detected by sensors.
	 */
	mrpt::viz::CSetOfObjects::Ptr guiUserObjectsPhysical_, guiUserObjectsViz_;
	std::mutex guiUserObjectsMtx_;

	/// Update 3D vehicles, sensors, run render-based sensors, etc:
	/// Called from World_gui thread in normal mode, or mvsim-cli in headless
	/// mode.
	void internalGraphicsLoopTasksForSimulation();

	/// Frees the sensors OpenGL resources. Must be called from the same thread
	/// that called internalGraphicsLoopTasksForSimulation(), before exiting it.
	void internalFreeOpenGLResourcesForSimulation();

	void internalRunSensorsOn3DScene(mrpt::viz::Scene& physicalObjects);

	void internalUpdate3DSceneObjects(mrpt::viz::Scene& viz, mrpt::viz::Scene& physical);
	void internal_GUI_thread();
	void internal_process_pending_gui_user_tasks();

	std::mutex pendingRunSensorsOn3DSceneMtx_;
	bool pendingRunSensorsOn3DScene_ = false;

	void mark_as_pending_running_sensors_on_3D_scene()
	{
		{
			std::lock_guard<std::mutex> lck(pendingRunSensorsOn3DSceneMtx_);
			pendingRunSensorsOn3DScene_ = true;
		}
		internal_wake_up_gui_thread();
	}

	/// Makes the GUI thread attend pending tasks right away, instead of
	/// waiting for its next frame.
	void internal_wake_up_gui_thread();

	/// Called from the GUI window input callbacks:
	void internal_on_gui_key(int key, int action, int mods);
	void internal_on_gui_input_event();
	void internal_on_gui_focus(bool focused);

	/// Sets the GUI camera from the world file <gui> options.
	void internal_apply_initial_camera();
	void clear_pending_running_sensors_on_3D_scene()
	{
		std::lock_guard<std::mutex> lck(pendingRunSensorsOn3DSceneMtx_);
		pendingRunSensorsOn3DScene_ = false;
	}
	bool pending_running_sensors_on_3D_scene()
	{
		std::lock_guard<std::mutex> lck(pendingRunSensorsOn3DSceneMtx_);
		return pendingRunSensorsOn3DScene_;
	}

	std::string guiMsgLines_;
	std::mutex guiMsgLinesMtx_;

	std::thread gui_thread_;

	std::atomic_bool gui_thread_running_ = false;
	std::atomic_bool simulator_must_close_ = false;
	mutable std::mutex gui_thread_start_mtx_;

	bool simulator_must_close() const
	{
		std::lock_guard<std::mutex> lck(gui_thread_start_mtx_);
		return simulator_must_close_;
	}
	void simulator_must_close(bool value)
	{
		std::lock_guard<std::mutex> lck(gui_thread_start_mtx_);
		simulator_must_close_ = value;
	}

	void enqueue_task_to_run_in_gui_thread(const std::function<void(void)>& f) const
	{
		std::lock_guard<std::mutex> lck(guiUserPendingTasksMtx_);
		guiUserPendingTasks_.emplace_back(f);
	}

	mutable std::vector<std::function<void(void)>> guiUserPendingTasks_;
	mutable std::mutex guiUserPendingTasksMtx_;

	GUIKeyEvent lastKeyEvent_;
	std::atomic_bool lastKeyEventValid_ = false;
	std::mutex lastKeyEventMtx_;

	bool is_GUI_open() const;  //!< Return true if the GUI window is open, after
							   //! a previous call to update_GUI()

	void close_GUI();  //!< Forces closing the GUI window, if any.

	/** @} */

	/** \name Public types
	  @{*/

	/** Map 'vehicle-name' => vehicle object. See getListOfVehicles() */
	using VehicleList = std::multimap<std::string, VehicleBase::Ptr>;

	/** See getListOfWorldElements() */
	using WorldElementList = std::list<WorldElementBase::Ptr>;

	/** Map 'block-name' => block object. See getListOfBlocks()*/
	using BlockList = std::multimap<std::string, Block::Ptr>;

	/** For convenience, all elements (vehicles, world elements, blocks) are
	 * also stored here for each look-up by name */
	using SimulableList = std::multimap<std::string, Simulable::Ptr>;

	/** Map 'actor-name' => actor object. See getListOfActors() */
	using ActorList = std::multimap<std::string, HumanActor::Ptr>;

	/** @} */

	/** \name Access inner working objects
	  @{*/
	std::unique_ptr<b2World>& getBox2DWorld() { return box2d_world_; }
	const std::unique_ptr<b2World>& getBox2DWorld() const { return box2d_world_; }
	b2Body* getBox2DGroundBody() { return b2_ground_body_; }
	const VehicleList& getListOfVehicles() const { return vehicles_; }
	VehicleList& getListOfVehicles() { return vehicles_; }
	/** Ground truth of one named object (see getGroundTruthSnapshot()) */
	struct ObjectGroundTruth
	{
		std::string name;
		mrpt::math::TPose3D pose;
		mrpt::math::TTwist2D twist;	 //!< In local coordinates
	};
	struct GroundTruthSnapshot
	{
		double simul_time = 0;	//!< Simulation time of the poses [s]
		std::vector<ObjectGroundTruth> objects;
	};

	/** Thread-safe copy of the poses and velocities of all named objects
	 * (vehicles, blocks, actors, and runtime objects), as of the end of the
	 * last simulation step. Optionally, only for names starting with `prefix`.
	 */
	GroundTruthSnapshot getGroundTruthSnapshot(const std::string& prefix = {}) const;

	/** Visual-only objects (and ground decals) that can be spawned, moved
	 * and removed at runtime from any thread. */
	RuntimeObjects& runtimeObjects() { return runtimeObjects_; }
	const RuntimeObjects& runtimeObjects() const { return runtimeObjects_; }

	/** @name Insertion and removal of entities at runtime
	 * @{ */

	enum class EntityKind : uint8_t
	{
		Vehicle = 0,
		Block,
		Element
	};

	/** An entity added to or removed from the world at runtime. */
	struct EntityChange
	{
		std::string name;
		EntityKind kind = EntityKind::Block;
		bool added = true;	//!< false if it was removed
		std::shared_ptr<Simulable> object;
	};
	using on_entity_change_callback_t = std::function<void(const EntityChange&)>;

	/** Registers a function to be called after an entity is inserted or
	 * removed at runtime, from the thread that did it. */
	void registerCallbackOnEntityChange(const on_entity_change_callback_t& f);

	/** Inserts entities into the running simulation, given as world XML:
	 * the same tags as in a world file (`<vehicle>`, `<block>`, `<element>`,
	 * `<include>`, classes, variables...), optionally enclosed in a
	 * `<mvsim_world>` root tag. Relative paths are resolved wrt `basePath`
	 * (default: the directory of the loaded world file). Unnamed elements get
	 * a unique `element_<N>` name.
	 *
	 * It must not run concurrently with run_simulation(): call it from the
	 * thread that runs the simulation, or through runInSimulationThread().
	 *
	 * \return Names of the new vehicles, blocks and elements.
	 * \exception std::exception On errors (e.g. invalid XML, or a name
	 * already in use). Entities inserted before the error are removed.
	 */
	std::vector<std::string> insertEntitiesFromXML(
		const std::string& xmlText, const std::string& basePath = {});

	/** Options of insertEntitiesFromXML(). Both overrides require the XML to
	 * define exactly one entity, with a top-level `<vehicle>`, `<block>` or
	 * `<element>` tag. */
	struct InsertOptions
	{
		std::string basePath;  //!< See insertEntitiesFromXML()
		std::optional<std::string> name;  //!< Overrides the entity name
		std::optional<mrpt::math::TPose3D> pose;  //!< Overrides its initial pose
	};

	std::vector<std::string> insertEntitiesFromXML(
		const std::string& xmlText, const InsertOptions& options);

	/** Removes a vehicle, block or world element by name, with its sensors,
	 * physics bodies, joints and 3D visualization. Same threading rules as
	 * insertEntitiesFromXML(). \return false if there is no such entity. */
	bool removeEntity(const std::string& name);

	/** Runs `task` in the simulation thread, at the start of the next
	 * run_simulation() call. Exceptions are forwarded to the future. */
	std::future<void> runInSimulationThread(const std::function<void()>& task);

	/** @} */

	const BlockList& getListOfBlocks() const { return blocks_; }
	BlockList& getListOfBlocks() { return blocks_; }
	const WorldElementList& getListOfWorldElements() const { return worldElements_; }

	const std::vector<WorldJoint>& getListOfJoints() const { return joints_; }

	const ActorList& getListOfActors() const { return actors_; }
	ActorList& getListOfActors() { return actors_; }

	/// Always lock/unlock getListOfSimulableObjectsMtx() before using this:
	SimulableList& getListOfSimulableObjects() { return simulableObjects_; }
	const SimulableList& getListOfSimulableObjects() const { return simulableObjects_; }
	auto& getListOfSimulableObjectsMtx() { return simulableObjectsMtx_; }

	/** Sets the pose of the simulable object `name`, and also its velocity if
	 * given (see Simulable::setPoseAndVelocity()); otherwise the velocity is
	 * kept, as in Simulable::setPose(). Unlike those methods, this one updates
	 * the object states returned by getGroundTruthSnapshot() and the services
	 * right away, so they see the change before the next time step (e.g.
	 * while paused).
	 * Call it while holding getListOfSimulableObjectsMtx().
	 * \return false if there is no such object (runtime objects are not
	 * simulable, see runtimeObjects()). */
	bool setObjectState(
		const std::string& name, const mrpt::math::TPose3D& pose,
		const std::optional<mrpt::math::TTwist2D>& dqLocal = std::nullopt);

	mrpt::system::CTimeLogger& getTimeLogger() { return timlogger_; }

	/** Switches a light group (`<light_group>` XML tags) of a vehicle, block,
	 * etc. on or off. It can be called from any thread.
	 * \return false if there is no such object or light group.
	 * \sa CVisualObject::setLightGroupState() */
	bool setLightGroupState(const std::string& objectName, const std::string& groupName, bool on);

	/** Whether a light group of an object is on, or empty if there is no such
	 * object or light group. */
	std::optional<bool> lightGroupState(
		const std::string& objectName, const std::string& groupName) const;

	/** Video recording of the 3D view, in simulation time: start(), stop()
	 * and status() can be called from any thread. It is also controlled from
	 * the GUI, the `<video_recording>` world XML block, and ZMQ services. */
	VideoRecorder& videoRecorder() { return videoRecorder_; }
	const VideoRecorder& videoRecorder() const { return videoRecorder_; }

	/** Replace macros, prefix the base_path if input filename is relative, etc.
	 *  \sa xmlPathToActualPath
	 */
	std::string local_to_abs_path(const std::string& in_path) const;

	/** Parses URIs in all the forms explained in
	 * RemoteResourcesManager::resolve_path(), then passes it through
	 * local_to_abs_path().
	 *
	 *  \sa local_to_abs_path
	 */
	std::string xmlPathToActualPath(const std::string& modelURI) const;

	/** Returns the image (e.g. a texture) in a file given as in XML files
	 * (resolved with xmlPathToActualPath()). Each file is read once, and read
	 * again only if its modification time or size change. The returned images
	 * share their pixel data with each other (so MRPT can upload a single GPU
	 * texture for all their users): never modify them in place, make a deep
	 * copy first. Images stay cached until another world is loaded. Thread
	 * safe. Throws if the file cannot be read.
	 */
	mrpt::img::CImage getTextureImage(const std::string& xmlPath) const;

	/** As getTextureImage(), with `transform` applied to the image. The
	 * results are cached by file and `transformName` (and computed again
	 * when the file is read again), so they share their pixel data too.
	 * `transform` runs with the cache locked: it must not call
	 * getTextureImage().
	 */
	mrpt::img::CImage getTextureImage(
		const std::string& xmlPath, const std::string& transformName,
		const std::function<mrpt::img::CImage(const mrpt::img::CImage&)>& transform) const;

	/** @} */

	/** \name Visitors API
	  @{*/

	using vehicle_visitor_t = std::function<void(VehicleBase&)>;
	using world_element_visitor_t = std::function<void(WorldElementBase&)>;
	using block_visitor_t = std::function<void(Block&)>;

	/** Run the user-provided visitor on each vehicle */
	void runVisitorOnVehicles(const vehicle_visitor_t& v);

	/** Run the user-provided visitor on each world element */
	void runVisitorOnWorldElements(const world_element_visitor_t& v);

	/** Run the user-provided visitor on each world block */
	void runVisitorOnBlocks(const block_visitor_t& v);

	/** @} */

	/** \name Optional user hooks
	  @{*/

	using on_observation_callback_t =
		std::function<void(const Simulable& /*veh*/, const mrpt::obs::CObservation::Ptr& /*obs*/)>;

	void registerCallbackOnObservation(const on_observation_callback_t& f)
	{
		callbacksOnObservation_.emplace_back(f);
	}

	/** Performance statistics, measured over consecutive windows of
	 * simulated time. \sa getPerformanceStats() */
	struct PerformanceStats
	{
		double window_simul_time = 0;  //!< [s] Simulated time of the window
		double window_wall_time = 0;  //!< [s] Wall-clock time of the window
		double realtime_factor = 0;	 //!< window_simul_time/window_wall_time
		/// Wall-clock time when the window ended [s] (as mrpt::Clock::nowDouble())
		double window_end_wall_time = 0;
		size_t steps = 0;  //!< Number of physics steps
		double physics_time = 0;  //!< [s] Wall-clock time in physics steps, excluding sensors
		double sensors_wait_time = 0;  //!< [s] Waiting for OpenGL sensors

		struct Sensor
		{
			double processing_time = 0;	 //!< [s] Wall-clock time
			size_t observations = 0;  //!< Number of generated observations
		};
		/** Per sensor, by "<vehicle>/<sensor>" */
		std::map<std::string, Sensor> sensors;
	};

	/** Statistics of the last completed window (a few seconds of simulated
	 * time). Thread-safe. */
	PerformanceStats getPerformanceStats() const;

	/** Internal: accounts the wall-clock processing time of a sensor.
	 * `inSimulationThread` must be true if it was spent within a physics step
	 * (CPU-side sensors), so it is not counted as physics time. */
	void internalAddSensorProcessingTime(
		const std::string& key, double seconds, bool inSimulationThread);

	/** Registers a function to be called at the end of each simulation step,
	 * from the simulation thread, with the simulation time (seconds) as
	 * argument. Used for lock-step co-simulation (e.g. ros2_control).
	 * Callbacks may add or remove callbacks, but must not wait for other
	 * threads that do so, since that would deadlock.
	 * \return An ID for removePostStepCallback() */
	size_t addPostStepCallback(const std::function<void(double)>& f)
	{
		auto lck = mrpt::lockHelper(postStepCallbacksMtx_);
		postStepCallbacks_.emplace(++postStepCallbacksLastId_, f);
		return postStepCallbacksLastId_;
	}

	/** Unregisters a callback. Once it returns, the callback is not running
	 * and it will not be called again. */
	void removePostStepCallback(size_t id)
	{
		auto lck = mrpt::lockHelper(postStepCallbacksMtx_);
		postStepCallbacks_.erase(id);
	}

	/** Calls all registered callbacks: */
	void dispatchOnObservation(const Simulable& veh, const mrpt::obs::CObservation::Ptr& obs);

	/** @} */

	/** Connect to server, advertise topics and services, etc. per the world
	 * description loaded from XML file. */
	void connectToServer();

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
	mvsim::Client& commsClient() { return client_; }
	const mvsim::Client& commsClient() const { return client_; }
#endif

	void free_opengl_resources();

	auto& physical_objects_mtx() { return worldPhysicalMtx_; }

	bool headless() const { return guiOptions_.headless; }
	void headless(bool setHeadless) { guiOptions_.headless = setHeadless; }

	bool sensor_has_to_create_egl_context();

	/** Number of shadow map cascades used while rendering camera sensors. */
	int sensor_shadow_cascades() const { return lightOptions_.sensor_shadow_cascades; }

	/** Maximum distance [m] from camera sensors with shadows (0: automatic) */
	float sensor_shadow_max_distance() const { return lightOptions_.sensor_shadow_max_distance; }

#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
	/** The precomputed indirect light for camera sensors (`<irradiance_volume>`),
	 * in rendering coordinates, or nullptr if there is none, or it is a URL that could
	 * not be downloaded. The file is loaded the first time. */
	mrpt::viz::CIrradianceVolume::ConstPtr irradianceVolume() const;

	/** The absolute path of the `<irradiance_volume>` file, which may not exist, or
	 * its URL if it is a remote one, or empty if there is no such tag. */
	std::string irradianceVolumeFile() const;

	/** Saves a volume, given in rendering coordinates, computed for the current
	 * lights of this world. */
	void saveIrradianceVolume(
		const mrpt::viz::CIrradianceVolume& volume, const std::string& fileName) const;
#endif

	/** Sets the lights of the world XML <lights> options (direction, colors,
	 * shadows and the point and spot lights) in a viewport, as in the scene
	 * camera sensors see. For renderers of their own scene (e.g. offline
	 * dataset generation). */
	void applyLightOptionsTo(mrpt::viz::Viewport& v) const;

	const std::map<std::string, std::string>& user_defined_variables() const
	{
		return userDefinedVariables_;
	}

	/** If joystick usage is enabled (via XML file option, for example),
	 *  this will read the joystick state and return it. Otherwise (or on device
	 * error or disconnection), a null optional variable is returned.
	 */
	std::optional<mvsim::TJoyStickEvent> getJoystickState() const;

	bool evaluate_tag_if(const rapidxml::xml_node<char>& node) const;

	float collisionThreshold() const { return collisionThreshold_; }

	/** Returns the list of "z" coordinate or "elevations" for all simulable objects at a given
	 *  world-frame 2D coordinates (x,y). If no object reports any height, the value "0.0" will be
	 * always reported by default. In multistorey worlds, for example, this will return the height
	 * of each floor for the queried point.
	 */
	std::set<float> getElevationsAt(const mrpt::math::TPoint2D& worldXY) const;

	/// with query points the center of a wheel, this returns the highest "ground" under it. If
	/// none, the lowest solid ground (elevation map) above it, or else .0.
	float getHighestElevationUnder(const mrpt::math::TPoint3Df& queryPt) const;

	/** Must be called when world elements are added or moved, so the spatial
	 * index used by elevation queries is rebuilt. */
	void invalidateElevationIndex() { elevationIndexIsUpToDate_ = false; }

	void internal_simul_pre_step_terrain_elevation();

	/** Query all mvsim::WorldElementBase objects for a given custom property at the specific 3D
	 * location. It returns nullopt if no object defines this property.
	 * \sa WorldElementBase::queryProperty()
	 */
	std::optional<std::any> getPropertyAt(
		const std::string& propertyName, const mrpt::math::TPoint3D& worldXYZ) const;

   private:
	friend class VehicleBase;
	friend class Block;
	friend class RuntimeObjects;

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
	mvsim::Client client_{"World"};
#endif

	std::vector<on_observation_callback_t> callbacksOnObservation_;

	std::vector<on_entity_change_callback_t> callbacksOnEntityChange_;
	std::mutex callbacksOnEntityChangeMtx_;

	/// Tasks to run at the start of the next run_simulation() call:
	std::vector<std::packaged_task<void()>> simulationThreadTasks_;
	std::mutex simulationThreadTasksMtx_;
	void internalRunSimulationThreadTasks();

	/// Removed entities, whose 3D objects must be removed by the thread that
	/// renders the scenes (see internalGraphicsLoopTasksForSimulation()):
	std::vector<std::shared_ptr<Simulable>> removedEntitiesPendingGui_;
	std::mutex removedEntitiesPendingGuiMtx_;
	void internalProcessRemovedEntitiesInGui();

	/// Used to give unique indices to vehicles and blocks inserted at runtime:
	size_t nextVehicleIndex_ = 0;
	size_t nextBlockIndex_ = 0;
	size_t nextRuntimeElementId_ = 0;

	void internalNotifyEntityChange(const EntityChange& c);
	void internalResetPerObjectCollisionCaches();
	void internalDestroyBox2DBodiesOf(Simulable& obj);
	/// Lock simulationStepRunningMtx_, world_cs_ and the physical objects first.
	void internalRemoveEntityNoLock(const std::shared_ptr<Simulable>& obj);

	// -------- World Params ----------
	/** Gravity acceleration (Default=9.81 m/s^2). Used to evaluate weights for
	 * friction, etc. */
	double gravity_ = 9.81;

	/** Simulation fixed-time interval for numerical integration.
	 * `0` means auto-determine as the minimum of 50 ms and the shortest sensor
	 * sample period.
	 */
	mutable double simulTimestep_ = 0;

	mutable bool joystickEnabled_ = false;
	mutable std::optional<Joystick> joystick_;

	/** Velocity and position iteration count (refer to libbox2d docs) */
	int b2dVelIters_ = 8, b2dPosIters_ = 3;

	/** Distance between two body edges to be considered a collision. */
	float collisionThreshold_ = 0.03f;

	std::string serverAddress_ = "localhost";

	/** If non-empty, all observations will be saved to a .rawlog */
	std::string save_to_rawlog_;

	double rawlog_odometry_rate_ = 10.0;  //!< In Hz.

	/** If non-empty, the ground truth trajectory of all vehicles will be saved
	 * to a text file in the TUM trajectory format */
	std::string save_ground_truth_trajectory_;

	VideoRecorder videoRecorder_;

	/// Simulation thread, after each step (physical_objects_mtx() locked):
	void internalPostSimulStepForVideo();

	/// Rendering thread (physical_objects_mtx() locked):
	void internalRenderVideoFrame();

	/// Camera for the video frames, from the recording options:
	mrpt::viz::CCamera internalVideoCamera(const VideoRecorder::Options& opts) const;

	double ground_truth_rate_ = 50.0;  //!< In Hz.

	/// Set with `<random_seed>` (empty: non-deterministic random numbers)
	std::optional<uint32_t> randomSeed_;

	double max_slope_to_collide_ = 0.30;
	double min_slope_to_collide_ = -0.50;

	const TParameterDefinitions otherWorldParams_ = {
		{"server_address", {"%s", &serverAddress_}},
		{"gravity", {"%lf", &gravity_}},
		{"simul_timestep", {"%lf", &simulTimestep_}},
		{"b2d_vel_iters", {"%i", &b2dVelIters_}},
		{"b2d_pos_iters", {"%i", &b2dPosIters_}},
		{"collision_threshold", {"%f", &collisionThreshold_}},
		{"joystick_enabled", {"%bool", &joystickEnabled_}},
		{"save_to_rawlog", {"%s", &save_to_rawlog_}},
		{"rawlog_odometry_rate", {"%lf", &rawlog_odometry_rate_}},
		{"save_ground_truth_trajectory", {"%s", &save_ground_truth_trajectory_}},
		{"ground_truth_rate", {"%lf", &ground_truth_rate_}},
		{"max_slope_to_collide", {"%lf", &max_slope_to_collide_}},
		{"min_slope_to_collide", {"%lf", &min_slope_to_collide_}},
		{"start_paused", {"%bool", &startPaused_}},
	};

	/// See setPaused(). `<start_paused>` is applied when the world is loaded.
	std::atomic_bool paused_ = false;
	bool startPaused_ = false;

	/** User-defined variables as defined via `<variable name='' value='' />`
	 * tags in the World xml file, for use within `$f{}` expressions */
	std::map<std::string, std::string> userDefinedVariables_;

	/** In seconds, real simulation time since beginning (may be different than
	 * wall-clock time because of time warp, etc.) */
	double simulTime_ = 0;
	std::optional<double> simul_start_wallclock_time_;
	std::mutex simul_time_mtx_;

	/** Achieved real-time factor (simulated seconds advanced per wall-clock
	 * second), exponentially smoothed. 1.0 = real time; below 1.0 = running
	 * slower than real time (e.g. CPU-bound). Updated by run_simulation(). */
	std::atomic<double> achievedRealtimeFactor_{1.0};
	/// See simulation_busy_fraction()
	std::atomic<double> simulBusyFraction_{0.0};
	/// Wall-clock start of the run_simulation() call in progress, or 0.
	std::atomic<double> runSimulStartWallclock_{0.0};
	static constexpr double BUSY_FRACTION_TIME_CONSTANT = 1.0;	// [s]
	std::optional<double> lastRunSimulWallclock_;

	/// Set by open_GUI_while_loading(), until load_from_XML() ends.
	std::atomic_bool guiWaitsForWorldLoad_ = false;

	/// Wall-clock time when the world got ready: loaded, and its first frame
	/// rendered (or, in headless mode, its sensors first updated). 0=not yet.
	std::atomic<double> worldReadyWallclock_{0};

	/// See cpu_usage(). Updated by run_simulation():
	std::atomic<double> cpuUsage_{0};
	double cpuUsageSumCpuTime_ = 0;
	double cpuUsageSumSimulTime_ = 0;
	bool highCpuUsageChecked_ = false;

	void updateCpuUsage(double simulTime, double cpuTime);

	/** Path from which to take relative directories. */
	std::string basePath_{"."};

	/// This private container will be filled with objects in the public
	/// gui_user_objects_
	mrpt::viz::CSetOfObjects::Ptr glUserObjsPhysical_ = mrpt::viz::CSetOfObjects::Create();
	mrpt::viz::CSetOfObjects::Ptr glUserObjsViz_ = mrpt::viz::CSetOfObjects::Create();

	// ------- GUI options -----
	struct TGUI_Options
	{
		unsigned int win_w = 800, win_h = 600;
		bool start_maximized = true;
		int refresh_fps = 20;
		bool ortho = false;
		bool show_forces = false;
		bool show_sensor_points = true;
		bool show_sensor_previews = true;
		bool show_gui_panels = true;
		bool show_trajectories = false;
		double force_scale = 0.01;	//!< In meters/Newton
		double camera_distance = 80.0;
		double camera_azimuth_deg = 45.0;
		double camera_elevation_deg = 40.0;
		double fov_deg = 60.0;
		float clip_plane_min = 0.05f;
		float clip_plane_max = 10e3f;
		mrpt::math::TPoint3D camera_point_to{0, 0, 0};
		std::string follow_vehicle;	 //!< Vehicle name to follow (empty=none)
		bool headless = false;

		const TParameterDefinitions params = {
			{"win_w", {"%u", &win_w}},
			{"win_h", {"%u", &win_h}},
			{"ortho", {"%bool", &ortho}},
			{"show_forces", {"%bool", &show_forces}},
			{"show_sensor_points", {"%bool", &show_sensor_points}},
			{"show_sensor_previews", {"%bool", &show_sensor_previews}},
			{"show_gui_panels", {"%bool", &show_gui_panels}},
			{"show_trajectories", {"%bool", &show_trajectories}},
			{"force_scale", {"%lf", &force_scale}},
			{"fov_deg", {"%lf", &fov_deg}},
			{"follow_vehicle", {"%s", &follow_vehicle}},
			{"start_maximized", {"%bool", &start_maximized}},
			{"refresh_fps", {"%i", &refresh_fps}},
			{"headless", {"%bool", &headless}},
			{"clip_plane_min", {"%f", &clip_plane_min}},
			{"clip_plane_max", {"%f", &clip_plane_max}},
			{"cam_distance", {"%lf", &camera_distance}},
			{"cam_azimuth", {"%lf", &camera_azimuth_deg}},
			{"cam_elevation", {"%lf", &camera_elevation_deg}},
			{"cam_point_to", {"%point3d", &camera_point_to}},
		};

		TGUI_Options() = default;
		void parse_from(const rapidxml::xml_node<char>& node, COutputLogger& logger);
	};

	/** Some of these options are only used the first time the GUI window is
	 * created. */
	TGUI_Options guiOptions_;

	struct LightOptions
	{
		LightOptions() = default;

		void parse_from(const rapidxml::xml_node<char>& node, COutputLogger& logger);

		bool enable_shadows = true;
		int shadow_map_size = 2048;

		/// Turn off the point and spot lights if the simulation is slower
		/// than real time during its first seconds:
		bool disable_lights_on_high_cpu_usage = true;

		/// Cascaded shadow map splits (1-4) for the GUI view.
		int shadow_cascades = 4;

		/// Cascaded shadow map splits (1-4) for camera sensors. Each one
		/// costs a full shadow map pass per rendered image.
		int sensor_shadow_cascades = 2;

		/// Maximum distance [m] from the camera with shadows, for the GUI view
		/// and for camera sensors. Shorter ones give sharper shadows.
		/// 0: automatic.
		float shadow_max_distance = 0;
		float sensor_shadow_max_distance = 0;

		/// File with the precomputed indirect light, for camera sensors only
		/// (see mvsim-bake-light)
		std::string irradiance_volume;

		double light_azimuth = mrpt::DEG2RAD(45.0);
		double light_elevation = mrpt::DEG2RAD(45.0);

		float light_clip_plane_min = 0.1f;
		float light_clip_plane_max = 900.0f;

		float shadow_bias = 1e-5;
		float shadow_bias_cam2frag = 1e-5;
		float shadow_bias_normal = 1e-4;

		mrpt::img::TColor light_color = {0xff, 0xf4, 0xe6, 0xff};
		float light_ambient = 0.4f;
		float light_diffuse = 0.8f;
		float light_specular = 0.2f;

		/// Hemisphere ambient sky color (surfaces facing up)
		mrpt::img::TColor ambient_sky_color = {0xe0, 0xe8, 0xff, 0xff};
		/// Hemisphere ambient ground color (surfaces facing down)
		mrpt::img::TColor ambient_ground_color = {0x40, 0x3a, 0x30, 0xff};

		float eye_distance_to_shadow_map_extension = 2.0f;	//!< [m/m]
		float minimum_shadow_map_extension_ratio = 0.005f;	//!< [0,1]

		/** Additional light sources (point and spot) parsed from XML */
		std::vector<mrpt::viz::TLight> extra_lights;

		const TParameterDefinitions params = {
			{"enable_shadows", {"%bool", &enable_shadows}},
			{"disable_lights_on_high_cpu_usage", {"%bool", &disable_lights_on_high_cpu_usage}},
			{"shadow_map_size", {"%i", &shadow_map_size}},
			{"shadow_cascades", {"%i", &shadow_cascades}},
			{"sensor_shadow_cascades", {"%i", &sensor_shadow_cascades}},
			{"shadow_max_distance", {"%f", &shadow_max_distance}},
			{"sensor_shadow_max_distance", {"%f", &sensor_shadow_max_distance}},
			{"irradiance_volume", {"%s", &irradiance_volume}},
			{"light_azimuth_deg", {"%lf_deg", &light_azimuth}},
			{"light_elevation_deg", {"%lf_deg", &light_elevation}},
			{"light_clip_plane_min", {"%f", &light_clip_plane_min}},
			{"light_clip_plane_max", {"%f", &light_clip_plane_max}},
			{"light_color", {"%color", &light_color}},
			{"light_diffuse", {"%f", &light_diffuse}},
			{"light_specular", {"%f", &light_specular}},
			{"shadow_bias", {"%f", &shadow_bias}},
			{"shadow_bias_cam2frag", {"%f", &shadow_bias_cam2frag}},
			{"shadow_bias_normal", {"%f", &shadow_bias_normal}},
			{"light_ambient", {"%f", &light_ambient}},
			{"ambient_sky_color", {"%color", &ambient_sky_color}},
			{"ambient_ground_color", {"%color", &ambient_ground_color}},
			{"eye_distance_to_shadow_map_extension", {"%f", &eye_distance_to_shadow_map_extension}},
			{"minimum_shadow_map_extension_ratio", {"%f", &minimum_shadow_map_extension_ratio}},
		};
	};

	/** Options for lights */
	LightOptions lightOptions_;

#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
	/** Local copy of `<irradiance_volume>`, or empty if it could not be downloaded */
	std::string irradianceVolumeLocalFile_;
	mutable std::mutex irradianceVolumeMtx_;
	mutable mrpt::viz::CIrradianceVolume::ConstPtr irradianceVolume_;
#endif

	/** The lights that a precomputed volume depends on, to tell if it is outdated */
	std::string describeLights() const;

   public:
	// Options for simulating GNSS (GPS) sensors.
	struct GeoreferenceOptions
	{
		GeoreferenceOptions() = default;

		void parse_from(const rapidxml::xml_node<char>& node, COutputLogger& logger);

		/// Whether the world has a <georeference> tag (any origin, even 0, 0).
		bool is_set = false;

		/// Latitude/longitude/height of the world (0,0,0) frame.
		mrpt::topography::TGeodeticCoords georefCoord;

		/** Optional world rotation (in radians, in degrees in the XML file)
		 *  wrt ENU frame: 0 (default) means +X points East. Always 0 in UTM
		 *  worlds: use worldToEnuRotation() for the actual rotation.
		 */
		double world_to_enu_rotation = .0;

		/** Is world in UTM coordinates? */
		bool world_is_utm = false;

		/** The UTM coords of georefCoord (calculated on start up) */
		mrpt::topography::TUTMCoords utmRef;
		int utm_zone = 0;  // auto calculated
		char utm_band = 'X';  // auto calculated

		/** In UTM worlds, the yaw (radians) of the UTM grid East axis in the ENU frame at
		 *  georefCoord, i.e. minus the grid convergence there (calculated on start up). */
		double utm_grid_to_enu_rotation = .0;

		/** The yaw (radians) of the world +X axis in the ENU frame at georefCoord. */
		double worldToEnuRotation() const
		{
			return world_is_utm ? utm_grid_to_enu_rotation : world_to_enu_rotation;
		}

		/** A world point in the ENU frame at georefCoord. In UTM worlds (UTM coordinates
		 *  and height over the ellipsoid) it is the exact conversion, which includes the
		 *  grid convergence and scale factor; otherwise, a rotation of the world point. */
		mrpt::math::TPoint3D worldToEnu(const mrpt::math::TPoint3D& p) const;

		const TParameterDefinitions params = {
			{"latitude", {"%lf", &georefCoord.lat.decimal_value}},
			{"longitude", {"%lf", &georefCoord.lon.decimal_value}},
			{"height", {"%lf", &georefCoord.height}},
			{"world_to_enu_rotation_deg", {"%lf_deg", &world_to_enu_rotation}},
			{"world_is_utm", {"%bool", &world_is_utm}},
		};
	};

	const GeoreferenceOptions& georeferenceOptions() const { return georeferenceOptions_; }

	/// (See docs for worldRenderOffset_)
	mrpt::math::TVector3D worldRenderOffset() const
	{
		return worldRenderOffset_ ? *worldRenderOffset_ : mrpt::math::TVector3D(0, 0, 0);
	}
	mrpt::math::TPose3D applyWorldRenderOffset(mrpt::math::TPose3D p) const
	{
		const auto t = worldRenderOffset();
		p.x += t.x;
		p.y += t.y;
		p.z += t.z;
		return p;
	}
	mrpt::poses::CPose3D applyWorldRenderOffset(mrpt::poses::CPose3D p) const
	{
		const auto t = worldRenderOffset();
		p.x_incr(t.x);
		p.y_incr(t.y);
		p.z_incr(t.z);
		return p;
	}
	/// (See docs for worldRenderOffset_)
	void worldRenderOffsetPropose(const mrpt::math::TVector3D& v)
	{
		if (!worldRenderOffset_)
		{
			worldRenderOffset_ = v;
		}
	}

   private:
	/** Options for lights */
	GeoreferenceOptions georeferenceOptions_;

	// -------- World contents ----------
	/** Mutex protecting simulation objects from multi-thread access */
	std::recursive_mutex world_cs_;

	/** Box2D dynamic simulator instance */
	std::unique_ptr<b2World> box2d_world_;

	/** Used to declare friction between vehicles-ground*/
	b2Body* b2_ground_body_ = nullptr;

	VehicleList vehicles_;
	WorldElementList worldElements_;
	BlockList blocks_;

	RuntimeObjects runtimeObjects_{*this};
	ActorList actors_;

	/// Inter-body joints (distance / revolute)
	std::vector<WorldJoint> joints_;

	bool initialized_ = false;

	// List of all objects above (vehicles, world_elements, blocks), but as
	// shared_ptr to their Simulable interfaces, so we can easily iterate on
	// this list only for common tasks:
	SimulableList simulableObjects_;
	mutable std::mutex simulableObjectsMtx_;

	/** Runs one individual time step */
	/// \return false if it did not run (the simulator is closing)
	bool internal_one_timestep(double dt);

	/// Held while a step runs or the world changes. Recursive, so that code
	/// called from a step (e.g. callbacks) can also take it.
	std::recursive_mutex simulationStepRunningMtx_;

	// A 2D-hash table of objects
	struct lut_2d_coordinates_t
	{
		int32_t x, y;

		bool operator==(const lut_2d_coordinates_t& o) const noexcept
		{
			return (x == o.x && y == o.y);
		}
	};

	static lut_2d_coordinates_t xy_to_lut_coords(const mrpt::math::TPoint2Df& p);

	struct LutIndexHash
	{
		std::size_t operator()(const lut_2d_coordinates_t& p) const noexcept
		{
			// These are the implicit assumptions of the reinterpret cast below:
			static_assert(sizeof(int32_t) == sizeof(uint32_t));
			static_assert(offsetof(lut_2d_coordinates_t, x) == 0 * sizeof(uint32_t));
			static_assert(offsetof(lut_2d_coordinates_t, y) == 1 * sizeof(uint32_t));

			const uint32_t* vec = reinterpret_cast<const uint32_t*>(&p);
			return ((1 << 20) - 1) & (vec[0] * 73856093 ^ vec[1] * 19349663);
		}
		/// k1 < k2? for std::map containers
		bool operator()(
			const lut_2d_coordinates_t& k1, const lut_2d_coordinates_t& k2) const noexcept
		{
			if (k1.x != k2.x)
			{
				return k1.x < k2.x;
			}
			return k1.y < k2.y;
		}
	};

	using LUTCache =
		std::unordered_map<lut_2d_coordinates_t, std::vector<Simulable::Ptr>, LutIndexHash>;

	/// Ensure the cache is built and up-to-date, then return it:
	const LUTCache& getLUTCacheOfObjects() const;

	mutable LUTCache lut2d_objects_;
	mutable bool lut2d_objects_is_up_to_date_ = false;

	/** Objects covering more cells than this are not indexed by cell, but
	 * queried everywhere, to keep the indices small. */
	static constexpr std::size_t MAX_LUT_CELLS_PER_OBJECT = 4096;

	/** Blocks too large to be indexed by cell */
	mutable std::vector<Simulable::Ptr> lut2d_oversized_objects_;

	void internal_update_lut_cache() const;

	/** Spatial index of the world elements, for elevation queries: elements
	 * by 2D cell, plus those without a known bounding box. */
	mutable std::unordered_map<lut_2d_coordinates_t, std::vector<WorldElementBase*>, LutIndexHash>
		elevationIndex_;
	mutable std::vector<WorldElementBase*> elevationIndexUnbounded_;
	mutable std::atomic_bool elevationIndexIsUpToDate_ = false;
	mutable std::shared_mutex elevationIndexMtx_;

	void internal_update_elevation_index() const;

	/** Calls f(z, isSolidGround) for each elevation at the given point. */
	template <typename Functor>
	void forEachElevationAt(const mrpt::math::TPoint2D& worldXY, const Functor& f) const;

	/** GUI stuff  */
	struct GUI
	{
		explicit GUI(World& parent);
		~GUI();

		GLFWwindow* window = nullptr;
		/// Set while `window` exists, so other threads can wake up the GUI.
		/// Both protected by windowMtx.
		bool windowReady = false;
		std::mutex windowMtx;

		/// Set by close_GUI(): the window gets hidden, but the GUI thread
		/// keeps running the OpenGL sensors.
		std::atomic_bool hideRequested = false;
		bool hidden = false;

		/// Renders worldVisual_ behind all panels:
		std::unique_ptr<mrpt::imgui::CImGuiSceneView> sceneView;

		/// Mouse over the 3D view, and the ray (scene coordinates) under it:
		bool scene_hovered() const;
		std::optional<mrpt::math::TLine3D> scene_mouse_ray() const;

		/// Ground point under the mouse cursor:
		mrpt::math::TPoint3D clickedPt{0, 0, 0};

		/// Set from GLFW input callbacks; used to raise the frame rate while
		/// the user interacts with the window.
		std::atomic_bool gotInputEvents = false;
		bool windowFocused = false;

		/// Smoothed time a frame occupies the GUI thread and the GPU [s]
		double frameCost = 0.02;
		/// GPU time stamp queries: two alternating [begin,end] pairs
		unsigned int gpuQueries[2][2] = {{0, 0}, {0, 0}};
		bool gpuQueriesIssued[2] = {false, false};
		int gpuQueryIdx = 0;
		double lastGpuFrameTime = 0;  //!< [s]

		// Panels visibility:
		bool showWorld = true;
		bool showInspector = true;
		bool showLighting = true;
		bool showMessages = true;
		bool resetLayoutRequested = false;

		// View options (others are in guiOptions_):
		bool showSensorPoses = false;
		bool showSensorFOVs = false;
		bool showCollisionShapes = false;
		float sunIntensity = 1.0f;

		std::string worldFilter;  //!< "World" panel search box

		/// Snapshot of the world objects shown in the panels. Only refreshed
		/// while the simulation thread does not hold the list of objects, so
		/// the GUI thread (which also renders the OpenGL sensors) never waits
		/// for a simulation step.
		struct ObjectsSnapshot
		{
			using List = std::vector<std::pair<std::string, Simulable::Ptr>>;
			List vehicles;
			List blocks;
			List actors;
			List elements;

			struct LightGroup
			{
				std::string label;
				Simulable::Ptr owner;  //!< keeps `visual` alive
				CVisualObject* visual = nullptr;
				std::string group;
			};
			std::vector<LightGroup> lightGroups;
		};
		ObjectsSnapshot objects;
		void refresh_objects_snapshot();

		// Selected object in the "World" panel:
		Simulable::Ptr selected;
		std::string selectedName;
		CVisualObject* selectedVisual = nullptr;
		/// If true, the selected object follows the mouse until clicking:
		bool placingWithMouse = false;

		/// Live camera/depth images, one window per sensor:
		struct SensorPreview
		{
			std::string title;	//!< "vehicle/sensor"
			bool open = true;
			bool visible = false;  //!< Not collapsed nor hidden, last frame
			/// [0]=RGB, [1]=depth. GL textures (0=none yet).
			unsigned int tex[2] = {0, 0};
			int width[2] = {0, 0};
			int height[2] = {0, 0};
		};
		std::map<std::string, SensorPreview> sensorPreviews;

		void select(const std::string& name, const Simulable::Ptr& obj);

		void draw_frame();
		void draw_loading_frame();
		void draw_menu_bar();
		void draw_status_bar();
		void draw_dockspace_and_background();
		void draw_world_panel();
		void draw_inspector_panel();
		void draw_lighting_panel();
		void draw_messages_panel();
		void draw_sensor_previews();

		/// With the world file options; an empty file name keeps theirs:
		void start_video_recording(const std::string& outputFile);
		void stop_video_recording();

		void handle_mouse_operations();

		/// Custom panels (see add_gui_panel()). Only accessed from the GUI thread.
		struct UserPanel
		{
			gui::WindowDescription desc;
			/// Unique ImGui ID: the title, plus a suffix for repeated titles.
			/// Stable across runs, so the saved layout applies.
			std::string id;
			bool open = true;
			std::map<std::string, bool> checkStates;  //!< By widget id
		};
		std::vector<UserPanel> userPanels;
		std::function<void(const gui::MouseState&)> mouseCallback;
		void draw_user_panels();

		/// False if the preview exists but is not visible, so the image
		/// does not need to be prepared.
		bool preview_needs_update(const std::string& previewName, int slot) const;
		void update_preview_texture(
			const std::string& previewName, int slot, const mrpt::img::CImage& im,
			bool startVisible);
		void free_preview_textures();

		/// Drops the sensor previews and the selection of a removed entity.
		void forget_entity(const std::string& name);

	   private:
		World& parent_;

		unsigned int dockspaceId_ = 0;
		unsigned int dockLeftTopId_ = 0;
		unsigned int dockLeftMiddleId_ = 0;
		unsigned int dockLeftBottomId_ = 0;
		unsigned int dockRightId_ = 0;

		void build_default_layout();
		void show_performance_tooltip();
		/// Docks a window in the right column, unless it has saved settings.
		void dock_new_window_right(const std::string& title);
	};
	GUI gui_{*this};  //!< gui state

	/** 3D scene with all visual objects (vehicles, obstacles, markers, etc.)
	 *  \sa worldPhysical_
	 */
	mrpt::viz::Scene::Ptr worldVisual_ = mrpt::viz::Scene::Create();

	/** 3D scene with all physically observable objects: we will use this
	 * scene as input to simulated sensors like cameras, where we don't wont
	 * to see visualization marks, etc.
	 * \sa world_visual_
	 */
	mrpt::viz::Scene worldPhysical_;
	std::recursive_mutex worldPhysicalMtx_;

	/// World coordinates offset for rendering. Useful mainly to keep numerical accuracy
	/// in the OpenGL pipeline (using "floats") when using UTM world coordinates.
	/// All coordinates to be send to OpenGL must **add** this number.
	/// It is automatically set via calling worldRenderOffsetPropose()
	/// and must be retrieved via worldRenderOffset()
	std::optional<mrpt::math::TVector3D> worldRenderOffset_;

	/// Updated in internal_one_step()
	std::map<std::string, mrpt::math::TPose3D> copy_of_objects_dynstate_pose_;
	std::map<std::string, mrpt::math::TTwist2D> copy_of_objects_dynstate_twist_;
	std::set<std::string> copy_of_objects_had_collision_;

	/// See sensor_has_to_create_egl_context()
	bool eglContextCreated_ = false;

	mutable std::mutex perfStatsMtx_;
	PerformanceStats perfStatsCurrent_;
	PerformanceStats perfStatsLast_;
	std::optional<double> perfWindowStartSim_;
	std::optional<double> perfWindowStartWall_;
	double perfSensorTimeInStep_ = 0;  //!< CPU-side sensors, current step
	void internalUpdatePerformanceStats(double physicsTime, double sensorsWaitTime);

	std::map<size_t, std::function<void(double)>> postStepCallbacks_;
	size_t postStepCallbacksLastId_ = 0;
	std::recursive_mutex postStepCallbacksMtx_;
	double copy_of_objects_dynstate_time_ = 0;
	/// Stores the current pose, velocity and collision flag of `obj` in the
	/// copies above
	void internalCopyObjectState(const std::string& name, const Simulable& obj);
	mutable std::recursive_mutex copy_of_objects_dynstate_mtx_;

	/// Objects whose collision flag get_pose has reported, to be reset in the
	/// next time step. Protected by copy_of_objects_dynstate_mtx_.
	std::set<std::string> reset_collision_flags_;

	void internal_gui_on_observation(const Simulable& veh, const mrpt::obs::CObservation::Ptr& obs);
	void internal_gui_on_observation_3Dscan(
		const Simulable& veh, const std::shared_ptr<mrpt::obs::CObservation3DRangeScan>& obs);
	void internal_gui_on_observation_image(
		const Simulable& veh, const std::shared_ptr<mrpt::obs::CObservationImage>& obs);

	/** Looks up, among veh's sensors, the one with the given sensorLabel
	 * (nullptr if not found). */
	static const SensorBase* internal_gui_find_sensor(
		const Simulable& veh, const std::string& sensorLabel);

	/** Changes the light source direction from azimuth and elevation angles (in
	 * radians) */
	void setLightDirectionFromAzimuthElevation(const float azimuth, const float elevation);

	/** Scales the diffuse and specular intensities of the directional light
	 * (from the world XML options) by the given factor. */
	void setLightIntensityFactor(const float factor);

	/** Changes the ambient light intensity (both viewports). */
	void setLightAmbient(const float ambient);

	/// Applies lightOptions_ to the visual and physical world viewports.
	void applyLightOptions();

	/** Turns on or off the point and spot lights from the world XML <lights>
	 * tag (both viewports). */
	void setPointAndSpotLightsEnabled(bool enabled);
	bool pointAndSpotLightsEnabled_ = true;

	/// The point and spot lights from the world XML, in rendering coordinates.
	std::vector<mrpt::viz::TLight> pointAndSpotLightsForRendering() const;

	/** @} */  // end GUI stuff

	mrpt::system::CTimeLogger timlogger_{true /*enabled*/, "mvsim::World"};
	mrpt::system::CTicTac timer_iteration_;

	void process_load_walls(const rapidxml::xml_node<char>& node);
	void insertBlock(const Block::Ptr& block);

	struct XmlParserContext
	{
		XmlParserContext(const rapidxml::xml_node<char>* n, const std::string& basePath)
			: node(n), currentBasePath(basePath)
		{
		}

		const rapidxml::xml_node<char>* node = nullptr;
		const std::string currentBasePath;
	};

	/// This will parse a main XML file, or its included
	void internal_recursive_parse_XML(const XmlParserContext& ctx);

	using xml_tag_parser_function_t = std::function<void(const XmlParserContext&)>;

	std::map<std::string, xml_tag_parser_function_t> xmlParsers_;

	void register_standard_xml_tag_parsers();

	void register_tag_parser(const std::string& xmlTagName, const xml_tag_parser_function_t& f)
	{
		xmlParsers_.emplace(xmlTagName, f);
	}
	void register_tag_parser(
		const std::string& xmlTagName, void (World::*f)(const XmlParserContext& ctx))
	{
		xmlParsers_.emplace(
			xmlTagName, [this, f](const XmlParserContext& ctx) { (this->*f)(ctx); });
	}

	// ======== XML parser tags ========
	void parse_tag_element(const XmlParserContext& ctx);  //!< `<element>`
	void parse_tag_vehicle(const XmlParserContext& ctx);  //!< `<vehicle>`
	/** <vehicle:class> */
	void parse_tag_vehicle_class(const XmlParserContext& ctx);
	void parse_tag_sensor(const XmlParserContext& ctx);	 //!<  `<sensor>`
	void parse_tag_block(const XmlParserContext& ctx);
	void parse_tag_block_class(const XmlParserContext& ctx);
	void parse_tag_gui(const XmlParserContext& ctx);
	void parse_tag_lights(const XmlParserContext& ctx);
	void parse_tag_video_recording(const XmlParserContext& ctx);
	void parse_tag_georeference(const XmlParserContext& ctx);
	void parse_tag_walls(const XmlParserContext& ctx);
	void parse_tag_include(const XmlParserContext& ctx);
	void parse_tag_variable(const XmlParserContext& ctx);
	void parse_tag_for(const XmlParserContext& ctx);
	void parse_tag_if(const XmlParserContext& ctx);
	void parse_tag_marker(const XmlParserContext& ctx);
	void parse_tag_joint(const XmlParserContext& ctx);	//!< `<joint>`
	void parse_tag_actor(const XmlParserContext& ctx);
	void parse_tag_actor_class(const XmlParserContext& ctx);
	void parse_tag_remote_resources(const XmlParserContext& ctx);  //!< `<remote_resources>`
	void parse_tag_random_seed(const XmlParserContext& ctx);  //!< `<random_seed>`

	// ======== end of XML parser tags ========

	mutable RemoteResourcesManager remoteResources_;

	struct TextureCacheEntry
	{
		mrpt::img::CImage image;
		std::filesystem::file_time_type modified;
		std::uintmax_t size = 0;
	};
	/** Images loaded by getTextureImage(), by their canonical file path */
	mutable std::map<std::string, TextureCacheEntry> textureCache_;
	/** Transformed images, by canonical file path and transformation name:
	 * (source image, result) */
	mutable std::map<std::string, std::pair<mrpt::img::CImage, mrpt::img::CImage>>
		transformedTextureCache_;
	mutable std::mutex textureCacheMtx_;

	void internalOnObservation(const Simulable& veh, const mrpt::obs::CObservation::Ptr& obs);

	void internalPostSimulStepForRawlog();
	void internalPostSimulStepForTrajectory();

	std::mutex rawlog_io_mtx_;
	std::map<std::string, std::shared_ptr<mrpt::io::CCompressedOutputStream>> rawlog_io_per_veh_;
	std::optional<double> rawlog_last_odom_time_;

	std::mutex gt_io_mtx_;
	std::map<std::string, std::fstream> gt_io_per_veh_;
	std::optional<double> gt_last_time_;

	// ============ Elevation Field Collision artifacts ==============
	struct TFixturePtr
	{
		TFixturePtr() = default;
		b2Fixture* fixture = nullptr;
	};
	struct TInfoPerCollidableobj
	{
		TInfoPerCollidableobj() = default;

		mrpt::poses::CPose3D pose;
		b2Body* collide_body = nullptr;
		double representativeHeight = 0.01;
		double maxWorkableStepHeight = 0.10;
		double speed = .0;
		mrpt::math::TPolygon2D contour;
		/// Ground height under each contour point, above the wheels plane [m]
		std::vector<float> contour_heights;
		std::vector<TFixturePtr> collide_fixtures;
	};
	std::vector<std::optional<TInfoPerCollidableobj>> obstacles_for_each_obj_;
	// ============ end of elevation field collision =================

	// Services:
	void internal_advertiseServices();	// called from connectToServer()

#if MVSIM_HAS_ZMQ && MVSIM_HAS_PROTOBUF

	mvsim_msgs::SrvSetPoseAnswer srv_set_pose(const mvsim_msgs::SrvSetPose& req);
	mvsim_msgs::SrvGetPoseAnswer srv_get_pose(const mvsim_msgs::SrvGetPose& req);
	mvsim_msgs::SrvSetControllerTwistAnswer srv_set_controller_twist(
		const mvsim_msgs::SrvSetControllerTwist& req);
	mvsim_msgs::SrvShutdownAnswer srv_shutdown(const mvsim_msgs::SrvShutdown& req);
	mvsim_msgs::SrvSetLightStateAnswer srv_set_light_state(const mvsim_msgs::SrvSetLightState& req);
	mvsim_msgs::SrvGetLightStateAnswer srv_get_light_state(const mvsim_msgs::SrvGetLightState& req);
	mvsim_msgs::SrvSpawnObjectsAnswer srv_spawn_objects(const mvsim_msgs::SrvSpawnObjects& req);
	mvsim_msgs::SrvInsertEntitiesAnswer srv_insert_entities(
		const mvsim_msgs::SrvInsertEntities& req);
	mvsim_msgs::SrvRemoveEntitiesAnswer srv_remove_entities(
		const mvsim_msgs::SrvRemoveEntities& req);
	mvsim_msgs::SrvRemoveObjectsAnswer srv_remove_objects(const mvsim_msgs::SrvRemoveObjects& req);
	mvsim_msgs::SrvGetAllPosesAnswer srv_get_all_poses(const mvsim_msgs::SrvGetAllPoses& req);
	mvsim_msgs::SrvStartVideoRecordingAnswer srv_start_video_recording(
		const mvsim_msgs::SrvStartVideoRecording& req);
	mvsim_msgs::SrvStopVideoRecordingAnswer srv_stop_video_recording(
		const mvsim_msgs::SrvStopVideoRecording& req);
	mvsim_msgs::SrvGetVideoRecordingStatusAnswer srv_get_video_recording_status(
		const mvsim_msgs::SrvGetVideoRecordingStatus& req);
	mvsim_msgs::SrvSetPoseTwistAnswer srv_set_pose_twist(const mvsim_msgs::SrvSetPoseTwist& req);
	mvsim_msgs::SrvGetSimulationStateAnswer srv_get_simulation_state(
		const mvsim_msgs::SrvGetSimulationState& req);
	mvsim_msgs::SrvSetSimulationStateAnswer srv_set_simulation_state(
		const mvsim_msgs::SrvSetSimulationState& req);
	mvsim_msgs::SrvStepSimulationAnswer srv_step_simulation(
		const mvsim_msgs::SrvStepSimulation& req);
#endif
};
}  // namespace mvsim
