/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/obs/obs_frwds.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/random/RandomGenerators.h>
#include <mrpt/viz/viz_frwds.h>
#include <mvsim/ClassFactory.h>
#include <mvsim/Simulable.h>
#include <mvsim/VisualObject.h>

#include <atomic>
#include <cstdint>
#include <memory>
#include <vector>

namespace mvsim
{
class Simulable;

/** @addtogroup sensors_module  Sensor simulation module
 * \ingroup mvsim_simulator_module
 */

/**
 * @brief Virtual base class for all sensors.
 *
 * \ingroup sensors_module
 */
class SensorBase : public CVisualObject, public Simulable
{
   public:
	using Ptr = std::shared_ptr<SensorBase>;

	/** Ctor takes a ref to the vehicle to which the sensor is attached. */
	SensorBase(Simulable& vehicle);
	virtual ~SensorBase();

	/** Class factory: Creates a sensor from XML description of type "<sensor
	 * class='CLASS_NAME'>...</sensor>".  */
	static SensorBase::Ptr factory(Simulable& parent, const rapidxml::xml_node<char>* xml_node);

	/** Loads the parameters common to all sensors. Should be overriden, and
	 * they call to this base method. */
	virtual void loadConfigFrom(const rapidxml::xml_node<char>* root);

	void registerOnServer(mvsim::Client& c) override;

	virtual void simulateOn3DScene([[maybe_unused]] mrpt::viz::Scene& gl_scene) {}

	// Get all sensors visuals API:
	static std::shared_ptr<mrpt::viz::CSetOfObjects> GetAllSensorsOriginViz();

	static std::shared_ptr<mrpt::viz::CSetOfObjects> GetAllSensorsFOVViz();
	static void RegisterSensorFOVViz(const std::shared_ptr<mrpt::viz::CSetOfObjects>& o);
	static void RegisterSensorOriginViz(const std::shared_ptr<mrpt::viz::CSetOfObjects>& o);

	double sensor_period() const { return sensor_period_; }

	/** Simulation time of the next sensor reading. Thread-safe. */
	double next_sensor_time() const { return sensor_last_timestamp_ + sensor_period_; }

	/** Whether this sensor is simulated by rendering the 3D scene with
	 * OpenGL, in the GUI thread (or the headless rendering thread). */
	virtual bool rendersWithOpenGL() const { return false; }

	/** Whether the sensor preview subwindow (for sensors with a GUI
	 * image/point-cloud preview, e.g. cameras) should start opened (true,
	 * default) or minimized (false). See XML tag "preview_win_visible". */
	bool previewWinVisible() const { return previewWinVisible_; }

	/** Whether to show the depth image preview of RGBD sensors (default: true).
	 * See XML tag "preview_depth". */
	bool previewDepth() const { return previewDepth_; }

	/** The vehicle this sensor is attached to */
	Simulable& vehicle() { return vehicle_; }
	const Simulable& vehicle() const { return vehicle_; }

	/** Throws if another sensor of the same host already has this name, since
	 * names identify the observations (and seed the sensor noise). */
	void assertNameIsUnique(const std::vector<Ptr>& siblings) const;

   protected:
	/** Should be called within each derived class simul_post_timestep() method
	 *  to update sensor_last_timestamp_ and check if the sensor should be
	 * simulated now, given the current simulation time, and the sensor rate in
	 * sensor_period_.
	 *
	 * \return true if it is now time to simulate a new sensor reading,
	 *         false otherwise.
	 */
	bool should_simulate_sensor(const TSimulContext& context);

	/** Seeds \a rng with a seed specific to this sensor (from its vehicle and
	 * sensor names), derived from the world `<random_seed>`, so its noise is
	 * reproducible. Returns false, leaving \a rng untouched, if the world file
	 * does not set `<random_seed>`. */
	bool seedNoiseGenerator(mrpt::random::CRandomGenerator& rng) const;

	/** The seed of this sensor (see seedNoiseGenerator()), or 0 if the world
	 * file does not set `<random_seed>`. */
	uint32_t noiseSeed() const;

	Simulable& vehicle_;  //!< The vehicle this sensor is attached to

	World* world() { return vehicle_.getSimulableWorldObject(); }
	const World* world() const { return vehicle_.getSimulableWorldObject(); }

	/** Generate one sensor reading every this period [s] (Default = 0.1) */
	double sensor_period_ = 0.1;

	/** The nominal time of the last sensor reading (it keeps the sampling phase, so it may be
	 * up to one time step before the reading). See sensor_period_.
	 * Atomic, since the GUI thread reads it, see next_sensor_time(). */
	std::atomic<double> sensor_last_timestamp_ = 0;

	/** Publish to MVSIM ZMQ topic stream, if not empty (default) */
	std::string publishTopic_;

	/// Filled in by SensorBase::loadConfigFrom()
	std::map<std::string, std::string> varValues_;

	/** Whether the sensor GUI preview subwindow starts opened or minimized.
	 * See previewWinVisible() */
	bool previewWinVisible_ = true;

	/** See previewDepth() */
	bool previewDepth_ = true;

	bool parseSensorPublish(
		const rapidxml::xml_node<char>* node, const std::map<std::string, std::string>& varValues);

	void reportNewObservation(
		const std::shared_ptr<mrpt::obs::CObservation>& obs, const TSimulContext& context);

	void reportNewObservation_lidar_2d(
		const std::shared_ptr<mrpt::obs::CObservation2DRangeScan>& obs,
		const TSimulContext& context);

	/// Assign a sensible default name/sensor label if none is provided:
	void make_sure_we_have_a_name(const std::string& prefix);
};

/** Restores the viewport shadow settings (enabled, number of cascades, maximum
 * distance) and its precomputed indirect light on scope exit, so temporary
 * per-sensor changes never leak to other views.
 */
class ViewportShadowSettingsGuard
{
   public:
	explicit ViewportShadowSettingsGuard(mrpt::viz::Viewport& viewport);
	~ViewportShadowSettingsGuard();

	ViewportShadowSettingsGuard(const ViewportShadowSettingsGuard&) = delete;
	ViewportShadowSettingsGuard& operator=(const ViewportShadowSettingsGuard&) = delete;

	/** Sets the shadow options of the world for camera sensors, e.g. with fewer
	 * cascades than the GUI view, for speed, and the precomputed indirect light. */
	void useCameraSensorSettings(const World& world);

   private:
	mrpt::viz::Viewport& viewport_;
	bool shadowsEnabled_;
	uint8_t shadowCascades_;
	float shadowMaxDistance_;
#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
	mrpt::viz::CIrradianceVolume::ConstPtr irradianceVolume_;
#endif
};

using TListSensors = std::vector<SensorBase::Ptr>;

// Class factory:
using TClassFactory_sensors = ClassFactory<SensorBase, Simulable&, const rapidxml::xml_node<char>*>;

extern TClassFactory_sensors classFactory_sensors;

#define DECLARES_REGISTER_SENSOR(CLASS_NAME) \
	DECLARES_REGISTER_CLASS2(CLASS_NAME, SensorBase, Simulable&, const rapidxml::xml_node<char>*)

#define REGISTER_SENSOR(TEXTUAL_NAME, CLASS_NAME) \
	REGISTER_CLASS2(TClassFactory_sensors, classFactory_sensors, TEXTUAL_NAME, CLASS_NAME)
}  // namespace mvsim
