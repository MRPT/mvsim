/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <mrpt/core/format.h>
#include <mrpt/viz/Viewport.h>
#include <mvsim/Sensors/CameraSensor.h>
#include <mvsim/Sensors/DepthCameraSensor.h>
#include <mvsim/Sensors/GNSS.h>
#include <mvsim/Sensors/IMU.h>
#include <mvsim/Sensors/LaserScanner.h>
#include <mvsim/Sensors/Lidar3D.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>

#include <map>
#include <rapidxml.hpp>
#include <rapidxml_print.hpp>
#include <rapidxml_utils.hpp>
#include <sstream>	// std::stringstream
#include <string>

#include "parse_utils.h"
#include "xml_utils.h"

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
#include <mvsim/mvsim-msgs/GenericObservation.pb.h>
#include <mvsim/mvsim-msgs/ObservationLidar2D.pb.h>
#endif

using namespace mvsim;

TClassFactory_sensors mvsim::classFactory_sensors;

// Explicit registration calls seem to be one (the unique?) way to assure
// registration takes place:
void register_all_sensors()
{
	static bool done = false;
	if (done)
		return;
	else
		done = true;

	REGISTER_SENSOR("laser", LaserScanner)
	REGISTER_SENSOR("rgbd_camera", DepthCameraSensor)
	REGISTER_SENSOR("camera", CameraSensor)
	REGISTER_SENSOR("lidar3d", Lidar3D)
	REGISTER_SENSOR("imu", IMU)
	REGISTER_SENSOR("gnss", GNSS)
}

static auto gAllSensorsOriginViz = mrpt::viz::CSetOfObjects::Create();
static auto gAllSensorsFOVViz = mrpt::viz::CSetOfObjects::Create();
static std::mutex gAllSensorVizMtx;

mrpt::viz::CSetOfObjects::Ptr SensorBase::GetAllSensorsOriginViz()
{
	auto lck = mrpt::lockHelper(gAllSensorVizMtx);
	return gAllSensorsOriginViz;
}

mrpt::viz::CSetOfObjects::Ptr SensorBase::GetAllSensorsFOVViz()
{
	auto lck = mrpt::lockHelper(gAllSensorVizMtx);
	return gAllSensorsFOVViz;
}

void SensorBase::RegisterSensorFOVViz(const mrpt::viz::CSetOfObjects::Ptr& o)
{
	auto lck = mrpt::lockHelper(gAllSensorVizMtx);
	gAllSensorsFOVViz->insert(o);
}
void SensorBase::RegisterSensorOriginViz(const mrpt::viz::CSetOfObjects::Ptr& o)
{
	auto lck = mrpt::lockHelper(gAllSensorVizMtx);
	gAllSensorsOriginViz->insert(o);
}

SensorBase::SensorBase(Simulable& vehicle)
	: CVisualObject(vehicle.getSimulableWorldObject()),
	  Simulable(vehicle.getSimulableWorldObject()),
	  vehicle_(vehicle)
{
}

SensorBase::~SensorBase() = default;

SensorBase::Ptr SensorBase::factory(Simulable& parent, const rapidxml::xml_node<char>* root)
{
	register_all_sensors();

	using namespace std;
	using namespace rapidxml;

	if (!root) throw runtime_error("[SensorBase::factory] XML node is nullptr");
	if (0 != strcmp(root->name(), "sensor"))
		throw runtime_error(mrpt::format(
			"[SensorBase::factory] XML root element is '%s' ('sensor' "
			"expected)",
			root->name()));

	// Get "class" attrib:
	const xml_attribute<>* sensor_class = root->first_attribute("class");
	if (!sensor_class || !sensor_class->value())
		throw runtime_error(
			"[VehicleBase::factory] Missing mandatory attribute 'class' in "
			"node <sensor>");

	const string sName = string(sensor_class->value());

	// Class factory:
	auto we = classFactory_sensors.create(sName, parent, root);

	if (!we)
		throw runtime_error(
			mrpt::format("[SensorBase::factory] Unknown sensor type '%s'", root->name()));

	// parse the optional visual model:
	we->parseVisual(*root);

	return we;
}

bool SensorBase::parseSensorPublish(
	const rapidxml::xml_node<char>* node, const std::map<std::string, std::string>& varValues)
{
	MRPT_START

	if (node == nullptr) return false;

	// Parse XML params:
	{
		TParameterDefinitions params;
		params["publish_topic"] = TParamEntry("%s", &publishTopic_);

		parse_xmlnode_children_as_param(*node, params, varValues);
	}

	// Parse the "enabled" attribute:
	{
		bool publishEnabled = true;
		TParameterDefinitions auxPar;
		auxPar["enabled"] = TParamEntry("%bool", &publishEnabled);
		parse_xmlnode_attribs(*node, auxPar, varValues);

		// Reset publish topic if enabled==false
		if (!publishEnabled) publishTopic_.clear();
	}

	return true;
	MRPT_END
}

void SensorBase::reportNewObservation(
	const std::shared_ptr<mrpt::obs::CObservation>& obs, const TSimulContext& context)
{
	if (!obs)
	{
		return;
	}
	// Notify the world:
	world_->dispatchOnObservation(vehicle_, obs);

	// Publish:
#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
	if (!publishTopic_.empty())
	{
		mvsim_msgs::GenericObservation msg;
		msg.set_unixtimestamp(mrpt::Clock::toDouble(obs->timestamp));
		msg.set_sourceobjectid(vehicle_.getName());

		std::vector<uint8_t> serializedData;
		mrpt::serialization::ObjectToOctetVector(obs.get(), serializedData);

		msg.set_mrptserializedobservation(serializedData.data(), serializedData.size());

		context.world->commsClient().publishTopic(publishTopic_, msg);
	}
#endif
}

void SensorBase::reportNewObservation_lidar_2d(
	const std::shared_ptr<mrpt::obs::CObservation2DRangeScan>& obs, const TSimulContext& context)
{
	using namespace std::string_literals;

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
	if (publishTopic_.empty())
	{
		return;
	}
	mvsim_msgs::ObservationLidar2D msg;
	msg.set_unixtimestamp(mrpt::Clock::toDouble(obs->timestamp));
	msg.set_sourceobjectid(vehicle_.getName());

	msg.set_aperture(obs->aperture);
	for (size_t i = 0; i < obs->getScanSize(); i++)
	{
		msg.add_scanranges(obs->getScanRange(i));
		msg.add_validranges(obs->getScanRangeValidity(i));
	}

	msg.set_ccw(obs->rightToLeft);
	msg.set_maxrange(obs->maxRange);

	const auto& p = obs->sensorPose;
	auto sp = msg.mutable_sensorpose();
	sp->set_x(p.x());
	sp->set_y(p.y());
	sp->set_z(p.z());
	sp->set_yaw(p.yaw());
	sp->set_pitch(p.pitch());
	sp->set_roll(p.roll());

	context.world->commsClient().publishTopic(publishTopic_ + "_scan"s, msg);
#endif
}

void SensorBase::registerOnServer(mvsim::Client& c)
{
	// Default base stuff:
	Simulable::registerOnServer(c);

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
	// Topic:
	if (!publishTopic_.empty()) c.advertiseTopic<mvsim_msgs::GenericObservation>(publishTopic_);
#endif
}

void SensorBase::loadConfigFrom(const rapidxml::xml_node<char>* root)
{
	// Attribs:
	TParameterDefinitions attribs;
	attribs["name"] = TParamEntry("%s", &name_);
	parse_xmlnode_attribs(*root, attribs, {}, "[SensorBase]");

	varValues_ = world_->user_defined_variables();
	varValues_["NAME"] = name_;
	varValues_["PARENT_NAME"] = vehicle_.getName();

	// Parse common sensor XML params:
	this->parseSensorPublish(root->first_node("publish"), varValues_);

	TParameterDefinitions params;
	params["sensor_period"] = TParamEntry("%lf", &sensor_period_);
	params["preview_win_visible"] = TParamEntry("%bool", &previewWinVisible_);
	params["preview_depth"] = TParamEntry("%bool", &previewDepth_);

	// Parse XML params:
	parse_xmlnode_children_as_param(*root, params, varValues_);
}

void SensorBase::make_sure_we_have_a_name(const std::string& prefix)
{
	if (!name_.empty())
	{
		return;
	}
	// Sensors on a vehicle are numbered from 1; standalone ones (sharing one
	// host) from 0, so a single unnamed standalone sensor keeps its usual name.
	const TListSensors* siblings = nullptr;
	size_t nextIdx = 0;
	if (auto v = dynamic_cast<VehicleBase*>(&vehicle_); v)
	{
		siblings = &v->getSensors();
		nextIdx = siblings->size() + 1;
	}
	else if (auto b = dynamic_cast<DummyInvisibleBlock*>(&vehicle_); b)
	{
		siblings = &b->getSensors();
		nextIdx = siblings->size();
	}

	// Skip names already taken, so names (and noise seeds) are distinct:
	const auto isTaken = [siblings](const std::string& name)
	{
		if (!siblings)
		{
			return false;
		}
		for (const auto& s : *siblings)
		{
			if (s && s->getName() == name)
			{
				return true;
			}
		}
		return false;
	};
	do
	{
		name_ = mrpt::format("%s%u", prefix.c_str(), static_cast<unsigned int>(nextIdx++));
	} while (isTaken(name_));
}

void SensorBase::assertNameIsUnique(const std::vector<Ptr>& siblings) const
{
	for (const auto& s : siblings)
	{
		ASSERTMSG_(
			!s || s.get() == this || s->getName() != getName(),
			mrpt::format(
				"Duplicated sensor name '%s' in '%s': sensor names must be unique.",
				getName().c_str(), vehicle().getName().c_str()));
	}
}

uint32_t SensorBase::noiseSeed() const
{
	const World* w = world();
	if (!w)
	{
		return 0;
	}
	return w->noiseSeedFor(vehicle().getName() + "/" + getName()).value_or(0);
}

bool SensorBase::seedNoiseGenerator(mrpt::random::CRandomGenerator& rng) const
{
	const World* w = world();
	if (!w || !w->random_seed())
	{
		return false;
	}
	rng.randomize(noiseSeed());
	return true;
}

bool SensorBase::should_simulate_sensor(const TSimulContext& context)
{
	// to fix edge cases with sensor period a multiple of simulation timestep:
	const double timeEpsilon = 1e-6;

	if (context.simul_time < sensor_last_timestamp_ + sensor_period_ - timeEpsilon)
	{
		return false;
	}

	if ((context.simul_time - sensor_last_timestamp_) >= 2 * sensor_period_)
	{
		std::cout << "[mvsim::SensorBase] WARNING: "
					 "At least one sensor sample has been lost due to too coarse "
					 "discrete time steps. sensor_period="
				  << sensor_period_ << " [s], (simul_time - sensor_last_timestamp)="
				  << (context.simul_time - sensor_last_timestamp_) << " [s]." << std::endl;
	}

	// Keep the sampling phase, so the mean rate is exact with time steps that are not a divisor
	// of the period (e.g. the shorter last step of a run_simulation() call). Restart it if a
	// whole period was missed (e.g. a first sample long after time 0).
	const double next = sensor_last_timestamp_ + sensor_period_;
	sensor_last_timestamp_ =
		(context.simul_time - next >= sensor_period_ - timeEpsilon) ? context.simul_time : next;

	return true;
}

ViewportShadowSettingsGuard::ViewportShadowSettingsGuard(mrpt::viz::Viewport& viewport)
	: viewport_(viewport),
	  shadowsEnabled_(viewport.isShadowCastingEnabled()),
	  shadowCascades_(viewport.lightParameters().shadow_cascades),
	  shadowMaxDistance_(viewport.lightParameters().shadow_max_distance)
#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
	  ,
	  irradianceVolume_(viewport.lightParameters().irradiance_volume)
#endif
{
}

ViewportShadowSettingsGuard::~ViewportShadowSettingsGuard()
{
	viewport_.enableShadowCasting(shadowsEnabled_);
	viewport_.lightParameters().shadow_cascades = shadowCascades_;
	viewport_.lightParameters().shadow_max_distance = shadowMaxDistance_;
#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
	viewport_.lightParameters().irradiance_volume = irradianceVolume_;
#endif
}

void ViewportShadowSettingsGuard::useCameraSensorSettings(const World& world)
{
	auto& lp = viewport_.lightParameters();
	lp.shadow_cascades = static_cast<uint8_t>(world.sensor_shadow_cascades());
	lp.shadow_max_distance = world.sensor_shadow_max_distance();
#if defined(MRPT_VIZ_HAS_IRRADIANCE_VOLUME)
	lp.irradiance_volume = world.irradianceVolume();
#endif
}
