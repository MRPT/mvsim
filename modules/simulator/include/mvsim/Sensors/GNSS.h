/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#pragma once

#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/poses/CPose3D.h>
#include <mrpt/random.h>
#include <mvsim/Sensors/SensorBase.h>

#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace mvsim
{
/** A Global Navigation Satellite System (GNSS) sensor (GPS).
 *
 * XML parameters: `horizontal_std_noise`, `vertical_std_noise` [m], and
 * `fix_type` (`no_fix`, `single`, `dgps` (default), `rtk_float`,
 * `rtk_fixed`).
 *
 * Optional degradation events, in simulation time, for robustness tests:
 * \code
 * <event start="10" end="20" fix_type="rtk_float" horizontal_std_noise="0.5" />
 * <event start="30" end="35" outage="true" />       <!-- no data at all -->
 * <event start="40" end="45" fix_type="no_fix" />   <!-- data without fix -->
 * <event start="50" end="60" offset="2.0 -1.0 0" /> <!-- ENU position jump [m] -->
 * \endcode
 *
 * An event with an offset and no other change keeps the fix type and the
 * reported covariance: with `rtk_fixed`, a "false fix" meters off.
 *
 * Optional time-correlated error, added to the white noise: a first-order
 * Gauss-Markov process per ENU axis, with stationary sigmas
 * `correlated_horizontal_std` and `correlated_vertical_std` [m] (0, the
 * default: disabled) and time constant `correlated_time_constant` [s]. Events
 * may change its sigmas too. The reported covariance is that of the white
 * plus the correlated error.
 *
 * A `<sky_visibility>` tag (quality from the visible fraction of the sky at
 * each reading, from ray casting; world objects may let part of the signal
 * through, see Simulable::gnssTransmission()) is parsed here, but only
 * mvsim-dataset-gen uses it.
 *
 * \sa See the property `gps_no_coverage` in `property_region` world elements.
 *
 * \ingroup sensors_module
 */
class GNSS : public SensorBase
{
	DECLARES_REGISTER_SENSOR(GNSS)
   public:
	GNSS(Simulable& parent, const rapidxml::xml_node<char>* root);
	virtual ~GNSS();

	// Deleted copy and move operations
	GNSS(const GNSS&) = delete;
	GNSS& operator=(const GNSS&) = delete;
	GNSS(GNSS&&) = delete;
	GNSS& operator=(GNSS&&) = delete;

	// See docs in base class
	virtual void loadConfigFrom(const rapidxml::xml_node<char>* root) override;

	virtual void simul_pre_timestep(const TSimulContext& context) override;
	virtual void simul_post_timestep(const TSimulContext& context) override;

	void registerOnServer(mvsim::Client& c) override;

	/** Quality fields to change: those set replace the values in effect */
	struct QualityChange
	{
		std::optional<mrpt::obs::GnssFixType> fix_type;
		std::optional<double> horizontal_std_noise;
		std::optional<double> vertical_std_noise;
		std::optional<double> correlated_horizontal_std;
		std::optional<double> correlated_vertical_std;
	};

	/** A time interval with modified GNSS quality */
	struct Event : public QualityChange
	{
		double start = 0;  //!< [s] simulation time
		double end = 0;	 //!< [s] simulation time
		bool outage = false;
		mrpt::math::TPoint3D offset = {0, 0, 0};  //!< ENU [m]
	};

	/** A quality level of the sky visibility model */
	struct SkyLevel : public QualityChange
	{
		double min_fraction = 0;  //!< Of the sky directions with no obstacle
	};

	/** Sky visibility model, used by mvsim-dataset-gen only */
	struct SkyVisibility
	{
		bool enabled = false;
		double elevation_mask_deg = 15;	 //!< Directions above it make up the sky
		int rays = 400;
		double max_range = 1000;  //!< [m] Obstacles farther away are ignored
		std::vector<SkyLevel> levels;  //!< In strictly decreasing min_fraction
	};

	/** \name Read-only access to the XML-configured parameters, for exact
	 * (non-simulation) consumers such as the offline dataset generator.
	 * @{ */
	double horizontalStdNoise() const { return horizontal_std_noise_; }
	double verticalStdNoise() const { return vertical_std_noise_; }
	mrpt::obs::GnssFixType fixType() const { return fix_type_; }
	double correlatedHorizontalStd() const { return correlated_horizontal_std_; }
	double correlatedVerticalStd() const { return correlated_vertical_std_; }
	double correlatedTimeConstant() const { return correlated_time_constant_; }
	const std::vector<Event>& events() const { return events_; }
	const SkyVisibility& skyVisibility() const { return sky_visibility_; }
	/** The antenna pose on the vehicle (see IMU::sensorPoseOnVehicle()) */
	mrpt::poses::CPose3D sensorPoseOnVehicle() const { return obs_model_.sensorPose; }
	/** @} */

	/** The XML name of a fix type ("rtk_fixed", etc.) */
	static std::string fixTypeName(mrpt::obs::GnssFixType t);

	/** The quality of the readings at a given time */
	struct Quality
	{
		bool outage = false;  //!< No readings at all
		mrpt::obs::GnssFixType fix_type = mrpt::obs::GnssFixType::DGPS;
		double horizontal_std_noise = 0;  //!< [m]
		double vertical_std_noise = 0;	//!< [m]
		double correlated_horizontal_std = 0;  //!< [m]
		double correlated_vertical_std = 0;	 //!< [m]
		mrpt::math::TPoint3D offset = {0, 0, 0};  //!< ENU [m]

		bool operator==(const Quality& o) const
		{
			return outage == o.outage && fix_type == o.fix_type &&
				   horizontal_std_noise == o.horizontal_std_noise &&
				   vertical_std_noise == o.vertical_std_noise &&
				   correlated_horizontal_std == o.correlated_horizontal_std &&
				   correlated_vertical_std == o.correlated_vertical_std && offset == o.offset;
		}
		bool operator!=(const Quality& o) const { return !(*this == o); }
	};

	/** The sensor defaults, without events */
	Quality nominalQuality() const;

	/** The quality for a visible sky fraction (0 to 1): the sensor defaults
	 * changed by the first sky visibility level whose `min_fraction` is met
	 * (within 1e-9, for rounding), or an outage if none is. */
	Quality skyVisibilityQuality(double fraction) const;

	/** The quality at simulation time `t` [s]: `base` (by default, the
	 * sensor defaults) changed by the events covering `t` in their order (the
	 * offsets add up). An outage in `base` stays. */
	Quality qualityAt(double t) const { return qualityAt(t, nominalQuality()); }
	Quality qualityAt(double t, const Quality& base) const;

	/** The error added to one reading, by component (ENU [m]) */
	struct ReadingError
	{
		Quality quality;  //!< In effect (`outage`: no reading)
		mrpt::math::TPoint3D white = {0, 0, 0};
		mrpt::math::TPoint3D correlated = {0, 0, 0};
		mrpt::math::TPoint3D offset = {0, 0, 0};  //!< From the events

		mrpt::math::TPoint3D total() const { return white + correlated + offset; }
	};

	/** Simulates one reading at simulation time `t` [s] (the clock of the
	 * degradation events), stamped `stamp`, with the vehicle at `vehiclePose`
	 * in the world. `noiseScale` scales the position errors and the event
	 * offsets, but not the reported covariance. `baseQuality` replaces the
	 * sensor defaults (e.g. with skyVisibilityQuality()), before the events.
	 * Returns nullptr if there is no reading: during an outage, in a
	 * `gps_no_coverage` region, or if the world has no `<georeference>`.
	 * If given, `error` gets the quality in effect and the added errors.
	 *
	 * The correlated error state is kept in this object: call it in time
	 * order (going back in time restarts the process). */
	mrpt::obs::CObservationGPS::Ptr simulateReading(
		const mrpt::poses::CPose3D& vehiclePose, double t, const mrpt::Clock::time_point& stamp,
		mrpt::random::CRandomGenerator& rng, double noiseScale = 1.0,
		const std::optional<Quality>& baseQuality = std::nullopt, ReadingError* error = nullptr);

   protected:
	void internalGuiUpdate(
		const mrpt::optional_ref<mrpt::viz::Scene>& viz,
		[[maybe_unused]] const mrpt::optional_ref<mrpt::viz::Scene>& physical,
		[[maybe_unused]] bool childrenOnly) override;

	void notifySimulableSetPose(const mrpt::math::TPose3D& newPose) override;

	mrpt::math::TPose3D getRelativePose() const override { return obs_model_.sensorPose.asTPose(); }
	void setRelativePose(const mrpt::math::TPose3D& p) override
	{
		obs_model_.sensorPose = mrpt::poses::CPose3D(p);
	}

	void internal_simulate_gnss(const TSimulContext& context);

	/** Advances the correlated error to time `t` and returns it for `q`
	 * (zero, with no random draws, if `q` has no correlated error). */
	mrpt::math::TPoint3D correlatedErrorAt(
		double t, const Quality& q, mrpt::random::CRandomGenerator& rng);

	double horizontal_std_noise_ = 2.0;	 //!< [m]
	double vertical_std_noise_ = 4.0;  //!< [m]
	mrpt::obs::GnssFixType fix_type_ = mrpt::obs::GnssFixType::DGPS;
	double correlated_horizontal_std_ = 0;	//!< [m]
	double correlated_vertical_std_ = 0;  //!< [m]
	double correlated_time_constant_ = 60.0;  //!< [s]

	std::vector<Event> events_;
	SkyVisibility sky_visibility_;

	/** The correlated error, sigma times a unit-variance Gauss-Markov
	 * process per ENU axis (so quality changes scale it at once). */
	struct CorrelatedState
	{
		bool initialized = false;
		double t = 0;  //!< [s] of the last update
		mrpt::math::TPoint3D z = {0, 0, 0};
	};
	CorrelatedState correlated_;

	// Store here all default parameters. This obj will be copied as a
	// "pattern" to fill it with actual data.
	mrpt::obs::CObservationGPS obs_model_;

	std::mutex last_obs_cs_;

	/** Last simulated obs */
	mrpt::obs::CObservationGPS::Ptr last_obs_;

	mrpt::viz::CSetOfObjects::Ptr gl_sensor_origin_, gl_sensor_origin_corner_;

	mrpt::random::CRandomGenerator rng_;
	bool noiseSeeded_ = false;
};
}  // namespace mvsim
