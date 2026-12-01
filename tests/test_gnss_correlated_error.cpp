/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

// GNSS sensor: time-correlated (Gauss-Markov) error statistics, readings
// without it as before, and the parsing of the sky visibility levels.

#include <mrpt/obs/CObservationGPS.h>
#include <mrpt/topography/conversions.h>
#include <mvsim/Sensors/GNSS.h>
#include <mvsim/VehicleBase.h>
#include <mvsim/World.h>

#include <cmath>
#include <iostream>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "test_utils.h"

int g_failures = 0;

namespace
{
/** A world with one vehicle carrying a GNSS sensor with the given tags */
std::string worldXml(const std::string& sensorTags)
{
	return R"(
<mvsim_world version="1.0">
  <random_seed>5</random_seed>
  <simul_timestep>0.01</simul_timestep>
  <georeference>
    <latitude>36.0</latitude> <longitude>-2.0</longitude> <height>100.0</height>
  </georeference>
  <vehicle name="r1">
    <dynamics class="differential">
      <l_wheel pos="0  0.3" mass="1.0" width="0.05" diameter="0.20" />
      <r_wheel pos="0 -0.3" mass="1.0" width="0.05" diameter="0.20" />
      <chassis mass="10.0" zmin="0.05" zmax="0.25" />
    </dynamics>
    <init_pose>0 0 0</init_pose>
    <sensor class="gnss" name="gps1">
      <pose_3d>0 0 0 0 0 0</pose_3d>
      <sensor_period>0.1</sensor_period>
      )" + sensorTags +
		   R"(
    </sensor>
  </vehicle>
</mvsim_world>
)";
}

std::shared_ptr<mvsim::GNSS> gnssOf(const mvsim::World& world)
{
	auto g = std::dynamic_pointer_cast<mvsim::GNSS>(
		world.getListOfVehicles().begin()->second->getSensors().at(0));
	ASSERT_(g);
	return g;
}

/** The ENU position of a reading, wrt the georeference */
mrpt::math::TPoint3D enuOf(const mrpt::obs::CObservationGPS& gps)
{
	const auto& gga = gps.getMsgByClass<mrpt::obs::gnss::Message_NMEA_GGA>().fields;
	mrpt::math::TPoint3D enu;
	mrpt::topography::geodeticToENU_WGS84(
		mrpt::topography::TGeodeticCoords(
			gga.latitude_degrees, gga.longitude_degrees, gga.altitude_meters),
		enu, mrpt::topography::TGeodeticCoords(36.0, -2.0, 100.0));
	return enu;
}

/** The reported ENU covariance of a reading */
mrpt::math::CMatrixDouble33 covarianceOf(const mrpt::obs::CObservationGPS& gps)
{
	if (!gps.covariance_enu.has_value())
	{
		throw std::runtime_error("GNSS reading without a covariance");
	}
	return *gps.covariance_enu;
}

bool loads(const std::string& sensorTags)
{
	try
	{
		mvsim::World world;
		world.headless(true);
		world.load_from_XML(worldXml(sensorTags), ".");
		return true;
	}
	catch (const std::exception&)
	{
		return false;
	}
}

// Sample std and autocorrelation of the correlated error, with time steps
// alternating between two values, against the exact first-order
// Gauss-Markov values.
void testStatistics()
{
	const double sigmaH = 2.0;
	const double sigmaV = 3.0;
	const double tau = 10.0;
	mvsim::World world;
	world.headless(true);
	world.load_from_XML(
		worldXml("<horizontal_std_noise>0</horizontal_std_noise>"
				 "<vertical_std_noise>0</vertical_std_noise>"
				 "<correlated_horizontal_std>2.0</correlated_horizontal_std>"
				 "<correlated_vertical_std>3.0</correlated_vertical_std>"
				 "<correlated_time_constant>10.0</correlated_time_constant>"),
		".");
	auto gnss = gnssOf(world);
	mrpt::random::CRandomGenerator rng(1234);

	const double dts[2] = {0.5, 2.0};
	const int n = 100000;
	std::vector<mrpt::math::TPoint3D> err(n);
	double t = 0;
	double maxDiff = 0;
	for (int k = 0; k < n; k++)
	{
		mvsim::GNSS::ReadingError e;
		auto obs = gnss->simulateReading(
			mrpt::poses::CPose3D(), t, mrpt::Clock::now(), rng, 1.0, std::nullopt, &e);
		ASSERT_(obs);
		err[k] = enuOf(*obs);
		maxDiff = std::max(maxDiff, (err[k] - e.correlated).norm());
		EXPECT_TRUE(e.white == mrpt::math::TPoint3D(0, 0, 0));
		if (k == 0)
		{
			// Reported: the stationary sigmas
			EXPECT_NEAR(covarianceOf(*obs)(0, 0), sigmaH * sigmaH, 1e-12);
			EXPECT_NEAR(covarianceOf(*obs)(2, 2), sigmaV * sigmaV, 1e-12);
		}
		t += dts[k % 2];
	}
	EXPECT_LT(maxDiff, 1e-6);

	double varH = 0;
	double varV = 0;
	double cov[2] = {0, 0};	 // lag-one products, by time step
	int nCov[2] = {0, 0};
	for (int k = 0; k < n; k++)
	{
		varH += (err[k].x * err[k].x + err[k].y * err[k].y) / (2 * n);
		varV += err[k].z * err[k].z / n;
		if (k + 1 < n)
		{
			cov[k % 2] += err[k].x * err[k + 1].x + err[k].y * err[k + 1].y;
			nCov[k % 2] += 2;
		}
	}
	std::cout << "Correlated error std: " << std::sqrt(varH) << " (h), " << std::sqrt(varV)
			  << " (v)\n";
	EXPECT_NEAR(std::sqrt(varH), sigmaH, 0.04 * sigmaH);
	EXPECT_NEAR(std::sqrt(varV), sigmaV, 0.04 * sigmaV);
	for (int i = 0; i < 2; i++)
	{
		const double rho = cov[i] / nCov[i] / varH;
		std::cout << "Autocorrelation at dt=" << dts[i] << ": " << rho
				  << " (theory: " << std::exp(-dts[i] / tau) << ")\n";
		EXPECT_NEAR(rho, std::exp(-dts[i] / tau), 0.01);
	}
}

// Without correlated error, each reading draws exactly its three white noise
// values, as it always did, and reports their variance.
void testDisabledIsWhiteNoiseOnly()
{
	mvsim::World world;
	world.headless(true);
	world.load_from_XML(
		worldXml("<horizontal_std_noise>0.5</horizontal_std_noise>"
				 "<vertical_std_noise>0.8</vertical_std_noise>"),
		".");
	auto gnss = gnssOf(world);
	EXPECT_NEAR(gnss->correlatedHorizontalStd(), 0, 0);
	EXPECT_NEAR(gnss->correlatedVerticalStd(), 0, 0);
	EXPECT_TRUE(!gnss->skyVisibility().enabled);

	mrpt::random::CRandomGenerator rng(77);
	mrpt::random::CRandomGenerator ref(77);
	double maxDiff = 0;
	for (int k = 0; k < 50; k++)
	{
		mvsim::GNSS::ReadingError e;
		auto obs = gnss->simulateReading(
			mrpt::poses::CPose3D(), 0.1 * k, mrpt::Clock::now(), rng, 1.0, std::nullopt, &e);
		ASSERT_(obs);
		mrpt::math::TPoint3D expected;
		expected.x = ref.drawGaussian1D(0.0, 0.5);
		expected.y = ref.drawGaussian1D(0.0, 0.5);
		expected.z = ref.drawGaussian1D(0.0, 0.8);
		maxDiff = std::max(maxDiff, (enuOf(*obs) - expected).norm());
		EXPECT_TRUE(e.correlated == mrpt::math::TPoint3D(0, 0, 0));
		EXPECT_NEAR(covarianceOf(*obs)(0, 0), 0.25, 1e-15);
		EXPECT_NEAR(covarianceOf(*obs)(2, 2), 0.64, 1e-15);
	}
	EXPECT_LT(maxDiff, 1e-6);
}

// In the interactive simulator, the error is kept between readings, and
// events change its sigma.
void testSimulatorAndEvents()
{
	mvsim::World world;
	world.headless(true);
	world.load_from_XML(
		worldXml("<horizontal_std_noise>0</horizontal_std_noise>"
				 "<vertical_std_noise>0</vertical_std_noise>"
				 "<correlated_horizontal_std>1.0</correlated_horizontal_std>"
				 "<correlated_vertical_std>1.0</correlated_vertical_std>"
				 "<correlated_time_constant>100</correlated_time_constant>"
				 "<event start=\"1.0\" end=\"2.0\" correlated_horizontal_std=\"0\" "
				 "correlated_vertical_std=\"0\" />"),
		".");
	std::vector<std::pair<double, mrpt::math::TPoint3D>> readings;
	world.registerCallbackOnObservation(
		[&](const mvsim::Simulable&, const mrpt::obs::CObservation::Ptr& o)
		{
			if (auto gps = std::dynamic_pointer_cast<mrpt::obs::CObservationGPS>(o); gps)
			{
				readings.emplace_back(world.get_simul_time(), enuOf(*gps));
			}
		});
	for (int i = 0; i < 300; i++)
	{
		world.run_simulation(0.01);
	}
	EXPECT_GT(readings.size(), 25);
	double maxStep = 0;
	double maxNorm = 0;
	for (size_t i = 0; i < readings.size(); i++)
	{
		const double t = readings[i].first;
		const auto& p = readings[i].second;
		if (t > 1.0 + 1e-6 && t < 2.0 - 1e-6)
		{
			EXPECT_LT(p.norm(), 1e-6);	// no correlated error during the event
			continue;
		}
		maxNorm = std::max(maxNorm, p.norm());
		if (i > 0 && readings[i - 1].first < 1.0 - 1e-6 && t < 1.0 - 1e-6)
		{
			maxStep = std::max(maxStep, (p - readings[i - 1].second).norm());
		}
	}
	// 0.1 s apart with tau = 100 s, consecutive errors differ by ~4.5 cm per axis:
	EXPECT_GT(maxNorm, 0.1);
	EXPECT_LT(maxStep, 0.3);
}

// The error stays correlated across epochs without it (outages, or a zero
// correlated sigma): by exp(-gap / tau) with the error before them.
void testContinuityAcrossGaps()
{
	const double tau = 10.0;
	mvsim::World world;
	world.headless(true);
	world.load_from_XML(
		worldXml("<horizontal_std_noise>0</horizontal_std_noise>"
				 "<vertical_std_noise>0</vertical_std_noise>"
				 "<correlated_horizontal_std>1.0</correlated_horizontal_std>"
				 "<correlated_vertical_std>1.0</correlated_vertical_std>"
				 "<correlated_time_constant>10.0</correlated_time_constant>"),
		".");
	auto gnss = gnssOf(world);
	mrpt::random::CRandomGenerator rng(4321);

	auto outage = gnss->nominalQuality();
	outage.outage = true;
	auto noCorrelated = gnss->nominalQuality();
	noCorrelated.correlated_horizontal_std = 0;
	noCorrelated.correlated_vertical_std = 0;

	const double gap = 5.0;
	const int n = 20000;
	double cov = 0;
	double var = 0;
	double t = 0;
	for (int k = 0; k < n; k++)
	{
		mvsim::GNSS::ReadingError before;
		mvsim::GNSS::ReadingError after;
		gnss->simulateReading(
			mrpt::poses::CPose3D(), t, mrpt::Clock::now(), rng, 1.0, std::nullopt, &before);
		for (int j = 1; j < 10; j++)
		{
			mvsim::GNSS::ReadingError e;
			gnss->simulateReading(
				mrpt::poses::CPose3D(), t + 0.5 * j, mrpt::Clock::now(), rng, 1.0,
				j % 2 ? outage : noCorrelated, &e);
			EXPECT_TRUE(e.correlated == mrpt::math::TPoint3D(0, 0, 0));
		}
		gnss->simulateReading(
			mrpt::poses::CPose3D(), t + gap, mrpt::Clock::now(), rng, 1.0, std::nullopt, &after);
		for (int axis = 0; axis < 3; axis++)
		{
			cov += before.correlated[axis] * after.correlated[axis];
			var += before.correlated[axis] * before.correlated[axis];
		}
		t += gap + 20.0;
	}
	const double rho = cov / var;
	std::cout << "Autocorrelation across a " << gap << " s gap: " << rho
			  << " (theory: " << std::exp(-gap / tau) << ")\n";
	EXPECT_NEAR(rho, std::exp(-gap / tau), 0.02);
}

// An event that scales the correlated sigma scales the same error at once:
// two sensors with the same random draws, one with the event.
void testEventScalesCorrelatedError()
{
	const std::string tags =
		"<horizontal_std_noise>0</horizontal_std_noise>"
		"<vertical_std_noise>0</vertical_std_noise>"
		"<correlated_horizontal_std>1.0</correlated_horizontal_std>"
		"<correlated_vertical_std>2.0</correlated_vertical_std>"
		"<correlated_time_constant>30</correlated_time_constant>";
	mvsim::World worldA;
	worldA.headless(true);
	worldA.load_from_XML(worldXml(tags), ".");
	mvsim::World worldB;
	worldB.headless(true);
	worldB.load_from_XML(
		worldXml(tags + "<event start=\"1\" end=\"2\" correlated_horizontal_std=\"3.0\" />"), ".");
	auto gnssA = gnssOf(worldA);
	auto gnssB = gnssOf(worldB);
	mrpt::random::CRandomGenerator rngA(99);
	mrpt::random::CRandomGenerator rngB(99);
	double maxErr = 0;
	for (int k = 0; k < 30; k++)
	{
		const double t = 0.1 * k;
		mvsim::GNSS::ReadingError a;
		mvsim::GNSS::ReadingError b;
		gnssA->simulateReading(
			mrpt::poses::CPose3D(), t, mrpt::Clock::now(), rngA, 1.0, std::nullopt, &a);
		gnssB->simulateReading(
			mrpt::poses::CPose3D(), t, mrpt::Clock::now(), rngB, 1.0, std::nullopt, &b);
		const double ratio = (t >= 1.0 && t < 2.0) ? 3.0 : 1.0;
		maxErr = std::max(maxErr, std::abs(b.correlated.x - ratio * a.correlated.x));
		maxErr = std::max(maxErr, std::abs(b.correlated.y - ratio * a.correlated.y));
		maxErr = std::max(maxErr, std::abs(b.correlated.z - a.correlated.z));
	}
	EXPECT_LT(maxErr, 1e-12);
}

void testSkyVisibilityParsing()
{
	const std::string sky =
		"<horizontal_std_noise>0.01</horizontal_std_noise>"
		"<vertical_std_noise>0.02</vertical_std_noise>"
		"<fix_type>rtk_fixed</fix_type>"
		"<sky_visibility elevation_mask_deg=\"10\" rays=\"200\">"
		"<level min_fraction=\"0.7\" />"
		"<level min_fraction=\"0.4\" fix_type=\"rtk_float\" horizontal_std_noise=\"0.2\" "
		"correlated_horizontal_std=\"0.1\" />"
		"<level min_fraction=\"0.2\" fix_type=\"single\" horizontal_std_noise=\"2\" "
		"vertical_std_noise=\"4\" />"
		"</sky_visibility>";
	mvsim::World world;
	world.headless(true);
	world.load_from_XML(worldXml(sky), ".");
	auto gnss = gnssOf(world);
	const auto& sv = gnss->skyVisibility();
	EXPECT_TRUE(sv.enabled);
	EXPECT_NEAR(sv.elevation_mask_deg, 10, 0);
	EXPECT_TRUE(sv.rays == 200);
	EXPECT_NEAR(sv.max_range, 1000, 0);
	EXPECT_TRUE(sv.levels.size() == 3);

	using mrpt::obs::GnssFixType;
	EXPECT_TRUE(gnss->skyVisibilityQuality(1.0).fix_type == GnssFixType::RTK_FIXED);
	EXPECT_TRUE(gnss->skyVisibilityQuality(0.7).fix_type == GnssFixType::RTK_FIXED);
	// Rounding below a threshold (the mean of 400 rays under a 0.7 cover):
	EXPECT_TRUE(gnss->skyVisibilityQuality(0.69999999999999474).fix_type == GnssFixType::RTK_FIXED);
	EXPECT_TRUE(gnss->skyVisibilityQuality(0.6999).fix_type == GnssFixType::RTK_FLOAT);
	const auto fl = gnss->skyVisibilityQuality(0.5);
	EXPECT_TRUE(fl.fix_type == GnssFixType::RTK_FLOAT && !fl.outage);
	EXPECT_NEAR(fl.horizontal_std_noise, 0.2, 0);
	EXPECT_NEAR(fl.vertical_std_noise, 0.02, 0);  // the sensor default
	EXPECT_NEAR(fl.correlated_horizontal_std, 0.1, 0);
	EXPECT_TRUE(gnss->skyVisibilityQuality(0.2).fix_type == GnssFixType::AUTONOMOUS);
	EXPECT_TRUE(gnss->skyVisibilityQuality(0.19).outage);

	// Events change the level for the fields they set:
	{
		mvsim::World w2;
		w2.headless(true);
		w2.load_from_XML(
			worldXml(
				sky + "<event start=\"1\" end=\"2\" vertical_std_noise=\"0.5\" />" +
				"<event start=\"3\" end=\"4\" outage=\"true\" />" +
				"<event start=\"5\" end=\"6\" correlated_horizontal_std=\"0.7\" />"),
			".");
		auto g2 = gnssOf(w2);
		const auto q = g2->qualityAt(1.5, g2->skyVisibilityQuality(0.5));
		EXPECT_TRUE(q.fix_type == GnssFixType::RTK_FLOAT);
		EXPECT_NEAR(q.horizontal_std_noise, 0.2, 0);
		EXPECT_NEAR(q.vertical_std_noise, 0.5, 0);
		EXPECT_TRUE(g2->qualityAt(1.5, g2->skyVisibilityQuality(0.1)).outage);
		EXPECT_TRUE(g2->qualityAt(3.5, g2->skyVisibilityQuality(1.0)).outage);
		const auto qc = g2->qualityAt(5.5, g2->skyVisibilityQuality(0.5));
		EXPECT_TRUE(qc.fix_type == GnssFixType::RTK_FLOAT);
		EXPECT_NEAR(qc.correlated_horizontal_std, 0.7, 0);
		EXPECT_NEAR(qc.horizontal_std_noise, 0.2, 0);
	}

	// The interactive simulator ignores it:
	int nFixed = 0;
	int nOther = 0;
	world.registerCallbackOnObservation(
		[&](const mvsim::Simulable&, const mrpt::obs::CObservation::Ptr& o)
		{
			auto gps = std::dynamic_pointer_cast<mrpt::obs::CObservationGPS>(o);
			if (!gps)
			{
				return;
			}
			if (gps->fix_type == GnssFixType::RTK_FIXED)
			{
				nFixed++;
			}
			else
			{
				nOther++;
			}
		});
	for (int i = 0; i < 100; i++)
	{
		world.run_simulation(0.01);
	}
	EXPECT_GT(nFixed, 5);
	EXPECT_TRUE(nOther == 0);

	// Disabled:
	EXPECT_TRUE(loads("<sky_visibility enabled=\"false\" />"));
}

void testInvalidXml()
{
	EXPECT_TRUE(loads("<correlated_horizontal_std>1</correlated_horizontal_std>"));
	EXPECT_TRUE(!loads("<correlated_horizontal_std>-1</correlated_horizontal_std>"));
	EXPECT_TRUE(
		!loads("<correlated_horizontal_std>1</correlated_horizontal_std>"
			   "<correlated_time_constant>0</correlated_time_constant>"));
	EXPECT_TRUE(!loads("<event start=\"1\" end=\"2\" correlated_vertical_std=\"-1\" />"));
	EXPECT_TRUE(!loads("<sky_visibility />"));	// no levels
	EXPECT_TRUE(!loads("<sky_visibility><level fix_type=\"single\" /></sky_visibility>"));
	EXPECT_TRUE(!loads("<sky_visibility><level min_fraction=\"1.5\" /></sky_visibility>"));
	EXPECT_TRUE(
		!loads("<sky_visibility><level min_fraction=\"0.2\" /><level min_fraction=\"0.5\" />"
			   "</sky_visibility>"));
	EXPECT_TRUE(
		!loads("<sky_visibility elevation_mask_deg=\"90\"><level min_fraction=\"0.2\" />"
			   "</sky_visibility>"));
	EXPECT_TRUE(
		!loads("<sky_visibility rays=\"0\"><level min_fraction=\"0.2\" /></sky_visibility>"));
	EXPECT_TRUE(
		!loads("<sky_visibility max_range=\"0\"><level min_fraction=\"0.2\" />"
			   "</sky_visibility>"));
	EXPECT_TRUE(
		!loads("<sky_visibility elevation_mask_deg=\"-5\"><level min_fraction=\"0.2\" />"
			   "</sky_visibility>"));
	EXPECT_TRUE(
		!loads("<sky_visibility><level min_fraction=\"0.2\" fix_type=\"\" />"
			   "</sky_visibility>"));
	// The time constant, when only an event or a level has a correlated error:
	const std::string badTau = "<correlated_time_constant>0</correlated_time_constant>";
	EXPECT_TRUE(loads(badTau));
	EXPECT_TRUE(!loads(badTau + "<event start=\"1\" end=\"2\" correlated_vertical_std=\"1\" />"));
	EXPECT_TRUE(!loads(
		badTau +
		"<sky_visibility><level min_fraction=\"0.2\" correlated_horizontal_std=\"1\" />"
		"</sky_visibility>"));
	// ...but not when the sky visibility is disabled:
	EXPECT_TRUE(loads(
		badTau +
		"<sky_visibility enabled=\"false\"><level min_fraction=\"0.2\" "
		"correlated_horizontal_std=\"1\" /></sky_visibility>"));
}
}  // namespace

int main()
{
	try
	{
		testStatistics();
		testDisabledIsWhiteNoiseOnly();
		testSimulatorAndEvents();
		testContinuityAcrossGaps();
		testEventScalesCorrelatedError();
		testSkyVisibilityParsing();
		testInvalidXml();
	}
	catch (const std::exception& e)
	{
		std::cerr << "Exception: " << e.what() << std::endl;
		return 1;
	}
	if (g_failures)
	{
		std::cerr << g_failures << " failure(s)\n";
		return 1;
	}
	std::cout << "All tests passed.\n";
	return 0;
}
