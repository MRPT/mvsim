/*+-------------------------------------------------------------------------+
  |                       MultiVehicle simulator (libmvsim)                 |
  |                                                                         |
  | Copyright (C) 2014-2026  Jose Luis Blanco Claraco                       |
  | Copyright (C) 2017  Borys Tymchenko (Odessa Polytechnic University)     |
  | Distributed under 3-clause BSD License                                  |
  |   See COPYING                                                           |
  +-------------------------------------------------------------------------+ */

#include <box2d/b2_contact.h>
#include <box2d/b2_distance.h>
#include <box2d/b2_world.h>
#include <mvsim/Block.h>
#include <mvsim/Simulable.h>
#include <mvsim/TParameterDefinitions.h>
#include <mvsim/VisualObject.h>
#include <mvsim/World.h>

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
#include <mvsim/Comms/Client.h>
#endif

#include <cmath>  // fmod()
#include <limits>
#include <string>

#include "JointXMLnode.h"
#include "parse_utils.h"
#include "xml_utils.h"

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
#include <mvsim/mvsim-msgs/TimeStampedPose.pb.h>

#endif

using namespace mvsim;

void Simulable::simul_pre_timestep([[maybe_unused]] const TSimulContext& context)
{
	// Follow animation, if enabled:
	if (anim_keyframes_path_ && !anim_keyframes_path_->empty())
	{
		auto& poseSeq = anim_keyframes_path_.value();

		mrpt::math::TPose3D q;
		bool interOk = false;
		const double tMax = mrpt::Clock::toDouble(poseSeq.rbegin()->first);

		poseSeq.interpolate(
			mrpt::Clock::fromDouble(std::fmod(context.simul_time, tMax)), q, interOk);

		if (interOk)
		{
			this->setPose(initial_q_ + q);
		}
	}

	if (!b2dBody_)
	{
		return;
	}

	// Position of the body reference point:
	const auto qq = simulable_parent_->applyWorldRenderOffset(q_);
	const b2Vec2 pos(static_cast<float>(qq.x), static_cast<float>(qq.y));
	const auto angle = static_cast<float>(q_.yaw);

	// Static bodies only move when their pose is set. Moving a body updates the
	// broad-phase of all its fixtures, which is costly with many objects:
	if (b2dBody_->GetType() == b2_staticBody && b2dBody_->GetPosition() == pos &&
		b2dBody_->GetAngle() == angle)
	{
		return;
	}

	b2dBody_->SetTransform(pos, angle);

	// Vel of the center of mass:
	b2dBody_->SetLinearVelocity(
		b2Vec2(static_cast<float>(dq_com_.vx), static_cast<float>(dq_com_.vy)));
	b2dBody_->SetAngularVelocity(static_cast<float>(dq_com_.omega));
}

void Simulable::simul_post_timestep(const TSimulContext& context)
{
	if (b2dBody_)
	{
		std::unique_lock lck(q_mtx_);

		// simulable_parent_->physical_objects_mtx(): already locked by caller

		// Position of the reference point:
		const b2Vec2& pos = b2dBody_->GetPosition();
		const float angle = b2dBody_->GetAngle();
		const auto off = simulable_parent_->worldRenderOffset();
		const auto prevQ = q_;
		q_.x = pos(0) - off.x;
		q_.y = pos(1) - off.y;
		q_.yaw = angle;
		// The rest (z,pitch,roll) will be always 0, unless other
		// world-element modifies them! (e.g. elevation map)

		// Update the GUI element **poses** only. Static bodies that did not
		// move need no update (setPose() already updates them):
		const bool moved = q_.x != prevQ.x || q_.y != prevQ.y || q_.yaw != prevQ.yaw;
		if (auto* vo = meAsCVisualObject(); vo && (moved || b2dBody_->GetType() != b2_staticBody))
		{
			vo->guiUpdate(std::nullopt, std::nullopt);
		}

		// Velocities: Box2D gives us the velocity of the center of mass, but we want to keep both:
		const b2Vec2& vel_com = b2dBody_->GetLinearVelocity();
		const float w = b2dBody_->GetAngularVelocity();
		mrpt::math::TTwist2D global_dq_com{vel_com(0), vel_com(1), w};
		mrpt::math::TTwist2D global_dq_ref = global_dq_com;
		if (b2dBody_->GetLocalCenter().x != 0 || b2dBody_->GetLocalCenter().y != 0)
		{
			// We have a reference point different from the center of mass, so we need to
			// compute the velocity of the reference point:
			// v_ref = v_com + ω × r_com→ref  (where r_com→ref = -localCenter)
			// r is in body frame, so rotate to global frame first:
			const b2Vec2 r_local = -b2dBody_->GetLocalCenter();
			const float cos_a = std::cos(angle);
			const float sin_a = std::sin(angle);
			const b2Vec2 r_global(
				cos_a * r_local.x - sin_a * r_local.y, sin_a * r_local.x + cos_a * r_local.y);
			const b2Vec2 v_ref = vel_com + b2Vec2(-w * r_global.y, w * r_global.x);
			global_dq_ref.vx = v_ref(0);
			global_dq_ref.vy = v_ref(1);
		}
		dq_ = global_dq_ref;
		dq_com_ = global_dq_com;

		// Estimate linear acceleration from finite differences of velocity of the reference point:
		{
			const double inv_dt = 1.0 / context.dt;
			ddq_lin_.x = (dq_.vx - former_dq_.vx) * inv_dt;
			ddq_lin_.y = (dq_.vy - former_dq_.vy) * inv_dt;
			ddq_lin_.z = 0.0;  // 2D sim only
		}
		former_q_ = q_;
		former_dq_ = dq_;

		// Instantaneous collision flag:
		isInCollision_ = false;
		for (b2ContactEdge* ce = b2dBody_->GetContactList(); ce != nullptr; ce = ce->next)
		{
			b2Contact* contact = ce->contact;
			if (!contact)
			{
				continue;
			}

			if (contact->GetFixtureA()->IsSensor() || contact->GetFixtureB()->IsSensor())
			{
				continue;
			}

			const auto* shA = contact->GetFixtureA()->GetShape();
			const auto* shB = contact->GetFixtureB()->GetShape();

			b2DistanceInput di;
			di.proxyA.Set(shA, 0 /*index for chains*/);
			di.proxyB.Set(shB, 0 /*index for chains*/);
			di.transformA = contact->GetFixtureA()->GetBody()->GetTransform();
			di.transformB = contact->GetFixtureB()->GetBody()->GetTransform();
			di.useRadii = true;

			b2SimplexCache dc{};
			dc.count = 0;
			b2DistanceOutput dO;
			b2Distance(&dO, &dc, &di);

			if (dO.distance < simulable_parent_->collisionThreshold() || contact->IsTouching())
			{
				isInCollision_ = true;
				break;	// no need to check further
			}
		}

		// Resettable collision flag:
		hadCollisionFlag_ = hadCollisionFlag_ || isInCollision_;
	}

	// Optional publish to topics:
	internalHandlePublish(context);
}

void Simulable::apply_force(
	[[maybe_unused]] const mrpt::math::TVector2D& force,
	[[maybe_unused]] const mrpt::math::TPoint2D& applyPoint)
{ /* default: do nothing*/
}

mrpt::math::TTwist2D Simulable::getRefVelocityLocal() const
{
	std::shared_lock lck(q_mtx_);

	// dq_: is the velocity of the ref point in global coords.
	mrpt::math::TTwist2D local_vel = dq_;
	local_vel.rotate(-q_.yaw);	// "-" means inverse pose
	return local_vel;
}

mrpt::math::TTwist2D Simulable::getRefVelocityGlobal() const
{
	std::shared_lock lck(q_mtx_);
	// dq_: is the velocity of the ref point in global coords.
	return dq_;
}

mrpt::math::TTwist2D Simulable::getComVelocityGlobal() const
{
	std::shared_lock lck(q_mtx_);
	// dq_com_: is the velocity of the COM point in global coords.
	return dq_com_;
}

mrpt::poses::CPose2D Simulable::getCPose2D() const
{
	std::shared_lock lck(q_mtx_);

	return {q_.x, q_.y, q_.yaw};
}

mrpt::poses::CPose3D Simulable::getCPose3D() const
{
	std::shared_lock lck(q_mtx_);
	return mrpt::poses::CPose3D(q_);
}

bool Simulable::isInCollision() const
{
	std::shared_lock lck(q_mtx_);
	return isInCollision_;
}

bool Simulable::hadCollision() const
{
	std::shared_lock lck(q_mtx_);
	return hadCollisionFlag_;
}

void Simulable::resetCollisionFlag()
{
	std::unique_lock lck(q_mtx_);
	hadCollisionFlag_ = false;
}

bool Simulable::parseSimulable(const JointXMLnode<>& rootNode, const ParseSimulableParams& psp)
{
	MRPT_START

	using namespace rapidxml;
	using namespace std::string_literals;

	// -------------------------------------
	// (Mandatory) initial pose:
	// -------------------------------------
	std::optional<mrpt::math::TPose3D> initPose;
	if (const xml_node<>* nPose = rootNode.first_node("init_pose"); nPose)
	{
		mrpt::math::TPose3D p;
		if (3 !=
			::sscanf(
				mvsim::parse(nPose->value(), getSimulableWorldObject()->user_defined_variables())
					.c_str(),
				"%lf %lf %lf", &p.x, &p.y, &p.yaw))
		{
			THROW_EXCEPTION_FMT("Error parsing <init_pose>%s</init_pose>", nPose->value());
		}
		p.yaw *= M_PI / 180.0;	// deg->rad

		initPose = p;
	}
	else if (const xml_node<>* nPose3 = rootNode.first_node("init_pose3d"); nPose3)
	{
		mrpt::math::TPose3D p;
		if (6 !=
			::sscanf(
				mvsim::parse(nPose3->value(), getSimulableWorldObject()->user_defined_variables())
					.c_str(),
				"%lf %lf %lf %lf %lf %lf ", &p.x, &p.y, &p.z, &p.yaw, &p.pitch, &p.roll))
		{
			THROW_EXCEPTION_FMT("Error parsing <init_pose3d>%s</init_pose3d>", nPose3->value());
		}
		p.yaw *= M_PI / 180.0;	// deg->rad
		p.pitch *= M_PI / 180.0;  // deg->rad
		p.roll *= M_PI / 180.0;	 // deg->rad

		initPose = p;
	}
	else if (psp.init_pose_mandatory)
	{
		THROW_EXCEPTION("Missing required XML node <init_pose>x y phi</init_pose>");
	}

	if (const rapidxml::xml_node<char>* xml_skip_elevation_adjust =
			rootNode.first_node("skip_elevation_adjust");
		initPose && xml_skip_elevation_adjust == nullptr)
	{
		// "skip" tag is NOT present => Do adjustment:

		// Query: the highest object point:
		auto queryPt = initPose->translation();

		// Automatic determine the height of the query point:
		if (auto meBlock = dynamic_cast<mvsim::Block*>(this); meBlock)
		{
			queryPt.z += 0.5 * meBlock->block_z_max();
		}
		else if (auto meVeh = dynamic_cast<mvsim::VehicleBase*>(this); meVeh)
		{
			queryPt.z += 0.5 * meVeh->chassisZMax();
		}
		else
		{
			queryPt.z += 1.5;  // default [m]
		}
		ASSERT_EQUAL_(queryPt.z, queryPt.z);  // != NaN

		if (std::optional<float> elev = simulable_parent_->getHighestElevationUnder(queryPt); elev)
		{
			initPose->z = elev.value();
		}
	}

	if (initPose)
	{
		this->setPose(*initPose);
		initial_q_ = *initPose;	 // save it for later usage in some animations, etc.
	}

	parseRayTracingTags(rootNode);

	// -------------------------------------
	// (Optional) initial vel:
	// -------------------------------------
	if (const xml_node<>* nInitVel = rootNode.first_node("init_vel"); nInitVel)
	{
		mrpt::math::TTwist2D dq;
		if (3 !=
			::sscanf(
				mvsim::parse(nInitVel->value(), getSimulableWorldObject()->user_defined_variables())
					.c_str(),
				"%lf %lf %lf", &dq.vx, &dq.vy, &dq.omega))
		{
			THROW_EXCEPTION_FMT("Error parsing <init_vel>%s</init_vel>", nInitVel->value());
		}
		dq.omega *= M_PI / 180.0;  // deg->rad

		// setRefVelocityLocal() expects body-frame twist and handles the conversion
		// to global frame internally:
		this->setRefVelocityLocal(dq);
	}

	// -------------------------------------
	// Parse <publish> XML tag
	// -------------------------------------
	if (auto node = rootNode.first_node("publish"); node)
	{
		TParameterDefinitions params;
		params["publish_pose_topic"] = TParamEntry("%s", &publishPoseTopic_);
		params["publish_pose_period"] = TParamEntry("%lf", &publishPosePeriod_);

		params["publish_relative_pose_topic"] = TParamEntry("%s", &publishRelativePoseTopic_);
		std::string listObjects;
		params["publish_relative_pose_objects"] = TParamEntry("%s", &listObjects);

		auto varValues = simulable_parent_->user_defined_variables();
		varValues["NAME"] = name_;

		parse_xmlnode_children_as_param(*node, params, varValues);

		// Parse the "enabled" attribute:
		{
			bool publishEnabled = true;
			TParameterDefinitions auxPar;
			auxPar["enabled"] = TParamEntry("%bool", &publishEnabled);
			parse_xmlnode_attribs(*node, auxPar, varValues);

			// Reset publish topic if enabled==false
			if (!publishEnabled)
			{
				publishPoseTopic_.clear();
			}
		}

		if (!listObjects.empty())
		{
			mrpt::system::tokenize(
				mrpt::system::trim(listObjects), " ,", publishRelativePoseOfOtherObjects_);
		}
		ASSERT_(
			(publishRelativePoseOfOtherObjects_.empty() && publishRelativePoseTopic_.empty()) ||
			(!publishRelativePoseOfOtherObjects_.empty() && !publishRelativePoseTopic_.empty()));

	}  // end <publish>

	// Parse animation effects:
	// ----------------------------
	if (auto nAnim = rootNode.first_node("animation"); nAnim)
	{
		auto aType = nAnim->first_attribute("type");
		ASSERTMSG_(aType, "<animation> tag requires a type=\"...\" attribute");
		const std::string sType = aType->value();

		if (sType == "keyframes")
		{
			auto& poseSeq = anim_keyframes_path_.emplace();
			poseSeq.setInterpolationMethod(mrpt::poses::imLinearSlerp);

			for (auto n = nAnim->first_node(); n; n = n->next_sibling())
			{
				if (strcmp(n->name(), "time_pose") == 0)
				{
					mrpt::math::TPose3D p;
					double t = 0;
					if (4 !=
						::sscanf(
							mvsim::parse(
								n->value(), getSimulableWorldObject()->user_defined_variables())
								.c_str(),
							"%lf %lf %lf %lf", &t, &p.x, &p.y, &p.yaw))
					{
						THROW_EXCEPTION_FMT("Error parsing <time_pose>:\n%s", n->value());
					}
					p.yaw *= M_PI / 180.0;	// deg->rad

					poseSeq.insert(mrpt::Clock::fromDouble(t), p);
				}
				else if (strcmp(n->name(), "time_pose3d") == 0)
				{
					mrpt::math::TPose3D p;
					double t = 0;
					if (7 !=
						::sscanf(
							mvsim::parse(
								n->value(), getSimulableWorldObject()->user_defined_variables())
								.c_str(),
							"%lf %lf %lf %lf %lf %lf %lf", &t, &p.x, &p.y, &p.z, &p.yaw, &p.pitch,
							&p.roll))
					{
						THROW_EXCEPTION_FMT("Error parsing <time_pose3d>:\n%s", n->value());
					}
					p.yaw *= M_PI / 180.0;	// deg->rad
					p.pitch *= M_PI / 180.0;  // deg->rad
					p.roll *= M_PI / 180.0;	 // deg->rad

					poseSeq.insert(mrpt::Clock::fromDouble(t), p);
				}
			}

			// anim_keyframes_path_->saveToTextFile(name_ + "_path.txt"s);
		}
		else
		{
			THROW_EXCEPTION_FMT("Invalid animation type='%s'", sType.c_str());
		}
	}

	return true;
	MRPT_END
}

void Simulable::parseRayTracingTags(const JointXMLnode<>& node)
{
	const auto parseId = [&](const char* tag, uint16_t& out)
	{
		const rapidxml::xml_node<>* n = node.first_node(tag);
		if (!n)
		{
			return;
		}
		const std::string s = mrpt::system::trim(
			mvsim::parse(n->value(), getSimulableWorldObject()->user_defined_variables()));
		size_t used = 0;
		long v = -1;
		try
		{
			v = std::stol(s, &used);
		}
		catch (const std::exception&)
		{
			used = 0;
		}
		if (used != s.size() || v < 0 || v > std::numeric_limits<uint16_t>::max())
		{
			THROW_EXCEPTION_FMT(
				"Object '%s': <%s> must be an integer in [0, 65535], got '%s'", name_.c_str(), tag,
				s.c_str());
		}
		out = static_cast<uint16_t>(v);
	};
	parseId("semantic_class", semanticClass_);
	parseId("instance_id", instanceId_);

	if (const rapidxml::xml_node<>* n = node.first_node("gnss_transmission"); n)
	{
		const std::string s = mrpt::system::trim(
			mvsim::parse(n->value(), getSimulableWorldObject()->user_defined_variables()));
		size_t used = 0;
		double v = -1;
		try
		{
			v = std::stod(s, &used);
		}
		catch (const std::exception&)
		{
			used = 0;
		}
		if (used != s.size() || !(v >= 0 && v <= 1))
		{
			THROW_EXCEPTION_FMT(
				"Object '%s': <gnss_transmission> must be a number in [0, 1], got '%s'",
				name_.c_str(), s.c_str());
		}
		gnssTransmission_ = v;
	}
}

void Simulable::internalHandlePublish(const TSimulContext& context)
{
#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
	std::shared_lock lck(q_mtx_);

	MRPT_START

	if (publishPoseTopic_.empty() && publishRelativePoseTopic_.empty())
	{
		return;
	}
	auto& client = context.world->commsClient();

	const double tNow = mrpt::Clock::toDouble(mrpt::Clock::now());
	if (tNow < publishPoseLastTime_ + publishPosePeriod_)
	{
		return;
	}
	publishPoseLastTime_ = tNow;

	if (!publishPoseTopic_.empty())
	{
		mvsim_msgs::TimeStampedPose msg;
		msg.set_unixtimestamp(tNow);
		msg.set_objectid(name_);

		auto pose = msg.mutable_pose();
		pose->set_x(q_.x);
		pose->set_y(q_.y);
		pose->set_z(.0);
		pose->set_yaw(q_.yaw);
		pose->set_pitch(q_.pitch);
		pose->set_roll(q_.roll);

		client.publishTopic(publishPoseTopic_, msg);
	}

	if (!publishRelativePoseTopic_.empty())
	{
		mvsim_msgs::TimeStampedPose msg;
		msg.set_unixtimestamp(tNow);
		msg.set_relativetoobjectid(name_);

		// Note: getSimulableWorldObjectMtx() is already hold by my caller.
		const auto& allObjects = getSimulableWorldObject()->getListOfSimulableObjects();

		// detect other objects and publish their relative poses wrt me:
		for (const auto& otherId : publishRelativePoseOfOtherObjects_)
		{
			if (auto itObj = allObjects.find(otherId); itObj != allObjects.end())
			{
				msg.set_objectid(otherId);

				const auto relPose = itObj->second->q_ - q_;

				auto pose = msg.mutable_pose();
				pose->set_x(relPose.x);
				pose->set_y(relPose.y);
				pose->set_z(relPose.z);
				pose->set_yaw(relPose.yaw);
				pose->set_pitch(relPose.pitch);
				pose->set_roll(relPose.roll);

				client.publishTopic(publishRelativePoseTopic_, msg);
			}
			else
			{
				std::cerr << "[WARNING] Trying to publish relative pose of '" << otherId
						  << "' wrt '" << name_
						  << "' but could not find any object in the world with "
							 "the former name."
						  << std::endl;
			}
		}
	}

	MRPT_END
#else
	(void)context;
#endif
}

void Simulable::registerOnServer(mvsim::Client& c)
{
	MRPT_START

#if defined(MVSIM_HAS_ZMQ) && defined(MVSIM_HAS_PROTOBUF)
	// Topic:
	if (!publishPoseTopic_.empty())
	{
		c.advertiseTopic<mvsim_msgs::TimeStampedPose>(publishPoseTopic_);
	}

	if (!publishRelativePoseTopic_.empty())
	{
		c.advertiseTopic<mvsim_msgs::TimeStampedPose>(publishRelativePoseTopic_);
	}
#else
		(void)
	c;
#endif

	MRPT_END
}

void Simulable::setPose(const mrpt::math::TPose3D& p, bool notifyChange) const
{
	{
		std::unique_lock lck(q_mtx_);

		Simulable& me = const_cast<Simulable&>(*this);

		me.q_ = p;

		// Update the GUI element poses only:
		if (auto* vo = me.meAsCVisualObject(); vo)
		{
			vo->guiUpdate(std::nullopt, std::nullopt);
		}
	}

	if (notifyChange)
	{
		const_cast<Simulable*>(this)->notifySimulableSetPose(p);
	}
}

mrpt::math::TPose3D Simulable::getPose() const
{
	std::shared_lock lck(q_mtx_);
	return q_;
}

mrpt::math::TPose3D Simulable::getPoseNoLock() const { return q_; }

mrpt::math::TPose3D Simulable::getChassisPose() const
{
	const auto rel = chassisRelativePose();
	return rel ? (mrpt::poses::CPose3D(getPose()) + *rel).asTPose() : getPose();
}

mrpt::math::TPose3D Simulable::getChassisPoseNoLock() const
{
	const auto rel = chassisRelativePose();
	return rel ? (mrpt::poses::CPose3D(getPoseNoLock()) + *rel).asTPose() : getPoseNoLock();
}

mrpt::math::TVector3D Simulable::getLinearAcceleration() const
{
	std::shared_lock lck(q_mtx_);
	return ddq_lin_;
}

void Simulable::setRefVelocityLocal(const mrpt::math::TTwist2D& dq)
{
	std::unique_lock lck(q_mtx_);

	if (b2dBody_)
	{
		// Use the body angle, not q_.yaw: when called after a physics step (e.g.
		// from ideal controllers), q_ has not been updated yet.
		const double currentYaw = b2dBody_->GetAngle();

		// Compute COM velocity in body frame first:
		// v_com_body = v_ref_body + ω × r_ref→com
		// where r_ref→com = (com.x, com.y) in body frame
		const auto com = b2dBody_->GetLocalCenter();

		mrpt::math::TTwist2D body_dq_com;
		body_dq_com.vx = dq.vx + (-com.y * dq.omega);
		body_dq_com.vy = dq.vy + (com.x * dq.omega);
		body_dq_com.omega = dq.omega;

		// Convert both to global frame:
		mrpt::math::TTwist2D global_dq_ref = dq.rotated(currentYaw);
		mrpt::math::TTwist2D global_dq_com = body_dq_com.rotated(currentYaw);

		b2dBody_->SetLinearVelocity(
			b2Vec2(static_cast<float>(global_dq_com.vx), static_cast<float>(global_dq_com.vy)));
		b2dBody_->SetAngularVelocity(static_cast<float>(dq.omega));

		// Store in global frame:
		dq_ = global_dq_ref;
		dq_com_ = global_dq_com;
	}
	else
	{
		// No Box2D body: store as-is (body frame)
		dq_ = dq;
		dq_com_ = dq;
	}
}

void Simulable::setPoseAndVelocity(
	const mrpt::math::TPose3D& p, const mrpt::math::TTwist2D& dqLocal)
{
	setPose(p);

	if (b2dBody_)
	{
		// Move the Box2D body now, so setRefVelocityLocal() rotates the velocity
		// with the new heading:
		{
			std::unique_lock lck(q_mtx_);
			const auto qq = simulable_parent_->applyWorldRenderOffset(p);
			b2dBody_->SetTransform(
				b2Vec2(static_cast<float>(qq.x), static_cast<float>(qq.y)),
				static_cast<float>(p.yaw));
		}
		setRefVelocityLocal(dqLocal);
	}

	std::unique_lock lck(q_mtx_);
	if (!b2dBody_)
	{
		// Stored in global coordinates, as for objects with a body:
		dq_ = dqLocal.rotated(p.yaw);
		dq_com_ = dq_;
	}
	// No acceleration in the next step:
	former_dq_ = dq_;
	ddq_lin_ = mrpt::math::TVector3D(0, 0, 0);
}

void Simulable::destroyBox2DBodies(b2World& world)
{
	if (b2dBody_)
	{
		world.DestroyBody(b2dBody_);
		b2dBody_ = nullptr;
	}
}
