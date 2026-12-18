
#include <mrpt/core/exceptions.h>
#include <mvsim/Comms/Client.h>

#include <chrono>
#include <iostream>
#include <thread>

// mvsim_msgs:
#include <mvsim/mvsim-msgs/SrvSetPoseTwist.pb.h>
#include <mvsim/mvsim-msgs/SrvSetPoseTwistAnswer.pb.h>

int main(int argc, char** argv)
{
	try
	{
		mvsim::Client client;
		client.connect();

		for (int i = 0; i < 20; i++)
		{
			// Request: move "r1", and leave it stopped there
			mvsim_msgs::SrvSetPoseTwist req;

			req.set_objectid("r1");
			req.mutable_pose()->set_x(i * 0.50);
			req.mutable_pose()->set_y(0.0);
			req.mutable_pose()->set_z(0.0);
			req.mutable_pose()->set_yaw(0.0);
			req.mutable_pose()->set_pitch(0.0);
			req.mutable_pose()->set_roll(0.0);

			auto* twist = req.mutable_twist();
			twist->set_vx(0.0);
			twist->set_vy(0.0);
			twist->set_vz(0.0);
			twist->set_wx(0.0);
			twist->set_wy(0.0);
			twist->set_wz(0.0);

			mvsim_msgs::SrvSetPoseTwistAnswer ans;
			client.callService("set_pose_twist", req, ans);

			std::cout << "called service. Input:\n"
					  << req.DebugString() << "Response:\n"
					  << ans.DebugString() << std::endl;

			std::this_thread::sleep_for(std::chrono::milliseconds(1000));
		}

		return 0;
	}
	catch (const std::exception& e)
	{
		std::cerr << mrpt::exception_to_str(e);
		return 1;
	}
}
