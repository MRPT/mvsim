#!/usr/bin/env python3

# ---------------------------------------------------------------------
# This example shows how to control a simulation step by step, as e.g. a
# reinforcement learning environment does:
# - Pause the simulation, and run a number of time steps at will.
# - Reset a vehicle to a pose, stopped ("set_pose_twist").
# - Read the simulation time and the vehicle pose.
#
# Run it with any world with a vehicle "r1" with a twist controller, e.g.:
#  mvsim launch mvsim_tutorial/demo_2robots.world.xml
#
# Install mvsim, or test with a local build with:
# export PYTHONPATH=$HOME/code/mvsim/build/python:$PYTHONPATH
# ---------------------------------------------------------------------

from mvsim_comms import pymvsim_comms
from mvsim_msgs import SrvGetPose_pb2, SrvGetPoseAnswer_pb2
from mvsim_msgs import SrvGetSimulationState_pb2, SrvGetSimulationStateAnswer_pb2
from mvsim_msgs import SrvSetControllerTwist_pb2, SrvSetControllerTwistAnswer_pb2
from mvsim_msgs import SrvSetPoseTwist_pb2, SrvSetPoseTwistAnswer_pb2
from mvsim_msgs import SrvSetSimulationState_pb2, SrvSetSimulationStateAnswer_pb2
from mvsim_msgs import SrvStepSimulation_pb2, SrvStepSimulationAnswer_pb2

VEHICLE = 'r1'


def call(client, service, req, ans):
    ans.ParseFromString(client.callService(service, req.SerializeToString()))
    if hasattr(ans, 'success') and not ans.success:
        raise RuntimeError(f'{service}: {ans.errorMessage}')
    return ans


def set_paused(client, paused):
    req = SrvSetSimulationState_pb2.SrvSetSimulationState()
    req.paused = paused
    call(client, 'set_simulation_state', req,
         SrvSetSimulationStateAnswer_pb2.SrvSetSimulationStateAnswer())


def step(client, steps):
    req = SrvStepSimulation_pb2.SrvStepSimulation()
    req.steps = steps
    return call(client, 'step_simulation', req,
                SrvStepSimulationAnswer_pb2.SrvStepSimulationAnswer()).simulTime


def set_twist_command(client, vx, wz):
    req = SrvSetControllerTwist_pb2.SrvSetControllerTwist()
    req.objectId = VEHICLE
    t = req.twistSetPoint
    t.vx, t.vy, t.vz, t.wx, t.wy, t.wz = vx, 0, 0, 0, 0, wz
    call(client, 'set_controller_twist', req,
         SrvSetControllerTwistAnswer_pb2.SrvSetControllerTwistAnswer())


def reset_vehicle(client, x, y, yaw):
    req = SrvSetPoseTwist_pb2.SrvSetPoseTwist()
    req.objectId = VEHICLE
    p = req.pose
    p.x, p.y, p.z, p.yaw, p.pitch, p.roll = x, y, 0, yaw, 0, 0
    t = req.twist  # stopped
    t.vx, t.vy, t.vz, t.wx, t.wy, t.wz = 0, 0, 0, 0, 0, 0
    call(client, 'set_pose_twist', req,
         SrvSetPoseTwistAnswer_pb2.SrvSetPoseTwistAnswer())


def get_pose(client):
    req = SrvGetPose_pb2.SrvGetPose()
    req.objectId = VEHICLE
    return call(client, 'get_pose', req,
                SrvGetPoseAnswer_pb2.SrvGetPoseAnswer()).pose


if __name__ == "__main__":
    client = pymvsim_comms.mvsim.Client()
    client.setName("step_simulation_example")
    client.connect()

    st = call(client, 'get_simulation_state',
              SrvGetSimulationState_pb2.SrvGetSimulationState(),
              SrvGetSimulationStateAnswer_pb2.SrvGetSimulationStateAnswer())
    stepsPerAction = max(1, round(0.1 / st.timestep))  # actions at 10 Hz

    set_paused(client, True)
    for episode in range(3):
        # The command first: the vehicle keeps its controller setpoint.
        set_twist_command(client, 0, 0)
        reset_vehicle(client, 0, 0, 0)

        for i in range(20):
            set_twist_command(client, 1.0, 0.5 * (episode - 1))
            t = step(client, stepsPerAction)
            p = get_pose(client)
            print(f'episode {episode} t={t:.2f} s: '
                  f'x={p.x:.2f} y={p.y:.2f} yaw={p.yaw:.2f}')

    set_twist_command(client, 0, 0)
    set_paused(client, False)
