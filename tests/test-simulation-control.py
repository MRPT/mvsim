#!/usr/bin/env python3

# ---------------------------------------------------------------------
# Controls a simulation through the Python bindings, as e.g. a learning
# environment does: start paused, run steps, reset the vehicle state with
# "set_pose_twist", resume and pause again. Then, closes clients with topic
# callbacks running.
# ---------------------------------------------------------------------

from mvsim_comms import pymvsim_comms
from mvsim_msgs import SrvGetPose_pb2, SrvGetPoseAnswer_pb2
from mvsim_msgs import SrvGetSimulationState_pb2, SrvGetSimulationStateAnswer_pb2
from mvsim_msgs import SrvSetControllerTwist_pb2, SrvSetControllerTwistAnswer_pb2
from mvsim_msgs import SrvSetPoseTwist_pb2, SrvSetPoseTwistAnswer_pb2
from mvsim_msgs import SrvSetSimulationState_pb2, SrvSetSimulationStateAnswer_pb2
from mvsim_msgs import SrvShutdown_pb2
from mvsim_msgs import SrvStepSimulation_pb2, SrvStepSimulationAnswer_pb2

import socket
import subprocess
import sys
import time
import os

TESTS_DIR = os.environ['TESTS_DIR']
MVSIM_CLI_EXE_PATH = os.environ['MVSIM_CLI_EXE_PATH']

DT = 0.005  # <simul_timestep> in the world file


def call(client, service, req, ans):
    ans.ParseFromString(client.callService(service, req.SerializeToString()))
    return ans


def sim_state(client):
    st = call(client, 'get_simulation_state',
              SrvGetSimulationState_pb2.SrvGetSimulationState(),
              SrvGetSimulationStateAnswer_pb2.SrvGetSimulationStateAnswer())
    assert st.success
    return st


def step(client, steps):
    req = SrvStepSimulation_pb2.SrvStepSimulation()
    req.steps = steps
    ans = call(client, 'step_simulation', req,
               SrvStepSimulationAnswer_pb2.SrvStepSimulationAnswer())
    assert ans.success, ans.errorMessage
    return ans.simulTime


def set_paused(client, paused):
    req = SrvSetSimulationState_pb2.SrvSetSimulationState()
    req.paused = paused
    ans = call(client, 'set_simulation_state', req,
               SrvSetSimulationStateAnswer_pb2.SrvSetSimulationStateAnswer())
    assert ans.success, ans.errorMessage
    return ans.simulTime


def set_twist_cmd(client, vx):
    req = SrvSetControllerTwist_pb2.SrvSetControllerTwist()
    req.objectId = 'r1'
    req.twistSetPoint.vx = vx
    req.twistSetPoint.vy = 0
    req.twistSetPoint.vz = 0
    req.twistSetPoint.wx = 0
    req.twistSetPoint.wy = 0
    req.twistSetPoint.wz = 0
    ans = call(client, 'set_controller_twist', req,
               SrvSetControllerTwistAnswer_pb2.SrvSetControllerTwistAnswer())
    assert ans.success, ans.errorMessage


def reset_vehicle(client, x, y, yaw):
    req = SrvSetPoseTwist_pb2.SrvSetPoseTwist()
    req.objectId = 'r1'
    req.pose.x = x
    req.pose.y = y
    req.pose.z = 0
    req.pose.yaw = yaw
    req.pose.pitch = 0
    req.pose.roll = 0
    req.twist.vx = 0
    req.twist.vy = 0
    req.twist.vz = 0
    req.twist.wx = 0
    req.twist.wy = 0
    req.twist.wz = 0
    ans = call(client, 'set_pose_twist', req,
               SrvSetPoseTwistAnswer_pb2.SrvSetPoseTwistAnswer())
    assert ans.success, ans.errorMessage


def get_pose(client):
    req = SrvGetPose_pb2.SrvGetPose()
    req.objectId = 'r1'
    ans = call(client, 'get_pose', req,
               SrvGetPoseAnswer_pb2.SrvGetPoseAnswer())
    assert ans.success
    return ans


def close_subscribed_client(how):
    # Run in a child process, see close_subscribed_clients()
    received = []

    def on_pose(msg_type, data):
        received.append(len(data))
        t = time.time()
        while time.time() - t < 0.02:  # slow, holding the GIL
            pass

    sub = pymvsim_comms.mvsim.Client()
    sub.connect()
    sub.subscribeTopic('/r1/pose', on_pose)
    t = time.time()
    while len(received) < 5:
        assert time.time() - t < 20, 'No messages from /r1/pose'
        time.sleep(0.01)
    if how == 'shutdown':
        sub.shutdown()
    del sub
    print(f'Closed a subscribed client ({how}) after {len(received)} '
          'messages', flush=True)


def close_subscribed_clients(client):
    # shutdown() and the destructor join the client threads, so they must not
    # wait forever for a callback that is waiting for the GIL. In a child
    # process, since such a hang would block every Python thread:
    set_paused(client, False)
    for how in ('shutdown', 'del'):
        try:
            subprocess.run([sys.executable, __file__, how], check=True,
                           timeout=60)
        except subprocess.TimeoutExpired:
            raise AssertionError(f'Closing a subscribed client ({how}) hangs')
    set_paused(client, True)


def free_tcp_port():
    with socket.socket(socket.AF_INET, socket.SOCK_STREAM) as s:
        s.bind(('', 0))
        return s.getsockname()[1]


def run_test(client):
    # The world starts paused:
    st = sim_state(client)
    assert st.paused
    assert abs(st.timestep - DT) < 1e-9
    t0 = st.simulTime
    time.sleep(0.3)
    assert sim_state(client).simulTime == t0

    # Steps:
    t = step(client, 100)
    assert abs(t - (t0 + 100 * DT)) < 1e-6, t

    # Drive, by steps:
    set_twist_cmd(client, 1.0)
    step(client, 200)
    p = get_pose(client)
    assert p.pose.x > 0.5, p.pose.x
    assert p.twist.vx > 0.5, p.twist.vx

    # Reset the vehicle state, seen at once by get_pose:
    set_twist_cmd(client, 0.0)
    reset_vehicle(client, 1.0, 2.0, 0.0)
    p = get_pose(client)
    assert abs(p.pose.x - 1.0) < 1e-9 and abs(p.pose.y - 2.0) < 1e-9
    assert abs(p.twist.vx) < 1e-9

    # ...and it stays there:
    tPaused = step(client, 200)
    p = get_pose(client)
    assert abs(p.pose.x - 1.0) < 0.01, p.pose.x
    assert abs(p.pose.y - 2.0) < 0.01, p.pose.y

    # Resumed after a while: the time goes on from where it was paused, with
    # no jump to catch up with the wall clock:
    time.sleep(2.0)
    set_paused(client, False)
    time.sleep(0.5)
    t = sim_state(client).simulTime
    print(f'Paused at t={tPaused:.3f}, t={t:.3f} 0.5 s after resuming',
          flush=True)
    assert t > tPaused + 0.05, t
    assert t < tPaused + 1.5, t

    # Paused again: the time does not change after the answer:
    tPaused = set_paused(client, True)
    time.sleep(0.3)
    st = sim_state(client)
    assert st.paused
    assert st.simulTime == tPaused, (st.simulTime, tPaused)


if __name__ == "__main__":
    if len(sys.argv) > 1:
        close_subscribed_client(sys.argv[1])
        sys.exit(0)

    # A port of our own (see test-still-lidar2d.py):
    os.environ['MVSIM_SERVER_PORT'] = str(free_tcp_port())

    server = subprocess.Popen([MVSIM_CLI_EXE_PATH, "launch",
                               TESTS_DIR + "/test-simulation-control.world.xml",
                               "--headless"])
    try:
        client = pymvsim_comms.mvsim.Client()
        print("Connecting to server...", flush=True)
        client.connect()
        print("Connected successfully.", flush=True)

        # Wait for the world services:
        for i in range(100):
            try:
                sim_state(client)
                break
            except Exception:
                time.sleep(0.1)

        try:
            run_test(client)
            close_subscribed_clients(client)
            print("Test passed.", flush=True)
        finally:
            client.callService(
                'shutdown', SrvShutdown_pb2.SrvShutdown().SerializeToString())
    finally:
        # Never leave the simulator running (the test would hang until timeout):
        try:
            server.wait(timeout=10)
        except subprocess.TimeoutExpired:
            server.kill()
            server.wait()
