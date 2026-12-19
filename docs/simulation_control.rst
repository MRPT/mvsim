.. _simulation-control:

Simulation control
====================

Programs that drive a simulation from outside, e.g. reinforcement learning
environments or automated tests, can pause it, run it step by step, and reset
the state of vehicles and other objects, from Python or any ZMQ client, from
ROS 2, or from C++.

|

Pause and steps
-----------------

While paused, the simulation time does not advance, except for the time steps
requested explicitly. Everything else keeps working: services (e.g. moving or
inserting objects), the GUI, and topics. Each step lasts ``<simul_timestep>``
(see :doc:`world_global`), and sensors and controllers run in them as usual.

- **GUI**: the buttons next to the simulation time in the status bar pause and
  resume the simulation, and run one step while paused.
- **World file**: ``<start_paused>true</start_paused>`` starts the simulation
  paused, so a client can connect and set up everything before the time
  starts, e.g. for reproducible runs together with ``<random_seed>``.
- **ZMQ services**:

  ============================  =========================================  ===============================================
  Service                       Request / Answer                           Description
  ============================  =========================================  ===============================================
  ``get_simulation_state``      ``SrvGetSimulationState`` /                Simulation time, time step, whether it is
                                ``SrvGetSimulationStateAnswer``            paused, and achieved real-time factor.
  ``set_simulation_state``      ``SrvSetSimulationState`` /                ``paused``: pauses (``true``) or resumes
                                ``SrvSetSimulationStateAnswer``            (``false``). When pausing, it answers once the
                                                                           simulation has stopped, with its time.
  ``step_simulation``           ``SrvStepSimulation`` /                    Runs ``steps`` time steps (default: 1) while
                                ``SrvStepSimulationAnswer``                paused, and answers when they are done, with
                                                                           the new time. It fails if not paused.
  ============================  =========================================  ===============================================

- **ROS 2**: the ``mvsim_node`` offers the standard services
  ``get_simulation_state``, ``set_simulation_state`` (``STATE_PLAYING`` and
  ``STATE_PAUSED``) and ``step_simulation`` of the
  `simulation_interfaces <https://github.com/ros-simulation/simulation_interfaces>`_
  package (see :ref:`dynamic-worlds`). While paused, ``/clock`` keeps being
  published (with the same time), while TF, odometry and the other state
  topics are only published again after steps (so a pose set while paused
  shows up there with the next step).

  .. code-block:: bash

     ros2 service call /set_simulation_state simulation_interfaces/srv/SetSimulationState \
       "{state: {state: 2}}"  # 2: paused, 1: playing
     ros2 service call /step_simulation simulation_interfaces/srv/StepSimulation "{steps: 100}"

- **C++**: ``World::setPaused()``, ``World::isPaused()`` and
  ``World::runSimulationSteps()``. Programs that run the simulation loop
  themselves must keep calling ``World::run_simulation()`` while paused: it
  then runs the requested steps and other pending tasks only.

|

Setting the state of objects
------------------------------

- ``set_pose`` (``SrvSetPose``) moves an object, keeping its velocity: a
  vehicle that was moving goes on moving from the new pose, e.g. sliding or
  braking. With ``relativeIncrement``, the pose is relative to the current one.
- ``set_pose_twist`` (``SrvSetPoseTwist``) sets the pose and the velocity at
  once, e.g. to reset a vehicle, stopped, at its start pose. The twist is that
  of the object reference point in its own frame, as returned by
  ``get_pose`` (only ``vx``, ``vy`` and ``wz`` are used). Vehicles also get
  their wheels rolling at that velocity, and the jump is not added to their
  odometry. For runtime objects (see :ref:`runtime-objects`), which have no
  velocity, it only sets the pose.
- ``get_pose`` and ``get_all_poses`` return the new state right away, also
  while paused.
- The collision flag of ``get_pose`` (``objectIsInCollision``) tells whether
  the object collided since the last ``get_pose`` for it. Setting its state
  with any of these services clears it.
- ROS 2: ``set_entity_state`` does the same as ``set_pose_twist`` when it sets
  the twist, and as ``set_pose`` otherwise.

.. note::

   - The vehicle controller is not changed: it keeps its setpoint (e.g. that of
     the last ``set_controller_twist`` or ``cmd_vel``) and internal state. To
     reset a vehicle stopped, set a zero twist command too.
   - Objects attached with ``<joint>`` (e.g. trailers) are not moved along.

Example: reset a vehicle and run 0.5 s of simulation with a command, as a
learning environment does in each episode and action:

.. code-block:: python

    from mvsim_comms import pymvsim_comms
    from mvsim_msgs import SrvSetPoseTwist_pb2, SrvSetPoseTwistAnswer_pb2
    from mvsim_msgs import SrvStepSimulation_pb2, SrvStepSimulationAnswer_pb2

    client = pymvsim_comms.mvsim.Client()
    client.connect()
    # (pause it first, with "set_simulation_state", or with <start_paused>)

    req = SrvSetPoseTwist_pb2.SrvSetPoseTwist()
    req.objectId = 'r1'
    p = req.pose
    p.x, p.y, p.z, p.yaw, p.pitch, p.roll = 0, 0, 0, 0, 0, 0
    t = req.twist
    t.vx, t.vy, t.vz, t.wx, t.wy, t.wz = 0, 0, 0, 0, 0, 0
    ans = SrvSetPoseTwistAnswer_pb2.SrvSetPoseTwistAnswer()
    ans.ParseFromString(client.callService('set_pose_twist', req.SerializeToString()))

    # ... set the command with "set_controller_twist", then:
    req = SrvStepSimulation_pb2.SrvStepSimulation()
    req.steps = 100  # with <simul_timestep>0.005</simul_timestep>
    ans = SrvStepSimulationAnswer_pb2.SrvStepSimulationAnswer()
    ans.ParseFromString(client.callService('step_simulation', req.SerializeToString()))
    print(ans.success, ans.simulTime)

A complete example is ``examples_python/step-simulation-example.py``.

|

All ZMQ services
------------------

The ``World`` offers these services to ZMQ clients (e.g. Python programs, see
:doc:`architecture`). Each one has a ``Srv<Name>`` request and a
``Srv<Name>Answer`` message, defined in ``modules/msgs/proto/``.

==================================  ==================================================  ===========================
Service                             Description                                         See
==================================  ==================================================  ===========================
``get_pose``                        Pose, velocity and collision flag of an object.
``set_pose``                        Moves an object (keeps its velocity).               Above
``set_pose_twist``                  Sets the pose and velocity of an object.            Above
``get_all_poses``                   Ground truth of all named objects.                  :ref:`runtime-objects`
``set_controller_twist``            Twist command for a vehicle controller.
``get_simulation_state``            Time, time step, paused state.                      Above
``set_simulation_state``            Pauses or resumes the simulation.                   Above
``step_simulation``                 Runs time steps while paused.                       Above
``insert_entities``                 Inserts vehicles, blocks... from world XML.         :ref:`dynamic-worlds`
``remove_entities``                 Removes entities by name.                           :ref:`dynamic-worlds`
``spawn_objects``                   Spawns runtime (visual-only) objects.               :ref:`runtime-objects`
``remove_objects``                  Removes runtime objects.                            :ref:`runtime-objects`
``set_light_state``                 Switches a light group on or off.                   :ref:`world_lighting`
``get_light_state``                 Whether a light group is on.                        :ref:`world_lighting`
``start_video_recording``           Starts recording a video.                           :ref:`video-recording`
``stop_video_recording``            Stops the video recording.                          :ref:`video-recording`
``get_video_recording_status``      Video recording status.                             :ref:`video-recording`
``shutdown``                        Closes the simulator.
==================================  ==================================================  ===========================
