project(tests)

set(TESTS_DIR ${CMAKE_CURRENT_LIST_DIR})
set(MVSIM_CLI_EXE_PATH $<TARGET_FILE:mvsim>)
set(MVSIM_COMMS_LIB_PATH $<TARGET_FILE_DIR:mvsim-comms>)
set(MVSIM_MSGS_LIB_PATH $<TARGET_FILE_DIR:mvsim-msgs>)
set(MVSIM_SIMULATOR_LIB_PATH $<TARGET_FILE_DIR:mvsim-simulator>)


if(MVSIM_WITH_PYTHON AND MVSIM_WITH_ZMQ)
  # ----------------------------------------------------------
  # Python tests
  # ----------------------------------------------------------
  # Basic sensor readings
  add_test(
      NAME Still2DLidarRanges
      COMMAND ${CMAKE_COMMAND}
      -E env
          PYTHONPATH=${MVSIM_PYTHON_BUILD_DIRECTORY}:$ENV{PYTHONPATH}
          LD_LIBRARY_PATH=${MVSIM_COMMS_LIB_PATH}:${MVSIM_MSGS_LIB_PATH}:${MVSIM_SIMULATOR_LIB_PATH}:$ENV{LD_LIBRARY_PATH}
          TESTS_DIR=${TESTS_DIR}
          MVSIM_CLI_EXE_PATH=${MVSIM_CLI_EXE_PATH}
          ${MVSIM_PYTHON3_EXECUTABLE} ${TESTS_DIR}/test-still-lidar2d.py
  )
  # Fail instead of hanging forever if the server never comes up:
  set_tests_properties(Still2DLidarRanges PROPERTIES TIMEOUT 300)

  # Pause, steps and state reset, as e.g. a learning environment does:
  add_test(
      NAME PythonSimulationControl
      COMMAND ${CMAKE_COMMAND}
      -E env
          PYTHONPATH=${MVSIM_PYTHON_BUILD_DIRECTORY}:$ENV{PYTHONPATH}
          LD_LIBRARY_PATH=${MVSIM_COMMS_LIB_PATH}:${MVSIM_MSGS_LIB_PATH}:${MVSIM_SIMULATOR_LIB_PATH}:$ENV{LD_LIBRARY_PATH}
          TESTS_DIR=${TESTS_DIR}
          MVSIM_CLI_EXE_PATH=${MVSIM_CLI_EXE_PATH}
          ${MVSIM_PYTHON3_EXECUTABLE} ${TESTS_DIR}/test-simulation-control.py
  )
  set_tests_properties(PythonSimulationControl PROPERTIES TIMEOUT 300)
  # Not needed?
  #    LD_LIBRARY_PATH=${CMAKE_BINARY_DIR}/modules/comms/lib/:${CMAKE_BINARY_DIR}/modules/simulator/lib/:${CMAKE_BINARY_DIR}/modules/msgs/lib/:$ENV{LD_LIBRARY_PATH}
endif()

# Python tool tests (no ZMQ needed):
find_program(MVSIM_PYTHON3_EXE NAMES python3)
if (MVSIM_PYTHON3_EXE)
  add_test(
    NAME test_urdf2xml
    COMMAND ${MVSIM_PYTHON3_EXE} ${TESTS_DIR}/test_urdf2xml.py
  )
endif()

# ----------------------------------------------------------
# C++ tests
# ----------------------------------------------------------
mvsim_add_test(
	TARGET test_shape2p5
	SOURCES test_shape2p5.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_wheel_spin
	SOURCES test_wheel_spin.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_performance_stats
	SOURCES test_performance_stats.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_tilted_lidar2d
	SOURCES test_tilted_lidar2d.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_gnss_events
	SOURCES test_gnss_events.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_gnss_correlated_error
	SOURCES test_gnss_correlated_error.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_georef_texture
	SOURCES test_georef_texture.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_block_textures
	SOURCES test_block_textures.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_block_texture_render
	SOURCES test_block_texture_render.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_terrain_detail_texture
	SOURCES test_terrain_detail_texture.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_terrain_detail_render
	SOURCES test_terrain_detail_render.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_camera_distortion
	SOURCES test_camera_distortion.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_video_recorder
	SOURCES test_video_recorder.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_rgbd_camera
	SOURCES test_rgbd_camera.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_lidar3d_rgb
	SOURCES test_lidar3d_rgb.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_lidar3d_cubemap
	SOURCES test_lidar3d_cubemap.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_actor_follow_terrain
	SOURCES test_actor_follow_terrain.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_wheel_joints
	SOURCES test_wheel_joints.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_steering_joints
	SOURCES test_steering_joints.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_runtime_objects
	SOURCES test_runtime_objects.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_runtime_entities
	SOURCES test_runtime_entities.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_simulation_control
	SOURCES test_simulation_control.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_imu_frame
	SOURCES test_imu_frame.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_imu_noise_model
	SOURCES test_imu_noise_model.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_vehicle_trajectories
	SOURCES test_vehicle_trajectories.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_vehicle_motion
	SOURCES test_vehicle_motion.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_mecanum
	SOURCES test_mecanum.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_shipped_vehicles
	SOURCES test_shipped_vehicles.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_suspension
	SOURCES test_suspension.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_pose_trajectory_follower
	SOURCES test_pose_trajectory_follower.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_trajectory_controller
	SOURCES test_trajectory_controller.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_light_groups
	SOURCES test_light_groups.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_elevation_queries
	SOURCES test_elevation_queries.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_elevation_dem
	SOURCES test_elevation_dem.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_elevation_image_16bit
	SOURCES test_elevation_image_16bit.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_world_include
	SOURCES test_world_include.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_random_seed
	SOURCES test_random_seed.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_xml_param_types
	SOURCES test_xml_param_types.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_plane_textures
	SOURCES test_plane_textures.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_plane_texture_render
	SOURCES test_plane_texture_render.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_slope_load
	SOURCES test_slope_load.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_slope_obstacles
	SOURCES test_slope_obstacles.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_static_blocks
	SOURCES test_static_blocks.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_model_scale
	SOURCES test_model_scale.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_drift_on_elevation
	SOURCES test_drift_on_elevation.cpp
	LINK_LIBRARIES mvsim::simulator
	)

mvsim_add_test(
	TARGET test_raytracer_primitives
	SOURCES test_raytracer_primitives.cpp
	LINK_LIBRARIES mvsim::raytracer
	)

mvsim_add_test(
	TARGET test_raytracer_bvh
	SOURCES test_raytracer_bvh.cpp
	LINK_LIBRARIES mvsim::raytracer
	)

mvsim_add_test(
	TARGET test_lidar3d_model
	SOURCES test_lidar3d_model.cpp
	LINK_LIBRARIES mvsim::raytracer
	)

mvsim_add_test(
	TARGET test_sky_visibility
	SOURCES test_sky_visibility.cpp
	LINK_LIBRARIES mvsim::raytracer
	)

mvsim_add_test(
	TARGET test_dataset_gen_e2e
	SOURCES test_dataset_gen_e2e.cpp
	LINK_LIBRARIES mvsim::simulator
	)
target_compile_definitions(test_dataset_gen_e2e PRIVATE
	MVSIM_DATASET_GEN_EXE_PATH="$<TARGET_FILE:mvsim-dataset-gen>"
	MVSIM_TUTORIAL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../mvsim_tutorial"
	)
add_dependencies(test_dataset_gen_e2e mvsim-dataset-gen)

mvsim_add_test(
	TARGET test_dataset_gen_cameras
	SOURCES test_dataset_gen_cameras.cpp
	LINK_LIBRARIES mvsim::simulator
	)
target_compile_definitions(test_dataset_gen_cameras PRIVATE
	MVSIM_DATASET_GEN_EXE_PATH="$<TARGET_FILE:mvsim-dataset-gen>"
	)
add_dependencies(test_dataset_gen_cameras mvsim-dataset-gen)

find_package(Eigen3 REQUIRED)
mvsim_add_test(
	TARGET test_bake_light
	SOURCES test_bake_light.cpp ${CMAKE_CURRENT_SOURCE_DIR}/../mvsim-bake-light/LightBaker.cpp
	LINK_LIBRARIES mvsim::simulator mvsim::raytracer Eigen3::Eigen
	)
target_compile_definitions(test_bake_light PRIVATE
	MVSIM_BAKE_LIGHT_EXE_PATH="$<TARGET_FILE:mvsim-bake-light>"
	)
add_dependencies(test_bake_light mvsim-bake-light)

mvsim_add_test(
	TARGET test_dataset_gen_block_geometry
	SOURCES test_dataset_gen_block_geometry.cpp ${CMAKE_CURRENT_SOURCE_DIR}/../mvsim-dataset-gen/SceneBuilder.cpp
	LINK_LIBRARIES mvsim::simulator mvsim::raytracer
	)
target_include_directories(test_dataset_gen_block_geometry PRIVATE
	${CMAKE_CURRENT_SOURCE_DIR}/../mvsim-dataset-gen
	)

mvsim_add_test(
	TARGET test_xml_if_in_instances
	SOURCES test_xml_if_in_instances.cpp
	LINK_LIBRARIES mvsim::simulator
	)
