project(mvsim-dataset-gen)

find_package(CLI11 REQUIRED)
# The OpenGL context of the camera renderers (without EGL, runs with cameras
# stop with an error):
find_package(OpenGL COMPONENTS EGL)

add_executable(${PROJECT_NAME}
	main.cpp
	SceneBuilder.h
	SceneBuilder.cpp
	TrajectorySource.h
	TrajectorySource.cpp
	LidarSimulator.h
	LidarSimulator.cpp
	ImuSimulator.h
	ImuSimulator.cpp
	OdometrySimulator.h
	OdometrySimulator.cpp
	GroundTruthYaml.h
	GroundTruthYaml.cpp
	CameraSimulator.h
	CameraSimulator.cpp
)
target_link_libraries(
	${PROJECT_NAME}
	mvsim::simulator
	mvsim::raytracer
	CLI11::CLI11
	${CMAKE_THREAD_LIBS_INIT}
)

if(OpenGL_EGL_FOUND AND TARGET OpenGL::EGL)
	target_link_libraries(${PROJECT_NAME} OpenGL::EGL)
	target_compile_definitions(${PROJECT_NAME} PRIVATE MVSIM_DATASET_GEN_HAS_EGL)
else()
	message(STATUS "mvsim-dataset-gen: EGL not found, cameras cannot be rendered")
endif()

if(TBB_FOUND)
	target_link_libraries(${PROJECT_NAME} TBB::tbb)
	target_compile_definitions(${PROJECT_NAME} PRIVATE MVSIM_HAS_TBB)
endif()

mvsim_set_target_build_options(${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} DESTINATION bin)
