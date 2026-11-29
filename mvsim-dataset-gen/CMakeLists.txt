project(mvsim-dataset-gen)

find_package(CLI11 REQUIRED)
# The OpenGL context of the camera renderers:
find_package(OpenGL REQUIRED COMPONENTS EGL)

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
	OpenGL::EGL
	${CMAKE_THREAD_LIBS_INIT}
)

if(TBB_FOUND)
	target_link_libraries(${PROJECT_NAME} TBB::tbb)
	target_compile_definitions(${PROJECT_NAME} PRIVATE MVSIM_HAS_TBB)
endif()

mvsim_set_target_build_options(${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} DESTINATION bin)
