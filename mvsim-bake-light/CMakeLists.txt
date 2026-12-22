project(mvsim-bake-light)

find_package(CLI11 REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(${PROJECT_NAME}
	main.cpp
	LightBaker.h
	LightBaker.cpp
)
target_link_libraries(
	${PROJECT_NAME}
	mvsim::simulator
	mvsim::raytracer
	CLI11::CLI11
	Eigen3::Eigen
	${CMAKE_THREAD_LIBS_INIT}
)
mvsim_set_target_build_options(${PROJECT_NAME})

install(TARGETS ${PROJECT_NAME} DESTINATION bin)
