set(MODULE_NAME "comms")
project(mvsim-${MODULE_NAME} LANGUAGES CXX VERSION ${MVSIM_VERSION})

set(Comms_SRCS
	src/Comms/Client.cpp
	src/Comms/Server.cpp
	src/Comms/common.cpp
	include/mvsim/Comms/Client.h
	include/mvsim/Comms/Server.h
	include/mvsim/Comms/common.h
	include/mvsim/Comms/ports.h
	include/mvsim/Comms/zmq_fwrds.h
	include/mvsim/Comms/zmq_monitor.h
)

# Declare the target (a library)
add_library(${PROJECT_NAME}
	${Comms_SRCS}
)
mvsim_set_target_build_options(${PROJECT_NAME})

source_group(Comms FILES ${Comms_SRCS})

set(PACKAGE_DEPENDENCIES
  mrpt_system
  mrpt_io
  mrpt_serialization
  mvsim-msgs
  Protobuf
  )
mvsim_common_target_settings(${MODULE_NAME})

target_link_libraries(${PROJECT_NAME}
 PRIVATE
	${CMAKE_THREAD_LIBS_INIT}
	${ZeroMQ_LIBRARY}
 PUBLIC
	protobuf::libprotobuf
	mrpt::mrpt_system
	mrpt::mrpt_io
	mrpt::mrpt_serialization
	mvsim::msgs
)

# =========== Python wrapper ==================
if (MVSIM_WITH_PYTHON)
  # Different versions of pybind11 required different generated-sources:
  string(REGEX MATCH "^([0-9]+)\\.([0-9]+)\\.([0-9]+)" PYBIND11_VERSION_MATCH ${pybind11_VERSION})
  set(PYBIND11_MAJOR_VERSION ${CMAKE_MATCH_1})
  set(PYBIND11_MINOR_VERSION ${CMAKE_MATCH_2})
  set(PYBIND11_PATCH_VERSION ${CMAKE_MATCH_3})

  if ($ENV{VERBOSE})
    message(STATUS "PYBIND11_VERSION         : ${PYBIND11_MAJOR_VERSION}.${PYBIND11_MINOR_VERSION}.${PYBIND11_PATCH_VERSION}")
  endif()

  set(PY_SRCS_DIR ${CMAKE_CURRENT_LIST_DIR}/python/generated-sources-pybind)

  if (NOT EXISTS ${PY_SRCS_DIR})
	message(WARNING "Skipping python wrapper due to missing wrapper C++ files for especific pybind11 version ${PYBIND11_MM_VERSION}: expected directory '${PY_SRCS_DIR}'")
  else()
	# Generated files, as listed in pymvsim_comms.sources:
	set(PY_SRCS
		${PY_SRCS_DIR}/pymvsim_comms.cpp
		${PY_SRCS_DIR}/std/exception.cpp
		${PY_SRCS_DIR}/std/stdexcept.cpp
		${PY_SRCS_DIR}/mvsim/Comms/common.cpp
		${PY_SRCS_DIR}/mvsim/Comms/Client.cpp
	)

	pybind11_add_module(pymvsim_${MODULE_NAME}
		${PY_SRCS}
		)
	target_link_libraries(pymvsim_${MODULE_NAME} PUBLIC ${PROJECT_NAME})
	target_compile_definitions(pymvsim_${MODULE_NAME} PRIVATE 
		PYBIND11_MAJOR_VERSION=${PYBIND11_MAJOR_VERSION}
		PYBIND11_MINOR_VERSION=${PYBIND11_MINOR_VERSION}
		PYBIND11_PATCH_VERSION=${PYBIND11_PATCH_VERSION}
		)

	# Python package "mvsim_comms":
	set(PY_PKG_DIR ${MVSIM_PYTHON_BUILD_DIRECTORY}/mvsim_${MODULE_NAME})
	# (The generator expression avoids a per-configuration subdirectory with
	# multi-config generators, so the module stays next to __init__.py)
	set_target_properties(pymvsim_${MODULE_NAME} PROPERTIES
		LIBRARY_OUTPUT_DIRECTORY $<1:${PY_PKG_DIR}>
	)
	configure_file(python/__init__.py ${PY_PKG_DIR}/__init__.py COPYONLY)

	install(TARGETS pymvsim_${MODULE_NAME}
		LIBRARY DESTINATION ${MVSIM_PYTHON_INSTALL_DIR}/mvsim_${MODULE_NAME}
	)
	install(FILES ${PY_PKG_DIR}/__init__.py
		DESTINATION ${MVSIM_PYTHON_INSTALL_DIR}/mvsim_${MODULE_NAME}
	)
  endif()

endif()
