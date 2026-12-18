set(MODULE_NAME "msgs")
project(mvsim-${MODULE_NAME} LANGUAGES CXX VERSION ${MVSIM_VERSION})

if (NOT MVSIM_WITH_PROTOBUF)
  message(FATAL_ERROR "Cannot build this module without protobuf")
endif()

# Protobuf messages:
set(PROTOBUF_FILE_NAMES
  AdvertiseServiceRequest.proto
  AdvertiseTopicRequest.proto
  CallService.proto
  GenericAnswer.proto
  GenericObservation.proto
  GetServiceInfoAnswer.proto
  GetServiceInfoRequest.proto
  ListNodesAnswer.proto
  ListNodesRequest.proto
  ListTopicsAnswer.proto
  ListTopicsRequest.proto
  ObservationLidar2D.proto
  Pose.proto
  RegisterNodeAnswer.proto
  RegisterNodeRequest.proto
  RuntimeObject.proto
  SrvGetAllPoses.proto
  SrvGetAllPosesAnswer.proto
  SrvGetLightState.proto
  SrvGetLightStateAnswer.proto
  SrvGetPose.proto
  SrvGetPoseAnswer.proto
  SrvGetSimulationState.proto
  SrvGetSimulationStateAnswer.proto
  SrvGetVideoRecordingStatus.proto
  SrvGetVideoRecordingStatusAnswer.proto
  SrvInsertEntities.proto
  SrvInsertEntitiesAnswer.proto
  SrvRemoveEntities.proto
  SrvRemoveEntitiesAnswer.proto
  SrvRemoveObjects.proto
  SrvRemoveObjectsAnswer.proto
  SrvSetControllerTwist.proto
  SrvSetControllerTwistAnswer.proto
  SrvSetLightState.proto
  SrvSetLightStateAnswer.proto
  SrvSetPose.proto
  SrvSetPoseAnswer.proto
  SrvSetPoseTwist.proto
  SrvSetPoseTwistAnswer.proto
  SrvSetSimulationState.proto
  SrvSetSimulationStateAnswer.proto
  SrvShutdown.proto
  SrvShutdownAnswer.proto
  SrvSpawnObjects.proto
  SrvSpawnObjectsAnswer.proto
  SrvStartVideoRecording.proto
  SrvStartVideoRecordingAnswer.proto
  SrvStepSimulation.proto
  SrvStepSimulationAnswer.proto
  SrvStopVideoRecording.proto
  SrvStopVideoRecordingAnswer.proto
  SubscribeAnswer.proto
  SubscribeRequest.proto
  TimeStampedPose.proto
  TopicInfo.proto
  Twist.proto
  UnregisterNodeRequest.proto
)
set(PROTOBUF_DEFINITION_FILES "")
foreach(f ${PROTOBUF_FILE_NAMES})
  list(APPEND PROTOBUF_DEFINITION_FILES "${CMAKE_CURRENT_SOURCE_DIR}/proto/${f}")
endforeach()
protobuf_generate_cpp(PROTO_SRCS PROTO_HDRS ${PROTOBUF_DEFINITION_FILES})

# Declare the target (a library)
add_library(${PROJECT_NAME}
  ${PROTO_SRCS} ${PROTO_HDRS}
  ${PROTOBUF_DEFINITION_FILES}
)
#mvsim_set_target_build_options(${PROJECT_NAME})
source_group(ProtobufMessages FILES
  ${PROTO_SRCS} ${PROTO_HDRS}
  ${PROTOBUF_DEFINITION_FILES}
)
set(PACKAGE_DEPENDENCIES Protobuf)
mvsim_common_target_settings(${MODULE_NAME})

target_link_libraries(${PROJECT_NAME} PUBLIC protobuf::libprotobuf)

if (MVSIM_WITH_PROTOBUF)

	# Make a copy of headers so they appear under the same local
	# path for both, INSTALL and BUILD interfaces:
	file(MAKE_DIRECTORY ${CMAKE_CURRENT_BINARY_DIR}/mvsim/mvsim-msgs/)
	add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
		COMMAND ${CMAKE_COMMAND} -E copy ${PROTO_HDRS} ${CMAKE_CURRENT_BINARY_DIR}/mvsim/mvsim-msgs/
	)

	# Python package "mvsim_msgs": the protoc-generated *_pb2.py modules.
	if (MVSIM_WITH_PYTHON)
		protobuf_generate_python(PROTO_PY_FILES ${PROTOBUF_DEFINITION_FILES})

		set(PY_PKG_DIR ${MVSIM_PYTHON_BUILD_DIRECTORY}/mvsim_msgs)
		configure_file(python/__init__.py ${PY_PKG_DIR}/__init__.py COPYONLY)
		set(PY_PKG_FILES ${PY_PKG_DIR}/__init__.py)

		foreach(PY_IN ${PROTO_PY_FILES})
			get_filename_component(PY_NAME ${PY_IN} NAME)
			add_custom_command(
				OUTPUT ${PY_PKG_DIR}/${PY_NAME}
				COMMAND ${CMAKE_COMMAND}
					-DIN=${PY_IN} -DOUT=${PY_PKG_DIR}/${PY_NAME}
					-P ${mvsim_SOURCE_DIR}/cmake/fix-pb2-imports.cmake
				DEPENDS ${PY_IN} ${mvsim_SOURCE_DIR}/cmake/fix-pb2-imports.cmake
				VERBATIM
			)
			list(APPEND PY_PKG_FILES ${PY_PKG_DIR}/${PY_NAME})
		endforeach()
		add_custom_target(mvsim-msgs-python ALL DEPENDS ${PY_PKG_FILES})

		install(FILES ${PY_PKG_FILES}
			DESTINATION ${MVSIM_PYTHON_INSTALL_DIR}/mvsim_msgs
		)
	endif()
	
	target_include_directories(${PROJECT_NAME}
		SYSTEM PUBLIC
			#$<BUILD_INTERFACE:${Protobuf_INCLUDE_DIRS}>
			$<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
			$<INSTALL_INTERFACE:include>
	)

	install(
	FILES
	  ${PROTO_HDRS}
	DESTINATION
	  ${CMAKE_INSTALL_INCLUDEDIR}/mvsim/mvsim-msgs/
	)
	install(
	FILES
	  ${PROTOBUF_DEFINITION_FILES}
	DESTINATION
	  ${CMAKE_INSTALL_INCLUDEDIR}/mvsim/mvsim-msgs/proto/
	)
endif()


if (NOT MSVC)
  # silent warnings for older protobuf versions:
  target_compile_options(${PROJECT_NAME} PRIVATE -Wno-suggest-override)
endif()
