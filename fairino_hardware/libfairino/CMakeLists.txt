cmake_minimum_required(VERSION 3.16)
project(fairino_sdk LANGUAGES C CXX)
find_package(Threads REQUIRED)
option(FAIRINO_SERVOJ_PERSISTENT_TCP "Reuse the ServoJ XML-RPC connection" ON)
set(FAIRINO_SERVOJ_TIMEOUT_MS 60 CACHE STRING "ServoJ transport deadline in milliseconds")
if(NOT FAIRINO_SERVOJ_TIMEOUT_MS MATCHES "^[1-9][0-9]*$" OR FAIRINO_SERVOJ_TIMEOUT_MS GREATER 1000)
  message(FATAL_ERROR "FAIRINO_SERVOJ_TIMEOUT_MS must be an integer from 1 to 1000")
endif()
file(GLOB SDK_SOURCES CONFIGURE_DEPENDS
  src/src/Base/*.cpp src/src/Log/*.cpp src/src/Log/*.c
  src/src/Robot/*.cpp src/src/ComClient/*.cpp src/src/CNDE/*.cpp
  src/src/XmlRpc/*.cpp)
add_library(fairino_sdk SHARED ${SDK_SOURCES})
target_compile_features(fairino_sdk PRIVATE cxx_std_17)
target_compile_definitions(fairino_sdk PRIVATE LINUX_OPTION
  FAIRINO_SERVOJ_PERSISTENT_TCP=$<BOOL:${FAIRINO_SERVOJ_PERSISTENT_TCP}>
  FAIRINO_SERVOJ_TIMEOUT_MS=${FAIRINO_SERVOJ_TIMEOUT_MS})
target_include_directories(fairino_sdk PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  PRIVATE src/include/Base src/include/Log src/include/ComClient src/include/CNDE src/include/XmlRpc)
target_link_libraries(fairino_sdk PRIVATE Threads::Threads)
set_target_properties(fairino_sdk PROPERTIES OUTPUT_NAME fairino_mf_tcp VERSION 2.3.8 SOVERSION 2)
install(TARGETS fairino_sdk EXPORT fairino_hardware LIBRARY DESTINATION lib)
install(FILES LICENSE.sdk UPSTREAM.json DESTINATION share/fairino_hardware/sdk)
option(FAIRINO_SDK_TRANSPORT_TESTS "Build loopback-only SDK transport tests" OFF)
if(FAIRINO_SDK_TRANSPORT_TESTS)
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  find_program(UNSHARE_EXECUTABLE unshare REQUIRED)
  add_executable(sdk_udp_probe ../test/sdk_udp_probe.cpp)
  target_link_libraries(sdk_udp_probe PRIVATE fairino_sdk Threads::Threads)
  enable_testing()
  add_test(NAME sdk_udp_transport COMMAND ${UNSHARE_EXECUTABLE} -Urn
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../test/test_sdk_udp_transport.py
    --probe $<TARGET_FILE:sdk_udp_probe> --output ${CMAKE_CURRENT_BINARY_DIR}/transport-evidence)
  set_tests_properties(sdk_udp_transport PROPERTIES TIMEOUT 150 RUN_SERIAL TRUE)
  add_executable(sdk_cnde_probe ../test/sdk_cnde_probe.cpp)
  target_include_directories(sdk_cnde_probe PRIVATE src/include/CNDE src/include/ComClient
    src/include/XmlRpc src/include/Base src/include/Log)
  target_link_libraries(sdk_cnde_probe PRIVATE fairino_sdk Threads::Threads)
  add_test(NAME sdk_cnde_snapshot COMMAND ${UNSHARE_EXECUTABLE} -Urn
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../test/test_sdk_cnde_snapshot.py
    --probe $<TARGET_FILE:sdk_cnde_probe> --output ${CMAKE_CURRENT_BINARY_DIR}/cnde-evidence)
  set_tests_properties(sdk_cnde_snapshot PROPERTIES TIMEOUT 40 RUN_SERIAL TRUE)
  add_executable(sdk_servoj_probe ../test/sdk_servoj_probe.cpp)
  target_include_directories(sdk_servoj_probe PRIVATE src/include/XmlRpc)
  target_link_libraries(sdk_servoj_probe PRIVATE fairino_sdk Threads::Threads ${CMAKE_DL_LIBS})
  if(FAIRINO_SERVOJ_PERSISTENT_TCP)
    set(_transport_case_args "")
  else()
    set(_transport_case_args --case normal --legacy)
  endif()
  add_test(NAME sdk_servoj_transport COMMAND ${UNSHARE_EXECUTABLE} -Urn
    ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/../test/test_sdk_servoj_transport.py
    --prepare-loopback --probe $<TARGET_FILE:sdk_servoj_probe>
    --output ${CMAKE_CURRENT_BINARY_DIR}/tcp-transport-evidence ${_transport_case_args})
  set_tests_properties(sdk_servoj_transport PROPERTIES TIMEOUT 150 RUN_SERIAL TRUE)
endif()
