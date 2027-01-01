cmake_minimum_required(VERSION 3.25)
# c too: ubuntu's vtk, pulled in by pcl, needs mpi's c target
project(vcortex VERSION 0.1.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)  # for clangd

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

# --- dependencies ---

# point-cloud algorithms (core) and pcd reading (io); pcl is an algorithm library here,
# entity types never hold pcl types
find_package(PCL 1.14 REQUIRED COMPONENTS common io kdtree search filters)
# static build (docker): pcl module targets leave flann out, and flann's pkg-config names the
# shared liblz4.so, so link flann explicitly against the lz4 archive
if(TARGET FLANN::FLANN)
  get_target_property(_flann FLANN::FLANN ALIASED_TARGET)  # pcl makes it an alias of flann's own
  if(NOT _flann)
    set(_flann FLANN::FLANN)
  endif()
  get_target_property(_flann_type ${_flann} TYPE)
  if(_flann_type STREQUAL "STATIC_LIBRARY")
    find_library(LZ4_STATIC_LIBRARY NAMES liblz4.a REQUIRED)
    set_property(TARGET ${_flann} PROPERTY INTERFACE_LINK_LIBRARIES ${LZ4_STATIC_LIBRARY})
  endif()
endif()
# vectors, boxes and rotations for the entities and the model; no version asked: eigen 5 rejects
# a 3.x request, and pcl already needs some eigen 3.3+
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(nlohmann_json 3.11 REQUIRED)
find_package(Threads REQUIRED)

# http + websocket server, pinned: v1.3.4 fixed an auth bypass in the websocket upgrade
# docker passes -DFETCHCONTENT_SOURCE_DIR_CROW=<dir>, so nothing is downloaded there
include(FetchContent)
FetchContent_Declare(Crow
  URL https://github.com/CrowCpp/Crow/archive/refs/tags/v1.3.4.tar.gz
  URL_HASH SHA256=6be759b3a648b41f0adc3a8408a53fd0243775217b4e32e8101d69e4aadf48cc
  DOWNLOAD_EXTRACT_TIMESTAMP ON
  SYSTEM)  # crow headers are not ours: no warnings from them
set(CROW_INSTALL OFF CACHE BOOL "" FORCE)
FetchContent_MakeAvailable(Crow)

# --- warnings ---

add_library(vcortex_warnings INTERFACE)
target_compile_options(vcortex_warnings INTERFACE
  $<$<CXX_COMPILER_ID:GNU,Clang>:-Wall -Wextra -Wpedantic -Wshadow -Wconversion>)

# --- vcortex_core: entities, model, app, io/formats, io/web/messages; c++, eigen and pcl only, no crow, no files ---

add_library(vcortex_core STATIC
  src/model/geometry/points.cpp
  src/model/geometry/vectors.cpp
  src/model/geometry/grids.cpp
  src/model/settings.cpp
  src/model/clean.cpp
  src/model/floor/floor.cpp
  src/model/align.cpp
  src/model/grid.cpp
  src/model/wall/walls.cpp
  src/model/rooms.cpp
  src/model/min_cut.cpp
  src/model/floor/free_space.cpp
  src/model/wall/outline.cpp
  src/model/model.cpp
  src/model/object/objects.cpp
  src/model/object/grid.cpp
  src/model/object/labels.cpp
  src/model/object/boxes.cpp
  src/app/store.cpp
  src/app/source.cpp
  src/app/settings.cpp
  src/app/state.cpp
  src/io/formats/format.cpp
  src/io/formats/json.cpp
  src/io/formats/dxf.cpp
  src/io/formats/ply.cpp
  src/io/web/messages/ingest.cpp
  src/io/web/messages/origin.cpp
  src/io/web/messages/raw_frame.cpp
  src/io/web/viewer_budget.cpp
  src/io/web/answers.cpp
)
target_include_directories(vcortex_core PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(vcortex_core SYSTEM PUBLIC ${PCL_INCLUDE_DIRS})
target_compile_definitions(vcortex_core PUBLIC ${PCL_DEFINITIONS})
target_compile_features(vcortex_core PUBLIC cxx_std_17)
target_link_libraries(vcortex_core
  PUBLIC
    pcl_common pcl_kdtree pcl_search pcl_filters
    $<TARGET_NAME_IF_EXISTS:FLANN::FLANN>
    Eigen3::Eigen
    nlohmann_json::nlohmann_json
  PRIVATE
    vcortex_warnings)

# --- vcortex_io: frameworks and drivers (crow, pcd files, threads) ---

add_library(vcortex_io STATIC
  src/io/files/config.cpp
  src/io/files/offline.cpp
  src/io/worker.cpp
  src/io/web/server.cpp
)
target_link_libraries(vcortex_io
  PUBLIC vcortex_core pcl_io Crow::Crow Threads::Threads
  PRIVATE vcortex_warnings)

# --- vcortex: the server ---

add_executable(vcortex src/main.cpp)
target_link_libraries(vcortex PRIVATE vcortex_io vcortex_warnings)

# --- tests: off in docker, which builds offline and copies no tests/ ---

include(CTest)
if(BUILD_TESTING)
  FetchContent_Declare(doctest
    URL https://github.com/doctest/doctest/archive/refs/tags/v2.4.12.tar.gz
    URL_HASH SHA256=73381c7aa4dee704bd935609668cf41880ea7f19fa0504a200e13b74999c2d70
    DOWNLOAD_EXTRACT_TIMESTAMP ON
    SYSTEM)
  set(DOCTEST_NO_INSTALL ON CACHE BOOL "" FORCE)
  FetchContent_MakeAvailable(doctest)

  add_executable(vcortex_tests
    tests/main.cpp
    tests/unit/model/floor/free_space_test.cpp
    tests/unit/model/floor/floor_test.cpp
    tests/unit/model/align_test.cpp
    tests/unit/model/rooms_test.cpp
    tests/unit/model/min_cut_test.cpp
    tests/unit/model/object/labels_test.cpp
    tests/unit/io/files/config_test.cpp
    tests/unit/model/geometry/vectors_test.cpp
    tests/unit/model/geometry/points_test.cpp
    tests/unit/model/geometry/grids_test.cpp
    tests/unit/entities/snapshot_test.cpp
    tests/unit/model/median_test.cpp
    tests/unit/model/clean_test.cpp
    tests/unit/model/object/objects_test.cpp
    tests/unit/model/model_test.cpp
    tests/unit/model/wall/outline_test.cpp
    tests/unit/model/wall/outline_detail_test.cpp
    tests/unit/model/grid_test.cpp
    tests/unit/model/settings_test.cpp
    tests/unit/io/web/messages/ingest_test.cpp
    tests/unit/io/web/messages/origin_test.cpp
    tests/unit/io/web/messages/raw_frame_test.cpp
    tests/unit/io/web/viewer_budget_test.cpp
    tests/unit/io/web/answers_test.cpp
    tests/unit/io/worker_test.cpp
    tests/unit/io/formats/json_test.cpp
    tests/unit/io/formats/dxf_test.cpp
    tests/unit/io/formats/ply_test.cpp
    tests/unit/app/store_test.cpp
    tests/unit/app/source_test.cpp
    tests/unit/app/settings_test.cpp
    tests/unit/app/state_test.cpp
    tests/unit/model/wall/walls_test.cpp
    tests/unit/model/object/boxes_test.cpp
    tests/unit/model/object/grid_test.cpp
    tests/integration/twin_test.cpp
    tests/integration/growing_building_test.cpp
  )
  target_include_directories(vcortex_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/tests)
  target_compile_definitions(vcortex_tests PRIVATE
    VCORTEX_SCENES_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/tests/integration/scenes"
    VCORTEX_ANSWERS_DIRECTORY="${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/io/web/answers"
    VCORTEX_MODEL_CONFIG_FILE="${CMAKE_CURRENT_SOURCE_DIR}/config/model.jsonc")
  # vcortex_io for the io tests; it brings vcortex_core along
  target_link_libraries(vcortex_tests PRIVATE vcortex_io doctest::doctest vcortex_warnings)
  add_test(NAME vcortex_tests COMMAND vcortex_tests)
  # a port outside 1..65535 gets the usage message, not a wrapped port; the timeout catches a
  # server that starts instead
  set(_config --config ${CMAKE_CURRENT_SOURCE_DIR}/config/model.jsonc)
  add_test(NAME vcortex_refuses_port_0 COMMAND vcortex ${_config} --port 0)
  add_test(NAME vcortex_refuses_port_70000 COMMAND vcortex ${_config} --port 70000)
  add_test(NAME vcortex_refuses_no_config COMMAND vcortex --port 9002)
  set_tests_properties(vcortex_refuses_port_0 vcortex_refuses_port_70000 vcortex_refuses_no_config
    PROPERTIES PASS_REGULAR_EXPRESSION "usage" TIMEOUT 5)
  # each folder includes only what Clean Architecture lets it; a script, so no build needed
  add_test(NAME vcortex_architecture
    COMMAND sh ${CMAKE_CURRENT_SOURCE_DIR}/tests/architecture_conformance.sh)
endif()

install(TARGETS vcortex RUNTIME DESTINATION bin)
install(DIRECTORY config/ DESTINATION share/vcortex/config)
