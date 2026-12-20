cmake_minimum_required(VERSION 3.16)
project(arc)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
  set_property(CACHE CMAKE_BUILD_TYPE PROPERTY STRINGS
    Debug Release RelWithDebInfo MinSizeRel)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT Python3_EXECUTABLE AND EXISTS "/usr/bin/python3")
  set(Python3_EXECUTABLE "/usr/bin/python3")
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(nlohmann_json REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(OpenMP REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Eigen3 REQUIRED CONFIG)
find_package(NLopt REQUIRED)
find_package(TBB REQUIRED)
find_package(fmt REQUIRED)
find_package(urdf REQUIRED)
find_package(kdl_parser REQUIRED)
find_path(TINYXML2_INCLUDE_DIR tinyxml2.h REQUIRED)
find_library(TINYXML2_LIBRARY tinyxml2 REQUIRED)
find_path(SOPHUS_INCLUDE_DIR sophus/se3.hpp PATHS /opt/ros/humble/include REQUIRED)

file(GLOB LKH_SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/third_party/lkh/src/*.c)
add_library(arc_lkh STATIC
  ${LKH_SOURCES}
  third_party/lkh/lkh_mtsp_interface.cpp
)
target_include_directories(arc_lkh PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/third_party/lkh/include
)
target_compile_options(arc_lkh PRIVATE -w -fcommon)
target_link_libraries(arc_lkh PRIVATE m)

add_library(arc INTERFACE)
add_library(arc::arc ALIAS arc)

target_include_directories(arc INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_include_directories(arc SYSTEM INTERFACE
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${NLOPT_INCLUDE_DIRS}
  ${TINYXML2_INCLUDE_DIR}
)

target_link_libraries(arc INTERFACE
  arc_lkh
  rclcpp::rclcpp
  Eigen3::Eigen
  ${PCL_COMMON_LIBRARY}
  opencv_core
  geometry_msgs::geometry_msgs
  visualization_msgs::visualization_msgs
  ${NLOPT_LIBRARIES}
  urdf::urdf
  kdl_parser::kdl_parser
  orocos-kdl
  ${TINYXML2_LIBRARY}
)

add_library(arc_vio INTERFACE)
add_library(arc::vio ALIAS arc_vio)

target_include_directories(arc_vio INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_definitions(arc_vio INTERFACE EIGEN_DONT_PARALLELIZE)

target_include_directories(arc_vio SYSTEM INTERFACE
  ${SOPHUS_INCLUDE_DIR}
)

target_link_libraries(arc_vio INTERFACE
  Eigen3::Eigen
  fmt::fmt
  TBB::tbb
  opencv_core
  opencv_imgproc
  opencv_features2d
  nlohmann_json::nlohmann_json
  yaml-cpp
)

add_library(arc_lio INTERFACE)
add_library(arc::lio ALIAS arc_lio)

target_include_directories(arc_lio INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_compile_definitions(arc_lio INTERFACE EIGEN_DONT_PARALLELIZE)

target_include_directories(arc_lio SYSTEM INTERFACE
  ${PCL_INCLUDE_DIRS}
  ${SOPHUS_INCLUDE_DIR}
)

target_link_libraries(arc_lio INTERFACE
  pthread
  Eigen3::Eigen
  ${PCL_COMMON_LIBRARY}
  ${PCL_FILTERS_LIBRARY}
  OpenMP::OpenMP_CXX
  fmt::fmt
  yaml-cpp
)

add_library(arc_grasp INTERFACE)
add_library(arc::grasp ALIAS arc_grasp)

target_include_directories(arc_grasp INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(arc_grasp INTERFACE
  arc
  Eigen3::Eigen
  yaml-cpp
)

option(ARC_BUILD_GRASP_MPC "Build the acados UAM MPC wrapper" OFF)
if(ARC_BUILD_GRASP_MPC)
  set(ACADOS_SOURCE_DIR "$ENV{ACADOS_SOURCE_DIR}" CACHE PATH "acados source/install directory")
  if(NOT EXISTS "${ACADOS_SOURCE_DIR}/include/acados")
    message(FATAL_ERROR "ACADOS_SOURCE_DIR must point to an acados installation")
  endif()

  find_library(ACADOS_LIBRARY NAMES acados PATHS "${ACADOS_SOURCE_DIR}/lib")
  find_library(BLASFEO_LIBRARY NAMES blasfeo PATHS "${ACADOS_SOURCE_DIR}/lib")
  find_library(HPIPM_LIBRARY NAMES hpipm PATHS "${ACADOS_SOURCE_DIR}/lib")
  if(NOT ACADOS_LIBRARY OR NOT BLASFEO_LIBRARY OR NOT HPIPM_LIBRARY)
    message(FATAL_ERROR "acados libraries not found under ${ACADOS_SOURCE_DIR}/lib")
  endif()

  file(GLOB_RECURSE UAM_MPC_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/uam_mpc/*.c")
  list(FILTER UAM_MPC_SOURCES EXCLUDE REGEX "/main_.*\\.c$")
  list(FILTER UAM_MPC_SOURCES EXCLUDE REGEX "/acados_sim_solver_.*\\.c$")

  add_library(arc_grasp_solver STATIC ${UAM_MPC_SOURCES})
  target_include_directories(arc_grasp_solver PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/uam_mpc>
    $<INSTALL_INTERFACE:include/uam_mpc>
  )
  target_include_directories(arc_grasp_solver SYSTEM PRIVATE
    "${ACADOS_SOURCE_DIR}/include"
    "${ACADOS_SOURCE_DIR}/include/acados"
    "${ACADOS_SOURCE_DIR}/include/blasfeo/include"
    "${ACADOS_SOURCE_DIR}/include/hpipm/include"
  )
  target_compile_options(arc_grasp_solver PRIVATE -O3 -fPIC -w)
  target_link_libraries(arc_grasp_solver PUBLIC
    "${ACADOS_LIBRARY}"
    "${BLASFEO_LIBRARY}"
    "${HPIPM_LIBRARY}"
    m
  )

  add_library(arc_grasp_mpc INTERFACE)
  add_library(arc::grasp_mpc ALIAS arc_grasp_mpc)
  target_include_directories(arc_grasp_mpc INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/uam_mpc>
    $<INSTALL_INTERFACE:include/uam_mpc>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/acados>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/blasfeo/include>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/hpipm/include>
  )
  target_link_libraries(arc_grasp_mpc INTERFACE
    arc_grasp
    arc_grasp_solver
  )

  install(TARGETS arc_grasp_solver
    EXPORT export_arc
    ARCHIVE DESTINATION lib
  )
  install(TARGETS arc_grasp_mpc
    EXPORT export_arc
  )
  install(DIRECTORY third_party/acados_generated/uam_mpc/
    DESTINATION include/uam_mpc
    FILES_MATCHING PATTERN "*.h"
  )

  file(GLOB_RECURSE UAM_MPC_UNDERACTUATED_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/uam_mpc_underactuated/*.c")
  list(FILTER UAM_MPC_UNDERACTUATED_SOURCES EXCLUDE REGEX "/main_.*\\.c$")
  list(FILTER UAM_MPC_UNDERACTUATED_SOURCES EXCLUDE REGEX "/acados_sim_solver_.*\\.c$")

  add_library(arc_grasp_solver_underactuated STATIC ${UAM_MPC_UNDERACTUATED_SOURCES})
  target_include_directories(arc_grasp_solver_underactuated PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/uam_mpc_underactuated>
    $<INSTALL_INTERFACE:include/uam_mpc_underactuated>
  )
  target_include_directories(arc_grasp_solver_underactuated SYSTEM PRIVATE
    "${ACADOS_SOURCE_DIR}/include"
    "${ACADOS_SOURCE_DIR}/include/acados"
    "${ACADOS_SOURCE_DIR}/include/blasfeo/include"
    "${ACADOS_SOURCE_DIR}/include/hpipm/include"
  )
  target_compile_options(arc_grasp_solver_underactuated PRIVATE -O3 -fPIC -w)
  target_link_libraries(arc_grasp_solver_underactuated PUBLIC
    "${ACADOS_LIBRARY}"
    "${BLASFEO_LIBRARY}"
    "${HPIPM_LIBRARY}"
    m
  )

  add_library(arc_grasp_mpc_underactuated INTERFACE)
  add_library(arc::grasp_mpc_underactuated ALIAS arc_grasp_mpc_underactuated)
  target_include_directories(arc_grasp_mpc_underactuated INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/uam_mpc_underactuated>
    $<INSTALL_INTERFACE:include/uam_mpc_underactuated>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/acados>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/blasfeo/include>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/hpipm/include>
  )
  target_link_libraries(arc_grasp_mpc_underactuated INTERFACE
    arc_grasp
    arc_grasp_solver_underactuated
  )

  install(TARGETS arc_grasp_solver_underactuated
    EXPORT export_arc
    ARCHIVE DESTINATION lib
  )
  install(TARGETS arc_grasp_mpc_underactuated
    EXPORT export_arc
  )
  install(DIRECTORY third_party/acados_generated/uam_mpc_underactuated/
    DESTINATION include/uam_mpc_underactuated
    FILES_MATCHING PATTERN "*.h"
  )

  file(GLOB_RECURSE WRENCH_MHE_SOURCES
    "${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/wrench_mhe/*.c")
  list(FILTER WRENCH_MHE_SOURCES EXCLUDE REGEX "/main_.*\\.c$")
  list(FILTER WRENCH_MHE_SOURCES EXCLUDE REGEX "/acados_sim_solver_.*\\.c$")

  add_library(arc_wrench_mhe_solver STATIC ${WRENCH_MHE_SOURCES})
  target_include_directories(arc_wrench_mhe_solver PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/wrench_mhe>
    $<INSTALL_INTERFACE:include/wrench_mhe>
  )
  target_include_directories(arc_wrench_mhe_solver SYSTEM PRIVATE
    "${ACADOS_SOURCE_DIR}/include"
    "${ACADOS_SOURCE_DIR}/include/acados"
    "${ACADOS_SOURCE_DIR}/include/blasfeo/include"
    "${ACADOS_SOURCE_DIR}/include/hpipm/include"
  )
  target_compile_options(arc_wrench_mhe_solver PRIVATE -O3 -fPIC -w)
  target_link_libraries(arc_wrench_mhe_solver PUBLIC
    "${ACADOS_LIBRARY}"
    "${BLASFEO_LIBRARY}"
    "${HPIPM_LIBRARY}"
    m
  )

  add_library(arc_wrench_mhe INTERFACE)
  add_library(arc::wrench_mhe ALIAS arc_wrench_mhe)
  target_include_directories(arc_wrench_mhe INTERFACE
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/third_party/acados_generated/wrench_mhe>
    $<INSTALL_INTERFACE:include/wrench_mhe>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/acados>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/blasfeo/include>
    $<BUILD_INTERFACE:${ACADOS_SOURCE_DIR}/include/hpipm/include>
  )
  target_link_libraries(arc_wrench_mhe INTERFACE
    arc_grasp
    arc_wrench_mhe_solver
  )

  install(TARGETS arc_wrench_mhe_solver
    EXPORT export_arc
    ARCHIVE DESTINATION lib
  )
  install(TARGETS arc_wrench_mhe
    EXPORT export_arc
  )
  install(DIRECTORY third_party/acados_generated/wrench_mhe/
    DESTINATION include/wrench_mhe
    FILES_MATCHING PATTERN "*.h"
  )
endif()

install(DIRECTORY include/
  DESTINATION include
)

install(TARGETS arc arc_vio arc_lio arc_grasp
  EXPORT export_arc
)

install(TARGETS arc_lkh
  EXPORT export_arc
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(EXPORT export_arc
  NAMESPACE arc::
  DESTINATION share/${PROJECT_NAME}/cmake
)

ament_export_targets(export_arc)
ament_export_dependencies(
  rclcpp
  geometry_msgs
  visualization_msgs
  Eigen3
  PCL
  OpenCV
  NLopt
  TBB
  OpenMP
  fmt
  nlohmann_json
  yaml-cpp
  urdf
  kdl_parser
  orocos_kdl_vendor
)
ament_export_include_directories(include)

if(BUILD_TESTING)
  add_compile_definitions(
    ARC_TEST_URDF_PATH="${CMAKE_CURRENT_SOURCE_DIR}/../bringup/urdf/ua_quad.urdf"
  )
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_iterm test/test_iterm.cc)
  if(TARGET test_iterm)
    target_link_libraries(test_iterm arc_grasp)
  endif()

  ament_add_gtest(test_graspconfig test/test_graspconfig.cc)
  if(TARGET test_graspconfig)
    target_link_libraries(test_graspconfig arc yaml-cpp)
    ament_target_dependencies(test_graspconfig rclcpp)
    target_compile_definitions(test_graspconfig PRIVATE
      ARC_BRINGUP_CONFIG_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../bringup/config")
  endif()

  ament_add_gtest(test_planning test/test_planning.cc)
  if(TARGET test_planning)
    target_link_libraries(test_planning arc)
    ament_target_dependencies(test_planning rclcpp)
  endif()

  ament_add_gtest(test_bsplineopt test/test_bsplineopt.cc)
  if(TARGET test_bsplineopt)
    target_link_libraries(test_bsplineopt arc)
    ament_target_dependencies(test_bsplineopt rclcpp)
  endif()

  ament_add_gtest(test_graph_search test/test_graph_search.cc)
  if(TARGET test_graph_search)
    target_link_libraries(test_graph_search arc)
    ament_target_dependencies(test_graph_search rclcpp)
  endif()

  ament_add_gtest(test_planning_visualization test/test_planning_visualization.cc)
  if(TARGET test_planning_visualization)
    target_link_libraries(test_planning_visualization arc)
    ament_target_dependencies(test_planning_visualization rclcpp visualization_msgs)
  endif()

  ament_add_gtest(test_fastplanner test/test_fastplanner.cc)
  if(TARGET test_fastplanner)
    target_link_libraries(test_fastplanner arc)
    ament_target_dependencies(test_fastplanner rclcpp)
  endif()

  ament_add_gtest(test_frontiermanager test/test_frontiermanager.cc)
  if(TARGET test_frontiermanager)
    target_link_libraries(test_frontiermanager arc)
    ament_target_dependencies(test_frontiermanager rclcpp)
  endif()

  ament_add_gtest(test_uniformgrid test/test_uniformgrid.cc)
  if(TARGET test_uniformgrid)
    target_link_libraries(test_uniformgrid arc)
    ament_target_dependencies(test_uniformgrid rclcpp)
  endif()

  ament_add_gtest(test_hgrid test/test_hgrid.cc)
  if(TARGET test_hgrid)
    target_link_libraries(test_hgrid arc)
    ament_target_dependencies(test_hgrid rclcpp)
  endif()

  ament_add_gtest(test_multimapmanager test/test_multimapmanager.cc)
  if(TARGET test_multimapmanager)
    target_link_libraries(test_multimapmanager arc)
    ament_target_dependencies(test_multimapmanager rclcpp)
  endif()

  ament_add_gtest(test_gridfusion test/test_gridfusion.cc)
  if(TARGET test_gridfusion)
    target_link_libraries(test_gridfusion arc)
    ament_target_dependencies(test_gridfusion rclcpp)
  endif()

  ament_add_gtest(test_tsp test/test_tsp.cc)
  if(TARGET test_tsp)
    target_link_libraries(test_tsp arc)
    ament_target_dependencies(test_tsp rclcpp)
  endif()

  ament_add_gtest(test_exploration test/test_exploration.cc)
  if(TARGET test_exploration)
    target_link_libraries(test_exploration arc)
    ament_target_dependencies(test_exploration rclcpp)
  endif()

  ament_add_gtest(test_swarm test/test_swarm.cc)
  if(TARGET test_swarm)
    target_link_libraries(test_swarm arc)
    ament_target_dependencies(test_swarm rclcpp)
  endif()

  ament_add_gtest(test_diagnostics test/test_diagnostics.cc)
  if(TARGET test_diagnostics)
    target_link_libraries(test_diagnostics arc)
    ament_target_dependencies(test_diagnostics rclcpp)
  endif()

  ament_add_gtest(test_vio test/test_vio.cc test/test_vio_odr.cc)
  if(TARGET test_vio)
    target_link_libraries(test_vio arc_vio)
    target_compile_options(test_vio PRIVATE -O0 -g0)
  endif()

  ament_add_gtest(test_lio test/test_lio.cc)
  if(TARGET test_lio)
    target_link_libraries(test_lio arc_lio)
    target_compile_options(test_lio PRIVATE -O0 -g0)
  endif()

  ament_add_gtest(test_lio_odr test/test_lio_odr.cc test/test_lio_odr2.cc)
  if(TARGET test_lio_odr)
    target_link_libraries(test_lio_odr arc_lio)
    target_compile_options(test_lio_odr PRIVATE -O0 -g0)
  endif()

  ament_add_gtest(test_grasp_geometry test/test_grasp_geometry.cc)
  if(TARGET test_grasp_geometry)
    target_link_libraries(test_grasp_geometry arc_grasp)
  endif()

  ament_add_gtest(test_eemodel test/test_eemodel.cc)
  if(TARGET test_eemodel)
    target_link_libraries(test_eemodel arc_grasp)
  endif()

  ament_add_gtest(test_targettracker test/test_targettracker.cc)
  if(TARGET test_targettracker)
    target_link_libraries(test_targettracker arc_grasp)
  endif()

  ament_add_gtest(test_obstaclefield test/test_obstaclefield.cc)
  if(TARGET test_obstaclefield)
    target_link_libraries(test_obstaclefield arc_grasp)
  endif()

  ament_add_gtest(test_graspgoalbuilder test/test_graspgoalbuilder.cc)
  if(TARGET test_graspgoalbuilder)
    target_link_libraries(test_graspgoalbuilder arc_grasp)
  endif()

  ament_add_gtest(test_mpcreferenceadapter test/test_mpcreferenceadapter.cc)
  if(TARGET test_mpcreferenceadapter)
    target_link_libraries(test_mpcreferenceadapter arc_grasp)
  endif()

  ament_add_gtest(test_tasktrajectory test/test_tasktrajectory.cc)
  if(TARGET test_tasktrajectory)
    target_link_libraries(test_tasktrajectory arc_grasp)
  endif()

  ament_add_gtest(test_graspskills test/test_graspskills.cc)
  if(TARGET test_graspskills)
    target_link_libraries(test_graspskills arc_grasp)
  endif()

  ament_add_gtest(test_taskfactory test/test_taskfactory.cc)
  if(TARGET test_taskfactory)
    target_link_libraries(test_taskfactory arc_grasp)
  endif()

  ament_add_gtest(test_skill test/test_skill.cc)
  if(TARGET test_skill)
    target_link_libraries(test_skill arc_grasp)
  endif()

  ament_add_gtest(test_contactskills test/test_contactskills.cc)
  if(TARGET test_contactskills)
    target_link_libraries(test_contactskills arc_grasp)
  endif()

  ament_add_gtest(test_safety test/test_safety.cc)
  if(TARGET test_safety)
    target_link_libraries(test_safety arc_grasp)
  endif()

  ament_add_gtest(test_wrenchestimator test/test_wrenchestimator.cc)
  if(TARGET test_wrenchestimator)
    target_link_libraries(test_wrenchestimator arc_grasp)
  endif()

  ament_add_gtest(test_armdynamics test/test_armdynamics.cc)
  if(TARGET test_armdynamics)
    target_link_libraries(test_armdynamics arc_grasp)
  endif()

  ament_add_gtest(test_robotmodel test/test_robotmodel.cc)
  if(TARGET test_robotmodel)
    target_link_libraries(test_robotmodel arc_grasp)
  endif()

  ament_add_gtest(test_actuatorwrenchsource test/test_actuatorwrenchsource.cc)
  if(TARGET test_actuatorwrenchsource)
    target_link_libraries(test_actuatorwrenchsource arc_grasp)
  endif()

  ament_add_gtest(test_graspverifier test/test_graspverifier.cc)
  if(TARGET test_graspverifier)
    target_link_libraries(test_graspverifier arc_grasp)
  endif()

  if(ARC_BUILD_GRASP_MPC)
    ament_add_gtest(test_fullyact test/test_fullyact.cc)
    if(TARGET test_fullyact)
      target_link_libraries(test_fullyact arc_grasp_mpc)
      set_target_properties(test_fullyact PROPERTIES BUILD_RPATH "${ACADOS_SOURCE_DIR}/lib")
      set_tests_properties(test_fullyact PROPERTIES ENVIRONMENT "LD_LIBRARY_PATH=${ACADOS_SOURCE_DIR}/lib")
    endif()

    ament_add_gtest(test_graspcontroller test/test_graspcontroller.cc)
    if(TARGET test_graspcontroller)
      target_link_libraries(test_graspcontroller arc_grasp_mpc arc_grasp_mpc_underactuated)
      set_target_properties(test_graspcontroller PROPERTIES BUILD_RPATH "${ACADOS_SOURCE_DIR}/lib")
      set_tests_properties(test_graspcontroller PROPERTIES ENVIRONMENT "LD_LIBRARY_PATH=${ACADOS_SOURCE_DIR}/lib")
    endif()

    ament_add_gtest(test_underact test/test_underact.cc)
    if(TARGET test_underact)
      target_link_libraries(test_underact arc_grasp_mpc arc_grasp_mpc_underactuated)
      set_target_properties(test_underact PROPERTIES BUILD_RPATH "${ACADOS_SOURCE_DIR}/lib")
      set_tests_properties(test_underact PROPERTIES ENVIRONMENT "LD_LIBRARY_PATH=${ACADOS_SOURCE_DIR}/lib")
    endif()

    ament_add_gtest(test_mhewrenchestimator test/test_mhewrenchestimator.cc)
    if(TARGET test_mhewrenchestimator)
      target_link_libraries(test_mhewrenchestimator arc_wrench_mhe)
      set_target_properties(test_mhewrenchestimator PROPERTIES BUILD_RPATH "${ACADOS_SOURCE_DIR}/lib")
      set_tests_properties(test_mhewrenchestimator PROPERTIES ENVIRONMENT "LD_LIBRARY_PATH=${ACADOS_SOURCE_DIR}/lib")
    endif()
  endif()

  add_executable(urdf_model_dump test/urdf_model_dump.cc)
  target_link_libraries(urdf_model_dump arc_grasp)
  if(EXISTS "/usr/bin/python3")
    add_test(NAME test_urdf_parity
      COMMAND /usr/bin/python3 ${CMAKE_CURRENT_SOURCE_DIR}/test/test_urdf_parity.py
        $<TARGET_FILE:urdf_model_dump>)
    set_tests_properties(test_urdf_parity PROPERTIES ENVIRONMENT
      "PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}/tools/mpc")
  endif()
endif()

option(ARC_VIO_FULL_INSTANTIATION "Compile remaining VIO template instantiations" OFF)
if(ARC_VIO_FULL_INSTANTIATION)
  add_executable(test_vio_instantiate test/test_vio_instantiate.cc)
  target_link_libraries(test_vio_instantiate arc_vio)
  target_compile_options(test_vio_instantiate PRIVATE -O0 -g0)
endif()

ament_package()
