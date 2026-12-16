cmake_minimum_required(VERSION 2.8.3)
project(limot)

set(CMAKE_BUILD_TYPE "Release")
# set(CMAKE_CXX_FLAGS "-std=c++14")
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g -pthread")
#set(CMAKE_MODULE_PATH "${CMAKE_CURRENT_SOURCE_DIR}/cmake/Modules/" ${CMAKE_MODULE_PATH})
#find_package(Eigen REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  tf
  roscpp
  rospy
  cv_bridge
  # pcl library
  pcl_conversions
  # msgs
  std_msgs
  sensor_msgs
  geometry_msgs
  nav_msgs
  message_generation
)

set(Eigen_DIR "/usr/include/eigen3")
find_package(Eigen3 REQUIRED)
include_directories(SYSTEM ${EIGEN_INCLUDE_DIRS})

find_package(Boost REQUIRED COMPONENTS timer thread serialization chrono)

find_package(OpenMP REQUIRED)

find_package(OpenCV REQUIRED QUIET)
#GTSAM 4.0.0 or 4.0.3
# set(GTSAM_DIR "/home/tiev-vsim/gtsam-4.0.3/gtsam-4.0.3/build") #4.0.3
# 使用系统安装的 GTSAM 4.0.3，避免误用 /usr/local 下的 4.3a0（API 不兼容）
set(GTSAM_DIR "/usr/lib/cmake/GTSAM")
find_package(GTSAM REQUIRED QUIET)
# set(PCL_DIR "/usr/lib/x86_64-linux-gnu/cmake/pcl")
# set(PCL_DIR "/home/tiev-vsim/pcl-1.10.1/pcl-pcl-1.10.1/build") #会报错找不到eigen，pcl需要源码编译并且install
# set(PCL_DIR "/usr/lib/x86_64-linux-gnu/cmake/pcl")sensor_msgs
find_package(PCL REQUIRED QUIET)

add_message_files(
  DIRECTORY msg
  FILES
  cloud_info.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
  nav_msgs
  sensor_msgs
)

catkin_package(
  INCLUDE_DIRS include
  DEPENDS PCL GTSAM

  CATKIN_DEPENDS 
  std_msgs
  nav_msgs
  geometry_msgs
  sensor_msgs
  message_runtime 
  message_generation
)

# 本工程只支持 GTSAM 4.0.x。若系统 /usr/local 下另装有更高版本（如 4.3a0），
# GCC 默认会优先搜索 /usr/local/include，且 -I/usr/include 会被当作隐式路径去重，
# 导致 #include <gtsam/...> 误命中新版头文件而编译失败。
# 解决办法：为 4.0.3 的头文件建一个非系统别名目录并置顶，强制命中正确版本。
if(EXISTS "/usr/local/include/gtsam")
  set(GTSAM404_INCROOT "${CMAKE_BINARY_DIR}/gtsam404_include")
  file(MAKE_DIRECTORY "${GTSAM404_INCROOT}")
  foreach(gtsam_pkg gtsam gtsam_unstable)
    if(NOT EXISTS "${GTSAM404_INCROOT}/${gtsam_pkg}")
      execute_process(COMMAND ${CMAKE_COMMAND} -E create_symlink
        "/usr/include/${gtsam_pkg}" "${GTSAM404_INCROOT}/${gtsam_pkg}")
    endif()
  endforeach()
  include_directories(BEFORE "${GTSAM404_INCROOT}")
  message(STATUS "GTSAM: using 4.0.x headers via ${GTSAM404_INCROOT}")
endif()

# include directories
include_directories(
	include
#  ${EIGEN3_INCLUDE_DIR}
	${catkin_INCLUDE_DIRS}
	${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
	${GTSAM_INCLUDE_DIR}
)

# link directories
link_directories(
	include
	${PCL_LIBRARY_DIRS}
  ${OpenCV_LIBRARY_DIRS}
	${GTSAM_LIBRARY_DIRS}
)

# 4.0.3 与 /usr/local 的 4.3a0 共用 SONAME(libgtsam.so.4)，运行时可能误加载新版。
# 把 4.0.3 库目录放进 RPATH 最前面，保证运行时也命中正确版本。
set(CMAKE_BUILD_RPATH "/usr/lib/x86_64-linux-gnu")
set(CMAKE_INSTALL_RPATH "/usr/lib/x86_64-linux-gnu")

###########
## Build ##
###########

# Range Image Projection
add_executable(${PROJECT_NAME}_imageProjection src/imageProjection.cpp)
add_dependencies(${PROJECT_NAME}_imageProjection ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(${PROJECT_NAME}_imageProjection ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

# Feature Association
add_executable(${PROJECT_NAME}_featureExtraction src/featureExtraction.cpp)
add_dependencies(${PROJECT_NAME}_featureExtraction ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)
target_link_libraries(${PROJECT_NAME}_featureExtraction ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES})

# Mapping Optimization
add_executable(${PROJECT_NAME}_mapOptmization 
  src/mapOptmization.cpp
  src/Scancontext.cpp
  src/voxel_grid_omp.cpp
)
add_dependencies(${PROJECT_NAME}_mapOptmization ${catkin_EXPORTED_TARGETS} ${PROJECT_NAME}_generate_messages_cpp)
target_compile_options(${PROJECT_NAME}_mapOptmization PRIVATE ${OpenMP_CXX_FLAGS})
target_link_libraries(${PROJECT_NAME}_mapOptmization ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} ${OpenMP_CXX_FLAGS} gtsam)

# IMU Preintegration
add_executable(${PROJECT_NAME}_imuPreintegration src/imuPreintegration.cpp)
target_link_libraries(${PROJECT_NAME}_imuPreintegration ${catkin_LIBRARIES} ${PCL_LIBRARIES} ${OpenCV_LIBRARIES} gtsam)
