cmake_minimum_required(VERSION 3.5)
project(erdc_pointcloud2_filters)

##############################################################################
# Find dependencies
##############################################################################

set(THIS_PACKAGE_ROS_DEPS 
  sensor_msgs 
  roscpp
  nodelet
  pluginlib 
  dynamic_reconfigure 

  filters 
  message_filters

  tf2_ros
  tf2_eigen
  tf2_geometry_msgs
  tf2_sensor_msgs 

  pcl_ros
  pcl_conversions

  cv_bridge

  # erdc_filter_chains  
)

find_package(catkin REQUIRED COMPONENTS ${THIS_PACKAGE_ROS_DEPS})
find_package(Boost REQUIRED COMPONENTS system)
find_package(PCL REQUIRED)
find_package(OpenMP)
include_directories(include ${catkin_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS} ${PCL_INCLUDE_DIRS})

add_definitions(${PCL_DEFINITIONS})

## System dependencies are found with CMake's conventions
find_package(PkgConfig REQUIRED)

pkg_check_modules(TBB "tbb")
if (TBB_FOUND)
  add_definitions(
    ${TBB_CFLAGS}
    ${TBB_CFLAGS_OTHER}
  )
else()
  message([FATAL_ERROR] "tbb module not found")
endif ()

##############################################################################
# Define package
##############################################################################

# dynamic reconfigure
generate_dynamic_reconfigure_options(
  cfg/Transform.cfg
  cfg/PassThroughFilter.cfg 
  cfg/PassThroughFilterArray.cfg 
  cfg/BoxFilter.cfg
  cfg/StatisticalOutlierFilter.cfg
  cfg/VoxelGridFilter.cfg
  cfg/AddNormals.cfg
  cfg/DeskewTF.cfg
  cfg/DeskewImu.cfg
  cfg/DeskewLinear.cfg
  cfg/RadiusFilter.cfg
  cfg/MathExpression.cfg
  cfg/FieldValueFilter_Integer.cfg
  cfg/ConvertToImage.cfg
)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES pointcloud2_filters
  CATKIN_DEPENDS ${THIS_PACKAGE_ROS_DEPS}
  DEPENDS
  )

##############################################################################
# Build
##############################################################################

  add_library(${PROJECT_NAME}
    src/filters/Transform.cpp  
    src/filters/PassThroughFilter.cpp
    src/filters/PassThroughFilterArray.cpp
    src/filters/BoxFilter.cpp
    src/filters/FlipRings.cpp
    src/filters/StatisticalOutlierFilter.cpp
    src/filters/VoxelGridFilter.cpp
    src/filters/AddNormals.cpp
    src/filters/DeskewTF.cpp
    src/filters/DeskewImu.cpp
    src/filters/DeskewLinear.cpp
    src/filters/RadiusFilter.cpp
    src/filters/MathExpression.cpp
    src/filters/RemoveBlackPoints.cpp
    src/filters/FieldValueFilter_Integer.cpp
    src/filters/ConvertToImage.cpp
  )
  add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES} ${PCL_LIBRARIES})
  add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_gencfg)
  install(TARGETS ${PROJECT_NAME}
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
  )

##############################################################################
# Install
##############################################################################

install(TARGETS ${PROJECT_NAME} 
# # cloud_to_cloud_filter_chain
# # ${PROJECT_NAME}_nodelets
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

# # Install headers
# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})

install(FILES pointcloud2_filters_plugins.xml 
   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
