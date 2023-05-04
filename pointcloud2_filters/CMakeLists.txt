cmake_minimum_required(VERSION 3.0.2)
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

  # erdc_filter_chains  
)

find_package(catkin REQUIRED COMPONENTS ${THIS_PACKAGE_ROS_DEPS})
find_package(Boost REQUIRED COMPONENTS system)
include_directories(include ${catkin_INCLUDE_DIRS} ${Boost_INCLUDE_DIRS})

##############################################################################
# Define package
##############################################################################

# dynamic reconfigure
generate_dynamic_reconfigure_options(
  cfg/BoxFilter.cfg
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

# add_library(pointcloud_filters src/pointcloud_filters.cpp)
# target_link_libraries(pointcloud_filters ${catkin_LIBRARIES})

  add_library(${PROJECT_NAME}
    src/filters/BoxFilter.cpp
    src/filters/FlipRings.cpp
  )
  add_dependencies(${PROJECT_NAME} ${catkin_EXPORTED_TARGETS})
  target_link_libraries(${PROJECT_NAME} ${catkin_LIBRARIES})
  add_dependencies(${PROJECT_NAME} ${PROJECT_NAME}_gencfg)
  install(TARGETS ${PROJECT_NAME}
    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
    RUNTIME DESTINATION ${CATKIN_GLOBAL_BIN_DESTINATION}
  )

# add_executable(cloud_to_cloud_filter_chain src/cloud_to_cloud_filter_chain.cpp)
# target_link_libraries(cloud_to_cloud_filter_chain ${catkin_LIBRARIES} ${Boost_LIBRARIES})

# add_library(${PROJECT_NAME}_nodelets
#   src/cloud_to_cloud_filter_chain.cpp)
# target_link_libraries(${PROJECT_NAME}_nodelets ${catkin_LIBRARIES} ${Boost_LIBRARIES})
# target_compile_definitions(${PROJECT_NAME}_nodelets PRIVATE BUILDING_NODELET=1)


# if (CATKIN_ENABLE_TESTING)
#   if (CATKIN_ENABLE_PERFORMANCE_TESTING)
#     message(STATUS "Enabling performance tests")
#     add_definitions(-DENABLE_PERFORMANCE)
#   else()
#     message(STATUS "Disabled performance tests")
#   endif()

#   find_package(rostest)

#   add_rostest_gtest(test_cloud_filter_chain test/test_cloud_filter_chain.launch test/test_cloud_filter_chain.cpp)
#   target_link_libraries(test_cloud_filter_chain pointcloud2_filters ${catkin_LIBRARIES})
#   add_rostest(test/test_polygon_filter.launch)
#   add_rostest(test/test_speckle_filter.launch)

#   catkin_add_gtest(test_shadow_detector test/test_shadow_detector.cpp)
#   target_link_libraries(test_shadow_detector pointcloud2_filters ${catkin_LIBRARIES} ${rostest_LIBRARIES})

#   catkin_add_gtest(test_speckle_filter test/test_speckle_filter.cpp)
#   target_link_libraries(test_speckle_filter pointcloud2_filters ${catkin_LIBRARIES} ${rostest_LIBRARIES})

#   catkin_add_gtest(test_cloud_shadows_filter test/test_cloud_shadows_filter.cpp)
#   target_link_libraries(test_cloud_shadows_filter pointcloud2_filters ${catkin_LIBRARIES} ${rostest_LIBRARIES})
# endif()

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
#  nodelets.xml
   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
