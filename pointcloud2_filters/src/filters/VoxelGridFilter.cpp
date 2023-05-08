
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/VoxelGridFilterConfig.h>

#include <geometry_msgs/Point.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>

#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_pointcloud2_filters
{
  class VoxelGridFilter : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      ros::Publisher intermediate_pub_;
      
      // dynamic reconfigure
      VoxelGridFilterConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<VoxelGridFilterConfig>> dyn_server_;

      void reconfigureCB(VoxelGridFilterConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      VoxelGridFilter()
      {
        VoxelGridFilterConfig config_ = VoxelGridFilterConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2VoxelGridFilter started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<VoxelGridFilterConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<VoxelGridFilterConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("x_size", config_.x_size);
        getParam("y_size", config_.y_size);
        getParam("z_size", config_.z_size);
        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  Box: x_size %f, y_size, %f, z_size, %f", config_.x_size,config_.y_size, config_.z_size);

        return true;
      }

      bool update(
        const sensor_msgs::PointCloud2& input_msg,
        sensor_msgs::PointCloud2& output_msg)
      {
        if (input_msg.data.size() == 0)
        {
          ROS_WARN_STREAM_THROTTLE(1, "No data in pointcloud!");
          output_msg = input_msg;
          return false;
        }

        ros::WallTime beginTime = ros::WallTime::now();

        // Convert to pcl
        pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2);
        pcl_conversions::toPCL(input_msg, *cloud);

        // filter
        pcl::PCLPointCloud2::Ptr cloud_filtered(new pcl::PCLPointCloud2);
        pcl::VoxelGrid<pcl::PCLPointCloud2> VoxelGridFilter;
        VoxelGridFilter.setInputCloud(cloud);
        VoxelGridFilter.setLeafSize(config_.x_size, config_.y_size, config_.z_size);
        VoxelGridFilter.filter(*cloud_filtered);
    
        // Convert to msg
        pcl_conversions::fromPCL(*cloud_filtered, output_msg);

        // publish here for debug purposes
        if(intermediate_pub_.getNumSubscribers() > 0) intermediate_pub_.publish(output_msg);

        // Check timer
        ros::WallTime endTime = ros::WallTime::now();
        ros::WallDuration timer = beginTime - endTime;
        ROS_DEBUG_STREAM(getName() << " timer: " << timer);

        return true;
      }

  };

}

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::VoxelGridFilter, filters::FilterBase<sensor_msgs::PointCloud2>)
