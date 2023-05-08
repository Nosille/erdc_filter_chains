
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/StatisticalOutlierFilterConfig.h>

#include <geometry_msgs/Point.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl/point_types.h>
#include <pcl/filters/statistical_outlier_removal.h>

#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_pointcloud2_filters
{
  class StatisticalOutlierFilter : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      ros::Publisher intermediate_pub_;
      
      // dynamic reconfigure
      StatisticalOutlierFilterConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<StatisticalOutlierFilterConfig>> dyn_server_;

      void reconfigureCB(StatisticalOutlierFilterConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      StatisticalOutlierFilter()
      {
        StatisticalOutlierFilterConfig config_ = StatisticalOutlierFilterConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2StatisticalOutlierFilter started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<StatisticalOutlierFilterConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<StatisticalOutlierFilterConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("num_neighbors", config_.num_neighbors);
        getParam("std_dev_mul_thresh", config_.std_dev_mul_thresh);

        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  num_neighbors: %d", config_.num_neighbors);
        ROS_INFO("  std_dev_mul_thresh: %f", config_.std_dev_mul_thresh);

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
        pcl::StatisticalOutlierRemoval<pcl::PCLPointCloud2> sor;
        sor.setInputCloud(cloud);
        sor.setMeanK(config_.num_neighbors);
        sor.setStddevMulThresh(config_.std_dev_mul_thresh);
        sor.filter(*cloud_filtered);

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

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::StatisticalOutlierFilter, filters::FilterBase<sensor_msgs::PointCloud2>)
