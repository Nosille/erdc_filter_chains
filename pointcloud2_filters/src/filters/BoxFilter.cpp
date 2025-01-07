
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/BoxFilterConfig.h>

#include <geometry_msgs/Point.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>

#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_pointcloud2_filters
{
  class BoxFilter : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      ros::Publisher intermediate_pub_;
      
      // tf2
      tf2_ros::Buffer tfBuffer_;
      tf2_ros::TransformListener tfListener_;

      // dynamic reconfigure
      BoxFilterConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<BoxFilterConfig>> dyn_server_;

      void reconfigureCB(BoxFilterConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      BoxFilter()
      : tfBuffer_()
      , tfListener_(tfBuffer_)
      {
        BoxFilterConfig config_ = BoxFilterConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2BoxFilter started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<BoxFilterConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<BoxFilterConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("frame_id", config_.frame_id);
        getParam("wait_for_tf_delay", config_.wait_for_tf_delay);
        getParam("max_x", config_.max_x);
        getParam("max_y", config_.max_y);
        getParam("max_z", config_.max_z);
        getParam("min_x", config_.min_x);
        getParam("min_y", config_.min_y);
        getParam("min_z", config_.min_z);
        getParam("invert", config_.invert);
        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  Frame_id is: %s", config_.frame_id.c_str());
        ROS_INFO("  wait for tf delay: %f", config_.wait_for_tf_delay);
        ROS_INFO("  Box: x_min %f, x_max, %f, y_min, %f, y_max, %f, min_z %f, max_z %f", config_.min_x,
        config_.max_x, config_.min_y, config_.max_y, config_.min_z, config_.max_z);
        ROS_INFO("  Invert: %s", (config_.invert ? "true" : "false"));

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

        //transform
        if(config_.frame_id != "" && config_.frame_id != input_msg.header.frame_id)
        {
          geometry_msgs::TransformStamped transform;
          try
          {
            if(tfBuffer_.canTransform(config_.frame_id, input_msg.header.frame_id, input_msg.header.stamp, ros::Duration(config_.wait_for_tf_delay)))
            {
              transform = tfBuffer_.lookupTransform(config_.frame_id, input_msg.header.frame_id, input_msg.header.stamp);
              
              tf2::doTransform(input_msg, output_msg, transform);
            }
            else
            {
              ROS_WARN_STREAM("  BoxFilter is waiting for transform from " << input_msg.header.frame_id << " to " << config_.frame_id << " to become available.");
              output_msg = input_msg;
              return false;
            }
          }
          catch (tf2::TransformException &ex) 
          {
            ROS_WARN_STREAM("  BoxFilter Thread: " << ex.what());
            output_msg = input_msg;            
            return false;
          }
        }
        else
        {
          output_msg = input_msg;
        }

        // Convert to pcl
        pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2);
        pcl_conversions::toPCL(output_msg, *cloud);

        // filter
        pcl::PCLPointCloud2::Ptr cloud_filtered(new pcl::PCLPointCloud2);
        pcl::CropBox<pcl::PCLPointCloud2> boxFilter;
        boxFilter.setInputCloud(cloud);
        boxFilter.setNegative(config_.invert);
        boxFilter.setMin(Eigen::Vector4f(config_.min_x, config_.min_y, config_.min_z, 1.0));
        boxFilter.setMax(Eigen::Vector4f(config_.max_x, config_.max_y, config_.max_z, 1.0));
        boxFilter.filter(*cloud_filtered);
    
        // Convert to msg
        pcl_conversions::fromPCL(*cloud_filtered, output_msg);

        // publish here for debug purposes
        if(intermediate_pub_.getNumSubscribers() > 0) intermediate_pub_.publish(output_msg);

        // Check timer
        ros::WallTime endTime = ros::WallTime::now();
        ros::WallDuration timer = beginTime - endTime;
        ROS_DEBUG_STREAM(getName() << " timer: " << timer);

        output_msg.is_dense = false;

        return true;
      }

  };

}

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::BoxFilter, filters::FilterBase<sensor_msgs::PointCloud2>)
