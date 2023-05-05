
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/DeskewTFConfig.h>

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
  class DeskewTF : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      std::string frame_id_;
      ros::Publisher intermediate_pub_;
      
      // tf2
      tf2_ros::Buffer tfBuffer_;
      tf2_ros::TransformListener tfListener_;

      // dynamic reconfigure
      DeskewTFConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<DeskewTFConfig>> dyn_server_;

      void reconfigureCB(DeskewTFConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      DeskewTF()
      : tfBuffer_()
      , tfListener_(tfBuffer_)
      {
        DeskewTFConfig config_ = DeskewTFConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2DeskewTF started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<DeskewTFConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<DeskewTFConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("frame_id", config_.frame_id);
        getParam("field", config_.field);
        getParam("conversion", config_.conversion);
        getParam("wait_for_tf_delay", config_.wait_for_tf_delay);
        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  Frame_id is: %s", config_.frame_id.c_str());
        ROS_INFO("  Field is: %s", config_.field.c_str());
        ROS_INFO("  conversion: %f", config_.conversion);

        return true;
      }

      bool update(
        const sensor_msgs::PointCloud2& input_msg,
        sensor_msgs::PointCloud2& output_msg)
      {
        output_msg = input_msg;

        if (input_msg.data.size() == 0)
        {
          ROS_WARN_STREAM_THROTTLE(1, "No data in pointcloud!");
          return false;
        }

        ros::WallTime beginTime = ros::WallTime::now();

        //transform
        try
        {
          if(tfBuffer_.canTransform(config_.frame_id, input_msg.header.frame_id, input_msg.header.stamp, ros::Duration(config_.wait_for_tf_delay)))
          {
            // setup iterators
            sensor_msgs::PointCloud2Iterator<float> it_x(output_msg, "x");
            sensor_msgs::PointCloud2Iterator<float> it_y(output_msg, "y");
            sensor_msgs::PointCloud2Iterator<float> it_z(output_msg, "z");
            sensor_msgs::PointCloud2Iterator<uint32_t> it_t(output_msg, config_.field);

            // transform to static frame at time for each point
            for (; it_x != it_x.end() && it_y != it_y.end() && it_z != it_z.end(); ++it_x, ++it_y, ++it_z, ++it_t)
            {
              geometry_msgs::PointStamped pt_original, pt_transformed;
              pt_original.point.x = *it_x;
              pt_original.point.y = *it_y;
              pt_original.point.z = *it_z;
              
              uint32_t time = *it_t;
              ros::Duration timeshift = ros::Duration(0.0, config_.conversion * time);
              ros::Time timestamp = input_msg.header.stamp + timeshift;
              pt_original.header.stamp = timestamp;

              geometry_msgs::TransformStamped transform;
              transform = tfBuffer_.lookupTransform(config_.frame_id, input_msg.header.frame_id, timestamp, ros::Duration(config_.wait_for_tf_delay)); // Yes I know that including a wait time in this call effectively calls cantransform again, but it is necessary because individual points have a later timestamp than the header.
                            
              tf2::doTransform(pt_original, pt_transformed, transform);

              *it_x = pt_transformed.point.x;
              *it_y = pt_transformed.point.y;
              *it_z = pt_transformed.point.z;
              *it_t = 0.0;
            }
            //transform back to sensor frame at time in header
            geometry_msgs::TransformStamped transform;
            transform = tfBuffer_.lookupTransform(input_msg.header.frame_id, config_.frame_id, input_msg.header.stamp);
            
            tf2::doTransform(output_msg, output_msg, transform);
          }
          else
          {
            ROS_WARN_STREAM("  Filter is waiting for transform from " << input_msg.header.frame_id << " to " << config_.frame_id << " to become available.");
            return false;
          }
        }
        catch (tf2::TransformException &ex) 
        {
          ROS_WARN_STREAM("  Filter Thread: " << ex.what());
          return false;
        }

        // publish here for debug purposes
        if(intermediate_pub_.getNumSubscribers() > 0) intermediate_pub_.publish(output_msg);

        return true;
      }

  };

}

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::DeskewTF, filters::FilterBase<sensor_msgs::PointCloud2>)
