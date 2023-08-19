
#include <ros/ros.h>

#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_pointcloud2_filters
{
  class RemoveBlackPoints : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      std::string field_;
      ros::Publisher intermediate_pub_;

      // dynamic reconfigure
    
    public:
      RemoveBlackPoints()
      {

      }

      bool configure()
      {
        ROS_INFO("Pointcloud2RemoveBlackPoints started");

        ros::NodeHandle pnh("~" + getName());

        field_ = "rgba";
        getParam("field", field_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  field: %s", field_.c_str());
        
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

        // Remove Black Points
        try
        {
            output_msg.is_dense = false;

            sensor_msgs::PointCloud2Iterator<float> it_x (output_msg, "x");
            sensor_msgs::PointCloud2Iterator<float> it_y (output_msg, "y");
            sensor_msgs::PointCloud2Iterator<float> it_z (output_msg, "z");

            sensor_msgs::PointCloud2Iterator<uint8_t> it_r(output_msg, "r");
            sensor_msgs::PointCloud2Iterator<uint8_t> it_g(output_msg, "g");
            sensor_msgs::PointCloud2Iterator<uint8_t> it_b(output_msg, "b");

            // #pragma omp parallel for
            for (int j = 0; j < (output_msg.height * output_msg.width); ++j, ++it_x, ++it_y, ++it_z, ++it_r, ++it_g, ++it_b)
            {
              uint8_t r = *it_r;
              uint8_t g = *it_g;
              uint8_t b = *it_b;
              if (r == (uint8_t)0 && g == (uint8_t)0 && b == (uint8_t)0)
              {
                *it_x = std::numeric_limits<float>::quiet_NaN();
                *it_y = std::numeric_limits<float>::quiet_NaN();
                *it_z = std::numeric_limits<float>::quiet_NaN();
              }
            }
        }
        catch(const std::exception& e)
        {
          ROS_WARN_STREAM_THROTTLE(1, "Failed to find pointfield! :" << e.what());
          return false;
        }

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

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::RemoveBlackPoints, filters::FilterBase<sensor_msgs::PointCloud2>)
