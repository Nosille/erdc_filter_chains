
#include <ros/ros.h>

#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_pointcloud2_filters
{
  class FlipRings : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      int num_rings_;
      std::string field_;
      ros::Publisher intermediate_pub_;

      // dynamic reconfigure
    
    public:
      FlipRings()
      {

      }

      bool configure()
      {
        ROS_INFO("Pointcloud2FlipRings started");

        ros::NodeHandle pnh("~" + getName());

        field_ = "ring";
        getParam("field", field_);
        num_rings_ = 64;
        getParam("num_rings", num_rings_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  field: %s", field_.c_str());
        ROS_INFO("  num_rings: %d", num_rings_);
        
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

        // Flip the rings in the point cloud
        try
        {
          sensor_msgs::PointCloud2Iterator<uint16_t> it(output_msg, field_);
          for (; it != it.end(); ++it)
          {
            if ( *it  > num_rings_ )
            {
                ROS_WARN_STREAM( "Skipping ring flipping operation: current ring value is larger than num_rings: " << field_ << " : " << *it << " > " << num_rings_ );
                break;
            }

            *it = num_rings_ - *it - 1;
          }
        }
        catch(const std::exception& e)
        {
          ROS_WARN_STREAM_THROTTLE(1, "Failed to find pointfield! :" << e.what());
          output_msg = input_msg;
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

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::FlipRings, filters::FilterBase<sensor_msgs::PointCloud2>)
