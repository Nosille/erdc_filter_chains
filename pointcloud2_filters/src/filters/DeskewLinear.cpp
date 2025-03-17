

#include <cmath>

#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/DeskewLinearConfig.h>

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
  class DeskewLinear : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      ros::Publisher intermediate_pub_;
      
      // tf2
      tf2_ros::Buffer tfBuffer_;
      tf2_ros::TransformListener tfListener_;

      // dynamic reconfigure
      DeskewLinearConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<DeskewLinearConfig>> dyn_server_;

      void reconfigureCB(DeskewLinearConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      DeskewLinear()
      : tfBuffer_()
      , tfListener_(tfBuffer_)
      {
        DeskewLinearConfig config_ = DeskewLinearConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2DeskewLinear started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<DeskewLinearConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<DeskewLinearConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("frame_id", config_.frame_id);
        getParam("field", config_.field);
        getParam("conversion", config_.conversion);
        getParam("frequency", config_.frequency);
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
       
        if (input_msg.data.size() == 0)
        {
          ROS_WARN_STREAM_THROTTLE(1, "No data in pointcloud!");
          output_msg = input_msg;
          return false;
        }

        ros::WallTime beginTime = ros::WallTime::now();

        output_msg = input_msg;

        //transform
        try
        { 
          ros::Time startTime = output_msg.header.stamp;
          ros::Time endTime = output_msg.header.stamp + ros::Duration(1 / config_.frequency);
          if(tfBuffer_.canTransform(config_.frame_id, output_msg.header.frame_id, endTime, ros::Duration(config_.wait_for_tf_delay)))
          {
            geometry_msgs::TransformStamped startTransform, endTransform;
            startTransform.header = output_msg.header;
            startTransform.child_frame_id = output_msg.header.frame_id;
            endTransform = tfBuffer_.lookupTransform(output_msg.header.frame_id, startTime, output_msg.header.frame_id, endTime, config_.frame_id);


            // create map of field offsets for easy access
            std::map<std::string, uint32_t> offset;
            for (int i=0; i < output_msg.fields.size(); i++)
            {
              offset.emplace(output_msg.fields[i].name, output_msg.fields[i].offset);
            }      

            // Loop through points and transform to start time
            for(int i=0; i < output_msg.height * output_msg.width; i++)
            {
              // Copy cloud data into local memory
              uint32_t time;
              float x, y, z;
              uint64_t point_index = i * output_msg.point_step;

              std::memcpy(&x, &output_msg.data[point_index + offset["x"]], sizeof(float));
              std::memcpy(&y, &output_msg.data[point_index + offset["y"]], sizeof(float));
              std::memcpy(&z, &output_msg.data[point_index + offset["z"]], sizeof(float));
              std::memcpy(&time, &output_msg.data[point_index + offset[config_.field]], sizeof(uint32_t));

              geometry_msgs::PointStamped pt_original, pt_transformed;
              pt_original.point.x = x;
              pt_original.point.y = y;
              pt_original.point.z = z;            

              // Transform
              ros::Duration timeshift = ros::Duration(0.0, config_.conversion * time);
              ros::Time timestamp = output_msg.header.stamp + timeshift;
              pt_original.header.stamp = timestamp;

              geometry_msgs::TransformStamped transform = interpolateTransform(startTransform, endTransform, timestamp);
              tf2::doTransform(pt_original, pt_transformed, transform);

              // Copy transformed points back into cloud data
              x = pt_original.point.x;
              y = pt_original.point.y;
              z = pt_original.point.z;
              time = 0;
              
              std::memcpy(&output_msg.data[point_index + offset["x"]], &x, sizeof(float));
              std::memcpy(&output_msg.data[point_index + offset["y"]], &y, sizeof(float));
              std::memcpy(&output_msg.data[point_index + offset["z"]], &z, sizeof(float));
              std::memcpy(&output_msg.data[point_index + offset[config_.field]], &time, sizeof(uint32_t));
            }
          }
          else
          {
            ROS_WARN_STREAM("  DeskewLinear is waiting for transform from " << input_msg.header.frame_id << " to " << config_.frame_id << " to become available.");
            // output_msg = input_msg;
            return false;
          }
        }
        catch (tf2::TransformException &ex) 
        {
          ROS_WARN_STREAM("  DeskewLinear Thread: " << ex.what());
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

      geometry_msgs::TransformStamped interpolateTransform(const geometry_msgs::TransformStamped &startTransform, const geometry_msgs::TransformStamped &endTransform, const ros::Time time)
      {
        geometry_msgs::TransformStamped output;
        
        if( time == startTransform.header.stamp )
        {
          output = startTransform;
          return output;
        }
        else if( time == endTransform.header.stamp )
        {
          output = endTransform;
          return output;
        }
        else if( endTransform.header.stamp <= startTransform.header.stamp )
        {
          output = startTransform;
          return output;
        }


        //Calculate the ratio
        tf2Scalar ratio = (time - startTransform.header.stamp).toSec() / (endTransform.header.stamp - startTransform.header.stamp).toSec();

        //Interpolate translation
        tf2::Vector3 translation, translationStart, translationEnd;
        tf2::convert(startTransform.transform.translation, translationStart);
        tf2::convert(endTransform.transform.translation, translationEnd);
        translation.setInterpolate3(translationStart, translationEnd, ratio);
        tf2::convert(translation, output.transform.translation);

        //Interpolate rotation
        tf2::Quaternion rotation, rotationStart, rotationEnd;
        tf2::convert(startTransform.transform.rotation, rotationStart);
        tf2::convert(endTransform.transform.rotation, rotationEnd);
        rotation = tf2::slerp(rotationStart, rotationEnd, ratio);
        tf2::convert(rotation, output.transform.rotation);

        output.header.stamp = time;
        output.header.frame_id = startTransform.header.frame_id;
        output.child_frame_id = startTransform.child_frame_id;

        return output;
      }

  };

}

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::DeskewLinear, filters::FilterBase<sensor_msgs::PointCloud2>)
