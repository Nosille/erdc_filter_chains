
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/PassThroughFilterArrayConfig.h>

#include <geometry_msgs/Point.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl/point_types.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/extract_indices.h>

#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_pointcloud2_filters
{
  class PassThroughFilterArray : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;
      std::vector<std::string> fields_;
      std::vector<double> mins_;
      std::vector<double> maxs_;
      std::vector<std::string> negs_;

      ros::Publisher intermediate_pub_;
      
      // tf2
      tf2_ros::Buffer tfBuffer_;
      tf2_ros::TransformListener tfListener_;

      // dynamic reconfigure
      PassThroughFilterArrayConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<PassThroughFilterArrayConfig>> dyn_server_;

      void reconfigureCB(PassThroughFilterArrayConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      PassThroughFilterArray()
      : tfBuffer_()
      , tfListener_(tfBuffer_)
      {
        PassThroughFilterArrayConfig config_ = PassThroughFilterArrayConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2PassThroughFilterArray started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<PassThroughFilterArrayConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<PassThroughFilterArrayConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("frame_id", config_.frame_id);
        getParam("wait_for_tf_delay", config_.wait_for_tf_delay);
        
        if (!getParam("field", fields_))
        {
          ROS_ERROR("  PassThroughFilterArray did not find parameter 'field'.");
          return false;
        }
                
        if (!getParam("min", mins_))
        {
          ROS_ERROR("  PassThroughFilterArray did not find parameter 'min'.");
          return false;
        }
        
        if (!getParam("max", maxs_))
        {
          ROS_ERROR("  PassThroughFilterArray did not find parameter 'max'.");
          return false;
        }

        if (!getParam("neg", negs_))
        {
          ROS_ERROR("  PassThroughFilterArray did not find parameter 'neg'.");
          return false;
        }
      
        getParam("keep_organized", config_.keep_organized);
        getParam("invert", config_.invert);
        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  Frame_id is: %s", config_.frame_id.c_str());
        ROS_INFO("  wait for tf delay: %f", config_.wait_for_tf_delay);
        for(int i = 0; i < fields_.size(); i++)
        {
          ROS_INFO_STREAM("  Field is: " << fields_[i]);
          ROS_INFO_STREAM("    Min: " << mins_[i]);
          ROS_INFO_STREAM("    Max: " << maxs_[i]);
          ROS_INFO_STREAM("    Neg: " << negs_[i]);
        }
        ROS_INFO("  Keep Organized: %s", (config_.keep_organized ? "true" : "false"));        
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
              ROS_WARN_STREAM("  PassThroughFilterArray is waiting for transform from " << input_msg.header.frame_id << " to " << config_.frame_id << " to become available.");
              output_msg = input_msg;
              return false;
            }
          }
          catch (tf2::TransformException &ex) 
          {
            ROS_WARN_STREAM("  PassThroughFilterArray Thread: " << ex.what());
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

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromPCLPointCloud2(*cloud, *cloud_xyz);

        // find points that fall within filter
        pcl::IndicesPtr totalIndices(new pcl::Indices(cloud_xyz->size()));
        pcl::PassThrough<pcl::PointXYZ> PassThroughFilter(true); // Initializing with true will allow us to extract the removed indices
        PassThroughFilter.setInputCloud(cloud_xyz);
        PassThroughFilter.setFilterFieldName(fields_[0]);
        PassThroughFilter.setFilterLimits(mins_[0], maxs_[0]);
        PassThroughFilter.setNegative((negs_[0] == "true" || negs_[0] == "True") ? true : false);
        PassThroughFilter.filter(*totalIndices);
        for(int i = 1; i < fields_.size(); i++)
        {
          PassThroughFilter.setIndices(totalIndices);
          PassThroughFilter.setFilterFieldName(fields_[i]);
          PassThroughFilter.setFilterLimits(mins_[i], maxs_[i]);
          PassThroughFilter.setNegative((negs_[i] == "true" || negs_[i] == "True") ? true : false);
          PassThroughFilter.filter(*totalIndices);
        }

        // Filter
        pcl::PCLPointCloud2::Ptr cloud_filtered(new pcl::PCLPointCloud2);
        pcl::ExtractIndices<pcl::PCLPointCloud2> extract;
        extract.setInputCloud(cloud);
        extract.setKeepOrganized(config_.keep_organized);
        extract.setIndices(totalIndices);
        extract.setNegative(config_.invert);
        extract.filter(*cloud_filtered);
    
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

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::PassThroughFilterArray, filters::FilterBase<sensor_msgs::PointCloud2>)
