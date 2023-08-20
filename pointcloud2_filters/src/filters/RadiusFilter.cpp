
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/RadiusFilterConfig.h>

#include <geometry_msgs/Point.h>
#include <sensor_msgs/PointCloud2.h>

#include <pcl/point_types.h>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/filters/extract_indices.h>

#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_pointcloud2_filters
{
  class RadiusFilter : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      ros::Publisher intermediate_pub_;
      
      // tf2
      tf2_ros::Buffer tfBuffer_;
      tf2_ros::TransformListener tfListener_;

      // dynamic reconfigure
      RadiusFilterConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<RadiusFilterConfig>> dyn_server_;

      void reconfigureCB(RadiusFilterConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      RadiusFilter()
      : tfBuffer_()
      , tfListener_(tfBuffer_)
      {
        RadiusFilterConfig config_ = RadiusFilterConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2RadiusFilter started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<RadiusFilterConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<RadiusFilterConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("frame_id", config_.frame_id);
        getParam("wait_for_tf_delay", config_.wait_for_tf_delay);
        getParam("radius", config_.radius);
        getParam("invert", config_.invert);
        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  Frame_id is: %s", config_.frame_id.c_str());
        ROS_INFO("  wait for tf delay: %f", config_.wait_for_tf_delay);
        ROS_INFO("  Radius: %f", config_.radius);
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
              ROS_WARN_STREAM("  Publisher is waiting for transform from " << input_msg.header.frame_id << " to " << config_.frame_id << " to become available.");
              output_msg = input_msg;
              return false;
            }
          }
          catch (tf2::TransformException &ex) 
          {
            ROS_WARN_STREAM("  Publish Thread: " << ex.what());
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

        // Convert to pointxyz
        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<pcl::PointXYZ>);
        pcl::fromPCLPointCloud2(*cloud, *cloud_xyz);

        // filter        
        if(cloud_xyz->size() == 0)
        {
          ROS_ERROR("Zero Points in pointcloud! Should never happen");
          return false;
        }
        pcl::KdTreeFLANN<pcl::PointXYZ> kdtree;
        kdtree.setInputCloud(cloud_xyz);
        pcl::PointXYZ search_point;
        search_point.x = 0;
        search_point.y = 0;
        search_point.z = 0;
        
        // neighbors within radius search
        std::vector<int> pointIdxRadiusSearch;
        std::vector<float> pointRadiusSquaredDistance;
        int inlier_count = kdtree.radiusSearch(search_point, config_.radius, pointIdxRadiusSearch, pointRadiusSquaredDistance);
        if (inlier_count > 0)
        {
          pcl::PointIndices::Ptr inliers(new pcl::PointIndices());
          inliers->indices = pointIdxRadiusSearch;

          // Create the filtering object
          pcl::ExtractIndices<pcl::PCLPointCloud2> extract;
          // Extract the inliers
          extract.setInputCloud(cloud);
          extract.setIndices(inliers);
          extract.setNegative(config_.invert);
          extract.filter(*cloud);
        }
        else 
        {
          if (inlier_count == 0) ROS_WARN_STREAM_THROTTLE(10, "Zero points. Range Filter might be too extreme for lidar: " << cloud->header.frame_id);
          output_msg = input_msg;
          return false;
        }
    
        // Convert to msg
        pcl_conversions::fromPCL(*cloud, output_msg);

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

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::RadiusFilter, filters::FilterBase<sensor_msgs::PointCloud2>)
