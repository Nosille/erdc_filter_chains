
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/FieldValueFilter_IntegerConfig.h>

#include <geometry_msgs/Point.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>

#include <pcl/point_types.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/passthrough.h>
#include <pcl/filters/extract_indices.h>

#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_pointcloud2_filters
{
  class FieldValueFilter_Integer : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
   protected:

      boost::recursive_mutex own_mutex_;

      ros::Publisher intermediate_pub_;
      
      // tf2
      tf2_ros::Buffer tfBuffer_;
      tf2_ros::TransformListener tfListener_;

      // dynamic reconfigure
      FieldValueFilter_IntegerConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<FieldValueFilter_IntegerConfig>> dyn_server_;

      void reconfigureCB(FieldValueFilter_IntegerConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      FieldValueFilter_Integer()
      : tfBuffer_()
      , tfListener_(tfBuffer_)
      {
        FieldValueFilter_IntegerConfig config_ = FieldValueFilter_IntegerConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2FieldValueFilter_Integer started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<FieldValueFilter_IntegerConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<FieldValueFilter_IntegerConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("frame_id", config_.frame_id);
        getParam("wait_for_tf_delay", config_.wait_for_tf_delay);
        
        if (!getParam("field", config_.field))
        {
          ROS_ERROR("  FieldValueFilter_Integer did not find parameter 'field'.");
          return false;
        }
        
        if (!getParam("min", config_.min))
        {
          ROS_ERROR("  FieldValueFilter_Integer did not find parameter 'min'.");
          return false;
        }

        if (!getParam("max", config_.max))
        {
          ROS_ERROR("  FieldValueFilter_Integer did not find parameter 'max'.");
          return false;
        }

        getParam("keep_organized", config_.keep_organized);
        getParam("invert", config_.invert);
        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  Frame_id is: %s", config_.frame_id.c_str());
        ROS_INFO("  wait for tf delay: %f", config_.wait_for_tf_delay);
        ROS_INFO("  Field is: %s", config_.field.c_str());
        ROS_INFO("  Range: min %d, max %d", config_.min, config_.max);
        ROS_INFO("  Keep Organized: %s", (config_.keep_organized ? "true" : "false"));
        ROS_INFO("  Invert: %s", (config_.invert ? "true" : "false"));

        return true;
      }

      bool update(
        const sensor_msgs::PointCloud2& input_msg,
        sensor_msgs::PointCloud2& output_msg)
      {
        output_msg = input_msg;

        // ROS_WARN_STREAM("input_msg size:" << output_msg.height << "x" << output_msg.width);

        if (input_msg.data.size() == 0)
        {
          ROS_WARN_STREAM_THROTTLE(1, "No data in pointcloud!");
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
              ROS_WARN_STREAM("  PassThroughFilter is waiting for transform from " << input_msg.header.frame_id << " to " << config_.frame_id << " to become available.");
              // output_msg = input_msg;
              return false;
            }
          }
          catch (tf2::TransformException &ex) 
          {
            ROS_WARN_STREAM("  PassThroughFilter Thread: " << ex.what());
            // output_msg = input_msg;            
            return false;
          }
        }

        // Remove Points
        try
        {
          output_msg.is_dense = false;

          // Sort input cloud fields by field offset
          std::vector<sensor_msgs::PointField> sortedFields(output_msg.fields);
          std::sort(sortedFields.begin(), sortedFields.end(), compareFieldsOffset);

          // Copy data into cloud
          for (int i=0; i < sortedFields.size(); i++)
          {
            //Setup input field values
            std::string name = sortedFields[i].name;
            int datatype = sortedFields[i].datatype;
            int offset = sortedFields[i].offset;

            //Extract Indices
            if(name == config_.field)
            {
              // std::vector<pcl::index_t> indices;
              pcl::IndicesPtr indices(new pcl::Indices());
              for(uint32_t j = 0; j < output_msg.height; j++)
              {
                for(uint32_t k = 0; k < output_msg.width; k++)
                {
                  uint32_t input_begin = j * output_msg.row_step + k * output_msg.point_step + offset;

                  switch (datatype)
                  {
                  case sensor_msgs::PointField::INT8 :
                    int8_t value1;
                    std::memcpy(&value1, &output_msg.data[input_begin], sizeof(int8_t));                
                    if(config_.min <= value1 && value1 <= config_.max) indices->push_back(j * output_msg.width + k);
                    break;
                  case sensor_msgs::PointField::INT16 :
                    int16_t value3;
                    std::memcpy(&value3, &output_msg.data[input_begin], sizeof(int16_t));                   
                    if(config_.min <= value3 && value3 <= config_.max) indices->push_back(j * output_msg.width + k);
                    break;
                  case sensor_msgs::PointField::INT32 :
                    int32_t value5;
                    std::memcpy(&value5, &output_msg.data[input_begin], sizeof(int32_t));     
                    if(config_.min <= value5 && value5 <= config_.max) indices->push_back(j * output_msg.width + k);         
                    break;
                  case sensor_msgs::PointField::UINT8 :
                    uint8_t value2;                
                    std::memcpy(&value2, &output_msg.data[input_begin], sizeof(uint8_t));     
                    if(config_.min <= value2 && value2 <= config_.max) indices->push_back(j * output_msg.width + k);
                    break;
                  case sensor_msgs::PointField::UINT16 :
                    uint16_t value4;
                    std::memcpy(&value4, &output_msg.data[input_begin], sizeof(uint16_t));     
                    if(config_.min <= value4 && value4 <= config_.max) indices->push_back(j * output_msg.width + k);           
                    break;
                  case sensor_msgs::PointField::UINT32 :
                    uint32_t value6;
                    std::memcpy(&value6, &output_msg.data[input_begin], sizeof(uint32_t));     
                    if(config_.min <= value6 && value6 <= config_.max) indices->push_back(j * output_msg.width + k);
                    break;
                  case sensor_msgs::PointField::FLOAT32 :
                    _Float32 value7;
                    std::memcpy(&value7, &output_msg.data[input_begin], sizeof(_Float32));     
                    if(config_.min <= value7 && value7 <= config_.max) indices->push_back(j * output_msg.width + k);
                    break;
                  case sensor_msgs::PointField::FLOAT64 :
                    _Float64 value8;
                    std::memcpy(&value8, &output_msg.data[input_begin], sizeof(_Float64));     
                    if(config_.min <= value8 && value8 <= config_.max) indices->push_back(j * output_msg.width + k);
                    break;                
                  }
                }
              }

              // ROS_WARN_STREAM("  index size:" << indices->size());

              // Convert to pcl
              pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2);
              pcl_conversions::toPCL(output_msg, *cloud);

              // Filter
              pcl::PCLPointCloud2::Ptr cloud_filtered(new pcl::PCLPointCloud2);
              pcl::ExtractIndices<pcl::PCLPointCloud2> extract;
              extract.setInputCloud(cloud);
              extract.setKeepOrganized(config_.keep_organized);
              extract.setIndices(indices);
              extract.setNegative(config_.invert);
              extract.filter(*cloud_filtered);

              // Convert to msg
              pcl_conversions::fromPCL(*cloud_filtered, output_msg);

              // ROS_WARN_STREAM("output_msg size:" << output_msg.height << "x" << output_msg.width);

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

      static bool compareFieldsOffset(sensor_msgs::PointField& field1, sensor_msgs::PointField& field2)
      {
        return (field1.offset < field2.offset);
      }

  };

}

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::FieldValueFilter_Integer, filters::FilterBase<sensor_msgs::PointCloud2>)
