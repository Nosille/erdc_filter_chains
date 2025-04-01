
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_image_and_info_filters/RectifyConfig.h>

#include <erdc_filter_msgs/ImageAndInfo.h>

#include <cv_bridge/cv_bridge.h>
#include <opencv2/highgui/highgui.hpp>
#include <opencv2/imgproc/imgproc.hpp>
#include <opencv2/calib3d/calib3d.hpp>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


namespace erdc_image_and_info_filters
{
  class Rectify : public filters::FilterBase<erdc_filter_msgs::ImageAndInfo>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      ros::Publisher intermediate_pub_;
      
      // tf2
      tf2_ros::Buffer tfBuffer_;
      tf2_ros::TransformListener tfListener_;

      // dynamic reconfigure
      RectifyConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<RectifyConfig>> dyn_server_;

      void reconfigureCB(RectifyConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      Rectify()
      : tfBuffer_()
      , tfListener_(tfBuffer_)
      {
        RectifyConfig config_ = RectifyConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("ImageRectify started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<RectifyConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<RectifyConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("alpha", config_.alpha);
        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::Image>("output", 10);
        
        ROS_INFO("  Alpha is: %f", config_.alpha);

        return true;
      }

      bool update(
        const erdc_filter_msgs::ImageAndInfo& input_msg,
        erdc_filter_msgs::ImageAndInfo& output_msg)
      {

        if (input_msg.image.data.size() == 0)
        {
          ROS_WARN_STREAM_THROTTLE(1, "No data in image!");
          output_msg = input_msg;
          return false;
        }

        if(input_msg.info.K.size() == 0 ) 
        {
          ROS_WARN_STREAM_THROTTLE(1, "No camera_info with image!");
          output_msg = input_msg;
          return false;
        }

        ros::WallTime beginTime = ros::WallTime::now();

        output_msg.header = input_msg.header;
        output_msg.info = input_msg.info;
        output_msg.info.width = input_msg.image.width;
        output_msg.info.height = input_msg.image.height;

        // Calculate scaling values
        double xScale = ((double)(input_msg.image.width)) / ((double)(input_msg.info.width));
        double yScale = ((double)(input_msg.image.height)) / ((double)(input_msg.info.height));

        // get intrinsic matrix
        cv::Mat intrinsic_matrix = cv::Mat(3, 3, CV_64F);
        for (int row = 0; row < 3; row++)
        {
            for (int col = 0; col < 3; col++)
            {
                intrinsic_matrix.at<double>(row, col) = input_msg.info.K[row * 3 + col];

                if (row == 0)
                  intrinsic_matrix.at<double>(row, col) *= xScale;
                if (row == 1)
                  intrinsic_matrix.at<double>(row, col) *= yScale;
            }
        }

        // get distortion coefficients
        cv::Mat distortion_coefficients = cv::Mat(1, input_msg.info.D.size(), CV_64F);
        for (int col = 0; col < distortion_coefficients.total(); col++)
        {
          distortion_coefficients.at<double>(col) = input_msg.info.D[col];
          output_msg.info.D[col] = 0.0;
        }

        //  Get new camera matrix
        xScale = ((double)(output_msg.info.width)) / ((double)(input_msg.info.width));
        yScale = ((double)(output_msg.info.height)) / ((double)(input_msg.info.height));        
        cv::Size dimInput = cv::Size(input_msg.image.width, input_msg.image.height);
        cv::Size dimOutput = cv::Size(output_msg.info.width, output_msg.info.height);
        cv::Mat optimumMatrix = cv::getOptimalNewCameraMatrix(intrinsic_matrix, distortion_coefficients, dimInput, config_.alpha, dimOutput);

        for (int row = 0; row < 3; row++)
        {
            for (int col = 0; col < 3; col++)
            {
                output_msg.info.K[row * 3 + col] = optimumMatrix.at<double>(row, col);
            }
        }

        for (int row = 0; row < 3; row++)
        {
            for (int col = 0; col < 3; col++)
            {
                output_msg.info.P[row * 4 + col] = optimumMatrix.at<double>(row, col);
            }
        }
        output_msg.info.P[0, 3] = input_msg.info.P[0, 3] * xScale;
        output_msg.info.P[1, 3] = input_msg.info.P[1, 3] * yScale;

        for (int row = 0; row < 3; row++)
        {
            for (int col = 0; col < 3; col++)
            {
              output_msg.info.R[row * 3 + col] = input_msg.info.R[row * 3 + col];
            }
        }
        
        // Convert to opencv
        cv_bridge::CvImage::Ptr cv_input(new cv_bridge::CvImage);
        cv_input = cv_bridge::toCvCopy(input_msg.image, input_msg.image.encoding);
        
        // Unidistort
        cv_bridge::CvImage::Ptr cv_output(new cv_bridge::CvImage);        
        cv::undistort(cv_input->image, cv_output->image, intrinsic_matrix, distortion_coefficients, optimumMatrix);
        cv_output->header = cv_input->header;
        cv_output->encoding = cv_input->encoding;

        cv::resize(cv_output->image, cv_output->image, dimOutput, cv::INTER_LINEAR);

        // Convert to msg
        output_msg.image = *cv_output->toImageMsg();

        // publish here for debug purposes
        if(intermediate_pub_.getNumSubscribers() > 0) intermediate_pub_.publish(output_msg.image);

        // Check timer
        ros::WallTime endTime = ros::WallTime::now();
        ros::WallDuration timer = beginTime - endTime;
        ROS_DEBUG_STREAM(getName() << " timer: " << timer);

        return true;
      }

  };

}

PLUGINLIB_EXPORT_CLASS(erdc_image_and_info_filters::Rectify, filters::FilterBase<erdc_filter_msgs::ImageAndInfo>)
