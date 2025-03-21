
#include <ros/ros.h>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/message_filter.h>
#include <tf2_eigen/tf2_eigen.h>

#include <tf2/LinearMath/Vector3.h>
#include <tf2/LinearMath/Quaternion.h>

#include <tf2_eigen/tf2_eigen.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/DeskewImuConfig.h>

#include <geometry_msgs/Point.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/Imu.h>

#include <pcl/point_types.h>
#include <pcl/filters/crop_box.h>

#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"

#include <boost/circular_buffer.hpp>
#include <condition_variable>

// Geometric Observer
// struct Geo {
//   bool first_opt_done;
//   std::mutex mtx;
//   double dp;
//   double dq_deg;
//   Eigen::Vector3d prev_p;
//   Eigen::Quaterniond prev_q;
//   Eigen::Vector3d prev_vel;
// };

struct Frames {
  Eigen::Vector3d b;
  Eigen::Vector3d w;
};

struct Velocity {
  Frames lin;
  Frames ang;
};

struct Pose {
  Eigen::Vector3d p; // position in world frame
  Eigen::Quaterniond q; // orientation in world frame
  Eigen::Vector3d v;// linear velocity in world frame
};

struct ImuBias {
  Eigen::Vector3d gyro;
  Eigen::Vector3d accel;
};

struct ImuMeas {
  uint64_t stamp;
  uint32_t dt; // defined as the difference between the current and the previous measurement
  Eigen::Vector3d ang_vel;
  Eigen::Vector3d lin_accel;
};

struct State {
  Eigen::Vector3d p; // position in world frame
  Eigen::Quaterniond q; // orientation in world frame
  Velocity v; // velocity in world frame
  ImuBias b; // imu biases in body frame
};

namespace erdc_pointcloud2_filters
{
  class DeskewImu : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      ros::Subscriber imu_sub_;
      
      ros::Publisher intermediate_pub_;

      // tf2
      tf2_ros::Buffer tfBuffer_;
      tf2_ros::TransformListener tfListener_;

      std::atomic<bool> first_imu_received_;
      std::atomic<bool> first_lidar_received_;
      std::atomic<bool> imu_calibrated_;
      State state_;
      // ros::Time imu_stamp_;
      uint64_t first_imu_stamp_;
      uint64_t prev_imu_stamp_;

      // uint32_t first_scan_stamp_;
      uint64_t prev_scan_stamp_;
      uint64_t current_scan_stamp_;
      
      // Eigen::Matrix4d T_;
      Pose prevPose_;
      Pose currentPose_;
      ImuMeas imu_meas_;
      Eigen::Matrix3d imu_accel_sm_;

      // Geo geo_;
      std::mutex mtx_state_;
      std::mutex mtx_imu_;
      std::condition_variable cv_imu_stamp_;
      
      Eigen::Affine3d map2baselink_;
      Eigen::Affine3d baselink2imu_;
      Eigen::Affine3d baselink2lidar_;
      boost::circular_buffer<ImuMeas> imu_buffer_;

      // dynamic reconfigure
      std::string imu_topic_;
      DeskewImuConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<DeskewImuConfig>> dyn_server_;

      void reconfigureCB(DeskewImuConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      DeskewImu()
      : tfBuffer_()
      , tfListener_(tfBuffer_)
      {
        DeskewImuConfig config_ = DeskewImuConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2DeskewImu started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<DeskewImuConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<DeskewImuConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("imu_topic", imu_topic_);
        getParam("imu_buffer_size", config_.imu_buffer_size);
        getParam("robot_frame_id", config_.robot_frame_id);
        getParam("map_frame_id", config_.map_frame_id);
        getParam("field", config_.field);
        getParam("conversion", config_.conversion);
        getParam("frequency", config_.frequency);
        getParam("gravity", config_.gravity);
        getParam("wait_for_tf_delay", config_.wait_for_tf_delay);        
        dyn_server_->updateConfig(config_);

        imu_sub_ = pnh.template subscribe<sensor_msgs::Imu>(imu_topic_, 1000, boost::bind(&DeskewImu::callbackImu, this, _1));
        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  Map frame id is: %s", config_.map_frame_id.c_str());
        ROS_INFO("  Robot frame id is: %s", config_.robot_frame_id.c_str());
        ROS_INFO("  Field is: %s", config_.field.c_str());
        ROS_INFO("  conversion: %f", config_.conversion);

        map2baselink_.setIdentity();
        baselink2imu_.setIdentity();
        baselink2lidar_.setIdentity();
        imu_buffer_.set_capacity(config_.imu_buffer_size);

        first_imu_received_ = false;
        first_lidar_received_ = false;
        imu_calibrated_ =false;
        
        first_imu_stamp_ = 0;
        prev_imu_stamp_ = 0;
        // first_scan_stamp_ = 0;
        prev_scan_stamp_ = 0;

        state_.b.accel = Eigen::Vector3d(0., 0., 0.);
        state_.b.gyro = Eigen::Vector3d(0., 0., 0.);
        imu_accel_sm_ = Eigen::Matrix3d::Identity();

        // T_ = Eigen::Matrix4d::Identity();
        // T_prior_ = Eigen::Matrix4d::Identity();
        prevPose_.p = Eigen::Vector3d(0., 0., 0.);
        prevPose_.q = Eigen::Quaterniond(1., 0., 0., 0.);
        prevPose_.v = Eigen::Vector3d(0., 0., 0.);

        currentPose_.p = Eigen::Vector3d(0., 0., 0.);
        currentPose_.q = Eigen::Quaterniond(1., 0., 0., 0.);
        currentPose_.v = Eigen::Vector3d(0., 0., 0.);

        imu_meas_.stamp = 0;
        imu_meas_.ang_vel[0] = 0.;
        imu_meas_.ang_vel[1] = 0.;
        imu_meas_.ang_vel[2] = 0.;
        imu_meas_.lin_accel[0] = 0.;
        imu_meas_.lin_accel[1] = 0.;
        imu_meas_.lin_accel[2] = 0.;

        return true;
      }

      bool update(
        const sensor_msgs::PointCloud2& input_msg,
        sensor_msgs::PointCloud2& output_msg)
      {
        output_msg = input_msg;

        // Exit if input msg is empty
        if (input_msg.data.size() == 0)
        {
          ROS_WARN_STREAM_THROTTLE(1, "Pointcloud is empty!");
          return false;
        }

        // Exit if imu buffer is empty
        if (imu_buffer_.empty() || input_msg.header.stamp.toNSec() <= imu_buffer_.back().stamp) 
        {
          ROS_WARN_STREAM_THROTTLE(1, "Imu buffer does not contain data! " << input_msg.header.stamp.toSec());
          return false;
        }

        // Wait if imu buffer is behind
        if (input_msg.header.stamp.toNSec() >= imu_buffer_.front().stamp) 
        {
          ROS_WARN_STREAM_THROTTLE(1, "Imu buffer does not contain data! " << input_msg.header.stamp.toSec());
          return false;
        }

        // Store baselink to lidar transform on first call
        if(!first_lidar_received_)
        {
          try
          { 
            if(tfBuffer_.canTransform(config_.robot_frame_id, input_msg.header.frame_id, input_msg.header.stamp, ros::Duration(config_.wait_for_tf_delay)))
            {
              geometry_msgs::TransformStamped transform;
              transform = tfBuffer_.lookupTransform(config_.robot_frame_id, input_msg.header.frame_id, input_msg.header.stamp);
              baselink2lidar_ = tf2::transformToEigen(transform);
            }
            else
            {
              ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu is waiting for transform from " << input_msg.header.frame_id << " to " << config_.robot_frame_id << " to become available.");
              return false;
            }
          }
          catch (tf2::TransformException &ex) 
          {
            ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu Thread: " << ex.what());
            return false;
          }
          
          first_lidar_received_ = true;
        }

        ros::WallTime beginTime = ros::WallTime::now();

        // create map of field offsets for easy access
        std::map<std::string, uint32_t> offset;
        for (int i=0; i < input_msg.fields.size(); i++)
        {
          offset.emplace(input_msg.fields[i].name, input_msg.fields[i].offset);
        }    

        // Create sorted list of timestamps
        ROS_WARN_STREAM("Create sorted list");
        std::map<uint64_t, uint32_t> timestamps;
        for(int i=0; i < input_msg.height * input_msg.width; i++)
        {
          uint32_t timeInput;
          uint64_t point_index = i * input_msg.point_step;

          std::memcpy(&timeInput, &input_msg.data[point_index + offset[config_.field]], sizeof(uint32_t));
          
          uint32_t timeShift = config_.conversion * (double)timeInput;
          uint64_t timePoint = input_msg.header.stamp.toNSec() + timeShift;
          timestamps[timePoint] = 0; 
        }

        ROS_WARN_STREAM("  sorted list contains " << timestamps.size());

        // Get current lidar position in map frame
        if(prev_scan_stamp_ == 0) prev_scan_stamp_ = input_msg.header.stamp.toNSec() - (1 / config_.frequency * 1e9);         
        try
        { 
          if(tfBuffer_.canTransform(config_.map_frame_id, input_msg.header.frame_id, input_msg.header.stamp, ros::Duration(config_.wait_for_tf_delay)))
          {
            geometry_msgs::TransformStamped transform;
            transform = tfBuffer_.lookupTransform(config_.map_frame_id, input_msg.header.frame_id, input_msg.header.stamp);
            Eigen::Affine3d affine = tf2::transformToEigen(transform);
            double dt = (input_msg.header.stamp.toNSec() - prev_scan_stamp_) * 1e-9f;
            currentPose_.q = affine.rotation();
            currentPose_.p = affine.translation();
            currentPose_.v = (affine.translation() - prevPose_.p) / dt;

            currentPose_.q = Eigen::Quaterniond(1., 0., 0., 0.);
            currentPose_.p = Eigen::Vector3d(0., 0., 0.);
            currentPose_.v = affine.rotation().inverse() * currentPose_.v;
            current_scan_stamp_ = input_msg.header.stamp.toNSec(); 

            // Print location
            // ROS_INFO_STREAM("Position");
            // ROS_INFO_STREAM("  Velocity:");
            // ROS_INFO_STREAM("    X:" << currentPose_.v(0));
            // ROS_INFO_STREAM("    Y:" << currentPose_.v(1));
            // ROS_INFO_STREAM("    Z:" << currentPose_.v(2));

            // ROS_INFO_STREAM("  Position:");
            // ROS_INFO_STREAM("    X:" << currentPose_.p(0));
            // ROS_INFO_STREAM("    Y:" << currentPose_.p(1));
            // ROS_INFO_STREAM("    Z:" << currentPose_.p(2));              
          }
          else
          {
            ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu is waiting for transform from " << input_msg.header.frame_id << " to " << config_.map_frame_id << " to become available.");
            return false;
          }
        }
        catch (tf2::TransformException &ex) 
        {
          ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu Thread: " << ex.what());
          return false;
        }

        // Create poses for each timestamp from IMU priors
        std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>> frames;
        frames = integrateImu(prev_scan_stamp_, prevPose_.q, prevPose_.p, prevPose_.v, timestamps);
        // frames = integrateImu(current_scan_stamp_, currentPose_.q, currentPose_.p, currentPose_.v, timestamps);

        ROS_WARN_STREAM("frames contains " << frames.size());

        // if there are no frames between the start and end of the sweep
        // that probably means that there's a sync issue
        if (frames.size() != timestamps.size()) {
          ROS_FATAL("Bad time sync between LiDAR and IMU!");

          prev_scan_stamp_ = input_msg.header.stamp.toNSec();          
          prevPose_.p = Eigen::Vector3d(0., 0., 0.);
          prevPose_.q = Eigen::Quaterniond(1., 0., 0., 0.);
          prevPose_.v = Eigen::Vector3d(0., 0., 0.);    
          return false;
        }

        // return false;

        //transform
        try
        { 
          // //transform skewed pointcloud to robot frame
          // ros::Time timeStart = input_msg.header.stamp;
          // if(tfBuffer_.canTransform(config_.robot_frame_id, input_msg.header.frame_id, timeStart, ros::Duration(config_.wait_for_tf_delay)))
          // {
          //   geometry_msgs::TransformStamped transformStart;
          //   transformStart = tfBuffer_.lookupTransform(config_.robot_frame_id, input_msg.header.frame_id, timeStart);
          //   tf2::doTransform(input_msg, output_msg, transformStart);

            // Loop through points and transform to start time
            for(int i=0; i < input_msg.height * input_msg.width; i++)
            {
            
              // Copy cloud data into local memory
              uint32_t time;
              float x, y, z;
              uint64_t point_index = i * input_msg.point_step;

              std::memcpy(&x, &input_msg.data[point_index + offset["x"]], sizeof(float));
              std::memcpy(&y, &input_msg.data[point_index + offset["y"]], sizeof(float));
              std::memcpy(&z, &input_msg.data[point_index + offset["z"]], sizeof(float));
              std::memcpy(&time, &input_msg.data[point_index + offset[config_.field]], sizeof(uint32_t));

              geometry_msgs::PointStamped pt_original, pt_transformed;
              pt_original.point.x = x;
              pt_original.point.y = y;
              pt_original.point.z = z;      

              // Time
              uint32_t timeShift = config_.conversion * (double)time;
              uint64_t timePoint = input_msg.header.stamp.toNSec() + timeShift;
              ros::Time timeROS;
              timeROS.fromNSec(timePoint);
              pt_original.header.stamp = timeROS;

              // transform point to start frame
              uint32_t index = timestamps[timePoint];
              if(index == 512)
              {
                ROS_INFO_STREAM("frame:" << index);
                ROS_INFO_STREAM("  X:" << frames[index](0,3));
                ROS_INFO_STREAM("  Y:" << frames[index](1,3));
                ROS_INFO_STREAM("  Z:" << frames[index](2,3));
              }

              Eigen::Matrix4d T = frames[index];// * this->extrinsics.baselink2lidar_T;
              // Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
              // T.block<3,3>(0,0) = prevPose_.q.toRotationMatrix();
              // T.block<3,1>(0,3) = prevPose_.p;
              Eigen::Affine3d affine(T);
              geometry_msgs::TransformStamped transformPoint = tf2::eigenToTransform(affine);
              tf2::doTransform(pt_original, pt_transformed, transformPoint);

              // ROS_INFO_STREAM("X:" << pt_original.point.x << "  -> " << pt_transformed.point.x);
              // ROS_INFO_STREAM("Y:" << pt_original.point.y << "  -> " << pt_transformed.point.y);
              // ROS_INFO_STREAM("Z:" << pt_original.point.z << "  -> " << pt_transformed.point.z);

              x = pt_transformed.point.x;
              y = pt_transformed.point.y;
              z = pt_transformed.point.z;
              time = 0.0;

              std::memcpy(&output_msg.data[point_index + offset["x"]], &x, sizeof(float));
              std::memcpy(&output_msg.data[point_index + offset["y"]], &y, sizeof(float));
              std::memcpy(&output_msg.data[point_index + offset["z"]], &z, sizeof(float));
              std::memcpy(&output_msg.data[point_index + offset[config_.field]], &time, sizeof(uint32_t));
            }
            // transform back to sensor frame at time in header
            geometry_msgs::TransformStamped transformBack;
            transformBack = tfBuffer_.lookupTransform(output_msg.header.frame_id, config_.map_frame_id, output_msg.header.stamp);
            
            //   ROS_INFO_STREAM("back:");
            //   ROS_INFO_STREAM("  X:" << transformBack.transform.translation.x);
            //   ROS_INFO_STREAM("  Y:" << transformBack.transform.translation.y);
            //   ROS_INFO_STREAM("  Z:" << transformBack.transform.translation.z);

            tf2::doTransform(output_msg, output_msg, transformBack);

            // prev_scan_stamp_ = output_msg.header.stamp.toNSec();
            // Eigen::Affine3d affine = tf2::transformToEigen(transformBack);
            // prevPose_.p = affine.translation();
            // prevPose_.q = affine.rotation();            
          // }
          // else
          // {
          //   ROS_WARN_STREAM("  DeskewImu is waiting for transform from " << input_msg.header.frame_id << " to " << config_.robot_frame_id << " to become available.");
            
          //   output_msg = input_msg;
          //   prev_scan_stamp_ = output_msg.header.stamp.toNSec();
          //   prevPose_.p = Eigen::Vector3d(0., 0., 0.);
          //   prevPose_.q = Eigen::Quaterniond(1., 0., 0., 0.);
          //   prevPose_.v = Eigen::Vector3d(0., 0., 0.);
          //   return false;
          // }
        }
        catch (tf2::TransformException &ex) 
        {
          ROS_WARN_STREAM("  DeskewImu Thread: " << ex.what());
          output_msg = input_msg;

          prev_scan_stamp_ = output_msg.header.stamp.toNSec();          
          prevPose_.p = Eigen::Vector3d(0., 0., 0.);
          prevPose_.q = Eigen::Quaterniond(1., 0., 0., 0.);
          prevPose_.v = Eigen::Vector3d(0., 0., 0.);          
          return false;
        }

        // publish here for debug purposes
        if(intermediate_pub_.getNumSubscribers() > 0) intermediate_pub_.publish(output_msg);

        // Get current lidar position in map frame
        try
        { 
          if(tfBuffer_.canTransform(config_.map_frame_id, input_msg.header.frame_id, input_msg.header.stamp, ros::Duration(config_.wait_for_tf_delay)))
          {
            geometry_msgs::TransformStamped transform;
            transform = tfBuffer_.lookupTransform(config_.map_frame_id, input_msg.header.frame_id, input_msg.header.stamp);
            Eigen::Affine3d affine = tf2::transformToEigen(transform);
            double dt = (input_msg.header.stamp.toNSec() - prev_scan_stamp_) * 1e-9f;
            prevPose_.v = (affine.translation() - prevPose_.p) / dt;
            prevPose_.p = affine.translation();
            prevPose_.q = affine.rotation();
            prev_scan_stamp_ = input_msg.header.stamp.toNSec(); 

            // Print location
            // ROS_INFO_STREAM("Position");
            // ROS_INFO_STREAM("  Velocity:");
            // ROS_INFO_STREAM("    X:" << prevPose_.v(0));
            // ROS_INFO_STREAM("    Y:" << prevPose_.v(1));
            // ROS_INFO_STREAM("    Z:" << prevPose_.v(2));

            // ROS_INFO_STREAM("  Position:");
            // ROS_INFO_STREAM("    X:" << prevPose_.p(0));
            // ROS_INFO_STREAM("    Y:" << prevPose_.p(1));
            // ROS_INFO_STREAM("    Z:" << prevPose_.p(2));              
          }
          else
          {
            ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu is waiting for transform from " << input_msg.header.frame_id << " to " << config_.map_frame_id << " to become available.");
            return false;
          }
        }
        catch (tf2::TransformException &ex) 
        {
          ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu Thread: " << ex.what());
          return false;
        }

        // Check timer
        ros::WallTime endTime = ros::WallTime::now();
        ros::WallDuration timer = beginTime - endTime;
        ROS_DEBUG_STREAM(getName() << " timer: " << timer);

        return true;
      }

      // transform IMU values to reference frame
      sensor_msgs::Imu::Ptr transformImu(const sensor_msgs::Imu::ConstPtr& imu_raw) 
      {
        sensor_msgs::Imu::Ptr imu(new sensor_msgs::Imu);

        // Copy header
        // ROS_INFO_STREAM("Copy header");
        imu->header = imu_raw->header;

        // Transform angular velocity (will be the same on a rigid body, so just rotate to ROS convention)
        // ROS_INFO_STREAM("angular velocity");          
        Eigen::Vector3d ang_vel(imu_raw->angular_velocity.x,
                                imu_raw->angular_velocity.y,
                                imu_raw->angular_velocity.z);

        Eigen::Vector3d ang_vel_cg = baselink2imu_.rotation() * ang_vel;

        imu->angular_velocity.x = ang_vel_cg[0];
        imu->angular_velocity.y = ang_vel_cg[1];
        imu->angular_velocity.z = ang_vel_cg[2];

        // Transform linear acceleration (need to account for component due to translational difference)
        // ROS_INFO_STREAM("linear acceleration");        
        Eigen::Vector3d lin_accel(imu_raw->linear_acceleration.x,
                                  imu_raw->linear_acceleration.y,
                                  imu_raw->linear_acceleration.z);                                

        Eigen::Vector3d lin_accel_cg = baselink2imu_.rotation() * lin_accel;      

        static Eigen::Vector3d ang_vel_cg_prev = ang_vel_cg;

        lin_accel_cg = lin_accel_cg
        // + ((ang_vel_cg - ang_vel_cg_prev) / dt).cross(-this->extrinsics.baselink2imu.t)
        + ang_vel_cg.cross(ang_vel_cg.cross(-this->baselink2imu_.translation()));

        imu->linear_acceleration.x = lin_accel_cg[0];
        imu->linear_acceleration.y = lin_accel_cg[1];
        imu->linear_acceleration.z = lin_accel_cg[2];

        return imu;
      }

      // void propagateState() 
      // {
      //   // Lock thread to prevent state from being accessed by UpdateState
      //   std::lock_guard<std::mutex> lock( mtx_state_ );

      //   double dt = (double)imu_meas_.dt * 1e-9;

      //   Eigen::Quaterniond qhat = state_.q, omega;
      //   Eigen::Vector3d world_accel;

      //   // Transform accel from body to world frame
      //   world_accel = qhat._transformVector(imu_meas_.lin_accel);

      //   // Accel propogation
      //   state_.p[0] += state_.v.lin.w[0]*dt + 0.5*dt*dt*world_accel[0];
      //   state_.p[1] += state_.v.lin.w[1]*dt + 0.5*dt*dt*world_accel[1];
      //   state_.p[2] += state_.v.lin.w[2]*dt + 0.5*dt*dt*(world_accel[2] - config_.gravity);

      //   state_.v.lin.w[0] += world_accel[0]*dt;
      //   state_.v.lin.w[1] += world_accel[1]*dt;
      //   state_.v.lin.w[2] += (world_accel[2] - config_.gravity)*dt;
      //   state_.v.lin.b = state_.q.toRotationMatrix().inverse() * state_.v.lin.w;

      //   // Gyro propogation
      //   omega.w() = 0;
      //   omega.vec() = imu_meas_.ang_vel;
      //   Eigen::Quaterniond tmp = qhat * omega;
      //   state_.q.w() += 0.5 * dt * tmp.w();
      //   state_.q.vec() += 0.5 * dt * tmp.vec();

      //   // Ensure quaternion is properly normalized
      //   state_.q.normalize();

      //   state_.v.ang.b = imu_meas_.ang_vel;
      //   state_.v.ang.w = state_.q.toRotationMatrix() * state_.v.ang.b;
      // }

      // void dlio::OdomNode::updateState() {

      //   // Lock thread to prevent state from being accessed by PropagateState
      //   std::lock_guard<std::mutex> lock( mtx_state_ );
      
      //   Eigen::Vector3d pin = this->lidarPose.p;
      //   Eigen::Quaterniond qin = this->lidarPose.q;
      //   double dt = this->scan_stamp - this->prev_scan_stamp;
      
      //   Eigen::Quaternionf qe, qhat, qcorr;
      //   qhat = this->state.q;
      
      //   // Constuct error quaternion
      //   qe = qhat.conjugate()*qin;
      
      //   double sgn = 1.;
      //   if (qe.w() < 0) {
      //     sgn = -1;
      //   }
      
      //   // Construct quaternion correction
      //   qcorr.w() = 1 - abs(qe.w());
      //   qcorr.vec() = sgn*qe.vec();
      //   qcorr = qhat * qcorr;
      
      //   Eigen::Vector3f err = pin - this->state.p;
      //   Eigen::Vector3f err_body;
      
      //   err_body = qhat.conjugate()._transformVector(err);
      
      //   double abias_max = this->geo_abias_max_;
      //   double gbias_max = this->geo_gbias_max_;
      
      //   // Update accel bias
      //   this->state.b.accel -= dt * this->geo_Kab_ * err_body;
      //   this->state.b.accel = this->state.b.accel.array().min(abias_max).max(-abias_max);
      
      //   // Update gyro bias
      //   this->state.b.gyro[0] -= dt * this->geo_Kgb_ * qe.w() * qe.x();
      //   this->state.b.gyro[1] -= dt * this->geo_Kgb_ * qe.w() * qe.y();
      //   this->state.b.gyro[2] -= dt * this->geo_Kgb_ * qe.w() * qe.z();
      //   this->state.b.gyro = this->state.b.gyro.array().min(gbias_max).max(-gbias_max);
      
      //   // Update state
      //   this->state.p += dt * this->geo_Kp_ * err;
      //   this->state.v.lin.w += dt * this->geo_Kv_ * err;
      
      //   this->state.q.w() += dt * this->geo_Kq_ * qcorr.w();
      //   this->state.q.x() += dt * this->geo_Kq_ * qcorr.x();
      //   this->state.q.y() += dt * this->geo_Kq_ * qcorr.y();
      //   this->state.q.z() += dt * this->geo_Kq_ * qcorr.z();
      //   this->state.q.normalize();
      
      //   // store previous pose, orientation, and velocity
      //   this->geo.prev_p = this->state.p;
      //   this->geo.prev_q = this->state.q;
      //   this->geo.prev_vel = this->state.v.lin.w;
      
      // }

      void callbackImu(const sensor_msgs::Imu::ConstPtr& imu_raw) 
      {
        if(imu_raw == nullptr) return;

        // Store baselink to imu transform on first call
        if(!first_imu_received_)
        {
          try
          { 
            if(tfBuffer_.canTransform(config_.robot_frame_id, imu_raw->header.frame_id, imu_raw->header.stamp, ros::Duration(config_.wait_for_tf_delay)))
            {
              geometry_msgs::TransformStamped transform;
              transform = tfBuffer_.lookupTransform(config_.robot_frame_id, imu_raw->header.frame_id, imu_raw->header.stamp);
              baselink2imu_ = tf2::transformToEigen(transform);
            }
            else
            {
              ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu is waiting for transform from " << imu_raw->header.frame_id << " to " << config_.robot_frame_id << " to become available.");
              return;
            }
          }
          catch (tf2::TransformException &ex) 
          {
            ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu Thread: " << ex.what());
            return;
          }

          try
          { 
            if(tfBuffer_.canTransform(config_.map_frame_id, config_.robot_frame_id, imu_raw->header.stamp, ros::Duration(config_.wait_for_tf_delay)))
            {
              geometry_msgs::TransformStamped transform;
              transform = tfBuffer_.lookupTransform(config_.map_frame_id, config_.robot_frame_id, imu_raw->header.stamp);
              map2baselink_ = tf2::transformToEigen(transform);
            }
            else
            {
              ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu is waiting for transform from " << config_.robot_frame_id << " to " << config_.map_frame_id << " to become available.");
              return;
            }
          }
          catch (tf2::TransformException &ex) 
          {
            ROS_WARN_STREAM_THROTTLE(1.0, "  DeskewImu Thread: " << ex.what());
            return;
          }
          
          first_imu_received_ = true;
        }

        sensor_msgs::Imu::Ptr imu = transformImu( imu_raw );

        Eigen::Vector3d lin_accel;
        Eigen::Vector3d ang_vel;

        // Get IMU samples
        ang_vel[0] = (double)imu->angular_velocity.x;
        ang_vel[1] = (double)imu->angular_velocity.y;
        ang_vel[2] = (double)imu->angular_velocity.z;

        lin_accel[0] = (double)imu->linear_acceleration.x;
        lin_accel[1] = (double)imu->linear_acceleration.y;
        lin_accel[2] = (double)imu->linear_acceleration.z;

        if (first_imu_stamp_ == 0) {
          first_imu_stamp_ = imu->header.stamp.toNSec();
        }

        // IMU calibration procedure - do for three seconds
        if (!imu_calibrated_) {

          static int num_samples = 0;
          static Eigen::Vector3d gyro_avg (0., 0., 0.);
          static Eigen::Vector3d accel_avg (0., 0., 0.);
          static bool print = true;

          // Store data for calibration
          if ((imu->header.stamp.toNSec() - first_imu_stamp_) < (uint64_t)(config_.imu_calib_time * 1e+9f)) {

            num_samples++;

            ROS_INFO_STREAM("Get imu sample: " << (imu->header.stamp.toNSec() - first_imu_stamp_));   
            ROS_INFO_STREAM("  Angular velocity: " << (float)ang_vel[0] << ":" << (float)ang_vel[1] << ":" << (float)ang_vel[2]);  
            ROS_INFO_STREAM("  Linear_acceleration: " << (float)lin_accel[0] << ":" << (float)lin_accel[1] << ":" << (float)lin_accel[2]);  
            
            gyro_avg[0] += ang_vel[0];
            gyro_avg[1] += ang_vel[1];
            gyro_avg[2] += ang_vel[2];

            accel_avg[0] += lin_accel[0];
            accel_avg[1] += lin_accel[1];
            accel_avg[2] += lin_accel[2];
            if(print) {
              ROS_INFO_STREAM(" Calibrating IMU for " << config_.imu_calib_time << " seconds... ");
              print = false;
            }
          // Calibrate
          } else {

            ROS_INFO_STREAM("  Done calibrating IMU" << std::endl);

            gyro_avg /= num_samples;
            accel_avg /= num_samples;

            Eigen::Vector3d grav_vec (0., 0., config_.gravity);
            grav_vec = map2baselink_.rotation().inverse() * grav_vec;

            if (config_.calibrate_accel) {

              // subtract gravity from avg accel to get bias
              state_.b.accel = accel_avg - grav_vec;

              ROS_INFO_STREAM(" Accel biases [xyz]: " << (float)state_.b.accel[0] << ", "
                                                      << (float)state_.b.accel[1] << ", "
                                                      << (float)state_.b.accel[2] << std::endl);
            }

            if (config_.calibrate_gyro) {

              state_.b.gyro = gyro_avg;

              ROS_INFO_STREAM(" Gyro biases  [xyz]: " << (float)state_.b.gyro[0] << ", "
                                                      << (float)state_.b.gyro[1] << ", "
                                                      << (float)state_.b.gyro[2] << std::endl);
            }

            imu_calibrated_ = true;

          }

        } else {

          uint32_t dt = (imu->header.stamp.toNSec() - prev_imu_stamp_);
          if (dt == 0) { dt = 1e9/200; }
          // this->imu_rates.push_back( 1./dt );

          // Apply the calibrated bias to the new IMU measurements
          imu_meas_.stamp = imu->header.stamp.toNSec();
          imu_meas_.dt = dt;
          prev_imu_stamp_ = imu_meas_.stamp;

          Eigen::Vector3d lin_accel_corrected = (imu_accel_sm_ * lin_accel) - state_.b.accel;
          Eigen::Vector3d ang_vel_corrected = ang_vel - state_.b.gyro;

          imu_meas_.lin_accel = lin_accel_corrected;
          imu_meas_.ang_vel = ang_vel_corrected;

          // // Store calibrated IMU measurements into imu buffer for manual integration later.
          this->mtx_imu_.lock();
          imu_buffer_.push_front(imu_meas_);
          this->mtx_imu_.unlock();

          // Notify the callbackPointCloud thread that IMU data exists for this time
          cv_imu_stamp_.notify_one();

          // propagateState();
        }

      }

      std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>
      integrateImu(uint64_t start_time, Eigen::Quaterniond q_init, Eigen::Vector3d p_init,
                                  Eigen::Vector3d v_init, std::map<uint64_t, uint32_t>& sorted_timestamps) {

        const std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>> empty;

        if (sorted_timestamps.empty() || start_time > sorted_timestamps.begin()->first) {
          // invalid input, return empty vector
          return empty;
        }

        boost::circular_buffer<ImuMeas>::reverse_iterator begin_imu_it;
        boost::circular_buffer<ImuMeas>::reverse_iterator end_imu_it;
        if (imuMeasFromTimeRange(start_time, sorted_timestamps.rbegin()->first, begin_imu_it, end_imu_it) == false) {
          // not enough IMU measurements, return empty vector
          return empty;
        }

        // Backwards integration to find pose at first IMU sample
        const ImuMeas& f1 = *begin_imu_it;
        const ImuMeas& f2 = *(begin_imu_it+1);

        // Time between first two IMU samples
        double dt = (double)f2.dt * 1e-9;

        // Time between first IMU sample and start_time
        double idt = (double)(start_time - f1.stamp) * 1e-9;

        // Angular acceleration between first two IMU samples
        Eigen::Vector3d alpha_dt = f2.ang_vel - f1.ang_vel;
        Eigen::Vector3d alpha = alpha_dt / dt;

        // Average angular velocity (reversed) between first IMU sample and start_time
        Eigen::Vector3d omega_i = -(f1.ang_vel + 0.5*alpha*idt);

        // Set q_init to orientation at first IMU sample
        q_init = Eigen::Quaterniond (
          q_init.w() - 0.5*( q_init.x()*omega_i[0] + q_init.y()*omega_i[1] + q_init.z()*omega_i[2] ) * idt,
          q_init.x() + 0.5*( q_init.w()*omega_i[0] - q_init.z()*omega_i[1] + q_init.y()*omega_i[2] ) * idt,
          q_init.y() + 0.5*( q_init.z()*omega_i[0] + q_init.w()*omega_i[1] - q_init.x()*omega_i[2] ) * idt,
          q_init.z() + 0.5*( q_init.x()*omega_i[1] - q_init.y()*omega_i[0] + q_init.w()*omega_i[2] ) * idt
        );
        q_init.normalize();

        // Average angular velocity between first two IMU samples
        Eigen::Vector3d omega = f1.ang_vel + 0.5*alpha_dt;

        // Orientation at second IMU sample
        Eigen::Quaterniond q2 (
          q_init.w() - 0.5*( q_init.x()*omega[0] + q_init.y()*omega[1] + q_init.z()*omega[2] ) * dt,
          q_init.x() + 0.5*( q_init.w()*omega[0] - q_init.z()*omega[1] + q_init.y()*omega[2] ) * dt,
          q_init.y() + 0.5*( q_init.z()*omega[0] + q_init.w()*omega[1] - q_init.x()*omega[2] ) * dt,
          q_init.z() + 0.5*( q_init.x()*omega[1] - q_init.y()*omega[0] + q_init.w()*omega[2] ) * dt
        );
        q2.normalize();

        // Acceleration at first IMU sample
        Eigen::Vector3d a1 = q_init._transformVector(f1.lin_accel);
        a1[2] -= config_.gravity;

        // Acceleration at second IMU sample
        Eigen::Vector3d a2 = q2._transformVector(f2.lin_accel);
        a2[2] -= config_.gravity;

        // Jerk between first two IMU samples
        Eigen::Vector3d j = (a2 - a1) / dt;

        // Set v_init to velocity at first IMU sample (go backwards from start_time)
        v_init -= a1*idt + 0.5*j*idt*idt;

        // Set p_init to position at first IMU sample (go backwards from start_time)
        p_init -= v_init*idt + 0.5*a1*idt*idt + (1/6.)*j*idt*idt*idt;

        return this->integrateImuInternal(q_init, p_init, v_init, sorted_timestamps, begin_imu_it, end_imu_it);
      }

      std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>>
      integrateImuInternal(Eigen::Quaterniond q_init, Eigen::Vector3d p_init, Eigen::Vector3d v_init,
                                          std::map<uint64_t, uint32_t>& sorted_timestamps,
                                          boost::circular_buffer<ImuMeas>::reverse_iterator begin_imu_it,
                                          boost::circular_buffer<ImuMeas>::reverse_iterator end_imu_it) {

        std::vector<Eigen::Matrix4d, Eigen::aligned_allocator<Eigen::Matrix4d>> imu_se3;

        // Initialization
        Eigen::Quaterniond q = q_init;
        Eigen::Vector3d p = p_init;
        Eigen::Vector3d v = v_init;
        Eigen::Vector3d a = q._transformVector(begin_imu_it->lin_accel);
        a[2] -= config_.gravity;;

        // Iterate over IMU measurements and timestamps
        auto prev_imu_it = begin_imu_it;
        auto imu_it = prev_imu_it + 1;

        auto stamp_it = sorted_timestamps.begin();

        for (; imu_it != end_imu_it; imu_it++) {

          const ImuMeas& f0 = *prev_imu_it;
          const ImuMeas& f = *imu_it;

          // Time between IMU samples
          double dt = f.dt * 1e-9;

          // Angular acceleration
          Eigen::Vector3d alpha_dt = f.ang_vel - f0.ang_vel;
          Eigen::Vector3d alpha = alpha_dt / dt;

          // Average angular velocity
          Eigen::Vector3d omega = f0.ang_vel + 0.5*alpha_dt;

          // Orientation
          q = Eigen::Quaterniond (
            q.w() - 0.5*( q.x()*omega[0] + q.y()*omega[1] + q.z()*omega[2] ) * dt,
            q.x() + 0.5*( q.w()*omega[0] - q.z()*omega[1] + q.y()*omega[2] ) * dt,
            q.y() + 0.5*( q.z()*omega[0] + q.w()*omega[1] - q.x()*omega[2] ) * dt,
            q.z() + 0.5*( q.x()*omega[1] - q.y()*omega[0] + q.w()*omega[2] ) * dt
          );
          q.normalize();

          // Acceleration
          Eigen::Vector3d a0 = a;
          a = q._transformVector(f.lin_accel);
          a[2] -= config_.gravity;;

          // Jerk
          Eigen::Vector3d j_dt = a - a0;
          Eigen::Vector3d j = j_dt / dt;

          // Interpolate for given timestamps
          while (stamp_it != sorted_timestamps.end() && stamp_it->first <= f.stamp) {
            // Time between previous IMU sample and given timestamp
            double idt = (double)(stamp_it->first - f0.stamp) * 1e-9f;

            // Average angular velocity
            Eigen::Vector3d omega_i = f0.ang_vel + 0.5*alpha*idt;

            // Orientation
            Eigen::Quaterniond q_i (
              q.w() - 0.5*( q.x()*omega_i[0] + q.y()*omega_i[1] + q.z()*omega_i[2] ) * idt,
              q.x() + 0.5*( q.w()*omega_i[0] - q.z()*omega_i[1] + q.y()*omega_i[2] ) * idt,
              q.y() + 0.5*( q.z()*omega_i[0] + q.w()*omega_i[1] - q.x()*omega_i[2] ) * idt,
              q.z() + 0.5*( q.x()*omega_i[1] - q.y()*omega_i[0] + q.w()*omega_i[2] ) * idt
            );
            q_i.normalize();

            // Position
            Eigen::Vector3d p_i = p + v*idt + 0.5*a0*idt*idt + (1/6.)*j*idt*idt*idt;

            // Transformation
            Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
            T.block(0, 0, 3, 3) = q_i.toRotationMatrix();
            T.block(0, 3, 3, 1) = p_i;
            // ROS_INFO_STREAM("p_i: " << p_i);

            stamp_it->second = imu_se3.size();
            imu_se3.push_back(T);

            stamp_it++;
          }

          // Position
          p += v*dt + 0.5*a0*dt*dt + (1/6.)*j_dt*dt*dt;

          // Velocity
          v += a0*dt + 0.5*j_dt*dt;

          prev_imu_it = imu_it;

        }

        return imu_se3;

      }

      bool imuMeasFromTimeRange(uint64_t start_time, uint64_t end_time,
                                          boost::circular_buffer<ImuMeas>::reverse_iterator& begin_imu_it,
                                          boost::circular_buffer<ImuMeas>::reverse_iterator& end_imu_it) 
      {

        if (imu_buffer_.empty() || imu_buffer_.front().stamp < end_time) {
          // Wait for the latest IMU data
          std::unique_lock<decltype(this->mtx_imu_)> lock(this->mtx_imu_);
          cv_imu_stamp_.wait(lock, [this, &end_time]{ return imu_buffer_.front().stamp >= end_time; });
        }

        auto imu_it = imu_buffer_.begin();

        auto last_imu_it = imu_it;
        imu_it++;
        while (imu_it != imu_buffer_.end() && imu_it->stamp >= end_time) {
          last_imu_it = imu_it;
          imu_it++;
        }

        while (imu_it != imu_buffer_.end() && imu_it->stamp >= start_time) {
          imu_it++;
        }

        if (imu_it == imu_buffer_.end()) {
          // not enough IMU measurements, return false
          return false;
        }
        imu_it++;

        // Set reverse iterators (to iterate forward in time)
        end_imu_it = boost::circular_buffer<ImuMeas>::reverse_iterator(last_imu_it);
        begin_imu_it = boost::circular_buffer<ImuMeas>::reverse_iterator(imu_it);

        return true;
      }

  };

}

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::DeskewImu, filters::FilterBase<sensor_msgs::PointCloud2>)
