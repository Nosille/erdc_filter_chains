
#include <ros/ros.h>

#include <dynamic_reconfigure/server.h>
#include <erdc_pointcloud2_filters/AddNormalsConfig.h>

#include <sensor_msgs/PointCloud2.h>

#include <pcl/point_types.h>
#include <pcl/filters/filter.h>
#include <pcl/features/normal_3d.h>

#include <pcl_ros/transforms.h>
#include <pcl_conversions/pcl_conversions.h>

#include <filters/filter_base.hpp>
#include "pluginlib/class_list_macros.hpp"


#if defined __has_include
#  if __has_include (<pcl/gpu/features/features.hpp>)
#    define _PCL_GPU_FEATURES_
#    include <pcl/gpu/features/features.hpp>
#  endif
#endif

#ifdef _OPENMP
#include <pcl/features/normal_3d_omp.h>
#endif


namespace erdc_pointcloud2_filters
{
  class AddNormals : public filters::FilterBase<sensor_msgs::PointCloud2>
  {
    protected:

      boost::recursive_mutex own_mutex_;

      ros::Publisher intermediate_pub_;
      
      // dynamic reconfigure
      AddNormalsConfig config_;
      std::shared_ptr<dynamic_reconfigure::Server<AddNormalsConfig>> dyn_server_;

      void reconfigureCB(AddNormalsConfig& config, uint32_t level)
      {
        config_ = config;
      };
    
    public:
      AddNormals()
      {
        AddNormalsConfig config_ = AddNormalsConfig::__getDefault__();
      }

      bool configure()
      {
        ROS_INFO("Pointcloud2AddNormals started");

        ros::NodeHandle pnh("~" + getName());
        dyn_server_.reset(new dynamic_reconfigure::Server<AddNormalsConfig>(own_mutex_, pnh));
        dynamic_reconfigure::Server<AddNormalsConfig>::CallbackType f;
        f = [this](auto& config, auto level){ reconfigureCB(config, level); };
        dyn_server_->setCallback(f);

        getParam("num_neighbors", config_.num_neighbors);
        getParam("search_radius", config_.search_radius);

        dyn_server_->updateConfig(config_);

        intermediate_pub_ = pnh.template advertise<sensor_msgs::PointCloud2>("output", 10);
        
        ROS_INFO("  num_neighbors: %d", config_.num_neighbors);
        ROS_INFO("  search_radius: %f", config_.search_radius);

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

        // Convert to pcl
        pcl::PCLPointCloud2::Ptr cloud(new pcl::PCLPointCloud2);
        pcl_conversions::toPCL(input_msg, *cloud);

        pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_xyz(new pcl::PointCloud<pcl::PointXYZ>());
        pcl::PointCloud<pcl::Normal>::Ptr normals(new pcl::PointCloud<pcl::Normal>());

        pcl::fromPCLPointCloud2(*cloud, *cloud_xyz);
        // std::vector<int> indices;
        // pcl::removeNaNFromPointCloud(*cloud_xyz, *cloud_xyz, indices); //also converts from organized to dense

        #ifdef _PCL_GPU_FEATURES_
          #warning "Using  _PCL_GPU_FEATURES_ for normal estimation"

          // ROS_WARN_STREAM("PCL gpu features found");

          pcl::gpu::NormalEstimation::PointCloud cloud_gpu;
          pcl::gpu::NormalEstimation::Normals normals_gpu;
          
          // copy cloud to gpu memory
          cloud_gpu.upload(cloud_xyz->points);

          // calculate normals
          pcl::gpu::NormalEstimation ne;
          ne.setInputCloud(cloud_gpu);
          ne.setRadiusSearch(config_.search_radius, config_.num_neighbors);
          ne.compute(normals_gpu);

          // download normals to cpu
          std::vector<pcl::PointXYZ> download;
          normals_gpu.download(download);

          for (int i = 0; i < download.size(); i++)
          {
              pcl::PointXYZ entry = download[i];
              normals->push_back(pcl::Normal(entry.data[0], entry.data[1], entry.data[2], entry.data[3]));
          }

        #elif _OPENMP
          #warning "Using _OPENMP for normal estimation"

          // ROS_WARN_STREAM("OPENMP Found, Using " << omp_threads_ << " threads.");

          pcl::NormalEstimationOMP<pcl::PointXYZ, pcl::Normal> ne(params_->omp_threads);

          ne.setInputCloud(cloud_xyz);

          // Create an empty kdtree representation, and pass it to the normal estimation object.
          // Its content will be filled inside the object, based on the given input dataset (as no other search surface is
          // given).
          pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
          ne.setSearchMethod(tree);
          // Use all neighbors in a sphere
          if (config_.num_neighbors > 0)
          {
            ne.setKSearch(config_.num_neighbors);
          } 
          else
          {
            ne.setRadiusSearch(config_.search_radius);
          }
            
          // Compute the features
          ne.compute(*normals);
        #else
          #warning "Using neither _PCL_GPU_FEATURES_ or _OPENMP for normal estimation"

          // ROS_WARN_STREAM("OPENMP Not Found, Using single thread");

          pcl::NormalEstimation<pcl::PointXYZ, pcl::Normal> ne;
            
          ne.setInputCloud(cloud_xyz);

          // Create an empty kdtree representation, and pass it to the normal estimation object.
          // Its content will be filled inside the object, based on the given input dataset (as no other search surface is
          // given).
          pcl::search::KdTree<pcl::PointXYZ>::Ptr tree(new pcl::search::KdTree<pcl::PointXYZ>());
          ne.setSearchMethod(tree);

          // Use all neighbors in a sphere
          if (config_.num_neighbors > 0)
          {
            ne.setKSearch(config_.num_neighbors);
          } 
          else
          {
            ne.setRadiusSearch(config_.search_radius);
          }
            
          // Compute the features
          ne.compute(*normals);
        #endif

        // A bunch of conversion nonsense
        pcl::PCLPointCloud2::Ptr point_normals(new pcl::PCLPointCloud2);
        pcl::toPCLPointCloud2(*normals, *point_normals);
        
        pcl::PCLPointCloud2 cloud_normals;
        point_normals->width = cloud->width;
        point_normals->height = cloud->height;
        point_normals->row_step = point_normals->width * point_normals->point_step;
        pcl::concatenateFields(*cloud, *point_normals, cloud_normals);

        // Convert to msg
        pcl_conversions::fromPCL(cloud_normals, output_msg);
        output_msg.header = input_msg.header;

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

PLUGINLIB_EXPORT_CLASS(erdc_pointcloud2_filters::AddNormals, filters::FilterBase<sensor_msgs::PointCloud2>)
