/************************************************************
 *
 * Copyright (c) 2022, University of California, Los Angeles
 *
 * Authors: Kenny J. Chen, Brett T. Lopez
 * Contact: kennyjchen@ucla.edu, btlopez@ucla.edu
 *
 ***********************************************************/

#include "dlo/dlo.h"
#include <std_srvs/SetBool.h>   // add with other includes
#include <tf2_ros/static_transform_broadcaster.h>



class dlo::MapNode {

public:

  MapNode(ros::NodeHandle node_handle);
  ~MapNode();

  static void abort() {
    abort_ = true;
  }

  void start();
  void stop();

private:

  void abortTimerCB(const ros::TimerEvent& e);
  void publishTimerCB(const ros::TimerEvent& e);

  void keyframeCB(const sensor_msgs::PointCloud2ConstPtr& keyframe);

  bool savePcd(direct_lidar_odometry::save_pcd::Request& req,
               direct_lidar_odometry::save_pcd::Response& res);

  void getParams();
  void setupMapping();
  void teardownMapping();
  void baseMapCB(const sensor_msgs::PointCloud2ConstPtr& msg);
  bool toggleMapping(std_srvs::SetBool::Request& req,
                     std_srvs::SetBool::Response& res);

  tf2_ros::StaticTransformBroadcaster static_broadcaster_;
  bool base_map_loaded_ = false;
  ros::Subscriber base_map_sub;
  bool mapping_active_;
  pcl::PointCloud<PointType>::Ptr base_map_pcl_;
  ros::ServiceServer toggle_mapping_srv_;

  ros::NodeHandle nh;
  ros::Timer abort_timer;
  ros::Timer publish_timer;

  ros::Subscriber keyframe_sub;
  ros::Publisher map_pub;

  ros::ServiceServer save_pcd_srv;

  pcl::PointCloud<PointType>::Ptr dlo_map;
  pcl::VoxelGrid<PointType> voxelgrid;

  ros::Time map_stamp;
  std::string odom_frame;

  bool publish_full_map_;
  double publish_freq_;
  double leaf_size_;

  static std::atomic<bool> abort_;

};
