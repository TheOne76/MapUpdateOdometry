/************************************************************
 *
 * Copyright (c) 2022, University of California, Los Angeles
 *
 * Authors: Kenny J. Chen, Brett T. Lopez
 * Contact: kennyjchen@ucla.edu, btlopez@ucla.edu
 *
 ***********************************************************/

#include "dlo/map.h"

std::atomic<bool> dlo::MapNode::abort_(false);


/**
 * Constructor
 **/

dlo::MapNode::MapNode(ros::NodeHandle node_handle) 
  : nh(node_handle), mapping_active_(false), base_map_loaded_(false)
{
  this->getParams();
  // this->publishStaticMapToOdom();

  this->toggle_mapping_srv_ = this->nh.advertiseService(
      "toggle_mapping", &dlo::MapNode::toggleMapping, this);
  this->base_map_sub = this->nh.subscribe<sensor_msgs::PointCloud2>(
    "/ML/PointsMapSecond", 1, &dlo::MapNode::baseMapCB, this);

  this->dlo_map = pcl::PointCloud<PointType>::Ptr(new pcl::PointCloud<PointType>);

  ROS_INFO("DLO Map Node initialized. Use /toggle_mapping (std_srvs/SetBool) to start/stop mapping.");
}


/**
 * Destructor
 **/

dlo::MapNode::~MapNode() {}

void dlo::MapNode::setupMapping() {
  if (!this->dlo_map) this->dlo_map.reset(new pcl::PointCloud<PointType>);
  else this->dlo_map->clear();

  this->abort_timer = this->nh.createTimer(ros::Duration(0.01),
                                           &dlo::MapNode::abortTimerCB, this);

  if (this->publish_full_map_) {
    this->publish_timer = this->nh.createTimer(ros::Duration(this->publish_freq_),
                                               &dlo::MapNode::publishTimerCB, this);
  }

  this->keyframe_sub = this->nh.subscribe("keyframes", 1, &dlo::MapNode::keyframeCB, this);
  this->map_pub = this->nh.advertise<sensor_msgs::PointCloud2>("map", 1);
  this->save_pcd_srv = this->nh.advertiseService("save_pcd",
                                                 &dlo::MapNode::savePcd, this);

  ROS_INFO("Mapping started.");
}

void dlo::MapNode::teardownMapping() {
  try { this->abort_timer.stop(); } catch (...) {}
  try { if (this->publish_full_map_) this->publish_timer.stop(); } catch (...) {}

  this->keyframe_sub.shutdown();
  this->map_pub.shutdown();
  this->save_pcd_srv.shutdown();

  ROS_INFO("Mapping stopped.");
}

bool dlo::MapNode::toggleMapping(std_srvs::SetBool::Request& req,
                                 std_srvs::SetBool::Response& res) {
  if (req.data && !this->mapping_active_) {
    setupMapping();
    this->mapping_active_ = true;
    res.success = true;
    res.message = "Mapping started";
  } else if (!req.data && this->mapping_active_) {
    teardownMapping();
    this->mapping_active_ = false;
    res.success = true;
    res.message = "Mapping stopped";
  } else {
    res.success = false;
    res.message = (req.data ? "Already running" : "Already stopped");
  }
  return true;
}

/**
 * Get Params
 **/

void dlo::MapNode::getParams() {

  ros::param::param<std::string>("~dlo/odomNode/odom_frame", this->odom_frame, "odom");
  ros::param::param<bool>("~dlo/mapNode/publishFullMap", this->publish_full_map_, true);
  ros::param::param<double>("~dlo/mapNode/publishFreq", this->publish_freq_, 1.0);
  ros::param::param<double>("~dlo/mapNode/leafSize", this->leaf_size_, 0.5);

  // Get Node NS and Remove Leading Character
  std::string ns = ros::this_node::getNamespace();
  ns.erase(0,1);

  // Concatenate Frame Name Strings
  // this->odom_frame = ns + "/" + this->odom_frame;

}


/**
 * Start Map Node
 **/

void dlo::MapNode::start() {
  ROS_INFO("Starting DLO Map Node");
}


/**
 * Stop Map Node
 **/

void dlo::MapNode::stop() {
  ROS_WARN("Stopping DLO Map Node");

  // shutdown
  ros::shutdown();
}


/**
 * Abort Timer Callback
 **/

void dlo::MapNode::abortTimerCB(const ros::TimerEvent& e) {
  if (abort_) {
    stop();
  }
}

/**
 * Publish Timer Callback
 **/

void dlo::MapNode::publishTimerCB(const ros::TimerEvent& e) {

  if (this->dlo_map->points.size() == this->dlo_map->width * this->dlo_map->height) {
    sensor_msgs::PointCloud2 map_ros;
    pcl::toROSMsg(*this->dlo_map, map_ros);
    map_ros.header.stamp = ros::Time::now();
    map_ros.header.frame_id = this->odom_frame;
    this->map_pub.publish(map_ros);
  }
  
}

// void dlo::MapNode::baseMapCB(const sensor_msgs::PointCloud2ConstPtr& msg) {
//   if (base_map_loaded_) {
//     ROS_WARN_THROTTLE(5.0, "Base map already loaded, ignoring additional /map messages");
//     return;
//   }

//   // Convert incoming ROS message to PCL
//   pcl::PointCloud<PointType>::Ptr base_map_pcl(new pcl::PointCloud<PointType>);
//   pcl::fromROSMsg(*msg, *base_map_pcl);

//   if (base_map_pcl->empty()) {
//     ROS_ERROR("Received base map is empty. Ignoring.");
//     return;
//   }

//   // Merge into dlo_map
//   *dlo_map += *base_map_pcl;
//   base_map_loaded_ = true;

//   ROS_INFO("Base map successfully loaded and merged into dlo_map with %zu points",
//            base_map_pcl->points.size());
// }
void dlo::MapNode::baseMapCB(const sensor_msgs::PointCloud2ConstPtr& msg) {
  if (this->base_map_loaded_) {
    ROS_WARN("Base map already loaded, ignoring new /ML/PointsMapSecond message");
    return;
  }

  this->base_map_pcl_.reset(new pcl::PointCloud<PointType>);
  pcl::fromROSMsg(*msg, *this->base_map_pcl_);

  if (this->base_map_pcl_->empty()) {
    ROS_ERROR("Received base map is empty. Ignoring.");
    return;
  }

  *this->dlo_map += *this->base_map_pcl_;
  this->base_map_loaded_ = true;

  ROS_INFO("Base map loaded with %zu points. dlo_map now has %zu points",
           this->base_map_pcl_->points.size(),
           this->dlo_map->points.size());
}

/**
 * Node Callback
 **/

// void dlo::MapNode::keyframeCB(const sensor_msgs::PointCloud2ConstPtr& keyframe) {

//   // convert scan to pcl format
//   pcl::PointCloud<PointType>::Ptr keyframe_pcl = pcl::PointCloud<PointType>::Ptr (new pcl::PointCloud<PointType>);
//   pcl::fromROSMsg(*keyframe, *keyframe_pcl);

//   // voxel filter
//   this->voxelgrid.setLeafSize(this->leaf_size_, this->leaf_size_, this->leaf_size_);
//   this->voxelgrid.setInputCloud(keyframe_pcl);
//   this->voxelgrid.filter(*keyframe_pcl);

//   // save keyframe to map
//   this->map_stamp = keyframe->header.stamp;
//   *this->dlo_map += *keyframe_pcl;

//   if (!this->publish_full_map_) {
//     if (keyframe_pcl->points.size() == keyframe_pcl->width * keyframe_pcl->height) {
//       sensor_msgs::PointCloud2 map_ros;
//       pcl::toROSMsg(*keyframe_pcl, map_ros);
//       map_ros.header.stamp = ros::Time::now();
//       map_ros.header.frame_id = this->odom_frame;
//       this->map_pub.publish(map_ros);
//     }
//   }

// }

void dlo::MapNode::keyframeCB(const sensor_msgs::PointCloud2ConstPtr& keyframe) {
  // convert scan to pcl format
  pcl::PointCloud<PointType>::Ptr keyframe_pcl(new pcl::PointCloud<PointType>);
  pcl::fromROSMsg(*keyframe, *keyframe_pcl);

  // voxel filter
  this->voxelgrid.setLeafSize(this->leaf_size_, this->leaf_size_, this->leaf_size_);
  this->voxelgrid.setInputCloud(keyframe_pcl);
  this->voxelgrid.filter(*keyframe_pcl);

  // save keyframe to map (whether base map is there or not)
  this->map_stamp = keyframe->header.stamp;
  *this->dlo_map += *keyframe_pcl;

  if (!this->publish_full_map_) {
    if (keyframe_pcl->points.size() == keyframe_pcl->width * keyframe_pcl->height) {
      sensor_msgs::PointCloud2 map_ros;
      pcl::toROSMsg(*keyframe_pcl, map_ros);
      map_ros.header.stamp = ros::Time::now();
      map_ros.header.frame_id = this->odom_frame;
      this->map_pub.publish(map_ros);
    }
  }
}


bool dlo::MapNode::savePcd(direct_lidar_odometry::save_pcd::Request& req,
                           direct_lidar_odometry::save_pcd::Response& res) {
  pcl::PointCloud<PointType>::Ptr m(new pcl::PointCloud<PointType>);

  // Always include base map if loaded
  if (this->base_map_loaded_ && this->base_map_pcl_) {
    *m += *this->base_map_pcl_;
  }

  // Add keyframes
  *m += *this->dlo_map;

  float leaf_size = req.leaf_size;
  std::string p = req.save_path;

  std::cout << std::setprecision(2) << "Saving map to " << p + "/dlo_map.pcd" << "... "; std::cout.flush();

  pcl::VoxelGrid<PointType> vg;
  vg.setLeafSize(leaf_size, leaf_size, leaf_size);
  vg.setInputCloud(m);
  vg.filter(*m);

  int ret = pcl::io::savePCDFileBinary(p + "/dlo_map.pcd", *m);
  res.success = (ret == 0);

  if (res.success) std::cout << "done" << std::endl;
  else std::cout << "failed" << std::endl;

  return res.success;
}
