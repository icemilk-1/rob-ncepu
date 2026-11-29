#include "height_projection.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>

#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/Odometry.h>
#include <pcl/common/transforms.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl_ros/transforms.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/Float32.h>
#include <std_srvs/Empty.h>
#include <tf/transform_listener.h>

class CmuLite2Bridge {
 public:
  CmuLite2Bridge(ros::NodeHandle& nh, ros::NodeHandle& pnh)
      : nh_(nh), pnh_(pnh) {
    pnh_.param<std::string>("odom_topic", odom_topic_, "/airace/odometry/imu_filtered");
    pnh_.param<std::string>("cloud_topic", cloud_topic_, "/rslidar_points_self_filtered");
    pnh_.param<std::string>("map_frame", map_frame_, "map");
    pnh_.param<std::string>("base_frame", base_frame_, "base_link");
    pnh_.param<std::string>("map_topic", map_topic_, "/projected_map");
    pnh_.param("resolution", resolution_, 0.05);
    pnh_.param("map_size_m", map_size_m_, 40.0);
    pnh_.param("ground_height_thre", ground_height_thre_, 0.10);
    pnh_.param("obstacle_height_thre", obstacle_height_thre_, 0.15);
    pnh_.param("vehicle_height", vehicle_height_, 0.65);
    pnh_.param("map_publish_hz", map_publish_hz_, 2.5);

    grid_width_ = std::max(100, static_cast<int>(std::round(map_size_m_ / resolution_)));
    grid_height_ = grid_width_;
    grid_.assign(static_cast<std::size_t>(grid_width_) * grid_height_, -1);
    local_observed_.resize(grid_.size());
    origin_x_ = -0.5 * grid_width_ * resolution_;
    origin_y_ = -0.5 * grid_height_ * resolution_;

    state_pub_ = nh_.advertise<nav_msgs::Odometry>("/state_estimation", 10);
    scan_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/registered_scan", 5);
    map_pub_ = nh_.advertise<nav_msgs::OccupancyGrid>(map_topic_, 1, true);
    corrected_terrain_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/airace/cmu/terrain_map", 1);
    terrain_obs_pub_ = nh_.advertise<sensor_msgs::PointCloud2>("/airace/terrain_obstacles", 2);
    map_clear_pub_ = nh_.advertise<std_msgs::Float32>("/map_clearing", 2);
    cloud_clear_pub_ = nh_.advertise<std_msgs::Float32>("/cloud_clearing", 2);

    odom_sub_ = nh_.subscribe(odom_topic_, 10, &CmuLite2Bridge::onOdom, this);
    cloud_sub_ = nh_.subscribe(cloud_topic_, 2, &CmuLite2Bridge::onCloud, this);
    terrain_sub_ = nh_.subscribe("/terrain_map", 2, &CmuLite2Bridge::onTerrainMap, this);
    terrain_ext_sub_ = nh_.subscribe("/terrain_map_ext", 2, &CmuLite2Bridge::onTerrainMapExt, this);

    reset_srv_ = nh_.advertiseService("/octomap_server/reset", &CmuLite2Bridge::onReset, this);
    const double period = 1.0 / std::max(0.5, map_publish_hz_);
    map_timer_ = nh_.createTimer(ros::Duration(period), &CmuLite2Bridge::onMapTimer, this);

    ROS_INFO("cmu_lite2_bridge: odom=%s cloud=%s map=%s (%dx%d @ %.2fm, veh_h=%.2fm)",
             odom_topic_.c_str(), cloud_topic_.c_str(), map_topic_.c_str(),
             grid_width_, grid_height_, resolution_, vehicle_height_);
  }

 private:
  bool lookupTransformSafe(const std::string& target, const std::string& source,
                           const ros::Time& stamp, tf::StampedTransform& out,
                           double wait_s = 0.03) {
    try {
      if (wait_s > 0.0 && !stamp.isZero()) {
        tf_listener_.waitForTransform(target, source, stamp, ros::Duration(wait_s));
      }
      tf_listener_.lookupTransform(target, source, stamp, out);
      return true;
    } catch (const tf::TransformException&) {
      try {
        tf_listener_.lookupTransform(target, source, ros::Time(0), out);
        return true;
      } catch (const tf::TransformException& ex) {
        ROS_WARN_THROTTLE(2.0, "cmu_lite2_bridge: TF %s->%s unavailable: %s",
                          target.c_str(), source.c_str(), ex.what());
        return false;
      }
    }
  }

  void ensureOriginInitialized(double robot_x, double robot_y) {
    std::lock_guard<std::mutex> lock(grid_mutex_);
    if (origin_initialized_) return;
    origin_x_ = std::floor((robot_x - 0.5 * grid_width_ * resolution_) / resolution_) * resolution_;
    origin_y_ = std::floor((robot_y - 0.5 * grid_height_ * resolution_) / resolution_) * resolution_;
    origin_initialized_ = true;
  }

  inline int cellIndex(double wx, double wy) const {
    const int gx = static_cast<int>(std::floor((wx - origin_x_) / resolution_));
    const int gy = static_cast<int>(std::floor((wy - origin_y_) / resolution_));
    if (gx < 0 || gx >= grid_width_ || gy < 0 || gy >= grid_height_) return -1;
    return gy * grid_width_ + gx;
  }

  void onOdom(const nav_msgs::Odometry::ConstPtr& msg) {
    tf::StampedTransform map_to_base;
    if (!lookupTransformSafe(map_frame_, base_frame_, msg->header.stamp, map_to_base, 0.02)) {
      return;
    }
    const tf::Vector3& pos = map_to_base.getOrigin();
    const tf::Quaternion quat = map_to_base.getRotation();
    ensureOriginInitialized(pos.x(), pos.y());

    nav_msgs::Odometry est;
    est.header.stamp = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
    est.header.frame_id = map_frame_;
    est.child_frame_id = "sensor";
    est.pose.pose.position.x = pos.x();
    est.pose.pose.position.y = pos.y();
    est.pose.pose.position.z = pos.z();
    est.pose.pose.orientation.x = quat.x();
    est.pose.pose.orientation.y = quat.y();
    est.pose.pose.orientation.z = quat.z();
    est.pose.pose.orientation.w = quat.w();
    est.pose.covariance = msg->pose.covariance;
    est.twist = msg->twist;
    state_pub_.publish(est);
  }

  void onCloud(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    tf::StampedTransform map_to_cloud;
    if (!lookupTransformSafe(map_frame_, msg->header.frame_id, msg->header.stamp, map_to_cloud, 0.05)) {
      return;
    }
    Eigen::Matrix4f mat;
    pcl_ros::transformAsMatrix(map_to_cloud, mat);

    pcl::PointCloud<pcl::PointXYZI> raw_in;
    pcl::fromROSMsg(*msg, raw_in);
    pcl::PointCloud<pcl::PointXYZI> filtered_in;
    filtered_in.reserve(raw_in.size());
    for (const auto& pt : raw_in.points) {
      if (std::isfinite(pt.x) && std::isfinite(pt.y) && std::isfinite(pt.z)) {
        filtered_in.push_back(pt);
      }
    }
    pcl::PointCloud<pcl::PointXYZI> registered;
    pcl::transformPointCloud(filtered_in, registered, mat);

    const double elapsed = (msg->header.stamp - floor_attempt_stamp_).toSec();
    if (floor_attempt_stamp_.isZero() || elapsed < 0.0 || elapsed >= 0.25) {
      floor_attempt_stamp_ = msg->header.stamp;
      tf::StampedTransform base;
      try {
        tf_listener_.lookupTransform(map_frame_, base_frame_, msg->header.stamp, base);
        const auto& origin = base.getOrigin();
        floor_origin_ = {origin.x(), origin.y(), origin.z()};
        std::vector<lite2_height::Point> points;
        points.reserve(registered.size());
        for (const auto& p : registered) points.push_back({p.x, p.y, p.z});
        const auto floor = lite2_height::fit_floor(points, floor_origin_);
        if (floor.valid) {
          ground_tiles_.clear();
          for (const auto& point : points) {
            const double range = std::hypot(point.x - origin.x(), point.y - origin.y());
            if (range > 8.0 || std::abs(point.z - floor.z(point.x, point.y)) > 0.035)
              continue;
            auto& tile = ground_tiles_[groundTile(point.x, point.y)];
            tile.height_sum += point.z;
            ++tile.samples;
          }
          addObservedFreeRays(points, floor, map_to_cloud.getOrigin());
          ground_stamp_ = msg->header.stamp;
        }
      } catch (const tf::TransformException&) {
        // Keep the last verified ground evidence until its freshness window expires.
      }
    }

    sensor_msgs::PointCloud2 out_msg;
    pcl::toROSMsg(registered, out_msg);
    out_msg.header.stamp = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
    out_msg.header.frame_id = map_frame_;
    scan_pub_.publish(out_msg);

    std::lock_guard<std::mutex> lock(grid_mutex_);
    last_scan_stamp_ = out_msg.header.stamp;
  }

  void addObservedFreeRays(const std::vector<lite2_height::Point>& points,
                           const lite2_height::Plane& floor, const tf::Vector3& sensor) {
    // Only initialize unknown cells. Terrain hits retain priority, including overhangs.
    std::lock_guard<std::mutex> lock(grid_mutex_);
    if (!origin_initialized_) return;
    for (const auto& p : points) {
      const double height = p.z - floor.z(p.x, p.y);
      const bool floor_return = std::abs(height) <= 0.025;
      if (!floor_return && (height < obstacle_height_thre_ || height > vehicle_height_)) continue;
      const double dx = p.x - sensor.x();
      const double dy = p.y - sensor.y();
      const double range = std::hypot(dx, dy);
      if (range < resolution_ || range > 3.0) continue;
      const int steps = static_cast<int>(std::ceil(range / (0.5 * resolution_)));
      // Stop short of non-ground endpoints; their columns belong to terrain classification.
      const int last = floor_return ? steps : steps - 3;
      for (int i = 0; i <= last; ++i) {
        const double t = static_cast<double>(i) / steps;
        const int cell = cellIndex(sensor.x() + t * dx, sensor.y() + t * dy);
        if (cell < 0 || grid_[cell] == 100) break;
        if (grid_[cell] < 0) {
          grid_[cell] = 0;
          grid_dirty_ = true;
        }
      }
    }
  }

  static uint64_t groundTile(double x, double y) {
    const auto column = static_cast<uint32_t>(static_cast<int32_t>(std::floor(x / 0.20)));
    const auto row = static_cast<uint32_t>(static_cast<int32_t>(std::floor(y / 0.20)));
    return (static_cast<uint64_t>(row) << 32) | column;
  }

  void correctGround(pcl::PointCloud<pcl::PointXYZI>& cloud, const ros::Time& stamp) const {
    const double age = (stamp - ground_stamp_).toSec();
    if (ground_stamp_.isZero() || stamp.isZero() || age < -0.25 || age > 0.8) return;
    for (auto& point : cloud) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
      const auto found = ground_tiles_.find(groundTile(point.x, point.y));
      if (found == ground_tiles_.end() || found->second.samples < 2) continue;
      const double height = found->second.height_sum / found->second.samples;
      if (std::abs(point.z - height) <= 0.05) point.intensity = 0.0f;
    }
  }

  void onTerrainMapExt(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(*msg, cloud);
    correctGround(cloud, msg->header.stamp);

    std::lock_guard<std::mutex> lock(grid_mutex_);
    origin_initialized_ = true;
    std::unordered_map<int, int8_t> observed;
    for (const auto& pt : cloud.points) {
      if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.intensity)) continue;
      if (pt.intensity > vehicle_height_) continue;  // Ignore tunnel ceiling
      const int idx = cellIndex(pt.x, pt.y);
      if (idx < 0) continue;
      const auto& local_stamp = local_observed_[idx];
      if (!local_stamp.isZero() && (msg->header.stamp - local_stamp).toSec() < 1.0) continue;
      if (pt.intensity > obstacle_height_thre_) {
        observed[idx] = 100;
      } else if (pt.intensity <= ground_height_thre_) {
        observed.emplace(idx, 0);
      }
    }
    for (const auto& cell : observed) grid_[cell.first] = cell.second;
    grid_dirty_ = true;
  }

  void onTerrainMap(const sensor_msgs::PointCloud2::ConstPtr& msg) {
    pcl::PointCloud<pcl::PointXYZI> cloud;
    pcl::fromROSMsg(*msg, cloud);
    correctGround(cloud, msg->header.stamp);

    if (corrected_terrain_pub_.getNumSubscribers()) {
      sensor_msgs::PointCloud2 corrected;
      pcl::toROSMsg(cloud, corrected);
      corrected.header = msg->header;
      corrected_terrain_pub_.publish(corrected);
    }
    std::unordered_map<int, int8_t> scan_cells;
    scan_cells.reserve(cloud.size());
    pcl::PointCloud<pcl::PointXYZI> world_obstacles;
    const bool want_obs = terrain_obs_pub_.getNumSubscribers() > 0;
    if (want_obs) world_obstacles.reserve(cloud.size() / 2 + 16);

    {
      std::lock_guard<std::mutex> lock(grid_mutex_);
      origin_initialized_ = true;
      for (const auto& pt : cloud.points) {
        if (!std::isfinite(pt.x) || !std::isfinite(pt.y) || !std::isfinite(pt.intensity)) continue;
        if (pt.intensity > vehicle_height_) continue;  // Ignore tunnel ceiling
        const int idx = cellIndex(pt.x, pt.y);
        if (pt.intensity > obstacle_height_thre_) {
          if (idx >= 0) scan_cells[idx] = 100;
          if (want_obs) world_obstacles.push_back(pt);
        } else if (pt.intensity <= ground_height_thre_) {
          if (idx >= 0 && scan_cells.find(idx) == scan_cells.end()) {
            scan_cells[idx] = 0;
          }
        }
      }
      for (const auto& kv : scan_cells) {
        grid_[kv.first] = kv.second;
        local_observed_[kv.first] = msg->header.stamp;
      }
      if (!msg->header.stamp.isZero()) last_scan_stamp_ = msg->header.stamp;
      grid_dirty_ = true;
    }

    if (want_obs) {
      tf::StampedTransform base_to_map;
      if (lookupTransformSafe(base_frame_, map_frame_, msg->header.stamp, base_to_map, 0.02)) {
        Eigen::Matrix4f mat;
        pcl_ros::transformAsMatrix(base_to_map, mat);
        pcl::PointCloud<pcl::PointXYZI> base_obs;
        pcl::transformPointCloud(world_obstacles, base_obs, mat);
        sensor_msgs::PointCloud2 obs_msg;
        pcl::toROSMsg(base_obs, obs_msg);
        obs_msg.header.stamp = msg->header.stamp;
        obs_msg.header.frame_id = base_frame_;
        terrain_obs_pub_.publish(obs_msg);
      }
    }
  }

  void publishGridLocked() {
    nav_msgs::OccupancyGrid occ;
    occ.header.stamp = last_scan_stamp_.isZero() ? ros::Time::now() : last_scan_stamp_;
    occ.header.frame_id = map_frame_;
    occ.info.map_load_time = occ.header.stamp;
    occ.info.resolution = static_cast<float>(resolution_);
    occ.info.width = static_cast<uint32_t>(grid_width_);
    occ.info.height = static_cast<uint32_t>(grid_height_);
    occ.info.origin.position.x = origin_x_;
    occ.info.origin.position.y = origin_y_;
    occ.info.origin.position.z = 0.0;
    occ.info.origin.orientation.w = 1.0;
    occ.data = grid_;
    map_pub_.publish(occ);
    grid_dirty_ = false;
  }

  void onMapTimer(const ros::TimerEvent&) {
    std::lock_guard<std::mutex> lock(grid_mutex_);
    if (!grid_dirty_) return;
    publishGridLocked();
  }

  bool onReset(std_srvs::Empty::Request&, std_srvs::Empty::Response&) {
    std_msgs::Float32 clear_local;
    clear_local.data = 8.0f;
    map_clear_pub_.publish(clear_local);
    std_msgs::Float32 clear_ext;
    clear_ext.data = 30.0f;
    cloud_clear_pub_.publish(clear_ext);

    std::lock_guard<std::mutex> lock(grid_mutex_);
    std::fill(grid_.begin(), grid_.end(), -1);
    std::fill(local_observed_.begin(), local_observed_.end(), ros::Time());
    ground_tiles_.clear();
    ground_stamp_ = ros::Time();
    origin_initialized_ = false;
    publishGridLocked();
    ROS_INFO("cmu_lite2_bridge: map and terrain buffers cleared");
    return true;
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;
  tf::TransformListener tf_listener_;

  std::string odom_topic_;
  std::string cloud_topic_;
  std::string map_frame_;
  std::string base_frame_;
  std::string map_topic_;
  double resolution_ = 0.05;
  double map_size_m_ = 40.0;
  double ground_height_thre_ = 0.10;
  double obstacle_height_thre_ = 0.15;
  double vehicle_height_ = 0.65;
  double map_publish_hz_ = 2.5;

  struct GroundTile {
    double height_sum = 0.0;
    unsigned int samples = 0;
  };
  std::unordered_map<uint64_t, GroundTile> ground_tiles_;
  std::vector<ros::Time> local_observed_;
  ros::Time ground_stamp_;
  lite2_height::Point floor_origin_{0.0, 0.0, 0.0};
  ros::Time floor_attempt_stamp_;
  ros::Publisher corrected_terrain_pub_;
  ros::Publisher state_pub_;
  ros::Publisher scan_pub_;
  ros::Publisher map_pub_;
  ros::Publisher terrain_obs_pub_;
  ros::Publisher map_clear_pub_;
  ros::Publisher cloud_clear_pub_;
  ros::Subscriber odom_sub_;
  ros::Subscriber cloud_sub_;
  ros::Subscriber terrain_sub_;
  ros::Subscriber terrain_ext_sub_;
  ros::ServiceServer reset_srv_;
  ros::Timer map_timer_;

  std::mutex grid_mutex_;
  std::vector<int8_t> grid_;
  int grid_width_ = 800;
  int grid_height_ = 800;
  double origin_x_ = -20.0;
  double origin_y_ = -20.0;
  bool origin_initialized_ = false;
  bool grid_dirty_ = true;
  ros::Time last_scan_stamp_;
};

int main(int argc, char** argv) {
  ros::init(argc, argv, "cmu_lite2_bridge");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");
  CmuLite2Bridge bridge(nh, pnh);
  ros::spin();
  return 0;
}
