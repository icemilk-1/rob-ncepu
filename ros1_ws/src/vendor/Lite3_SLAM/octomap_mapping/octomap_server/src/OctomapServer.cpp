/*
 * Copyright (c) 2010-2013, A. Hornung, University of Freiburg
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the University of Freiburg nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

#include <octomap_server/OctomapServer.h>
#include <octomap_server/ground_band.hpp>
#include <octomap_server/projected_speckle.hpp>
#include <octomap_server/ramp_profile.hpp>
#include <Eigen/LU>
#include <boost/property_tree/json_parser.hpp>
#include <sstream>
#include <algorithm>
#include <cmath>
#include <map>
#include <set>

using namespace octomap;
using octomap_msgs::Octomap;

bool is_equal (double a, double b, double epsilon = 1.0e-7)
{
    return std::abs(a - b) < epsilon;
}

namespace octomap_server{

OctomapServer::OctomapServer(const ros::NodeHandle private_nh_, const ros::NodeHandle &nh_)
: m_nh(nh_),
  m_nh_private(private_nh_),
  m_pointCloudSub(NULL),
  m_tfPointCloudSub(NULL),
  m_reconfigureServer(m_config_mutex, private_nh_),
  m_octree(NULL),
  m_maxRange(-1.0),
  m_minRange(-1.0),
  m_worldFrameId("map"), m_baseFrameId("base_footprint"),
  m_useHeightMap(true),
  m_useColoredMap(false),
  m_colorFactor(0.8),
  m_latchedTopics(true),
  m_latched3DTopics(true),
  m_publishFreeSpace(false),
  m_res(0.05),
  m_treeDepth(0),
  m_maxTreeDepth(0),
  m_pointcloudMinX(-std::numeric_limits<double>::max()),
  m_pointcloudMaxX(std::numeric_limits<double>::max()),
  m_pointcloudMinY(-std::numeric_limits<double>::max()),
  m_pointcloudMaxY(std::numeric_limits<double>::max()),
  m_pointcloudMinZ(-std::numeric_limits<double>::max()),
  m_pointcloudMaxZ(std::numeric_limits<double>::max()),
  m_occupancyMinZ(-std::numeric_limits<double>::max()),
  m_occupancyMaxZ(std::numeric_limits<double>::max()),
  m_minSizeX(0.0), m_minSizeY(0.0),
  m_filterSpeckles(false), m_filterGroundPlane(false),
  m_projectedSpeckleMaxCells(0),
  m_indoorGroundRays(false), m_groundToleranceM(0.08), m_groundToleranceSlopePerM(0.04),
  m_belowGroundToleranceM(0.18), m_belowToleranceSlopePerM(0.02), m_maxRampSlope(0.50),
  m_haveLastFloor(false), m_lastFloorA(0.0), m_lastFloorB(0.0), m_lastFloorC(0.0),
  m_groundFilterDistance(0.04), m_groundFilterAngle(0.15), m_groundFilterPlaneDistance(0.07),
  m_compressMap(true),
  m_initConfig(true),
  m_incrementalUpdate(false),
  m_publish2DMap(false),
  m_mapOriginChanged(false),
  m_projectCompleteMap(true),
  m_fullReprojectInterval(5.0),
  m_occupiedTtlS(0.0), m_ttlDecayRangeM(8.0), m_ttlLockLogOdds(1.5)
{
  double probHit, probMiss, thresMin, thresMax;

  m_nh_private.param("frame_id", m_worldFrameId, m_worldFrameId);
  m_nh_private.param("base_frame_id", m_baseFrameId, m_baseFrameId);
  m_nh_private.param("height_map", m_useHeightMap, m_useHeightMap);
  m_nh_private.param("colored_map", m_useColoredMap, m_useColoredMap);
  m_nh_private.param("color_factor", m_colorFactor, m_colorFactor);

  m_nh_private.param("pointcloud_min_x", m_pointcloudMinX,m_pointcloudMinX);
  m_nh_private.param("pointcloud_max_x", m_pointcloudMaxX,m_pointcloudMaxX);
  m_nh_private.param("pointcloud_min_y", m_pointcloudMinY,m_pointcloudMinY);
  m_nh_private.param("pointcloud_max_y", m_pointcloudMaxY,m_pointcloudMaxY);
  m_nh_private.param("pointcloud_min_z", m_pointcloudMinZ,m_pointcloudMinZ);
  m_nh_private.param("pointcloud_max_z", m_pointcloudMaxZ,m_pointcloudMaxZ);
  m_nh_private.param("occupancy_min_z", m_occupancyMinZ,m_occupancyMinZ);
  m_nh_private.param("ground_relative_projection", m_groundRelativeProjection, false);
  m_nh_private.param("occupancy_max_z", m_occupancyMaxZ,m_occupancyMaxZ);
  m_nh_private.param("min_x_size", m_minSizeX,m_minSizeX);
  m_nh_private.param("min_y_size", m_minSizeY,m_minSizeY);

  m_nh_private.param("filter_speckles", m_filterSpeckles, m_filterSpeckles);
  // ROS1 NodeHandle::param has no unsigned overload; read as int and clamp.
  int projected_speckle_max_cells = static_cast<int>(m_projectedSpeckleMaxCells);
  m_nh_private.param("projected_speckle_max_cells", projected_speckle_max_cells,
                     projected_speckle_max_cells);
  m_projectedSpeckleMaxCells = projected_speckle_max_cells > 0
      ? static_cast<unsigned>(projected_speckle_max_cells) : 0u;
  m_nh_private.param("filter_ground", m_filterGroundPlane, m_filterGroundPlane);
  m_nh_private.param<std::string>("sensor_origin_frame", m_sensorOriginFrame, "");
  m_nh_private.param("indoor_ground_rays", m_indoorGroundRays, false);
  m_nh_private.param<std::string>("correction_frame", m_correctionFrame, "");
  m_nh_private.param("correction_reset_translation_m", m_resetTranslationM, 0.5);
  m_nh_private.param("correction_reset_rotation_rad", m_resetRotationRad, 0.174533);
  m_nh_private.param("ground_tolerance_m", m_groundToleranceM, 0.08);
  m_nh_private.param("ground_tolerance_slope_per_m", m_groundToleranceSlopePerM, 0.04);
  m_nh_private.param("below_ground_tolerance_m", m_belowGroundToleranceM, 0.18);
  m_nh_private.param("below_tolerance_slope_per_m", m_belowToleranceSlopePerM, 0.02);
  m_nh_private.param("max_ramp_slope", m_maxRampSlope, 0.50);
  if (!std::isfinite(m_maxRampSlope) || m_maxRampSlope < 0.0) m_maxRampSlope = 0.0;
  if (m_maxRampSlope > 1.5) m_maxRampSlope = 1.5;
  if (m_indoorGroundRays)
    m_terrainObstaclesPub = m_nh.advertise<sensor_msgs::PointCloud2>("/airace/terrain_obstacles", 1);
  std::string postureTopic;
  if (m_indoorGroundRays && m_nh_private.getParam("posture_topic", postureTopic) &&
      m_nh_private.getParam("lying_base_height_m", m_lyingBaseHeight) &&
      m_nh_private.getParam("standing_base_height_m", m_standingBaseHeight))
    m_postureSub = m_nh.subscribe(postureTopic, 1, &OctomapServer::postureCallback, this);
  if (m_nh_private.param<bool>("terrain_only", false)) {
    if (m_nh_private.getParam("required_clearance_m", m_requiredClearance) && m_requiredClearance > 0)
      m_clearancePub = m_nh.advertise<sensor_msgs::PointCloud2>("/airace/local_clearance", 1);
    if (!m_indoorGroundRays) throw std::runtime_error("terrain_only requires indoor_ground_rays");
    // Do not queue local obstacle observations behind octree insertion and serialization.
    m_pointCloudSub = new message_filters::Subscriber<sensor_msgs::PointCloud2>(m_nh, "cloud_in", 1);
    m_tfPointCloudSub = new tf::MessageFilter<sensor_msgs::PointCloud2>(
        *m_pointCloudSub, m_tfListener, m_worldFrameId, 2);
    m_tfPointCloudSub->registerCallback(boost::bind(&OctomapServer::insertCloudCallback, this, boost::placeholders::_1));
    return;
  }
  if (!m_sensorOriginFrame.empty()) {
    ROS_INFO_STREAM("Occupancy rays use " << m_sensorOriginFrame
                    << "; indoor ground segmentation=" << std::boolalpha << m_indoorGroundRays);
  }
  // distance of points from plane for RANSAC
  m_nh_private.param("ground_filter/distance", m_groundFilterDistance, m_groundFilterDistance);
  // angular derivation of found plane:
  m_nh_private.param("ground_filter/angle", m_groundFilterAngle, m_groundFilterAngle);
  // distance of found plane from z=0 to be detected as ground (e.g. to exclude tables)
  m_nh_private.param("ground_filter/plane_distance", m_groundFilterPlaneDistance, m_groundFilterPlaneDistance);

  m_nh_private.param("sensor_model/max_range", m_maxRange, m_maxRange);
  m_nh_private.param("sensor_model/min_range", m_minRange, m_minRange);

  m_nh_private.param("resolution", m_res, m_res);
  m_nh_private.param("sensor_model/hit", probHit, 0.7);
  m_nh_private.param("sensor_model/miss", probMiss, 0.4);
  m_nh_private.param("sensor_model/min", thresMin, 0.12);
  m_nh_private.param("sensor_model/max", thresMax, 0.97);
  m_nh_private.param("compress_map", m_compressMap, m_compressMap);
  m_nh_private.param("incremental_2D_projection", m_incrementalUpdate, m_incrementalUpdate);
  m_nh_private.param("full_reproject_interval_s", m_fullReprojectInterval,
                     m_fullReprojectInterval);
  m_nh_private.param("occupied_ttl_s", m_occupiedTtlS, m_occupiedTtlS);
  m_nh_private.param("ttl_decay_range_m", m_ttlDecayRangeM, m_ttlDecayRangeM);
  m_nh_private.param("ttl_lock_logodds", m_ttlLockLogOdds, m_ttlLockLogOdds);

  if (m_filterGroundPlane && (m_pointcloudMinZ > 0.0 || m_pointcloudMaxZ < 0.0)){
    ROS_WARN_STREAM("You enabled ground filtering but incoming pointclouds will be pre-filtered in ["
              <<m_pointcloudMinZ <<", "<< m_pointcloudMaxZ << "], excluding the ground level z=0. "
              << "This will not work.");
  }

  if (m_useHeightMap && m_useColoredMap) {
    ROS_WARN_STREAM("You enabled both height map and RGB color registration. This is contradictory. Defaulting to height map.");
    m_useColoredMap = false;
  }

  if (m_useColoredMap) {
#ifdef COLOR_OCTOMAP_SERVER
    ROS_INFO_STREAM("Using RGB color registration (if information available)");
#else
    ROS_ERROR_STREAM("Colored map requested in launch file - node not running/compiled to support colors, please define COLOR_OCTOMAP_SERVER and recompile or launch the octomap_color_server node");
#endif
  }

  // initialize octomap object & params
  m_octree = new OcTreeT(m_res);
  m_octree->setProbHit(probHit);
  m_octree->setProbMiss(probMiss);
  m_octree->setClampingThresMin(thresMin);
  m_octree->setClampingThresMax(thresMax);
  m_treeDepth = m_octree->getTreeDepth();
  m_maxTreeDepth = m_treeDepth;
  m_gridmap.info.resolution = m_res;
  m_gridmap.info.origin.orientation.w = 1.0;

  double r, g, b, a;
  m_nh_private.param("color/r", r, 0.0);
  m_nh_private.param("color/g", g, 0.0);
  m_nh_private.param("color/b", b, 1.0);
  m_nh_private.param("color/a", a, 1.0);
  m_color.r = r;
  m_color.g = g;
  m_color.b = b;
  m_color.a = a;

  m_nh_private.param("color_free/r", r, 0.0);
  m_nh_private.param("color_free/g", g, 1.0);
  m_nh_private.param("color_free/b", b, 0.0);
  m_nh_private.param("color_free/a", a, 1.0);
  m_colorFree.r = r;
  m_colorFree.g = g;
  m_colorFree.b = b;
  m_colorFree.a = a;

  m_nh_private.param("publish_free_space", m_publishFreeSpace, m_publishFreeSpace);

  m_nh_private.param("latch", m_latchedTopics, m_latchedTopics);
  m_nh_private.param("latch_3d_topics", m_latched3DTopics, m_latchedTopics);
  ROS_INFO("OctoMap latching: projected map=%s, 3D topics=%s",
           m_latchedTopics ? "on" : "off", m_latched3DTopics ? "on" : "off");

  m_markerPub = m_nh.advertise<visualization_msgs::MarkerArray>("occupied_cells_vis_array", 1, m_latched3DTopics);
  m_binaryMapPub = m_nh.advertise<Octomap>("octomap_binary", 1, m_latched3DTopics);
  m_fullMapPub = m_nh.advertise<Octomap>("octomap_full", 1, m_latched3DTopics);
  m_pointCloudPub = m_nh.advertise<sensor_msgs::PointCloud2>("octomap_point_cloud_centers", 1, m_latched3DTopics);
  m_mapPub = m_nh.advertise<nav_msgs::OccupancyGrid>("projected_map", 5, m_latchedTopics);
  m_fmarkerPub = m_nh.advertise<visualization_msgs::MarkerArray>("free_cells_vis_array", 1, m_latched3DTopics);

  // Keep only the latest waiting scan when insertion/projection is slower than LiDAR.
  m_pointCloudSub = new message_filters::Subscriber<sensor_msgs::PointCloud2> (m_nh, "cloud_in", 1);
  m_tfPointCloudSub = new tf::MessageFilter<sensor_msgs::PointCloud2> (*m_pointCloudSub, m_tfListener, m_worldFrameId, 5);
  m_tfPointCloudSub->registerCallback(boost::bind(&OctomapServer::insertCloudCallback, this, boost::placeholders::_1));

  m_octomapBinaryService = m_nh.advertiseService("octomap_binary", &OctomapServer::octomapBinarySrv, this);
  m_octomapFullService = m_nh.advertiseService("octomap_full", &OctomapServer::octomapFullSrv, this);
  m_clearBBXService = m_nh_private.advertiseService("clear_bbx", &OctomapServer::clearBBXSrv, this);
  m_resetService = m_nh_private.advertiseService("reset", &OctomapServer::resetSrv, this);

  dynamic_reconfigure::Server<OctomapServerConfig>::CallbackType f;
  f = boost::bind(&OctomapServer::reconfigureCallback, this, boost::placeholders::_1, boost::placeholders::_2);
  m_reconfigureServer.setCallback(f);
}

OctomapServer::~OctomapServer(){
  if (m_tfPointCloudSub){
    delete m_tfPointCloudSub;
    m_tfPointCloudSub = NULL;
  }

  if (m_pointCloudSub){
    delete m_pointCloudSub;
    m_pointCloudSub = NULL;
  }


  if (m_octree){
    delete m_octree;
    m_octree = NULL;
  }

}

bool OctomapServer::openFile(const std::string& filename){
  if (!m_octree) return false;
  if (filename.length() <= 3)
    return false;

  std::string suffix = filename.substr(filename.length()-3, 3);
  if (suffix== ".bt"){
    if (!m_octree->readBinary(filename)){
      return false;
    }
  } else if (suffix == ".ot"){
    AbstractOcTree* tree = AbstractOcTree::read(filename);
    if (!tree){
      return false;
    }
    if (m_octree){
      delete m_octree;
      m_octree = NULL;
    }
    m_octree = dynamic_cast<OcTreeT*>(tree);
    if (!m_octree){
      ROS_ERROR("Could not read OcTree in file, currently there are no other types supported in .ot");
      return false;
    }

  } else{
    return false;
  }

  ROS_INFO("Octomap file %s loaded (%zu nodes).", filename.c_str(),m_octree->size());

  m_treeDepth = m_octree->getTreeDepth();
  m_maxTreeDepth = m_treeDepth;
  m_res = m_octree->getResolution();
  m_gridmap.info.resolution = m_res;
  double minX, minY, minZ;
  double maxX, maxY, maxZ;
  m_octree->getMetricMin(minX, minY, minZ);
  m_octree->getMetricMax(maxX, maxY, maxZ);

  m_updateBBXMin[0] = m_octree->coordToKey(minX);
  m_updateBBXMin[1] = m_octree->coordToKey(minY);
  m_updateBBXMin[2] = m_octree->coordToKey(minZ);

  m_updateBBXMax[0] = m_octree->coordToKey(maxX);
  m_updateBBXMax[1] = m_octree->coordToKey(maxY);
  m_updateBBXMax[2] = m_octree->coordToKey(maxZ);

  publishAll();

  return true;

}

void OctomapServer::insertCloudCallback(const sensor_msgs::PointCloud2::ConstPtr& cloud){
  ros::WallTime startTime = ros::WallTime::now();


  //
  // ground filtering in base frame
  //
  PCLPointCloud pc; // input cloud for filtering and ground-detection
  pcl::fromROSMsg(*cloud, pc);

  tf::StampedTransform sensorToWorldTf;
  try {
    m_tfListener.lookupTransform(m_worldFrameId, cloud->header.frame_id, cloud->header.stamp, sensorToWorldTf);
  } catch(tf::TransformException& ex){
    ROS_ERROR_STREAM( "Transform error of sensor data: " << ex.what() << ", quitting callback");
    return;
  }

  tf::Point rayOrigin = sensorToWorldTf.getOrigin();
  Eigen::Matrix4f cloudToBase = Eigen::Matrix4f::Identity();
  try {
    tf::StampedTransform transform;
    if (!m_sensorOriginFrame.empty()) {
      m_tfListener.lookupTransform(m_worldFrameId, m_sensorOriginFrame, cloud->header.stamp, transform);
      rayOrigin = transform.getOrigin();
    }
    if (m_indoorGroundRays && cloud->header.frame_id != m_baseFrameId) {
      m_tfListener.lookupTransform(m_baseFrameId, cloud->header.frame_id, cloud->header.stamp, transform);
      pcl_ros::transformAsMatrix(transform, cloudToBase);
    }
  } catch (const tf::TransformException& error) {
    ROS_WARN_STREAM_THROTTLE(2.0, "Skipping occupancy scan: " << error.what());
    return;
  }
  if (!m_sensorOriginFrame.empty() && cloud->header.stamp.isZero()) {
    ROS_WARN_THROTTLE(2.0, "Skipping occupancy scan with zero timestamp");
    return;
  }

  if (m_octree && !m_correctionFrame.empty()) {
    const ros::Time stamp = cloud->header.stamp;
    if (stamp.isZero() || stamp <= m_lastCorrectionScan) return;
    tf::StampedTransform correction;
    try {
      m_tfListener.lookupTransform(m_worldFrameId, m_correctionFrame, stamp, correction);
    } catch (const tf::TransformException& error) {
      ROS_WARN_STREAM_THROTTLE(2.0, "Waiting for scan-time map correction: " << error.what());
      return;
    }
    if (m_lastCorrectionScan.isZero()) {
      m_mapEpochCorrection = correction;
    } else {
      const tf::Transform delta = m_mapEpochCorrection.inverse() * correction;
      if (delta.getOrigin().length() >= m_resetTranslationM ||
          delta.getRotation().getAngleShortestPath() >= m_resetRotationRad) {
        ROS_WARN("Large map correction; rebuilding occupancy from subsequent observations");
        // Invalidate the old map even if the first new scan yields no hits.
        if (!m_gridmap.data.empty()) {
          std::fill(m_gridmap.data.begin(), m_gridmap.data.end(), -1);
          publishProjected2DMap(stamp);
        }
        clearOccupancy();
        m_mapEpochCorrection = correction;
      }
    }
    m_lastCorrectionScan = stamp;
  }

  Eigen::Matrix4f sensorToWorld;
  pcl_ros::transformAsMatrix(sensorToWorldTf, sensorToWorld);


  // set up filter for height range, also removes NANs:
  pcl::PassThrough<PCLPoint> pass_x;
  pass_x.setFilterFieldName("x");
  pass_x.setFilterLimits(m_pointcloudMinX, m_pointcloudMaxX);
  pcl::PassThrough<PCLPoint> pass_y;
  pass_y.setFilterFieldName("y");
  pass_y.setFilterLimits(m_pointcloudMinY, m_pointcloudMaxY);
  pcl::PassThrough<PCLPoint> pass_z;
  pass_z.setFilterFieldName("z");
  pass_z.setFilterLimits(m_pointcloudMinZ, m_pointcloudMaxZ);

  PCLPointCloud pc_ground; // segmented ground plane
  PCLPointCloud pc_nonground; // everything else

  if (m_indoorGroundRays) {
    splitIndoorGround(pc, cloudToBase, sensorToWorld, pc_ground, pc_nonground, cloud->header.stamp);
    if (!m_octree && m_requiredClearance > 0) {
      // Require ground and obstacle hits in the same world-vertical column.
      // An unobserved floor must never turn an obstacle into a passable roof.
      struct Column {
        unsigned count = 0;
        float floor = -std::numeric_limits<float>::infinity();
        float clearance = std::numeric_limits<float>::infinity();
      };
      using Cell = std::pair<int, int>;
      const float size = 0.20f;
      auto cell = [size](const PCLPoint& p) -> Cell {
        return {static_cast<int>(std::floor(p.x/size)), static_cast<int>(std::floor(p.y/size))};
      };
      std::map<Cell, Column> columns;
      for (const auto& p : pc_ground) {
        auto& c = columns[cell(p)];
        ++c.count;
        c.floor = std::max(c.floor, p.z);
      }
      if (m_worldFrameId == "odom") {
        const ros::Time stamp = cloud->header.stamp;
        if (stamp <= m_floorScanStamp || (rayOrigin - m_floorScanOrigin).length() > 0.30)
          m_recentFloor.clear();
        m_floorScanStamp = stamp;
        m_floorScanOrigin = rayOrigin;
        for (auto it = m_recentFloor.begin(); it != m_recentFloor.end();) {
          if ((stamp - it->second.stamp).toSec() > 2.0) it = m_recentFloor.erase(it);
          else ++it;
        }
        for (const auto& entry : columns)
          if (entry.second.count >= 2)
            m_recentFloor[entry.first] = {entry.second.floor, stamp};
      }
      auto& hits = pc_nonground.points;
      hits.erase(std::remove_if(hits.begin(), hits.end(), [&](const PCLPoint& p) {
        const Cell key = cell(p);
        auto& c = columns[key];
        if (c.count < 2) {
          const auto prior = m_recentFloor.find(key);
          if (prior != m_recentFloor.end()) c.floor = std::max(c.floor, prior->second.height);
          else {
            float lo = std::numeric_limits<float>::infinity(), hi = -lo;
            for (Cell d : {Cell(-1,0), Cell(1,0), Cell(0,-1), Cell(0,1)}) {
              auto n = m_recentFloor.find({key.first+d.first, key.second+d.second});
              if (n == m_recentFloor.end()) return false;
              lo = std::min(lo, n->second.height);
              hi = std::max(hi, n->second.height);
            }
            if (hi - lo > 0.04f) return false;
            c.floor = std::max(c.floor, hi);
          }
        }
        const float gap = p.z - c.floor;
        c.clearance = std::min(c.clearance, gap);
        return gap > m_requiredClearance;
      }), hits.end());
      pc_nonground.width = hits.size();
      pc_nonground.height = 1;
      if (m_clearancePub.getNumSubscribers()) {
        pcl::PointCloud<pcl::PointXYZI> measured;
        for (const auto& entry : columns) {
          if (!std::isfinite(entry.second.clearance)) continue;
          pcl::PointXYZI p;
          p.x = (entry.first.first + .5f)*size;
          p.y = (entry.first.second + .5f)*size;
          p.z = entry.second.floor;
          p.intensity = entry.second.clearance;
          measured.push_back(p);
        }
        sensor_msgs::PointCloud2 msg;
        pcl::toROSMsg(measured, msg);
        msg.header.frame_id = m_worldFrameId;
        msg.header.stamp = cloud->header.stamp;
        m_clearancePub.publish(msg);
      }
    }
    if (m_terrainObstaclesPub.getNumSubscribers()) {
      sensor_msgs::PointCloud2 classified;
      // Preserve the scan-time pose for local STVL without a map->odom
      // transform at the consumer. The OctoMap insertion still uses map.
      PCLPointCloud sensorObstacles;
      const Eigen::Matrix4f worldToSensor = sensorToWorld.inverse();
      pcl::transformPointCloud(pc_nonground, sensorObstacles, worldToSensor);
      pcl::toROSMsg(sensorObstacles, classified);
      classified.header.stamp = cloud->header.stamp;
      classified.header.frame_id = cloud->header.frame_id;
      // A stale scan must not refresh the control watchdog.
      const double age = (ros::Time::now() - classified.header.stamp).toSec();
      if (m_octree || (!classified.header.stamp.isZero() && age >= 0.0 && age < 0.5))
        m_terrainObstaclesPub.publish(classified);
    }
    if (!m_octree) return;
  } else if (m_filterGroundPlane){
    tf::StampedTransform sensorToBaseTf, baseToWorldTf;
    try{
      m_tfListener.waitForTransform(m_baseFrameId, cloud->header.frame_id, cloud->header.stamp, ros::Duration(0.2));
      m_tfListener.lookupTransform(m_baseFrameId, cloud->header.frame_id, cloud->header.stamp, sensorToBaseTf);
      m_tfListener.lookupTransform(m_worldFrameId, m_baseFrameId, cloud->header.stamp, baseToWorldTf);


    }catch(tf::TransformException& ex){
      ROS_ERROR_STREAM( "Transform error for ground plane filter: " << ex.what() << ", quitting callback.\n"
                        "You need to set the base_frame_id or disable filter_ground.");
    }


    Eigen::Matrix4f sensorToBase, baseToWorld;
    pcl_ros::transformAsMatrix(sensorToBaseTf, sensorToBase);
    pcl_ros::transformAsMatrix(baseToWorldTf, baseToWorld);

    // transform pointcloud from sensor frame to fixed robot frame
    pcl::transformPointCloud(pc, pc, sensorToBase);
    pass_x.setInputCloud(pc.makeShared());
    pass_x.filter(pc);
    pass_y.setInputCloud(pc.makeShared());
    pass_y.filter(pc);
    pass_z.setInputCloud(pc.makeShared());
    pass_z.filter(pc);
    filterGroundPlane(pc, pc_ground, pc_nonground);

    // transform clouds to world frame for insertion
    pcl::transformPointCloud(pc_ground, pc_ground, baseToWorld);
    pcl::transformPointCloud(pc_nonground, pc_nonground, baseToWorld);
  } else {
    // directly transform to map frame:
    pcl::transformPointCloud(pc, pc, sensorToWorld);

    // just filter height range:
    pass_x.setInputCloud(pc.makeShared());
    pass_x.filter(pc);
    pass_y.setInputCloud(pc.makeShared());
    pass_y.filter(pc);
    pass_z.setInputCloud(pc.makeShared());
    pass_z.filter(pc);

    pc_nonground = pc;
    // pc_nonground is empty without ground segmentation
    pc_ground.header = pc.header;
    pc_nonground.header = pc.header;
  }


  if (m_groundRelativeProjection && m_indoorGroundRays) {
    // The lidar has a blind spot under its own body. Use the current fitted
    // floor at the base origin there; this only selects voxels, never marks free.
    if (m_haveLastFloor && (ros::WallTime::now() - m_lastFloorWall).toSec() <= 1.0) {
      const Eigen::Matrix4f baseToWorld = sensorToWorld * cloudToBase.inverse();
      for (double dx : {-0.15, 0.0, 0.15}) {
        for (double dy : {-0.15, 0.0, 0.15}) {
          octomap::OcTreeKey key;
          const double z = baseToWorld(2,3) + m_lastFloorC + dx*m_lastFloorA + dy*m_lastFloorB;
          if (m_octree->coordToKeyChecked(baseToWorld(0,3)+dx, baseToWorld(1,3)+dy, z, key))
            m_floorHeight[floorTile(key[0], key[1])] = z;
        }
      }
    }
    std::unordered_map<unsigned, std::pair<double, unsigned>> samples;
    for (const auto& point : pc_ground) {
      const tf::Vector3 delta = tf::Vector3(point.x, point.y, point.z) - rayOrigin;
      if (m_maxRange > 0 && delta.length2() > m_maxRange * m_maxRange) continue;
      octomap::OcTreeKey key;
      if (!m_octree->coordToKeyChecked(point.x, point.y, point.z, key)) continue;
      auto& tile = samples[floorTile(key[0], key[1])];
      tile.first += point.z;
      ++tile.second;
    }
    for (const auto& sample : samples) {
      if (sample.second.second >= 1)
        m_floorHeight[sample.first] = sample.second.first / sample.second.second;
    }
  }
  insertScan(rayOrigin, pc_ground, pc_nonground);

  double total_elapsed = (ros::WallTime::now() - startTime).toSec();
  ROS_DEBUG("Pointcloud insertion in OctomapServer done (%zu+%zu pts (ground/nonground), %f sec)", pc_ground.size(), pc_nonground.size(), total_elapsed);

  publishAll(cloud->header.stamp);
}

void OctomapServer::insertScan(const tf::Point& sensorOriginTf, const PCLPointCloud& ground, const PCLPointCloud& nonground){
  point3d sensorOrigin = pointTfToOctomap(sensorOriginTf);
  if (m_occupiedTtlS > 0.0)
    m_lastTtlOrigin = sensorOrigin;

  if (!m_octree->coordToKeyChecked(sensorOrigin, m_updateBBXMin)
    || !m_octree->coordToKeyChecked(sensorOrigin, m_updateBBXMax))
  {
    ROS_ERROR_STREAM("Could not generate Key for origin "<<sensorOrigin);
  }

#ifdef COLOR_OCTOMAP_SERVER
  unsigned char* colors = new unsigned char[3];
#endif

  // instead of direct scan insertion, compute update to filter ground:
  KeySet free_cells, occupied_cells;
  // insert ground points only as free:
  for (PCLPointCloud::const_iterator it = ground.begin(); it != ground.end(); ++it){
    point3d point(it->x, it->y, it->z);

    if ((m_minRange > 0) && (point - sensorOrigin).norm() < m_minRange) continue;

    // maxrange check
    if ((m_maxRange > 0.0) && ((point - sensorOrigin).norm() > m_maxRange) ) {
      point = sensorOrigin + (point - sensorOrigin).normalized() * m_maxRange;
    }

    // only clear space (ground points)
    if (m_octree->computeRayKeys(sensorOrigin, point, m_keyRay)){
      free_cells.insert(m_keyRay.begin(), m_keyRay.end());
    }

    octomap::OcTreeKey endKey;
    if (m_octree->coordToKeyChecked(point, endKey)){
      // computeRayKeys excludes the endpoint, which may still hold an older hit.
      if (m_indoorGroundRays) free_cells.insert(endKey);
      updateMinKey(endKey, m_updateBBXMin);
      updateMaxKey(endKey, m_updateBBXMax);
    } else{
      ROS_ERROR_STREAM("Could not generate Key for endpoint "<<point);
    }
  }

  // all other points: free on ray, occupied on endpoint:
  for (PCLPointCloud::const_iterator it = nonground.begin(); it != nonground.end(); ++it){
    point3d point(it->x, it->y, it->z);
    
    if ((m_minRange > 0) && (point - sensorOrigin).norm() < m_minRange) continue;
    
    // maxrange check
    if ((m_maxRange < 0.0) || ((point - sensorOrigin).norm() <= m_maxRange) ) {

      // free cells
      if (m_octree->computeRayKeys(sensorOrigin, point, m_keyRay)){
        free_cells.insert(m_keyRay.begin(), m_keyRay.end());
      }
      // occupied endpoint
      OcTreeKey key;
      if (m_octree->coordToKeyChecked(point, key)){
        occupied_cells.insert(key);

        updateMinKey(key, m_updateBBXMin);
        updateMaxKey(key, m_updateBBXMax);

#ifdef COLOR_OCTOMAP_SERVER // NB: Only read and interpret color if it's an occupied node
        m_octree->averageNodeColor(it->x, it->y, it->z, /*r=*/it->r, /*g=*/it->g, /*b=*/it->b);
#endif
      }
    } else {// ray longer than maxrange:;
      point3d new_end = sensorOrigin + (point - sensorOrigin).normalized() * m_maxRange;
      if (m_octree->computeRayKeys(sensorOrigin, new_end, m_keyRay)){
        free_cells.insert(m_keyRay.begin(), m_keyRay.end());

        octomap::OcTreeKey endKey;
        if (m_octree->coordToKeyChecked(new_end, endKey)){
          free_cells.insert(endKey);
          updateMinKey(endKey, m_updateBBXMin);
          updateMaxKey(endKey, m_updateBBXMax);
        } else{
          ROS_ERROR_STREAM("Could not generate Key for endpoint "<<new_end);
        }


      }
    }
  }

  // mark free cells only if not seen occupied in this cloud
  for(KeySet::iterator it = free_cells.begin(), end=free_cells.end(); it!= end; ++it){
    if (occupied_cells.find(*it) == occupied_cells.end()){
      m_octree->updateNode(*it, false);
    }
  }

  // now mark all occupied cells:
  const double ttlNow = (m_occupiedTtlS > 0.0) ? ros::WallTime::now().toSec() : 0.0;
  for (KeySet::iterator it = occupied_cells.begin(), end=occupied_cells.end(); it!= end; it++) {
    m_octree->updateNode(*it, true);
    // TTL 时间衰减的"最后命中"记录：只有真实命中才续命，残影随消
    // （见 decayStaleOccupiedLeaves）。
    if (m_occupiedTtlS > 0.0)
      m_lastHit[*it] = ttlNow;
  }

  // TODO: eval lazy+updateInner vs. proper insertion
  // non-lazy by default (updateInnerOccupancy() too slow for large maps)
  //m_octree->updateInnerOccupancy();
  octomap::point3d minPt, maxPt;
  ROS_DEBUG_STREAM("Bounding box keys (before): " << m_updateBBXMin[0] << " " <<m_updateBBXMin[1] << " " << m_updateBBXMin[2] << " / " <<m_updateBBXMax[0] << " "<<m_updateBBXMax[1] << " "<< m_updateBBXMax[2]);

  // TODO: snap max / min keys to larger voxels by m_maxTreeDepth
//   if (m_maxTreeDepth < 16)
//   {
//      OcTreeKey tmpMin = getIndexKey(m_updateBBXMin, m_maxTreeDepth); // this should give us the first key at depth m_maxTreeDepth that is smaller or equal to m_updateBBXMin (i.e. lower left in 2D grid coordinates)
//      OcTreeKey tmpMax = getIndexKey(m_updateBBXMax, m_maxTreeDepth); // see above, now add something to find upper right
//      tmpMax[0]+= m_octree->getNodeSize( m_maxTreeDepth ) - 1;
//      tmpMax[1]+= m_octree->getNodeSize( m_maxTreeDepth ) - 1;
//      tmpMax[2]+= m_octree->getNodeSize( m_maxTreeDepth ) - 1;
//      m_updateBBXMin = tmpMin;
//      m_updateBBXMax = tmpMax;
//   }

  // TODO: we could also limit the bbx to be within the map bounds here (see publishing check)
  minPt = m_octree->keyToCoord(m_updateBBXMin);
  maxPt = m_octree->keyToCoord(m_updateBBXMax);
  ROS_DEBUG_STREAM("Updated area bounding box: "<< minPt << " - "<<maxPt);
  ROS_DEBUG_STREAM("Bounding box keys (after): " << m_updateBBXMin[0] << " " <<m_updateBBXMin[1] << " " << m_updateBBXMin[2] << " / " <<m_updateBBXMax[0] << " "<<m_updateBBXMax[1] << " "<< m_updateBBXMax[2]);

  if (m_compressMap)
    m_octree->prune();

#ifdef COLOR_OCTOMAP_SERVER
  if (colors)
  {
    delete[] colors;
    colors = NULL;
  }
#endif
}

void OctomapServer::publishProjected2DMap(const ros::Time& rostime) {
  m_publish2DMap = (m_latchedTopics || m_mapPub.getNumSubscribers() > 0);
  if (m_publish2DMap) {
    m_gridmap.header.stamp = rostime;
    if (m_projectedSpeckleMaxCells > 0) {
      // Filter a copy: the internal grid keeps every octree leaf, so a
      // component that grows past the limit reappears intact on the next
      // publish. Publishing speckles as free (0) lets allow_unknown=false
      // planners cross noise that used to close narrow gaps; the occupancy
      // threshold and TTL still decide what the octree considers occupied.
      nav_msgs::OccupancyGrid filtered(m_gridmap);
      lite2_projection::removeSmallOccupiedComponents(
          filtered.data, filtered.info.width, filtered.info.height,
          m_projectedSpeckleMaxCells);
      m_mapPub.publish(filtered);
    } else {
      m_mapPub.publish(m_gridmap);
    }
  }
}

void OctomapServer::publishAll(const ros::Time& rostime){
  ros::WallTime startTime = ros::WallTime::now();
  size_t octomapSize = m_octree->size();
  // TODO: estimate num occ. voxels for size of arrays (reserve)
  if (octomapSize <= 1){
    ROS_WARN("Nothing to publish, octree is empty");
    return;
  }

  const bool publishFreeMarkerArray = m_publishFreeSpace && (m_latched3DTopics || m_fmarkerPub.getNumSubscribers() > 0);
  const bool publishMarkerArray = m_latched3DTopics || m_markerPub.getNumSubscribers() > 0;
  const bool publishPointCloud = m_latched3DTopics || m_pointCloudPub.getNumSubscribers() > 0;
  const bool publishBinaryMap = m_latched3DTopics || m_binaryMapPub.getNumSubscribers() > 0;
  const bool publishFullMap = m_latched3DTopics || m_fullMapPub.getNumSubscribers() > 0;
  m_publish2DMap = (m_latchedTopics || m_mapPub.getNumSubscribers() > 0);

  // init markers for free space:
  visualization_msgs::MarkerArray freeNodesVis;
  // each array stores all cubes of a different size, one for each depth level:
  if (publishFreeMarkerArray)
    freeNodesVis.markers.resize(m_treeDepth+1);

  // init markers:
  visualization_msgs::MarkerArray occupiedNodesVis;
  // each array stores all cubes of a different size, one for each depth level:
  if (publishMarkerArray)
    occupiedNodesVis.markers.resize(m_treeDepth+1);

  // init pointcloud:
  pcl::PointCloud<PCLPoint> pclCloud;

  // call pre-traversal hook:
  handlePreNodeTraversal(rostime);

  const bool need3DLeafTraversal = publishFreeMarkerArray || publishMarkerArray || publishPointCloud;
  if (m_publish2DMap && !m_projectCompleteMap && !need3DLeafTraversal) {
    // Fast incremental 2D projection: visit only leaves overlapping the updated
    // XY bounding box and active occupancy Z band instead of scanning all nodes.
    double treeMinX = 0.0, treeMinY = 0.0, treeMinZ = 0.0;
    double treeMaxX = 0.0, treeMaxY = 0.0, treeMaxZ = 0.0;
    m_octree->getMetricMin(treeMinX, treeMinY, treeMinZ);
    m_octree->getMetricMax(treeMaxX, treeMaxY, treeMaxZ);
    const double queryMinZ = m_groundRelativeProjection ? treeMinZ : std::max(treeMinZ, m_occupancyMinZ);
    const double queryMaxZ = m_groundRelativeProjection ? treeMaxZ : std::min(treeMaxZ, m_occupancyMaxZ);
    if (queryMinZ <= queryMaxZ) {
      octomap::OcTreeKey bbxMin = m_updateBBXMin;
      octomap::OcTreeKey bbxMax = m_updateBBXMax;
      bbxMin[2] = m_octree->coordToKey(queryMinZ);
      bbxMax[2] = m_octree->coordToKey(queryMaxZ);
      for (OcTreeT::leaf_bbx_iterator it = m_octree->begin_leafs_bbx(bbxMin, bbxMax, m_maxTreeDepth),
           end = m_octree->end_leafs_bbx(); it != end; ++it) {
        if (it.getKey()[0] + (1u << (m_maxTreeDepth - it.getDepth())) < m_updateBBXMin[0] ||
            it.getKey()[1] + (1u << (m_maxTreeDepth - it.getDepth())) < m_updateBBXMin[1] ||
            it.getKey()[0] > m_updateBBXMax[0] ||
            it.getKey()[1] > m_updateBBXMax[1]) {
          continue;
        }
        const double z = it.getZ();
        const double half_size = it.getSize() / 2.0;
        if (!m_groundRelativeProjection && (z + half_size <= m_occupancyMinZ || z - half_size >= m_occupancyMaxZ))
          continue;
        if (m_octree->isNodeOccupied(*it)) {
          if (m_filterSpeckles && (it.getDepth() == m_treeDepth + 1) && isSpeckleNode(it.getKey()))
            continue;
          update2DMapKey(it.getKey(), it.getIndexKey(), it.getDepth(), true, z, half_size);
        } else {
          update2DMapKey(it.getKey(), it.getIndexKey(), it.getDepth(), false, z, half_size);
        }
      }
    }
  } else if (m_publish2DMap || need3DLeafTraversal) {
    // now, traverse all leafs in the tree:
    for (OcTreeT::iterator it = m_octree->begin(m_maxTreeDepth),
        end = m_octree->end(); it != end; ++it)
    {
      bool inUpdateBBX = isInUpdateBBX(it);

      // call general hook:
      handleNode(it);
      if (inUpdateBBX)
        handleNodeInBBX(it);

      // The marker and point-cloud filters below keep their world-Z semantics.
      if (m_groundRelativeProjection && m_publish2DMap &&
          (m_projectCompleteMap || inUpdateBBX) &&
          (it.getZ() + it.getSize()/2 <= m_occupancyMinZ ||
           it.getZ() - it.getSize()/2 >= m_occupancyMaxZ)) {
        update2DMap(it, m_octree->isNodeOccupied(*it));
      }

      if (m_octree->isNodeOccupied(*it)){
        double z = it.getZ();
        double half_size = it.getSize() / 2.0;
        if (z + half_size > m_occupancyMinZ && z - half_size < m_occupancyMaxZ)
        {
          double x = it.getX();
          double y = it.getY();
#ifdef COLOR_OCTOMAP_SERVER
          int r = it->getColor().r;
          int g = it->getColor().g;
          int b = it->getColor().b;
#endif

          // Ignore speckles in the map:
          if (m_filterSpeckles && (it.getDepth() == m_treeDepth +1) && isSpeckleNode(it.getKey())){
            ROS_DEBUG("Ignoring single speckle at (%f,%f,%f)", x, y, z);
            continue;
          } // else: current octree node is no speckle, send it out

          handleOccupiedNode(it);
          if (inUpdateBBX)
            handleOccupiedNodeInBBX(it);


          //create marker:
          if (publishMarkerArray){
            unsigned idx = it.getDepth();
            assert(idx < occupiedNodesVis.markers.size());

            geometry_msgs::Point cubeCenter;
            cubeCenter.x = x;
            cubeCenter.y = y;
            cubeCenter.z = z;

            occupiedNodesVis.markers[idx].points.push_back(cubeCenter);
            if (m_useHeightMap){
              double minX, minY, minZ, maxX, maxY, maxZ;
              m_octree->getMetricMin(minX, minY, minZ);
              m_octree->getMetricMax(maxX, maxY, maxZ);

              double h = (1.0 - std::min(std::max((cubeCenter.z-minZ)/ (maxZ - minZ), 0.0), 1.0)) *m_colorFactor;
              occupiedNodesVis.markers[idx].colors.push_back(heightMapColor(h));
            }

#ifdef COLOR_OCTOMAP_SERVER
            if (m_useColoredMap) {
              std_msgs::ColorRGBA _color; _color.r = (r / 255.); _color.g = (g / 255.); _color.b = (b / 255.); _color.a = 1.0; // TODO/EVALUATE: potentially use occupancy as measure for alpha channel?
              occupiedNodesVis.markers[idx].colors.push_back(_color);
            }
#endif
          }

          // insert into pointcloud:
          if (publishPointCloud) {
#ifdef COLOR_OCTOMAP_SERVER
            PCLPoint _point = PCLPoint();
            _point.x = x; _point.y = y; _point.z = z;
            _point.r = r; _point.g = g; _point.b = b;
            pclCloud.push_back(_point);
#else
            pclCloud.push_back(PCLPoint(x, y, z));
#endif
          }

        }
      } else{ // node not occupied => mark as free in 2D map if unknown so far
        double z = it.getZ();
        double half_size = it.getSize() / 2.0;
        if (z + half_size > m_occupancyMinZ && z - half_size < m_occupancyMaxZ)
        {
          handleFreeNode(it);
          if (inUpdateBBX)
            handleFreeNodeInBBX(it);

          if (publishFreeMarkerArray){
            unsigned idx = it.getDepth();
            assert(idx < freeNodesVis.markers.size());

            geometry_msgs::Point cubeCenter;
            cubeCenter.x = it.getX();
            cubeCenter.y = it.getY();
            cubeCenter.z = z;
            freeNodesVis.markers[idx].points.push_back(cubeCenter);
          }

        }
      }
    }
  }

  // call post-traversal hook:
  handlePostNodeTraversal(rostime);

  // finish MarkerArray:
  if (publishMarkerArray){
    for (unsigned i= 0; i < occupiedNodesVis.markers.size(); ++i){
      double size = m_octree->getNodeSize(i);

      occupiedNodesVis.markers[i].header.frame_id = m_worldFrameId;
      occupiedNodesVis.markers[i].header.stamp = rostime;
      occupiedNodesVis.markers[i].ns = "map";
      occupiedNodesVis.markers[i].id = i;
      occupiedNodesVis.markers[i].type = visualization_msgs::Marker::CUBE_LIST;
      occupiedNodesVis.markers[i].scale.x = size;
      occupiedNodesVis.markers[i].scale.y = size;
      occupiedNodesVis.markers[i].scale.z = size;
      occupiedNodesVis.markers[i].pose.orientation.x=0;
      occupiedNodesVis.markers[i].pose.orientation.y=0;
      occupiedNodesVis.markers[i].pose.orientation.z=0;
      occupiedNodesVis.markers[i].pose.orientation.w=1;
      if (!m_useColoredMap)
        occupiedNodesVis.markers[i].color = m_color;


      if (occupiedNodesVis.markers[i].points.size() > 0)
        occupiedNodesVis.markers[i].action = visualization_msgs::Marker::ADD;
      else
        occupiedNodesVis.markers[i].action = visualization_msgs::Marker::DELETE;
    }

    m_markerPub.publish(occupiedNodesVis);
  }


  // finish FreeMarkerArray:
  if (publishFreeMarkerArray){
    for (unsigned i= 0; i < freeNodesVis.markers.size(); ++i){
      double size = m_octree->getNodeSize(i);

      freeNodesVis.markers[i].header.frame_id = m_worldFrameId;
      freeNodesVis.markers[i].header.stamp = rostime;
      freeNodesVis.markers[i].ns = "map";
      freeNodesVis.markers[i].id = i;
      freeNodesVis.markers[i].type = visualization_msgs::Marker::CUBE_LIST;
      freeNodesVis.markers[i].scale.x = size;
      freeNodesVis.markers[i].scale.y = size;
      freeNodesVis.markers[i].scale.z = size;
      freeNodesVis.markers[i].color = m_colorFree;


      if (freeNodesVis.markers[i].points.size() > 0)
        freeNodesVis.markers[i].action = visualization_msgs::Marker::ADD;
      else
        freeNodesVis.markers[i].action = visualization_msgs::Marker::DELETE;
    }

    m_fmarkerPub.publish(freeNodesVis);
  }


  // finish pointcloud:
  if (publishPointCloud){
    sensor_msgs::PointCloud2 cloud;
    pcl::toROSMsg (pclCloud, cloud);
    cloud.header.frame_id = m_worldFrameId;
    cloud.header.stamp = rostime;
    m_pointCloudPub.publish(cloud);
  }

  if (publishBinaryMap)
    publishBinaryOctoMap(rostime);

  if (publishFullMap)
    publishFullOctoMap(rostime);


  double total_elapsed = (ros::WallTime::now() - startTime).toSec();
  ROS_DEBUG("Map publishing in OctomapServer took %f sec", total_elapsed);
}

bool OctomapServer::octomapBinarySrv(OctomapSrv::Request  &req,
                                    OctomapSrv::Response &res)
{
  ros::WallTime startTime = ros::WallTime::now();
  ROS_INFO("Sending binary map data on service request");
  res.map.header.frame_id = m_worldFrameId;
  res.map.header.stamp = ros::Time::now();
  if (!octomap_msgs::binaryMapToMsg(*m_octree, res.map))
    return false;

  double total_elapsed = (ros::WallTime::now() - startTime).toSec();
  ROS_INFO("Binary octomap sent in %f sec", total_elapsed);
  return true;
}

bool OctomapServer::octomapFullSrv(OctomapSrv::Request  &req,
                                    OctomapSrv::Response &res)
{
  ROS_INFO("Sending full map data on service request");
  res.map.header.frame_id = m_worldFrameId;
  res.map.header.stamp = ros::Time::now();


  if (!octomap_msgs::fullMapToMsg(*m_octree, res.map))
    return false;

  return true;
}

bool OctomapServer::clearBBXSrv(BBXSrv::Request& req, BBXSrv::Response& resp){
  point3d min = pointMsgToOctomap(req.min);
  point3d max = pointMsgToOctomap(req.max);

  double thresMin = m_octree->getClampingThresMin();
  for(OcTreeT::leaf_bbx_iterator it = m_octree->begin_leafs_bbx(min,max),
      end=m_octree->end_leafs_bbx(); it!= end; ++it){

    it->setLogOdds(octomap::logodds(thresMin));
    //			m_octree->updateNode(it.getKey(), -6.0f);
  }
  // TODO: eval which is faster (setLogOdds+updateInner or updateNode)
  m_octree->updateInnerOccupancy();

  publishAll(ros::Time::now());

  return true;
}

void OctomapServer::clearOccupancy() {
  m_octree->clear();
  m_lastHit.clear();
  m_floorHeight.clear();
  m_haveLastFloor = false;
  m_lastCorrectionScan = ros::Time();
  m_lastFullReproject = ros::WallTime();
  m_lastTtlSweep = ros::WallTime();
  // clear 2D map:
  m_gridmap.data.clear();
  m_gridmap.info.height = 0.0;
  m_gridmap.info.width = 0.0;
  m_gridmap.info.resolution = 0.0;
  m_gridmap.info.origin.position.x = 0.0;
  m_gridmap.info.origin.position.y = 0.0;
}

bool OctomapServer::resetSrv(std_srvs::Empty::Request& req, std_srvs::Empty::Response& resp) {
  visualization_msgs::MarkerArray occupiedNodesVis;
  occupiedNodesVis.markers.resize(m_treeDepth +1);
  ros::Time rostime = ros::Time::now();
  clearOccupancy();

  ROS_INFO("Cleared octomap");
  publishAll(rostime);  // Note: This will return as the octree is empty

  publishProjected2DMap(rostime);

  publishBinaryOctoMap(rostime);

  for (std::size_t i = 0; i < occupiedNodesVis.markers.size(); ++i){
    occupiedNodesVis.markers[i].header.frame_id = m_worldFrameId;
    occupiedNodesVis.markers[i].header.stamp = rostime;
    occupiedNodesVis.markers[i].ns = "map";
    occupiedNodesVis.markers[i].id = i;
    occupiedNodesVis.markers[i].type = visualization_msgs::Marker::CUBE_LIST;
    occupiedNodesVis.markers[i].action = visualization_msgs::Marker::DELETE;
  }
  m_markerPub.publish(occupiedNodesVis);

  visualization_msgs::MarkerArray freeNodesVis;
  freeNodesVis.markers.resize(m_treeDepth +1);
  for (std::size_t i = 0; i < freeNodesVis.markers.size(); ++i){
    freeNodesVis.markers[i].header.frame_id = m_worldFrameId;
    freeNodesVis.markers[i].header.stamp = rostime;
    freeNodesVis.markers[i].ns = "map";
    freeNodesVis.markers[i].id = i;
    freeNodesVis.markers[i].type = visualization_msgs::Marker::CUBE_LIST;
    freeNodesVis.markers[i].action = visualization_msgs::Marker::DELETE;
  }
  m_fmarkerPub.publish(freeNodesVis);

  return true;
}

void OctomapServer::publishBinaryOctoMap(const ros::Time& rostime) const{

  Octomap map;
  map.header.frame_id = m_worldFrameId;
  map.header.stamp = rostime;

  if (octomap_msgs::binaryMapToMsg(*m_octree, map))
    m_binaryMapPub.publish(map);
  else
    ROS_ERROR("Error serializing OctoMap");
}

void OctomapServer::publishFullOctoMap(const ros::Time& rostime) const{

  Octomap map;
  map.header.frame_id = m_worldFrameId;
  map.header.stamp = rostime;

  if (octomap_msgs::fullMapToMsg(*m_octree, map))
    m_fullMapPub.publish(map);
  else
    ROS_ERROR("Error serializing OctoMap");

}


void OctomapServer::postureCallback(const std_msgs::String::ConstPtr& message) {
  int posture = 0;
  double received = 0.0;
  try {
    boost::property_tree::ptree state;
    std::istringstream input(message->data);
    boost::property_tree::read_json(input, state);
    posture = state.get<int>("basic");
    received = state.get<double>("received");
  } catch (const boost::property_tree::ptree_error&) {
    posture = 0;
  }
  if (posture != m_posture || received - m_postureReceived > 0.3 || received < m_postureReceived) {
    m_postureSince = ros::Time::now();
    m_haveLastFloor = false;
  }
  m_posture = posture;
  m_postureReceived = received;
}

void OctomapServer::splitIndoorGround(
    const PCLPointCloud& cloud, const Eigen::Matrix4f& cloudToBase,
    const Eigen::Matrix4f& cloudToWorld, PCLPointCloud& ground,
    PCLPointCloud& obstacles, const ros::Time& stamp) {
  // Fit relative to the robot position in the gravity-aligned map axes.
  // Body height changes with posture; a standing-only band can fit an
  // unrelated surface and mark the actual floor as occupied.
  const Eigen::Matrix4f baseToWorld = cloudToWorld * cloudToBase.inverse();
  Eigen::Matrix4f cloudToLevel = cloudToWorld;
  cloudToLevel.block<3, 1>(0, 3) -= baseToWorld.block<3, 1>(0, 3);
  const float maxFloorTilt =
      std::max(0.20944f, static_cast<float>(std::atan(m_maxRampSlope) + 0.06));
  PCLPointCloud::Ptr candidates(new PCLPointCloud);
  for (const auto& point : cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    const auto base = (cloudToBase * point.getVector4fMap()).eval();
    const auto level = (cloudToLevel * point.getVector4fMap()).eval();
    const float range = std::hypot(level.x(), level.y());
    if (range < 0.8f || range > 3.0f || base.z() < -0.70f || base.z() > -0.08f) continue;
    PCLPoint sample = point;
    sample.getVector3fMap() = level.head<3>();
    candidates->push_back(sample);
  }

  pcl::PointIndices inliers;
  pcl::ModelCoefficients plane;
  if (candidates->size() >= 100) {
    pcl::SACSegmentation<PCLPoint> fit;
    fit.setOptimizeCoefficients(true);
    fit.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    fit.setMethodType(pcl::SAC_RANSAC);
    fit.setAxis(Eigen::Vector3f::UnitZ());
    fit.setEpsAngle(maxFloorTilt);
    fit.setDistanceThreshold(0.025);
    fit.setMaxIterations(120);
    fit.setInputCloud(candidates);
    fit.segment(inliers, plane);
  }
  Eigen::Array2f lower = Eigen::Array2f::Constant(1e6f);
  Eigen::Array2f upper = Eigen::Array2f::Constant(-1e6f);
  for (const int index : inliers.indices) {
    const auto& point = (*candidates)[index];
    const Eigen::Array2f xy(point.x, point.y);
    lower = lower.min(xy);
    upper = upper.max(xy);
  }
  const float perpHeight = plane.values.size() == 4
      ? plane.values[3] * (plane.values[2] >= 0.0f ? 1.0f : -1.0f)
      : 0.0f;
  const bool valid = plane.values.size() == 4 && inliers.indices.size() >= 100 &&
      inliers.indices.size() * 4 >= candidates->size() &&
      std::abs(plane.values[2]) >= std::cos(maxFloorTilt) &&
      (upper - lower).minCoeff() >= 0.8f &&
      perpHeight >= 0.08f &&
      perpHeight <= 0.72f;
  if (!valid) ROS_WARN_THROTTLE(2.0, "Indoor floor fit unavailable; using conservative body-height obstacle filter");
  const auto heightAbove = [](const pcl::ModelCoefficients& model,
                              const Eigen::Vector4f& point) {
    const auto& v = model.values;
    return (v[0]*point.x() + v[1]*point.y() + v[2]*point.z() + v[3]) / v[2];
  };
  // Standing beside a low platform, the platform top can win the first RANSAC
  // and would become "the floor": the step and the true floor below it would
  // both classify as ground and the 2-D map would leave the step traversable.
  // When a horizontal surface 0.12-0.50 m below the first fit has enough
  // support of its own, that lower surface is the real floor.
  if (valid) {
    PCLPointCloud::Ptr below(new PCLPointCloud);
    for (const auto& point : *candidates) {
      const Eigen::Vector4f level = point.getVector4fMap();
      const float height = heightAbove(plane, level);
      if (height <= -0.12f && height >= -0.50f) below->push_back(point);
    }
    // Heights refer to base_link at the robot centre. Use posture only to
    // break an ambiguity between surfaces, never to manufacture a floor.
    const double stateAge = ros::SteadyTime::now().toSec() - m_postureReceived;
    const double expected = m_posture == 1 ? m_lyingBaseHeight : m_standingBaseHeight;
    const bool supportedByPosture = (m_posture == 1 || m_posture == 6) &&
        stateAge >= 0.0 && stateAge < 0.3 && (stamp - m_postureSince).toSec() >= 0.5 &&
        std::abs(perpHeight - expected) <= 0.05;
    if (below->size() >= 100 && !supportedByPosture) {
      pcl::PointIndices lowerInliers;
      pcl::ModelCoefficients lowerPlane;
      pcl::SACSegmentation<PCLPoint> lowerFit;
      lowerFit.setOptimizeCoefficients(true);
      lowerFit.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
      lowerFit.setMethodType(pcl::SAC_RANSAC);
      lowerFit.setAxis(Eigen::Vector3f::UnitZ());
      lowerFit.setEpsAngle(maxFloorTilt);
      lowerFit.setDistanceThreshold(0.025);
      lowerFit.setMaxIterations(120);
      lowerFit.setInputCloud(below);
      lowerFit.segment(lowerInliers, lowerPlane);
      const float lowerPerp = lowerPlane.values.size() == 4
          ? lowerPlane.values[3] * (lowerPlane.values[2] >= 0.0f ? 1.0f : -1.0f)
          : 0.0f;
      if (lowerPlane.values.size() == 4 && lowerInliers.indices.size() >= 100 &&
          lowerInliers.indices.size() * 4 >= below->size() &&
          std::abs(lowerPlane.values[2]) >= std::cos(maxFloorTilt) &&
          lowerPerp >= 0.20f &&
          lowerPerp <= 0.90f) {
        plane = lowerPlane;
        inliers = lowerInliers;
        ROS_INFO_THROTTLE(2.0, "Indoor floor: lower surface 0.12-0.50 m below the first fit selected");
      }
    }
  }
  // Ground band around the fitted planes, widened with range. The part of the
  // height error that survives a per-scan floor fit grows with the distance a
  // beam travels while the body pitches, so a fixed band turns the far floor
  // rings into obstacles (see ground_band.hpp).
  lite2_ground::Settings band;
  band.ground_tolerance_m = m_groundToleranceM;
  band.tolerance_slope_per_m = m_groundToleranceSlopePerM;
  band.max_obstacle_height_m = m_pointcloudMaxZ;
  band.below_ground_tolerance_m = m_belowGroundToleranceM;
  band.below_tolerance_slope_per_m = m_belowToleranceSlopePerM;
  lite2_ground::Plane floorPlane;
  bool bandUsable = valid;
  if (valid) {
    floorPlane = lite2_ground::Plane{-plane.values[0] / plane.values[2],
                                     -plane.values[1] / plane.values[2],
                                     -plane.values[3] / plane.values[2]};
    try {
      lite2_ground::validate(floorPlane, band);
    } catch (const std::invalid_argument& error) {
      ROS_ERROR_THROTTLE(2.0, "Invalid ground band (%s); using conservative body-height band",
                         error.what());
      bandUsable = false;
    }
    if (bandUsable) {
      m_haveLastFloor = true;
      m_lastFloorA = floorPlane.a;
      m_lastFloorB = floorPlane.b;
      m_lastFloorC = floorPlane.c;
      m_lastFloorWall = ros::WallTime::now();
    }
  } else if (m_haveLastFloor &&
             (ros::WallTime::now() - m_lastFloorWall).toSec() <= 1.0) {
    // A failed fit would otherwise fall back to a fixed body-frame band, which
    // puts far floor back into obstacles under pitch and drops every low
    // obstacle. A plane from the last second is the better reference.
    floorPlane = lite2_ground::Plane{m_lastFloorA, m_lastFloorB, m_lastFloorC};
    bandUsable = true;
    ROS_WARN_THROTTLE(2.0, "Indoor floor fit unavailable; reusing the last valid plane");
  }

  // Fit traversable ramp and landing surfaces up to m_maxRampSlope (see ramp_profile.hpp).
  const bool voxelized = m_octree != nullptr;
  lite2_ramp::Settings rampSettings;
  rampSettings.max_ramp_slope = m_maxRampSlope;
  rampSettings.foot_tolerance_m = m_groundToleranceM;
  rampSettings.voxelized = voxelized;
  std::map<lite2_ramp::Cell, lite2_ramp::Line> radialLines;
  std::set<lite2_ramp::Cell> rampCells;
  lite2_ground::Plane rampModel;
  bool hasRamp = false;

  if (bandUsable && m_maxRampSlope >= rampSettings.min_ramp_slope) {
    const double maxProfileRange = voxelized
        ? (m_maxRange > 0.0 ? m_maxRange + 0.5 : 12.5)
        : 5.5;
    const float maxCellRange = static_cast<float>(maxProfileRange);
    std::vector<lite2_ground::Point> levelPoints;
    levelPoints.reserve(cloud.size());
    std::map<lite2_ramp::Cell, PCLPointCloud> cells;

    for (const auto& point : cloud) {
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
      const auto level = (cloudToLevel * point.getVector4fMap()).eval();
      const float range = std::hypot(level.x(), level.y());
      if (range < 0.40f || range > static_cast<float>(maxProfileRange)) continue;
      levelPoints.push_back(lite2_ground::Point{level.x(), level.y(), level.z()});
      if (range >= 0.45f && range <= maxCellRange) {
        PCLPoint sample = point;
        sample.getVector3fMap() = level.head<3>();
        cells[lite2_ramp::grid_cell(level.x(), level.y())].push_back(sample);
      }
    }

    radialLines = lite2_ramp::fit_radial_ramps(
        levelPoints, floorPlane, rampSettings, maxProfileRange, m_pointcloudMaxZ);

    std::set<lite2_ramp::Cell> flatCells;
    PCLPointCloud::Ptr surface(new PCLPointCloud);
    for (auto& entry : cells) {
      auto& points = entry.second;
      if (!voxelized && points.size() < 3) continue;
      auto low = points.begin() + points.size() / 5;
      std::nth_element(points.begin(), low, points.end(),
                       [](const PCLPoint& a, const PCLPoint& b) { return a.z < b.z; });
      const lite2_ground::Point pt{low->x, low->y, low->z};
      const double departure = lite2_ground::height_above(floorPlane, pt);
      if (std::abs(departure) <= 0.04) flatCells.insert(entry.first);
      if (std::abs(departure) >= 0.045 &&
          low->z >= -1.5f && low->z <= static_cast<float>(m_pointcloudMaxZ)) {
        surface->push_back(*low);
      }
    }

    const std::size_t minSurface = voxelized ? 5u : 6u;
    if (surface->size() >= minSurface) {
      pcl::PointIndices rampInliers;
      pcl::ModelCoefficients rampPlane;
      pcl::SACSegmentation<PCLPoint> fit;
      fit.setOptimizeCoefficients(true);
      fit.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
      fit.setMethodType(pcl::SAC_RANSAC);
      fit.setAxis(Eigen::Vector3f::UnitZ());
      fit.setEpsAngle(static_cast<float>(std::atan(m_maxRampSlope) + 0.06));
      fit.setDistanceThreshold(0.035);
      fit.setMaxIterations(120);
      fit.setInputCloud(surface);
      fit.segment(rampInliers, rampPlane);
      if (rampPlane.values.size() == 4 && std::abs(rampPlane.values[2]) > 0.2f) {
        rampModel = lite2_ground::Plane{-rampPlane.values[0] / rampPlane.values[2],
                                        -rampPlane.values[1] / rampPlane.values[2],
                                        -rampPlane.values[3] / rampPlane.values[2]};
        std::map<lite2_ramp::Cell, lite2_ground::Point> inlierCells;
        for (const int index : rampInliers.indices) {
          const auto& pt = (*surface)[index];
          inlierCells.emplace(lite2_ramp::grid_cell(pt.x, pt.y),
                              lite2_ground::Point{pt.x, pt.y, pt.z});
        }
        rampCells = lite2_ramp::filter_ramp_cells(
            inlierCells, flatCells, floorPlane, rampModel, rampSettings);
        hasRamp = !rampCells.empty();
      }
    }
    if (hasRamp) {
      ROS_INFO_THROTTLE(2.0, "Indoor ramp support: %zu connected cells", rampCells.size());
    }
  }

  for (const auto& point : cloud) {
    if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z)) continue;
    PCLPoint worldPoint = point;
    worldPoint.getVector3fMap() = (cloudToWorld * Eigen::Vector4f(point.x, point.y, point.z, 1.0f)).head<3>();
    if (worldPoint.x < m_pointcloudMinX || worldPoint.x > m_pointcloudMaxX ||
        worldPoint.y < m_pointcloudMinY || worldPoint.y > m_pointcloudMaxY) continue;
    if (bandUsable) {
      const auto level = (cloudToLevel * point.getVector4fMap()).eval();
      const lite2_ground::Point levelPt{level.x(), level.y(), level.z()};
      if (hasRamp && rampCells.count(lite2_ramp::grid_cell(level.x(), level.y()))) {
        const auto kind = lite2_ground::classify_point(levelPt, rampModel, band);
        if (kind == lite2_ground::Kind::Ground) ground.push_back(worldPoint);
        else if (kind == lite2_ground::Kind::Obstacle) obstacles.push_back(worldPoint);
        continue;
      }
      if (!radialLines.empty()) {
        const double r = std::hypot(level.x(), level.y());
        lite2_ramp::Line matchedLine;
        if (lite2_ramp::lookup_radial_line(
                radialLines, lite2_ramp::radial_cell(level.x(), level.y(), r, voxelized),
                voxelized, matchedLine)) {
          const auto kind = lite2_ramp::classify_on_line(levelPt, floorPlane, matchedLine, band);
          if (kind == lite2_ground::Kind::Ground) ground.push_back(worldPoint);
          else if (kind == lite2_ground::Kind::Obstacle) obstacles.push_back(worldPoint);
          continue;
        }
      }
      const auto kind = lite2_ground::classify_point(levelPt, floorPlane, band);
      if (kind == lite2_ground::Kind::Ground) ground.push_back(worldPoint);
      else if (kind == lite2_ground::Kind::Obstacle) obstacles.push_back(worldPoint);
      continue;
    }
    // Without a valid standing floor fit (e.g. robot lying down), fall back to
    // the conservative body-relative obstacle band so the flat floor is not
    // misclassified as obstacles.
    const auto base = (cloudToBase * point.getVector4fMap()).eval();
    if (base.z() >= m_pointcloudMinZ && base.z() <= m_pointcloudMaxZ) {
      obstacles.push_back(worldPoint);
    }
  }
}

void OctomapServer::filterGroundPlane(const PCLPointCloud& pc, PCLPointCloud& ground, PCLPointCloud& nonground) const{
  ground.header = pc.header;
  nonground.header = pc.header;

  if (pc.size() < 50){
    ROS_WARN("Pointcloud in OctomapServer too small, skipping ground plane extraction");
    nonground = pc;
  } else {
    // plane detection for ground plane removal:
    pcl::ModelCoefficients::Ptr coefficients (new pcl::ModelCoefficients);
    pcl::PointIndices::Ptr inliers (new pcl::PointIndices);

    // Create the segmentation object and set up:
    pcl::SACSegmentation<PCLPoint> seg;
    seg.setOptimizeCoefficients (true);
    // TODO: maybe a filtering based on the surface normals might be more robust / accurate?
    seg.setModelType(pcl::SACMODEL_PERPENDICULAR_PLANE);
    seg.setMethodType(pcl::SAC_RANSAC);
    seg.setMaxIterations(200);
    seg.setDistanceThreshold (m_groundFilterDistance);
    seg.setAxis(Eigen::Vector3f(0,0,1));
    seg.setEpsAngle(m_groundFilterAngle);


    PCLPointCloud cloud_filtered(pc);
    // Create the filtering object
    pcl::ExtractIndices<PCLPoint> extract;
    bool groundPlaneFound = false;

    while(cloud_filtered.size() > 10 && !groundPlaneFound){
      seg.setInputCloud(cloud_filtered.makeShared());
      seg.segment (*inliers, *coefficients);
      if (inliers->indices.size () == 0){
        ROS_INFO("PCL segmentation did not find any plane.");

        break;
      }

      extract.setInputCloud(cloud_filtered.makeShared());
      extract.setIndices(inliers);

      if (std::abs(coefficients->values.at(3)) < m_groundFilterPlaneDistance){
        ROS_DEBUG("Ground plane found: %zu/%zu inliers. Coeff: %f %f %f %f", inliers->indices.size(), cloud_filtered.size(),
                  coefficients->values.at(0), coefficients->values.at(1), coefficients->values.at(2), coefficients->values.at(3));
        extract.setNegative (false);
        extract.filter (ground);

        // remove ground points from full pointcloud:
        // workaround for PCL bug:
        if(inliers->indices.size() != cloud_filtered.size()){
          extract.setNegative(true);
          PCLPointCloud cloud_out;
          extract.filter(cloud_out);
          nonground += cloud_out;
          cloud_filtered = cloud_out;
        }

        groundPlaneFound = true;
      } else{
        ROS_DEBUG("Horizontal plane (not ground) found: %zu/%zu inliers. Coeff: %f %f %f %f", inliers->indices.size(), cloud_filtered.size(),
                  coefficients->values.at(0), coefficients->values.at(1), coefficients->values.at(2), coefficients->values.at(3));
        pcl::PointCloud<PCLPoint> cloud_out;
        extract.setNegative (false);
        extract.filter(cloud_out);
        nonground +=cloud_out;
        // debug
        //            pcl::PCDWriter writer;
        //            writer.write<PCLPoint>("nonground_plane.pcd",cloud_out, false);

        // remove current plane from scan for next iteration:
        // workaround for PCL bug:
        if(inliers->indices.size() != cloud_filtered.size()){
          extract.setNegative(true);
          cloud_out.points.clear();
          extract.filter(cloud_out);
          cloud_filtered = cloud_out;
        } else{
          cloud_filtered.points.clear();
        }
      }

    }
    // TODO: also do this if overall starting pointcloud too small?
    if (!groundPlaneFound){ // no plane found or remaining points too small
      ROS_WARN("No ground plane found in scan");

      // do a rough fitlering on height to prevent spurious obstacles
      pcl::PassThrough<PCLPoint> second_pass;
      second_pass.setFilterFieldName("z");
      second_pass.setFilterLimits(-m_groundFilterPlaneDistance, m_groundFilterPlaneDistance);
      second_pass.setInputCloud(pc.makeShared());
      second_pass.filter(ground);

      second_pass.setNegative (true);
      second_pass.filter(nonground);
    }

    // debug:
    //        pcl::PCDWriter writer;
    //        if (pc_ground.size() > 0)
    //          writer.write<PCLPoint>("ground.pcd",pc_ground, false);
    //        if (pc_nonground.size() > 0)
    //          writer.write<PCLPoint>("nonground.pcd",pc_nonground, false);

  }


}

void OctomapServer::decayStaleOccupiedLeaves(){
  if (m_occupiedTtlS <= 0.0)
    return;
  const double now = ros::WallTime::now().toSec();
  const double ttl = m_occupiedTtlS;
  const double maxRange = m_ttlDecayRangeM;
  const double freeLogOdds = octomap::logodds(m_octree->getClampingThresMin());
  size_t decayed = 0;
  size_t pruned = 0;
  size_t locked = 0;
  for (std::map<octomap::OcTreeKey, double, TtlKeyLess>::iterator it = m_lastHit.begin();
       it != m_lastHit.end();) {
    const double age = now - it->second;
    octomap::OcTreeNode* node = m_octree->search(it->first);
    if (!node) {
      it = m_lastHit.erase(it);
      ++pruned;
      continue;
    }
    if (age <= ttl) {
      ++it;
      continue;
    }
    const octomap::point3d p = m_octree->keyToCoord(it->first);
    if (maxRange > 0.0) {
      const double dx = p.x() - m_lastTtlOrigin.x();
      const double dy = p.y() - m_lastTtlOrigin.y();
      if (std::sqrt(dx*dx + dy*dy) > maxRange) {
        ++it;  // 视野外的地图记忆保留，不做时间衰减
        continue;
      }
    }
    // Repeatedly observed structure has high occupancy confidence. Keep it
    // persistent and reserve TTL decay for weak or transient hits.
    if (m_ttlLockLogOdds > 0.0 && node->getLogOdds() >= m_ttlLockLogOdds) {
      ++locked;
      ++it;
      continue;
    }
    if (node->getLogOdds() > freeLogOdds)
      ++decayed;
    node->setLogOdds(freeLogOdds);
    if (age > 2.0 * ttl) {
      it = m_lastHit.erase(it);
      ++pruned;
      continue;
    }
    ++it;
  }
  if (decayed || pruned || locked)
    ROS_INFO("octomap TTL: decayed %zu stale occupied leaves (ttl=%.1fs, range=%.1fm), "
             "locked %zu high-confidence leaves, pruned %zu keys",
             decayed, ttl, maxRange, locked, pruned);
}

void OctomapServer::handlePreNodeTraversal(const ros::Time& rostime){
  if (m_publish2DMap){
    // init projected 2D map:
    m_gridmap.header.frame_id = m_worldFrameId;
    m_gridmap.header.stamp = rostime;
    nav_msgs::MapMetaData oldMapInfo = m_gridmap.info;

    // TODO: move most of this stuff into c'tor and init map only once (adjust if size changes)
    double minX, minY, minZ, maxX, maxY, maxZ;
    m_octree->getMetricMin(minX, minY, minZ);
    m_octree->getMetricMax(maxX, maxY, maxZ);

    octomap::point3d minPt(minX, minY, minZ);
    octomap::point3d maxPt(maxX, maxY, maxZ);
    octomap::OcTreeKey minKey = m_octree->coordToKey(minPt, m_maxTreeDepth);
    octomap::OcTreeKey maxKey = m_octree->coordToKey(maxPt, m_maxTreeDepth);

    ROS_DEBUG("MinKey: %d %d %d / MaxKey: %d %d %d", minKey[0], minKey[1], minKey[2], maxKey[0], maxKey[1], maxKey[2]);

    // add padding if requested (= new min/maxPts in x&y):
    double halfPaddedX = 0.5*m_minSizeX;
    double halfPaddedY = 0.5*m_minSizeY;
    minX = std::min(minX, -halfPaddedX);
    maxX = std::max(maxX, halfPaddedX);
    minY = std::min(minY, -halfPaddedY);
    maxY = std::max(maxY, halfPaddedY);
    minPt = octomap::point3d(minX, minY, minZ);
    maxPt = octomap::point3d(maxX, maxY, maxZ);

    OcTreeKey paddedMaxKey;
    if (!m_octree->coordToKeyChecked(minPt, m_maxTreeDepth, m_paddedMinKey)){
      ROS_ERROR("Could not create padded min OcTree key at %f %f %f", minPt.x(), minPt.y(), minPt.z());
      return;
    }
    if (!m_octree->coordToKeyChecked(maxPt, m_maxTreeDepth, paddedMaxKey)){
      ROS_ERROR("Could not create padded max OcTree key at %f %f %f", maxPt.x(), maxPt.y(), maxPt.z());
      return;
    }

    ROS_DEBUG("Padded MinKey: %d %d %d / padded MaxKey: %d %d %d", m_paddedMinKey[0], m_paddedMinKey[1], m_paddedMinKey[2], paddedMaxKey[0], paddedMaxKey[1], paddedMaxKey[2]);
    assert(paddedMaxKey[0] >= maxKey[0] && paddedMaxKey[1] >= maxKey[1]);

    m_multires2DScale = 1 << (m_treeDepth - m_maxTreeDepth);
    m_gridmap.info.width = (paddedMaxKey[0] - m_paddedMinKey[0])/m_multires2DScale +1;
    m_gridmap.info.height = (paddedMaxKey[1] - m_paddedMinKey[1])/m_multires2DScale +1;

    int mapOriginX = minKey[0] - m_paddedMinKey[0];
    int mapOriginY = minKey[1] - m_paddedMinKey[1];
    assert(mapOriginX >= 0 && mapOriginY >= 0);

    // might not exactly be min / max of octree:
    octomap::point3d origin = m_octree->keyToCoord(m_paddedMinKey, m_treeDepth);
    double gridRes = m_octree->getNodeSize(m_maxTreeDepth);
    m_projectCompleteMap = (!m_incrementalUpdate || (std::abs(gridRes-m_gridmap.info.resolution) > 1e-6));
    m_gridmap.info.resolution = gridRes;
    m_gridmap.info.origin.position.x = origin.x() - gridRes*0.5;
    m_gridmap.info.origin.position.y = origin.y() - gridRes*0.5;
    if (m_maxTreeDepth != m_treeDepth){
      m_gridmap.info.origin.position.x -= m_res/2.0;
      m_gridmap.info.origin.position.y -= m_res/2.0;
    }

    // workaround for  multires. projection not working properly for inner nodes:
    // force re-building complete map
    if (m_maxTreeDepth < m_treeDepth)
      m_projectCompleteMap = true;

    // TTL 时间衰减：与周期全量重投影同节拍做占占据叶清扫，随后强制一次
    // 全量重建让 2D 立即反映（残影格在 TTL+interval 内消失）。
    if (m_occupiedTtlS > 0.0) {
      const ros::WallTime nowTtl = ros::WallTime::now();
      const double sweepInterval = (m_fullReprojectInterval > 0.0)
          ? m_fullReprojectInterval : 1.0;
      if (m_lastTtlSweep.toSec() == 0.0 ||
          (nowTtl - m_lastTtlSweep).toSec() >= sweepInterval) {
        decayStaleOccupiedLeaves();
        m_lastTtlSweep = nowTtl;
        if (!m_projectCompleteMap) {
          m_projectCompleteMap = true;
          ROS_DEBUG("TTL decay ran; forcing complete 2-D reprojection");
        }
      }
    }

    // Incremental updates only rewrite the current scan's bounding box.  A
    // cell that the 3-D octree cleared but that no recent scan's BBX covered
    // can otherwise stay 100 in the published 2-D grid forever.  Rebuild the
    // whole projection periodically so /projected_map always reflects the
    // octree within one interval.  0 disables the periodic rebuild.
    if (!m_projectCompleteMap && m_fullReprojectInterval > 0.0) {
      const ros::WallTime now = ros::WallTime::now();
      if (m_lastFullReproject.toSec() == 0.0 ||
          (now - m_lastFullReproject).toSec() >= m_fullReprojectInterval) {
        m_projectCompleteMap = true;
      }
    }
    if (m_projectCompleteMap) {
      m_lastFullReproject = ros::WallTime::now();
    }


    if(m_projectCompleteMap){
      ROS_DEBUG("Rebuilding complete 2D map");
      m_gridmap.data.clear();
      // init to unknown:
      m_gridmap.data.resize(m_gridmap.info.width * m_gridmap.info.height, -1);

    } else {

       if (mapChanged(oldMapInfo, m_gridmap.info)){
          ROS_DEBUG("2D grid map size changed to %dx%d", m_gridmap.info.width, m_gridmap.info.height);
          adjustMapData(m_gridmap, oldMapInfo);
       }
       nav_msgs::OccupancyGrid::_data_type::iterator startIt;
       size_t mapUpdateBBXMinX = std::max(0, (int(m_updateBBXMin[0]) - int(m_paddedMinKey[0]))/int(m_multires2DScale));
       size_t mapUpdateBBXMinY = std::max(0, (int(m_updateBBXMin[1]) - int(m_paddedMinKey[1]))/int(m_multires2DScale));
       size_t mapUpdateBBXMaxX = std::min(int(m_gridmap.info.width-1), (int(m_updateBBXMax[0]) - int(m_paddedMinKey[0]))/int(m_multires2DScale));
       size_t mapUpdateBBXMaxY = std::min(int(m_gridmap.info.height-1), (int(m_updateBBXMax[1]) - int(m_paddedMinKey[1]))/int(m_multires2DScale));

       assert(mapUpdateBBXMaxX > mapUpdateBBXMinX);
       assert(mapUpdateBBXMaxY > mapUpdateBBXMinY);

       size_t numCols = mapUpdateBBXMaxX-mapUpdateBBXMinX +1;

       // test for max idx:
       uint max_idx = m_gridmap.info.width*mapUpdateBBXMaxY + mapUpdateBBXMaxX;
       if (max_idx  >= m_gridmap.data.size())
         ROS_ERROR("BBX index not valid: %d (max index %zu for size %d x %d) update-BBX is: [%zu %zu]-[%zu %zu]", max_idx, m_gridmap.data.size(), m_gridmap.info.width, m_gridmap.info.height, mapUpdateBBXMinX, mapUpdateBBXMinY, mapUpdateBBXMaxX, mapUpdateBBXMaxY);

       // reset proj. 2D map in bounding box:
       for (unsigned int j = mapUpdateBBXMinY; j <= mapUpdateBBXMaxY; ++j){
          std::fill_n(m_gridmap.data.begin() + m_gridmap.info.width*j+mapUpdateBBXMinX,
                      numCols, -1);
       }

    }



  }

}

void OctomapServer::handlePostNodeTraversal(const ros::Time& rostime){
  publishProjected2DMap(rostime);
}

void OctomapServer::handleOccupiedNode(const OcTreeT::iterator& it){
  if (m_publish2DMap && m_projectCompleteMap){
    update2DMap(it, true);
  }
}

void OctomapServer::handleFreeNode(const OcTreeT::iterator& it){
  if (m_publish2DMap && m_projectCompleteMap){
    update2DMap(it, false);
  }
}

void OctomapServer::handleOccupiedNodeInBBX(const OcTreeT::iterator& it){
  if (m_publish2DMap && !m_projectCompleteMap){
    update2DMap(it, true);
  }
}

void OctomapServer::handleFreeNodeInBBX(const OcTreeT::iterator& it){
  if (m_publish2DMap && !m_projectCompleteMap){
    update2DMap(it, false);
  }
}

void OctomapServer::update2DMap(const OcTreeT::iterator& it, bool occupied){
  update2DMapKey(it.getKey(), it.getIndexKey(), it.getDepth(), occupied, it.getZ(), it.getSize() / 2);
}

void OctomapServer::update2DMapKey(const octomap::OcTreeKey& key,
                                   const octomap::OcTreeKey& indexKey,
                                   unsigned depth, bool occupied, double z, double halfSize){
  const auto inBand = [&](unsigned x, unsigned y) {
    if (!m_groundRelativeProjection) return true;
    const auto tile = m_floorHeight.find(floorTile(x, y));
    // A wall can hide the floor under it. Keep classified hits in such tiles.
    double floor = tile == m_floorHeight.end() ? 0.0 : tile->second;
    if (tile == m_floorHeight.end() && occupied) {
      if (x < 8 || y < 8 || x > 65527 || y > 65527) return true;
      double lo = std::numeric_limits<double>::infinity(), hi = -lo;
      for (int dx : {-8, 0, 8}) for (int dy : {-8, 0, 8}) {
        if (!dx && !dy) continue;
        auto n = m_floorHeight.find(floorTile(x+dx,y+dy));
        if (n == m_floorHeight.end()) return true;
        lo = std::min(lo, n->second);
        hi = std::max(hi, n->second);
      }
      if (hi-lo > 0.04) return true;
      floor = hi;
    }
    return z + halfSize > floor + m_occupancyMinZ && z - halfSize < floor + m_occupancyMaxZ;
  };
  // update 2D map (occupied always overrides):
  if (depth == m_maxTreeDepth){
    if (!inBand(key[0], key[1])) return;
    unsigned idx = mapIdx(key);
    if (occupied)
      m_gridmap.data[idx] = 100;
    else if (m_gridmap.data[idx] == -1){
      m_gridmap.data[idx] = 0;
    }

  } else{
    int intSize = 1 << (m_maxTreeDepth - depth);
    for(int dx=0; dx < intSize; dx++){
      int i = (indexKey[0]+dx - m_paddedMinKey[0])/m_multires2DScale;
      for(int dy=0; dy < intSize; dy++){
        if (!inBand(indexKey[0]+dx, indexKey[1]+dy)) continue;
        unsigned idx = mapIdx(i, (indexKey[1]+dy - m_paddedMinKey[1])/m_multires2DScale);
        if (occupied)
          m_gridmap.data[idx] = 100;
        else if (m_gridmap.data[idx] == -1){
          m_gridmap.data[idx] = 0;
        }
      }
    }
  }
}



bool OctomapServer::isSpeckleNode(const OcTreeKey&nKey) const {
  OcTreeKey key;
  bool neighborFound = false;
  for (key[2] = nKey[2] - 1; !neighborFound && key[2] <= nKey[2] + 1; ++key[2]){
    for (key[1] = nKey[1] - 1; !neighborFound && key[1] <= nKey[1] + 1; ++key[1]){
      for (key[0] = nKey[0] - 1; !neighborFound && key[0] <= nKey[0] + 1; ++key[0]){
        if (key != nKey){
          OcTreeNode* node = m_octree->search(key);
          if (node && m_octree->isNodeOccupied(node)){
            // we have a neighbor => break!
            neighborFound = true;
          }
        }
      }
    }
  }

  return neighborFound;
}

void OctomapServer::reconfigureCallback(octomap_server::OctomapServerConfig& config, uint32_t level){
  if (m_maxTreeDepth != unsigned(config.max_depth))
    m_maxTreeDepth = unsigned(config.max_depth);
  else{
    m_pointcloudMinZ            = config.pointcloud_min_z;
    m_pointcloudMaxZ            = config.pointcloud_max_z;
    m_occupancyMinZ             = config.occupancy_min_z;
    m_occupancyMaxZ             = config.occupancy_max_z;
    m_filterSpeckles            = config.filter_speckles;
    m_filterGroundPlane         = config.filter_ground;
    m_compressMap               = config.compress_map;
    m_incrementalUpdate         = config.incremental_2D_projection;
    m_fullReprojectInterval     = config.full_reproject_interval_s;
    m_occupiedTtlS              = config.occupied_ttl_s;
    m_ttlDecayRangeM            = config.ttl_decay_range_m;
    m_ttlLockLogOdds            = config.ttl_lock_logodds;

    // Parameters with a namespace require an special treatment at the beginning, as dynamic reconfigure
    // will overwrite them because the server is not able to match parameters' names.
    if (m_initConfig){
		// If parameters do not have the default value, dynamic reconfigure server should be updated.
		if(!is_equal(m_groundFilterDistance, 0.04))
          config.ground_filter_distance = m_groundFilterDistance;
		if(!is_equal(m_groundFilterAngle, 0.15))
          config.ground_filter_angle = m_groundFilterAngle;
	    if(!is_equal( m_groundFilterPlaneDistance, 0.07))
          config.ground_filter_plane_distance = m_groundFilterPlaneDistance;
        if(!is_equal(m_maxRange, -1.0))
          config.sensor_model_max_range = m_maxRange;
	if(!is_equal(m_minRange, -1.0))
	  config.sensor_model_min_range = m_minRange;
        if(!is_equal(m_octree->getProbHit(), 0.7))
          config.sensor_model_hit = m_octree->getProbHit();
	    if(!is_equal(m_octree->getProbMiss(), 0.4))
          config.sensor_model_miss = m_octree->getProbMiss();
		if(!is_equal(m_octree->getClampingThresMin(), 0.12))
          config.sensor_model_min = m_octree->getClampingThresMin();
		if(!is_equal(m_octree->getClampingThresMax(), 0.97))
          config.sensor_model_max = m_octree->getClampingThresMax();
        if(!is_equal(m_fullReprojectInterval, 5.0))
          config.full_reproject_interval_s = m_fullReprojectInterval;
        if(!is_equal(m_occupiedTtlS, 0.0))
          config.occupied_ttl_s = m_occupiedTtlS;
        if(!is_equal(m_ttlDecayRangeM, 8.0))
          config.ttl_decay_range_m = m_ttlDecayRangeM;
        if(!is_equal(m_ttlLockLogOdds, 1.5))
          config.ttl_lock_logodds = m_ttlLockLogOdds;
        m_initConfig = false;

	    boost::recursive_mutex::scoped_lock reconf_lock(m_config_mutex);
        m_reconfigureServer.updateConfig(config);
    }
    else{
	  m_groundFilterDistance      = config.ground_filter_distance;
      m_groundFilterAngle         = config.ground_filter_angle;
      m_groundFilterPlaneDistance = config.ground_filter_plane_distance;
      m_maxRange                  = config.sensor_model_max_range;
      m_octree->setClampingThresMin(config.sensor_model_min);
      m_octree->setClampingThresMax(config.sensor_model_max);

     // Checking values that might create unexpected behaviors.
      if (is_equal(config.sensor_model_hit, 1.0))
		config.sensor_model_hit -= 1.0e-6;
      m_octree->setProbHit(config.sensor_model_hit);
	  if (is_equal(config.sensor_model_miss, 0.0))
		config.sensor_model_miss += 1.0e-6;
      m_octree->setProbMiss(config.sensor_model_miss);
	}
  }
  publishAll();
}

void OctomapServer::adjustMapData(nav_msgs::OccupancyGrid& map, const nav_msgs::MapMetaData& oldMapInfo) const{
  if (map.info.resolution != oldMapInfo.resolution){
    ROS_ERROR("Resolution of map changed, cannot be adjusted");
    return;
  }

  int i_off = int((oldMapInfo.origin.position.x - map.info.origin.position.x)/map.info.resolution +0.5);
  int j_off = int((oldMapInfo.origin.position.y - map.info.origin.position.y)/map.info.resolution +0.5);

  if (i_off < 0 || j_off < 0
      || oldMapInfo.width  + i_off > map.info.width
      || oldMapInfo.height + j_off > map.info.height)
  {
    ROS_ERROR("New 2D map does not contain old map area, this case is not implemented");
    return;
  }

  nav_msgs::OccupancyGrid::_data_type oldMapData = map.data;

  map.data.clear();
  // init to unknown:
  map.data.resize(map.info.width * map.info.height, -1);

  nav_msgs::OccupancyGrid::_data_type::iterator fromStart, fromEnd, toStart;

  for (int j =0; j < int(oldMapInfo.height); ++j ){
    // copy chunks, row by row:
    fromStart = oldMapData.begin() + j*oldMapInfo.width;
    fromEnd = fromStart + oldMapInfo.width;
    toStart = map.data.begin() + ((j+j_off)*m_gridmap.info.width + i_off);
    copy(fromStart, fromEnd, toStart);

//    for (int i =0; i < int(oldMapInfo.width); ++i){
//      map.data[m_gridmap.info.width*(j+j_off) +i+i_off] = oldMapData[oldMapInfo.width*j +i];
//    }

  }

}


std_msgs::ColorRGBA OctomapServer::heightMapColor(double h) {

  std_msgs::ColorRGBA color;
  color.a = 1.0;
  // blend over HSV-values (more colors)

  double s = 1.0;
  double v = 1.0;

  h -= floor(h);
  h *= 6;
  int i;
  double m, n, f;

  i = floor(h);
  f = h - i;
  if (!(i & 1))
    f = 1 - f; // if i is even
  m = v * (1 - s);
  n = v * (1 - s * f);

  switch (i) {
    case 6:
    case 0:
      color.r = v; color.g = n; color.b = m;
      break;
    case 1:
      color.r = n; color.g = v; color.b = m;
      break;
    case 2:
      color.r = m; color.g = v; color.b = n;
      break;
    case 3:
      color.r = m; color.g = n; color.b = v;
      break;
    case 4:
      color.r = n; color.g = m; color.b = v;
      break;
    case 5:
      color.r = v; color.g = m; color.b = n;
      break;
    default:
      color.r = 1; color.g = 0.5; color.b = 0.5;
      break;
  }

  return color;
}
}



