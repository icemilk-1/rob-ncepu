// Read-only OctoMap consumer and DERIVED navigation-map publisher. No SDK,
// cmd_vel, control services, point deletion, footprint clearing or radius changes.
#include "height_projection.hpp"
#include <ros/ros.h>
#include <nav_msgs/OccupancyGrid.h>
#include <octomap_msgs/Octomap.h>
#include <octomap_msgs/conversions.h>
#include <octomap/OcTree.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/point_cloud2_iterator.h>
#include <std_msgs/String.h>
#include <tf2_ros/transform_listener.h>
#include <tf2/LinearMath/Transform.h>
#include <memory>
#include <sstream>
#include <deque>

class HeightNavigationNode {
  ros::NodeHandle nh_,private_;
  tf2_ros::Buffer tf_;
  tf2_ros::TransformListener listener_;
  ros::Subscriber map_sub_,tree_sub_,cloud_sub_;
  ros::Publisher map_pub_,status_pub_,height_pub_;
  ros::Timer timer_;
  nav_msgs::OccupancyGrid::ConstPtr map_;
  octomap_msgs::Octomap::ConstPtr tree_message_;
  sensor_msgs::PointCloud2::ConstPtr cloud_;
  std::deque<sensor_msgs::PointCloud2::ConstPtr> clouds_;
  std::unique_ptr<octomap::OcTree> tree_;
  std::deque<nav_msgs::OccupancyGrid::ConstPtr> pending_maps_;
  std::deque<octomap_msgs::Octomap::ConstPtr> pending_trees_;
  ros::Time decoded_tree_stamp_,floor_stamp_;

  // OctomapServer publishes both outputs for a scan with the same stamp.
  // Keep the last complete pair while the next pair is in flight.
  void pair_inputs() {
    for(auto m=pending_maps_.rbegin();m!=pending_maps_.rend();++m) {
      for(auto t=pending_trees_.rbegin();t!=pending_trees_.rend();++t) {
        if((*m)->header.stamp==(*t)->header.stamp) {
          map_=*m;
          tree_message_=*t;
          return;
        }
      }
    }
  }
  lite2_height::Plane floor_;
  lite2_height::Settings settings_;
  double max_floor_age_=0.8,max_map_age_=8.;
  std::string map_frame_="map",base_frame_="base_link";

  tf2::Transform lookup(const std::string& target,const std::string& source,const ros::Time& stamp) {
    auto msg=tf_.lookupTransform(target,source,stamp,ros::Duration(0));
    auto& p=msg.transform.translation;auto& q=msg.transform.rotation;
    return tf2::Transform(tf2::Quaternion(q.x,q.y,q.z,q.w),tf2::Vector3(p.x,p.y,p.z));
  }
  void status(const std::string& state,const std::string& reason) {
    std_msgs::String msg;std::ostringstream s;
    s<<"{\"state\":\""<<state<<"\",\"reason\":\""<<reason<<"\",\"robot_height_upper_m\":"
     <<settings_.robot_height_upper<<",\"vertical_margin_m\":"<<settings_.vertical_margin
     <<",\"floor_rms_m\":"<<floor_.rms<<",\"floor_inliers\":"<<floor_.inliers<<"}";
    msg.data=s.str();status_pub_.publish(msg);
  }
  void publish_heights(const std_msgs::Header& header,
                       const lite2_height::Geometry& geometry,
                       const lite2_height::Projection& projection) {
    sensor_msgs::PointCloud2 message;
    message.header=header;
    message.height=1;
    message.is_dense=false;
    sensor_msgs::PointCloud2Modifier fields(message);
    fields.setPointCloud2Fields(6,"x",1,sensor_msgs::PointField::FLOAT32,
      "y",1,sensor_msgs::PointField::FLOAT32,"z",1,sensor_msgs::PointField::FLOAT32,
      "first_occupied_z",1,sensor_msgs::PointField::FLOAT32,
      "observed_free_height",1,sensor_msgs::PointField::FLOAT32,
      "occupancy",1,sensor_msgs::PointField::FLOAT32);
    const size_t count=projection.known_free+projection.occupied+projection.unknown;
    if(!count) {
      height_pub_.publish(message);
      return;
    }
    fields.resize(count);
    sensor_msgs::PointCloud2Iterator<float> x(message,"x"),y(message,"y"),z(message,"z");
    sensor_msgs::PointCloud2Iterator<float> obstacle(message,"first_occupied_z");
    sensor_msgs::PointCloud2Iterator<float> free_height(message,"observed_free_height");
    sensor_msgs::PointCloud2Iterator<float> occupancy(message,"occupancy");
    for(size_t index=0;index<projection.columns.size();index++) {
      const auto& column=projection.columns[index];
      if(!std::isfinite(column.floor_z))continue;
      *x=geometry.ox+(index%geometry.width+.5)*geometry.resolution;
      *y=geometry.oy+(index/geometry.width+.5)*geometry.resolution;
      *z=column.floor_z;
      *obstacle=column.first_occupied_z;
      *free_height=column.observed_free_height;
      *occupancy=projection.cells[index];
      ++x;++y;++z;++obstacle;++free_height;++occupancy;
    }
    height_pub_.publish(message);
  }

  void invalid(const std::string& reason) {
    std_msgs::Header header;
    header.frame_id=map_frame_;
    publish_heights(header,{},{});
    status("invalid",reason);
    if(map_) {
      auto message=*map_;message.header.stamp=ros::Time(0);
      message.info.origin.orientation.x=message.info.origin.orientation.y=message.info.origin.orientation.z=0;
      message.info.origin.orientation.w=1.;message.data.assign(message.info.width*message.info.height,-1);
      map_pub_.publish(message);
    }
  }
  void update_floor() {
    sensor_msgs::PointCloud2::ConstPtr selected;
    for(auto it=clouds_.rbegin();it!=clouds_.rend();++it) {
      auto candidate=*it;double age=(ros::Time::now()-candidate->header.stamp).toSec();
      if(age<0||age>max_floor_age_||candidate->header.stamp==floor_stamp_)continue;
      if(tf_.canTransform(map_frame_,candidate->header.frame_id,candidate->header.stamp,ros::Duration(0))&&
         tf_.canTransform(map_frame_,base_frame_,candidate->header.stamp,ros::Duration(0))) {selected=candidate;break;}
    }
    if(!selected)return;
    auto transform=lookup(map_frame_,selected->header.frame_id,selected->header.stamp);
    auto base=lookup(map_frame_,base_frame_,selected->header.stamp).getOrigin();
    std::vector<lite2_height::Point> points;points.reserve(selected->width*selected->height);
    sensor_msgs::PointCloud2ConstIterator<float> x(*selected,"x"),y(*selected,"y"),z(*selected,"z");
    for(;x!=x.end();++x,++y,++z)if(std::isfinite(*x)&&std::isfinite(*y)&&std::isfinite(*z)) {
      auto p=transform*tf2::Vector3(*x,*y,*z);points.push_back({p.x(),p.y(),p.z()});
    }
    auto candidate=lite2_height::fit_floor(points,{base.x(),base.y(),base.z()});
    if(candidate.valid){floor_=candidate;floor_stamp_=selected->header.stamp;}
  }
  void tick(const ros::TimerEvent&) {
    try {
      if(!map_||!tree_message_||!cloud_){invalid("waiting_for_map_tree_and_raw_cloud");return;}
      map_frame_=map_->header.frame_id;
      if(map_frame_!=tree_message_->header.frame_id){invalid("map_tree_frame_mismatch");return;}
      double age=(ros::Time::now()-map_->header.stamp).toSec();
      if(map_->header.stamp.isZero()||age<0||age>max_map_age_){invalid("stale_original_map");return;}
      if(std::abs((map_->header.stamp-tree_message_->header.stamp).toSec())>.35){invalid("map_tree_stamp_mismatch");return;}
      update_floor();
      if(!floor_.valid||(ros::Time::now()-floor_stamp_).toSec()>max_floor_age_){invalid("floor_unverified_or_stale");return;}
      auto correction_now=lookup(map_frame_,"odom",floor_stamp_);
      auto correction_map=lookup(map_frame_,"odom",map_->header.stamp);
      auto correction_change=correction_now.inverse()*correction_map;
      if(correction_change.getOrigin().length()>.05||correction_change.getRotation().getAngleShortestPath()>.05236) {
        invalid("global_correction_requires_tree_rebuild");return;
      }
      auto& q=map_->info.origin.orientation;
      // OctoMap grid axes are aligned with its tree frame. The vendor publishes
      // a zero quaternion; emit its verified axis alignment explicitly, never
      // apply this repair to arbitrary rotated map sources.
      if(std::abs(q.x)+std::abs(q.y)+std::abs(q.z)>1e-6||
         !(std::abs(q.w)<1e-6||std::abs(q.w-1.)<1e-6)){invalid("non_axis_aligned_octomap_geometry");return;}
      if(!tree_||decoded_tree_stamp_!=tree_message_->header.stamp) {
        std::unique_ptr<octomap::AbstractOcTree> raw(tree_message_->binary?
          octomap_msgs::binaryMsgToMap(*tree_message_):octomap_msgs::fullMsgToMap(*tree_message_));
        auto typed=dynamic_cast<octomap::OcTree*>(raw.get());
        if(!typed){invalid("unsupported_octree_type");return;}
        raw.release();tree_.reset(typed);decoded_tree_stamp_=tree_message_->header.stamp;
      }
      if(std::abs(tree_->getResolution()-map_->info.resolution)>1e-6){invalid("map_tree_resolution_mismatch");return;}
      auto pose=lookup(map_frame_,base_frame_,map_->header.stamp).getOrigin();
      std::vector<lite2_height::Leaf> leaves;
      for(auto it=tree_->begin_leafs();it!=tree_->end_leafs();++it) {
        double half=it.getSize()*.5;
        if(std::abs(it.getX()-pose.x())<=settings_.patch_radius+half&&
           std::abs(it.getY()-pose.y())<=settings_.patch_radius+half)
          leaves.push_back({it.getX(),it.getY(),it.getZ(),it.getSize(),tree_->isNodeOccupied(*it)});
      }
      lite2_height::Geometry geometry{int(map_->info.width),int(map_->info.height),map_->info.resolution,
        map_->info.origin.position.x,map_->info.origin.position.y};
      auto projected=lite2_height::project(geometry,map_->data,leaves,floor_,{pose.x(),pose.y(),pose.z()},settings_);
      publish_heights(map_->header,geometry,projected);
      auto message=*map_;message.data.swap(projected.cells);
      message.info.origin.orientation.x=message.info.origin.orientation.y=message.info.origin.orientation.z=0;
      message.info.origin.orientation.w=1.;map_pub_.publish(message);
      status("valid","observed_free_and_body_height_occupied_projection");
      ROS_INFO_THROTTLE(5.,"height navigation floor=%.3f top=%.3f free=%d occupied=%d unknown=%d overhead=%d",
        floor_.z(pose.x(),pose.y()),floor_.z(pose.x(),pose.y())+settings_.robot_height_upper+settings_.vertical_margin,
        projected.known_free,projected.occupied,projected.unknown,projected.overhead_leaves);
    } catch(const tf2::TransformException&) {invalid("exact_time_tf_unavailable");}
      catch(const std::exception&) {invalid("projection_input_invalid");}
  }
 public:
  HeightNavigationNode():private_("~"),listener_(tf_) {
    private_.param("robot_height_upper_m",settings_.robot_height_upper,.50);
    private_.param("vertical_margin_m",settings_.vertical_margin,.20);
    private_.param("patch_radius_m",settings_.patch_radius,1.5);
    private_.param("max_floor_age_s",max_floor_age_,.8);
    private_.param("max_map_age_s",max_map_age_,8.);
    map_pub_=nh_.advertise<nav_msgs::OccupancyGrid>("/airace/navigation_map",1,true);
    height_pub_=nh_.advertise<sensor_msgs::PointCloud2>("/airace/height_map",1,true);
    status_pub_=nh_.advertise<std_msgs::String>("/airace/navigation_map_status",1,true);
    map_sub_=nh_.subscribe<nav_msgs::OccupancyGrid>("/projected_map",1,[this](const nav_msgs::OccupancyGrid::ConstPtr& m){
      pending_maps_.push_back(m);
      if(pending_maps_.size()>4)pending_maps_.pop_front();
      pair_inputs();
    });
    tree_sub_=nh_.subscribe<octomap_msgs::Octomap>("/octomap_full",1,[this](const octomap_msgs::Octomap::ConstPtr& m){
      pending_trees_.push_back(m);
      if(pending_trees_.size()>4)pending_trees_.pop_front();
      pair_inputs();
    });
    cloud_sub_=nh_.subscribe<sensor_msgs::PointCloud2>("/rslidar_points",1,[this](const sensor_msgs::PointCloud2::ConstPtr& m){
      cloud_=m;clouds_.push_back(m);while(clouds_.size()>12)clouds_.pop_front();});
    timer_=nh_.createTimer(ros::Duration(.2),&HeightNavigationNode::tick,this);
  }
};
int main(int argc,char** argv){ros::init(argc,argv,"airace_navigation_height");HeightNavigationNode node;ros::spin();}
