// Simulated omnidirectional voxel sensor. Global truth stays in this node.
#include "hw9/grid.hpp"
#include <nav_msgs/Odometry.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
using namespace hw9;
using Cloud = sensor_msgs::PointCloud2;
struct Visibility {
  Sensor scene;
  double range = 5;
  bool loaded = false, located = false;
  V position = V::Zero();
  ros::Time stamp;
  ros::Publisher vis, local, cells;
  ros::Subscriber global, odom;
  ros::Timer timer;
  Visibility(ros::NodeHandle &nh, const Sensor &s) : scene(s) {
    double hz = 10;
    nh.param("sensing_horizon", range, 5.);
    nh.param("sensing_rate", hz, 10.);
    if (!(hz > 0 && range > 0 && range < 1e3))
      throw std::invalid_argument("Invalid sensing configuration");
    vis = nh.advertise<Cloud>("global_map_vis", 1, true);
    local = nh.advertise<Cloud>("local_pointcloud", 1);
    cells = nh.advertise<Cloud>("observations", 1);
    global = nh.subscribe("global_map", 1, &Visibility::load, this);
    odom = nh.subscribe("odometry", 1, &Visibility::locate, this);
    timer = nh.createTimer(ros::Duration(1. / hz), &Visibility::render, this);
  }
  void locate(const nav_msgs::Odometry &msg) {
    const auto &p = msg.pose.pose.position;
    position = V(p.x, p.y, p.z);
    stamp = msg.header.stamp;
    located = scene.inside(scene.index(position));
  }
  void load(const Cloud &msg) {
    if (loaded)
      return;
    pcl::PointCloud<pcl::PointXYZ> points;
    pcl::fromROSMsg(msg, points);
    for (const auto &p : points.points)
      scene.obstacle(V(p.x, p.y, p.z));
    loaded = true;
    vis.publish(msg);
  }
  void render(const ros::TimerEvent &) {
    if (!loaded || !located || (ros::Time::now() - stamp).toSec() > .25)
      return;
    pcl::PointCloud<pcl::PointXYZI> seen;
    pcl::PointCloud<pcl::PointXYZ> hits;
    scene.scan(position, range, [&](int k, bool occupied) {
      V p = scene.center(scene.idx(k));
      pcl::PointXYZI q;
      q.x = p.x();
      q.y = p.y();
      q.z = p.z();
      q.intensity = occupied ? 1.f : 0.f;
      seen.push_back(q);
      if (occupied)
        hits.push_back(pcl::PointXYZ(q.x, q.y, q.z));
    });
    Cloud obs, vis_hits;
    pcl::toROSMsg(seen, obs);
    pcl::toROSMsg(hits, vis_hits);
    obs.header.frame_id = "world";
    obs.header.stamp = stamp;
    vis_hits.header = obs.header;
    cells.publish(obs);
    local.publish(vis_hits);
  }
};
int main(int argc, char **argv) {
  ros::init(argc, argv, "hw9_sensor");
  ros::NodeHandle nh("~");
  double x = 30, y = 30, z = 4, r = .2;
  nh.param("map/x_size", x, 30.);
  nh.param("map/y_size", y, 30.);
  nh.param("map/z_size", z, 4.);
  nh.param("map/resolution", r, .2);
  Visibility node(nh, Sensor(x, y, z, r));
  ros::spin();
  return 0;
}
