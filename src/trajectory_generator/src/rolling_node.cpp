// ROS adapter. All planning and supervisory decisions live in the portable core.
#include "hw9/rolling.hpp"
#include <geometry_msgs/PointStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <quadrotor_msgs/PolynomialTrajectory.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sstream>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
#include <visualization_msgs/Marker.h>
namespace {
using namespace hw9;
using Message = quadrotor_msgs::PolynomialTrajectory;
using Marker = visualization_msgs::Marker;
geometry_msgs::Point point(V p) {
  geometry_msgs::Point t;
  t.x = p.x();
  t.y = p.y();
  t.z = p.z();
  return t;
}
struct RollingNode {
  Map map;
  Supervisor ctrl;
  State measured;
  ros::Time odomStamp, cloudStamp;
  bool located = false, seen = false;
  int id = 0, attempts = 0, failAt = -1;
  double timeout = .45;
  ros::Publisher cmd, pathPub, trajPub, frontPub, statsPub, status, timing;
  ros::Subscriber cloudSub, goalSub, odomSub, obstacleSub;
  ros::Timer timer;
  RollingNode(ros::NodeHandle &nh, const Grid &geom, int pad) : map(geom, pad) {
    std::string mode;
    nh.param("local/mode", mode, std::string("kino"));
    if (mode != "rolling" && mode != "kino")
      throw std::invalid_argument("Expected mode:=kino, mode:=rolling or mode:=baseline");
    auto &k = ctrl.kino;
    k.enabled = mode == "kino";
    nh.param("kino/dt", k.dt, .45);
    nh.param("kino/dv", k.dv, .4);
    nh.param("kino/rho", k.rho, 4.);
    nh.param("kino/shot_range", k.shotRange, 2.4);
    nh.param("kino/max_expanded", k.maxExpanded, 600);
    if (k.enabled && !k.valid())
      throw std::invalid_argument("Invalid Kinodynamic A* settings");
    ROS_INFO("[HW9] mode=%s", mode.c_str());
    Limits &l = ctrl.lim;
    nh.param("planning/vel", l.v, 3.);
    nh.param("planning/acc", l.a, 2.);
    nh.param("local/horizon", l.horizon, 3.6);
    nh.param("local/period", l.period, .48);
    nh.param("local/lead", l.lead, .13);
    nh.param("local/timeout", timeout, .45);
    nh.param("local/unknown_cost", l.unknown, .25);
    nh.param("test/fail_at", failAt, -1);
    if (!(l.v > 0 && l.a > 0 && l.horizon >= 2 * geom.res && l.lead > .01 && l.period > l.lead &&
          l.unknown >= 0 && timeout > l.lead))
      throw std::invalid_argument("Invalid planning limits");
    cmd = nh.advertise<Message>("trajectory", 4);
    pathPub = nh.advertise<Marker>("vis_path", 8, true);
    trajPub = nh.advertise<Marker>("vis_trajectory", 8, true);
    if (k.enabled) {
      frontPub = nh.advertise<Marker>("vis_kino", 4, true);
      statsPub = nh.advertise<std_msgs::String>("kino_stats", 10, true);
    }
    status = nh.advertise<std_msgs::String>("status", 10, true);
    timing = nh.advertise<std_msgs::Float64>("plan_ms", 10);
    odomSub = nh.subscribe("odom", 1, &RollingNode::locate, this);
    cloudSub = nh.subscribe("observations", 1, &RollingNode::cloud, this);
    goalSub = nh.subscribe("waypoints", 1, &RollingNode::goal, this);
    obstacleSub = nh.subscribe("/clicked_point", 5, &RollingNode::inject, this);
    timer = nh.createTimer(ros::Duration(.02), &RollingNode::step, this);
  }
  void locate(const nav_msgs::Odometry &od) {
    auto &p = od.pose.pose.position;
    auto &v = od.twist.twist.linear;
    measured = State(V(p.x, p.y, p.z), V(v.x, v.y, v.z));
    odomStamp = od.header.stamp;
    located = measured.p.allFinite() && measured.v.allFinite();
  }
  void cloud(const sensor_msgs::PointCloud2 &msg) {
    if (msg.header.frame_id != "world" || msg.header.stamp < cloudStamp)
      return;
    pcl::PointCloud<pcl::PointXYZI> scan;
    pcl::fromROSMsg(msg, scan);
    if (scan.points.empty())
      return;
    for (const auto &p : scan.points) {
      I i = map.index(V(p.x, p.y, p.z));
      if (map.inside(i))
        map.observe(map.id(i), p.intensity > .5);
    }
    cloudStamp = msg.header.stamp;
    seen = true;
  }
  void goal(const nav_msgs::Path &path) {
    if (path.poses.empty())
      return;
    auto &p = path.poses.front().pose.position;
    V g(p.x, p.y, p.z);
    if (!g.allFinite())
      return;
    ctrl.target(g);
    attempts = 0;
  }
  // Static test injection updates the planner map, not the simulator's world.
  void inject(const geometry_msgs::PointStamped &msg) {
    auto &p = msg.point;
    I i = map.index(V(p.x, p.y, p.z));
    if (map.inside(i))
      map.observe(map.id(i), true);
  }
  void command(ros::Time stamp, bool abort) {
    Message msg;
    msg.header.stamp = stamp;
    msg.header.frame_id = "world";
    msg.trajectory_id = ++id;
    msg.action = abort ? Message::ACTION_ABORT : Message::ACTION_ADD;
    msg.num_order = 7;
    msg.num_segment = ctrl.active.size();
    msg.mag_coeff = 1.;
    for (auto &p : ctrl.active) {
      for (auto &c : p.power()) {
        msg.coef_x.push_back(c.x());
        msg.coef_y.push_back(c.y());
        msg.coef_z.push_back(c.z());
      }
      msg.time.push_back(p.t);
      msg.order.push_back(7);
    }
    cmd.publish(msg);
  }
  // Yellow guide, pink search result, blue executable curve, green boxes, orange fallback.
  void display(ros::Time now) {
    Marker m;
    m.header.frame_id = "world";
    m.header.stamp = now;
    m.pose.orientation.w = 1;
    m.ns = "traj_node/path";
    m.id = 0;
    m.type = Marker::LINE_STRIP;
    m.scale.x = .045;
    m.color.r = 1;
    m.color.g = .76;
    m.color.a = .9;
    const bool nominal = ctrl.mode == TRACK || ctrl.mode == FINISH;
    for (const auto &p : ctrl.latest.guide)
      m.points.push_back(point(p));
    m.action = nominal ? Marker::ADD : Marker::DELETE;
    pathPub.publish(m);
    m.points.clear();
    if (ctrl.kino.enabled) {
      m.ns = "kino_front";
      m.color.r = 1;
      m.color.g = .04;
      m.color.b = .63;
      m.scale.x = .055;
      m.action = nominal && !ctrl.latest.front.empty() ? Marker::ADD : Marker::DELETE;
      if (nominal)
        for (const auto &p : ctrl.latest.front)
          for (int i = 0; i <= 30; i++)
            m.points.push_back(point(p.eval(i * p.t / 30.).p));
      frontPub.publish(m);
      m.points.clear();
    }
    m.ns = "traj_node/trajectory";
    m.scale.x = .075;
    m.color.r = nominal ? .05 : 1.;
    m.color.g = .48;
    m.color.b = nominal ? 1. : .04;
    m.action = ctrl.active.empty() ? Marker::DELETE : Marker::ADD;
    for (const auto &p : ctrl.active)
      for (int i = 0; i <= 50; i++)
        m.points.push_back(point(p.eval(i * p.t / 50.).p));
    trajPub.publish(m);
    m.points.clear();
    m.ns = "corridor";
    m.type = Marker::CUBE;
    m.color.r = .1;
    m.color.g = .95;
    m.color.b = .45;
    m.color.a = .12;
    for (int j = 0; j < 6; j++) {
      m.id = j;
      m.action = Marker::DELETE;
      if (nominal && j < int(ctrl.latest.route.boxes.size())) {
        auto &b = ctrl.latest.route.boxes[j];
        m.pose.position = point(.5 * (b.lo + b.hi));
        V size = b.hi - b.lo;
        m.scale.x = size.x();
        m.scale.y = size.y();
        m.scale.z = size.z();
        m.action = Marker::ADD;
      }
      pathPub.publish(m);
    }
  }
  void step(const ros::TimerEvent &) {
    if (!seen || !located || cmd.getNumSubscribers() == 0)
      return;
    ros::Time now = ros::Time::now();
    double lag = (now - cloudStamp).toSec(), odomLag = (now - odomStamp).toSec();
    bool fresh = lag >= -.02 && lag < timeout && odomLag >= -.02 && odomLag < .25;
    Event e = ctrl.tick(map, measured, now.toSec(), fresh, attempts + 1 == failAt);
    if (e.send || e.abort)
      command(now, e.abort);
    if (e.attempt) {
      attempts++;
      std_msgs::Float64 ms;
      ms.data = e.ms;
      timing.publish(ms);
      if (ctrl.kino.enabled) {
        const auto &k = ctrl.latest.kino;
        std::ostringstream log;
        log << "plan=" << attempts << " result=" << e.note << " searches=" << k.searches
            << " expanded=" << k.expanded << " generated=" << k.generated
            << " rejected=" << k.rejected << " primitives=" << k.primitives
            << " shot_attempts=" << k.shots << " search_ms=" << k.searchMs
            << " qp_calls=" << ctrl.latest.qpCalls << " plan_ms=" << e.ms;
        std_msgs::String info;
        info.data = log.str();
        statsPub.publish(info);
        ROS_INFO("[HW9] %s", info.data.c_str());
      }
    }
    if (!e.note.empty()) {
      std_msgs::String text;
      text.data = std::string(modeName(ctrl.mode)) + " " + e.note;
      status.publish(text);
      display(now);
      ROS_INFO("[HW9] %s  %.2f ms, %d cuts", text.data.c_str(), e.ms, ctrl.latest.cuts);
      if (e.abort)
        ROS_ERROR("[HW9] No validated braking maneuver. Aborting reference only.");
    }
  }
};
} // namespace
int main(int argc, char **argv) {
  ros::init(argc, argv, "hw9_rolling");
  ros::NodeHandle nh("~");
  double x = 30, y = 30, z = 4, r = .2;
  int pad = 1;
  nh.param("map/x_size", x, 30.);
  nh.param("map/y_size", y, 30.);
  nh.param("map/z_size", z, 4.);
  nh.param("map/resolution", r, .2);
  nh.param("map/padding_cells", pad, 1);
  RollingNode node(nh, hw9::Grid(x, y, z, r), pad);
  ros::spin();
  return 0;
}
