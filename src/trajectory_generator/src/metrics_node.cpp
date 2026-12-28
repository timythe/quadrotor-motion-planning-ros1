// Independent observer only. No data from this node enter the planner.
#include "hw9/grid.hpp"
#include <fstream>
#include <geometry_msgs/PointStamped.h>
#include <iomanip>
#include <map>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl_conversions/pcl_conversions.h>
#include <quadrotor_msgs/PositionCommand.h>
#include <ros/ros.h>
#include <sensor_msgs/PointCloud2.h>
#include <sstream>
#include <std_msgs/Float64.h>
#include <std_msgs/String.h>
using namespace hw9;
namespace {
template <class Point> V xyz(const Point &p) {
  return V(p.x, p.y, p.z);
}
struct Metrics {
  Map truth;
  bool ready = false, busy = false, have = false;
  std::string name, last = "WAIT";
  int seed = 0, run = 0, matched = 0, samples = 0, padded = 0, hits = 0, stops = 0;
  V dest = V::Zero(), prev = V::Zero();
  std::map<double, V> od, ref;
  std::vector<double> times;
  double begin = 0, dist = 0, err2 = 0, vmax = 0, cmdv = 0, cmda = 0, settle = -1;
  ros::Subscriber s1, s2, s3, s4, s5, s6, s7;
  ros::Timer timer;
  std::ofstream out;
  Metrics(ros::NodeHandle &n, const Grid &g, int pad) : truth(g, pad) {
    std::string file;
    n.param("file", file, std::string("/tmp/hw9_metrics.csv"));
    n.param("variant", name, std::string("rolling"));
    n.param("seed", seed, 7);
    std::ifstream old(file.c_str());
    bool empty = !old || old.peek() == EOF;
    old.close();
    out.open(file.c_str(), std::ios::app);
    if (!out)
      throw std::runtime_error("Cannot open metrics file");
    if (empty)
      out << "start_s,variant,seed,run,event,last_status,goal_x,goal_y,goal_z,elapsed_s,path_m,"
             "goal_error_m,plan_calls,p95_ms,mean_ms,backup_events,odom_vmax,cmd_vmax,cmd_amax,"
             "matched,rmse_m,truth_samples,hit_samples,inflated_samples"
          << std::endl;
    s1 = n.subscribe("/waypoint_generator/waypoints", 4, &Metrics::goal, this);
    s2 = n.subscribe("/visual_slam/odom", 100, &Metrics::odom, this);
    s3 = n.subscribe("/traj_server/position_command", 100, &Metrics::command, this);
    s4 = n.subscribe("/trajectory_generator_node/plan_ms", 50, &Metrics::timing, this);
    s5 = n.subscribe("/trajectory_generator_node/status", 50, &Metrics::status, this);
    s6 = n.subscribe("/random_complex/global_map", 1, &Metrics::load, this);
    s7 = n.subscribe("/clicked_point", 10, &Metrics::click, this);
    timer = n.createTimer(ros::Duration(1), &Metrics::tick, this);
  }
  ~Metrics() {
    if (busy)
      write("SHUTDOWN");
  }
  void click(const geometry_msgs::PointStamped &p) {
    I i = truth.index(xyz(p.point));
    if (truth.inside(i))
      truth.observe(truth.id(i), true);
  }
  void load(const sensor_msgs::PointCloud2 &msg) {
    if (ready)
      return;
    pcl::PointCloud<pcl::PointXYZ> cloud;
    pcl::fromROSMsg(msg, cloud);
    for (const auto &p : cloud.points) {
      I i = truth.index(xyz(p));
      if (truth.inside(i))
        truth.observe(truth.id(i), true);
    }
    ready = true;
  }
  void goal(const nav_msgs::Path &p) {
    if (p.poses.empty())
      return;
    if (busy)
      write("REPLACED");
    ++run;
    busy = true;
    have = false;
    last = "WAIT";
    dest = xyz(p.poses[0].pose.position);
    begin = ros::Time::now().toSec();
    dist = err2 = vmax = cmdv = cmda = 0;
    settle = -1;
    samples = matched = padded = hits = stops = 0;
    od.clear();
    ref.clear();
    times.clear();
  }
  void timing(const std_msgs::Float64 &msg) {
    if (busy)
      times.push_back(msg.data);
  }
  void status(const std_msgs::String &msg) {
    if (!busy)
      return;
    last = msg.data;
    if (last.find("BACKUP ") == 0 || last.find("BRAKING ") == 0)
      stops++;
    if (last.find("HOLD ") == 0 || last.find("FAULT ") == 0) {
      write("STOPPED");
      busy = false;
    }
  }
  // Both messages share the exact odometry stamp. Arrival order is arbitrary.
  void match(double t) {
    if (od.count(t) && ref.count(t)) {
      err2 += (od[t] - ref[t]).squaredNorm();
      matched++;
      od.erase(t);
      ref.erase(t);
    }
    if (od.size() > 300)
      od.erase(od.begin());
    if (ref.size() > 300)
      ref.erase(ref.begin());
  }
  void command(const quadrotor_msgs::PositionCommand &c) {
    if (!busy)
      return;
    double t = c.header.stamp.toSec();
    if (t < begin)
      return;
    ref[t] = xyz(c.position);
    match(t);
    cmdv = std::max(cmdv, xyz(c.velocity).norm());
    cmda = std::max(cmda, xyz(c.acceleration).norm());
  }
  void odom(const nav_msgs::Odometry &msg) {
    if (!busy)
      return;
    double t = msg.header.stamp.toSec();
    if (t < begin)
      return;
    V p = xyz(msg.pose.pose.position);
    double v = xyz(msg.twist.twist.linear).norm();
    if (have)
      dist += (p - prev).norm();
    have = true;
    prev = p;
    vmax = std::max(vmax, v);
    od[t] = p;
    match(t);
    if (ready) {
      I i = truth.index(p);
      samples++;
      if (truth.at(i) == OCC)
        hits++;
      if (truth.wall(i))
        padded++;
    }
    if ((p - dest).norm() < .18 && v < .18) {
      if (settle < 0)
        settle = t;
      if (t - settle > .3) {
        write("ARRIVED");
        busy = false;
      }
    } else
      settle = -1;
  }
  void tick(const ros::TimerEvent &) {
    if (!busy)
      return;
    if (ros::Time::now().toSec() - begin > 90) {
      write("TIMEOUT");
      busy = false;
    } else
      write("RUNNING");
  }
  void write(std::string event) {
    std::vector<double> ts = times;
    std::sort(ts.begin(), ts.end());
    double mean = 0;
    for (double x : ts)
      mean += x;
    double p95 = ts.empty() ? -1 : ts[size_t(std::ceil(.95 * ts.size())) - 1];
    out << std::fixed << std::setprecision(6) << begin << ',' << name << ',' << seed << ',' << run
        << ',' << event << ',' << last << ',' << dest.x() << ',' << dest.y() << ',' << dest.z()
        << ',' << ros::Time::now().toSec() - begin << ',' << dist << ','
        << (have ? (dest - prev).norm() : -1) << ',' << ts.size() << ',' << p95 << ','
        << (ts.empty() ? -1 : mean / ts.size()) << ',' << stops << ',' << vmax << ',' << cmdv << ','
        << cmda << ',' << matched << ',' << (matched ? std::sqrt(err2 / matched) : -1) << ','
        << samples << ',' << (samples ? hits : -1) << ',' << (samples ? padded : -1) << std::endl;
    if (event != "RUNNING")
      ROS_INFO("[HW9 metrics] %s, calls=%zu, p95=%.2f ms", event.c_str(), ts.size(), p95);
  }
};
} // namespace
int main(int argc, char **argv) {
  ros::init(argc, argv, "hw9_metrics");
  ros::NodeHandle n("~");
  double x = 30, y = 30, z = 4, r = .2;
  int pad = 1;
  n.param("map/x_size", x, 30.);
  n.param("map/y_size", y, 30.);
  n.param("map/z_size", z, 4.);
  n.param("map/resolution", r, .2);
  n.param("map/padding_cells", pad, 1);
  Metrics node(n, Grid(x, y, z, r), pad);
  ros::spin();
  return 0;
}
