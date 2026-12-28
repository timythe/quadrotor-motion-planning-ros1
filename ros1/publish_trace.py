#!/usr/bin/env python
"""Loop a C++ trace in RViz using standard ROS 1 visualization messages only."""
from __future__ import division
import json
import sys
import time

import rosgraph
import rospy
from geometry_msgs.msg import Point
from visualization_msgs.msg import Marker, MarkerArray


def marker(i, kind, rgb, width, alpha=1.):
    """Create a world-frame marker without requiring a TF tree."""
    item = Marker()
    item.header.frame_id = "world"
    item.ns, item.id, item.type = "replay", i, kind
    item.pose.orientation.w = 1.
    item.color.r, item.color.g, item.color.b = rgb
    item.color.a = alpha
    item.scale.x = item.scale.y = item.scale.z = width
    return item


def cubes(keys):
    """Decode voxels on the z=1.5 m slice."""
    return [Point((k//150)*.2-14.9, (k%150)*.2-14.9, 1.5) for k in sorted(keys)]


def display(data, f, known, trail):
    """Build a frame of map, path, trajectory, corridor and progress markers."""
    out = MarkerArray()
    hidden = marker(0, Marker.CUBE_LIST, (.34, .43, .54), .194, .45)
    hidden.points = cubes(set(data["walls"])-known)
    walls = marker(1, Marker.CUBE_LIST, (1., .43, .32), .2)
    walls.points = cubes(known)
    out.markers.extend([hidden, walls])
    for i, path, color, w in [(2, f["guide"], (1., .78, .36), .05),
                              (3, f["plan"], (1., 1., 1.), .11),
                              (4, trail, (.26, .82, 1.), .085)]:
        m = marker(i, Marker.LINE_STRIP, color, w)
        m.points = [Point(*p) for p in path]
        if len(path)<2:
            m.action = Marker.DELETE
        out.markers.append(m)
    for i, p, color in [(5, data["goal"], (1., .78, .36)), (6, f["p"], (.27, .85, 1.))]:
        m = marker(i, Marker.SPHERE, color, .43)
        m.pose.position = Point(*p)
        out.markers.append(m)
    for i in range(6):
        m = marker(10+i, Marker.CUBE, (.3, 1., .64), 1., .22)
        if i >= len(f["boxes"]):
            m.action = Marker.DELETE
        else:
            lo, hi = f["boxes"][i]
            m.pose.position = Point(*[(a+b)/2 for a, b in zip(lo,hi)])
            m.scale.x, m.scale.y, m.scale.z = [b-a for a, b in zip(lo,hi)]
        out.markers.append(m)
    label = marker(20, Marker.TEXT_VIEW_FACING, (.91, .97, 1.), .54)
    label.pose.position = Point(-2, 5, 2)
    label.text = "IDEAL REPLAY  /  %s  /  %.1f s  /  %s  /  %.2f m/s" % (
        data["mode"], f["t"], f["state"], f["v"])
    out.markers.append(label)
    for m in out.markers:
        if m.type == Marker.CUBE_LIST and not m.points:
            m.action = Marker.DELETE
    return out


def main():
    """Wait for roslaunch, then send a visualization-only loop."""
    with open(sys.argv[1]) as fp:
        data = json.load(fp)
    deadline = time.time()+45
    while not rosgraph.is_master_online():
        if time.time() > deadline:
            raise RuntimeError("ROS master did not start")
        time.sleep(.2)
    rospy.init_node("quadrotor_trace_player", anonymous=True)
    pub = rospy.Publisher("/planner_replay/markers", MarkerArray, queue_size=1, latch=True)
    while not rospy.is_shutdown():
        seen, trail = set(), []
        for frame in data["frames"]:
            while not pub.get_num_connections() and not rospy.is_shutdown():
                time.sleep(.2)
            if rospy.is_shutdown():
                return
            seen.update(frame["hits"])
            trail.append(frame["p"])
            pub.publish(display(data, frame, seen, trail))
            time.sleep(.1)
        time.sleep(1.)


if __name__ == "__main__":
    main()
