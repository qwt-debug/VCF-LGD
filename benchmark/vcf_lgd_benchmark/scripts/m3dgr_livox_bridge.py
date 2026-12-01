#!/usr/bin/env python
# -*- coding: utf-8 -*-
import rospy
from sensor_msgs.msg import PointCloud2, PointField
import sensor_msgs.point_cloud2 as pc2

try:
    from livox_ros_driver.msg import CustomMsg as CustomMsgV1, CustomPoint as CustomPointV1
except Exception:
    CustomMsgV1 = None
    CustomPointV1 = None

try:
    from livox_ros_driver2.msg import CustomMsg as CustomMsgV2
except Exception:
    CustomMsgV2 = None


def to_cloud(msg, fields_mode="xyzirtl"):
    header = msg.header
    fields = [
        PointField('x', 0, PointField.FLOAT32, 1),
        PointField('y', 4, PointField.FLOAT32, 1),
        PointField('z', 8, PointField.FLOAT32, 1),
    ]
    points = []
    if fields_mode == "xyz":
        for p in msg.points:
            points.append((p.x, p.y, p.z))
    else:
        fields.extend([
            PointField('intensity', 12, PointField.FLOAT32, 1),
            PointField('tag', 16, PointField.UINT8, 1),
            PointField('line', 17, PointField.UINT8, 1),
        ])
        for p in msg.points:
            points.append((p.x, p.y, p.z, float(p.reflectivity), int(p.tag), int(p.line)))
    return pc2.create_cloud(header, fields, points)


class Bridge(object):
    def __init__(self):
        topic_in = rospy.get_param("~input_topic")
        topic_out = rospy.get_param("~output_topic")
        msg_variant = rospy.get_param("~msg_variant", "v1")  # v1 or v2
        fields_mode = rospy.get_param("~fields_mode", "xyzirtl")
        self.pub = rospy.Publisher(topic_out, PointCloud2, queue_size=2)

        self.fields_mode = fields_mode
        relay_topic = rospy.get_param("~relay_v1_topic", "")
        self.relay_pub = None
        if relay_topic:
            if msg_variant != "v2" or CustomMsgV1 is None:
                raise RuntimeError("V2-to-V1 relay requires both Livox message packages")
            self.relay_pub = rospy.Publisher(relay_topic, CustomMsgV1, queue_size=2)
        if msg_variant == "v1":
            if CustomMsgV1 is None:
                raise RuntimeError("livox_ros_driver.msg.CustomMsg not available")
            self.sub = rospy.Subscriber(topic_in, CustomMsgV1, self.cb, queue_size=2)
        elif msg_variant == "v2":
            if CustomMsgV2 is None:
                raise RuntimeError("livox_ros_driver2.msg.CustomMsg not available")
            self.sub = rospy.Subscriber(topic_in, CustomMsgV2, self.cb, queue_size=2)
        else:
            raise ValueError("~msg_variant must be 'v1' or 'v2'")

        self.fields_mode = fields_mode
        rospy.loginfo("Livox bridge started: %s -> %s (%s)", topic_in, topic_out, msg_variant)

    def cb(self, msg):
        if self.relay_pub is not None:
            out = CustomMsgV1()
            out.header = msg.header
            out.timebase = msg.timebase
            out.point_num = msg.point_num
            out.lidar_id = msg.lidar_id
            out.rsvd = msg.rsvd
            out.points = [CustomPointV1(p.offset_time, p.x, p.y, p.z,
                                         p.reflectivity, p.tag, p.line) for p in msg.points]
            self.relay_pub.publish(out)
        cloud = to_cloud(msg, self.fields_mode)
        self.pub.publish(cloud)


def main():
    rospy.init_node("m3dgr_livox_bridge")
    Bridge()
    rospy.spin()


if __name__ == "__main__":
    main()
