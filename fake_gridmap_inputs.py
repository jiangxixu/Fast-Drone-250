
#!/usr/bin/env python3

import rospy
import numpy as np

from nav_msgs.msg import Odometry
from sensor_msgs.msg import Image


def create_odom(stamp):
    """模拟 VINS 原始里程计"""

    msg = Odometry()

    msg.header.stamp = stamp
    msg.header.frame_id = "world"
    msg.child_frame_id = "base_link"

    msg.pose.pose.position.x = 0.0
    msg.pose.pose.position.y = 0.3
    msg.pose.pose.position.z = 1.0

    msg.pose.pose.orientation.w = 1.0

    return msg


def create_depth_image(stamp, depth):
    """模拟 640x480 深度图"""

    msg = Image()

    msg.header.stamp = stamp
    msg.header.frame_id = "camera_depth_optical_frame"

    msg.height = 480
    msg.width = 640

    msg.encoding = "16UC1"
    msg.is_bigendian = 0
    msg.step = 640 * 2

    msg.data = depth.tobytes()

    return msg


def create_extrinsic():
    """模拟相机到机体的固定外参"""

    msg = Odometry()

    msg.header.stamp = rospy.Time.now()
    msg.header.frame_id = "body"
    msg.child_frame_id = "camera_depth_optical_frame"

    msg.pose.pose.orientation.w = 0.5
    msg.pose.pose.orientation.x = -0.5
    msg.pose.pose.orientation.y = 0.5
    msg.pose.pose.orientation.z = -0.5

    return msg


def main():

    rospy.init_node("fake_gridmap_inputs")

    odom_pub = rospy.Publisher(
        "/vins_fusion/imu_propagate",
        Odometry,
        queue_size=10
    )

    depth_pub = rospy.Publisher(
        "/camera/depth/image_rect_raw",
        Image,
        queue_size=10
    )

    extrinsic_pub = rospy.Publisher(
        "/vins_fusion/extrinsic",
        Odometry,
        queue_size=1,
        latch=True
    )

    # 模拟一面距离相机 3 米的平面墙
    depth = np.full(
        (480, 640),
        3000,
        dtype=np.uint16
    )

    rospy.sleep(1.0)

    # 发布一次固定外参
    extrinsic_pub.publish(create_extrinsic())

    rate = rospy.Rate(10)

    rospy.loginfo("Fake VINS and RealSense started.")

    while not rospy.is_shutdown():

        stamp = rospy.Time.now()

        # 同一时刻生成里程计和深度图
        odom = create_odom(stamp)
        image = create_depth_image(stamp, depth)

        odom_pub.publish(odom)
        depth_pub.publish(image)

        rate.sleep()


if __name__ == "__main__":
    main()
