#!/usr/bin/env python3
"""Optional visualization of the model's nominal plane, never a fitted surface."""
import math
import rclpy
from rclpy.node import Node
from visualization_msgs.msg import Marker


def main():
    rclpy.init();node=Node('nominal_ground_reference_marker')
    height=node.declare_parameter('support_height_m',0.).value
    if not math.isfinite(height) or height<=0: raise ValueError('Model support height is required')
    pub=node.create_publisher(Marker,'/perception/nominal_ground_reference',1)
    def publish():
        m=Marker();m.header.frame_id='base_link';m.header.stamp=node.get_clock().now().to_msg()
        m.ns='nominal_model_plane_no_tilt_compensation';m.id=0;m.type=Marker.CUBE
        m.pose.orientation.w=1.;m.pose.position.z=-height
        m.scale.x=4.;m.scale.y=4.;m.scale.z=.001
        m.color.r=.2;m.color.g=.6;m.color.b=1.;m.color.a=.18
        pub.publish(m)
    node.create_timer(.5,publish)
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node();rclpy.try_shutdown()


if __name__=='__main__':main()
