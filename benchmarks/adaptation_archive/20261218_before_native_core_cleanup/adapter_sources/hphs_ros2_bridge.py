#!/usr/bin/env python3
"""HPHS has native completion but no return phase in the locked version."""
import argparse
import rclpy
from fael_ros2_bridge import Bridge


def main():
    p=argparse.ArgumentParser();p.add_argument('--output',required=True);args,ros=p.parse_known_args()
    rclpy.init(args=ros);node=Bridge(args.output,method='HPHS')
    try:rclpy.spin(node)
    finally:
        node.sock.close();node.log.close();node.destroy_node()
        if rclpy.ok():rclpy.shutdown()


if __name__=='__main__':main()
