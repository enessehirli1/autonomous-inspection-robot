#!/usr/bin/env python3
"""
LanderPi Inspection-Only Patrol Node — Phase 3.E.7
====================================================

Mevcut patrol_node.py'ın hızlı test versiyonu + YOLO inspection_trigger hook.

State Machine:
    IDLE → NAV_TO_WP4 → INSPECT_WP4 → NAV_TO_WP5 → INSPECT_WP5 → DONE

Her INSPECT_WP* state'i:
    1. Robot WP'ye ulaştığında girilir (sequential goal pattern)
    2. 1.5 sn bekle (kamera buffer yeni billboard ile dolsun)
    3. /yolo/inspection_trigger publish ('WP4_compliant' veya 'WP5_violation')
    4. 1.5 sn daha bekle (yolo inference + publish'in tamamlanması için)
    5. Bir sonraki state'e geç

Kullanım:
    ros2 run landerpi_description patrol_node_inspection_only

Önkoşul:
    Gazebo + EKF + Nav2 + RViz açık, robot map frame'e localize
    yolo_detector_node çalışıyor (/yolo/inspection_trigger dinliyor)

Tez: Otonom Endüstriyel Denetim Robotu — Phase 3 (KKD entegrasyon)
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import FollowWaypoints
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


# Phase 3 inspection waypoints (patrol_node.py PATROL_WAYPOINTS ile uyumlu)
INSPECTION_WAYPOINTS = [
    {"name": "WP4_compliant", "x": -1.0, "y": 2.5, "inspection_yaw": 1.5708},
    {"name": "WP5_violation", "x":  1.0, "y": 2.5, "inspection_yaw": 1.5708},
]

# Frame buffer + inference için bekleme süresi (saniye)
PRE_TRIGGER_DELAY  = 1.5  # kamera yeni billboard'u görsün
POST_TRIGGER_DELAY = 1.5  # YOLO inference + publish bitsin


class InspectionOnlyNode(Node):
    """
    Sequential inspection patrol with auto-trigger.
    Her WP için ayrı goal gönderir → ulaşınca trigger publish → sonraki WP.
    """

    def __init__(self):
        super().__init__('patrol_node_inspection_only')

        self.waypoints = INSPECTION_WAYPOINTS
        self.current_wp_idx = 0  # 0..N-1, N = DONE
        self._inspection_timer = None

        # Action client
        self._client = ActionClient(self, FollowWaypoints, 'follow_waypoints')

        # Trigger publisher (yolo_detector_node dinler)
        self.trigger_pub = self.create_publisher(
            String, '/yolo/inspection_trigger', 10
        )

        self.get_logger().info(
            f'[InspectionOnly] Started. {len(self.waypoints)} inspection waypoints loaded.'
        )
        self.get_logger().info('[InspectionOnly] Waiting for /follow_waypoints action server...')

        if not self._client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error(
                '[InspectionOnly] Action server NOT available after 30s. Is Nav2 running?'
            )
            raise RuntimeError('waypoint_follower action server unavailable')

        self.get_logger().info(
            '[InspectionOnly] Action server ready. Starting sequential inspection.'
        )

        # İlk WP'ye doğru goal başlat
        self._send_next_waypoint()

    @staticmethod
    def _yaw_to_quaternion(yaw):
        return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))

    def _build_pose_with_yaw(self, x, y, yaw):
        qx, qy, qz, qw = self._yaw_to_quaternion(yaw)
        ps = PoseStamped()
        ps.header.frame_id = 'map'
        ps.pose.position.x = float(x)
        ps.pose.position.y = float(y)
        ps.pose.position.z = 0.0
        ps.pose.orientation.x = qx
        ps.pose.orientation.y = qy
        ps.pose.orientation.z = qz
        ps.pose.orientation.w = qw
        return ps

    def _send_next_waypoint(self):
        """Sequence'in bir sonraki WP'sini tek-elemanlı bir goal olarak gönder."""
        if self.current_wp_idx >= len(self.waypoints):
            self.get_logger().info(
                '<<< [InspectionOnly] All inspection waypoints completed. Idle. Ctrl+C to exit.'
            )
            return

        wp = self.waypoints[self.current_wp_idx]
        pose = self._build_pose_with_yaw(
            wp["x"], wp["y"], wp["inspection_yaw"]
        )

        goal_msg = FollowWaypoints.Goal()
        goal_msg.poses = [pose]  # Tek WP

        self.get_logger().info(
            f'>>> [InspectionOnly] Goal #{self.current_wp_idx + 1}/{len(self.waypoints)}: '
            f'{wp["name"]} ({wp["x"]:+.2f}, {wp["y"]:+.2f}) yaw={wp["inspection_yaw"]:.3f}'
        )

        future = self._client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(
                f'[InspectionOnly] Goal #{self.current_wp_idx + 1} REJECTED'
            )
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future):
        """Robot WP'ye ulaştı, action complete. Şimdi trigger sekansını başlat."""
        try:
            result = future.result().result
            missed = list(result.missed_waypoints)
        except Exception as e:
            self.get_logger().error(
                f'[InspectionOnly] Goal #{self.current_wp_idx + 1} result error: {e}'
            )
            self.current_wp_idx += 1
            self._send_next_waypoint()
            return

        wp = self.waypoints[self.current_wp_idx]

        if missed:
            self.get_logger().warning(
                f'    [InspectionOnly] {wp["name"]} ULAŞILAMADI (missed): {missed}'
            )
            self.current_wp_idx += 1
            self._send_next_waypoint()
            return

        self.get_logger().info(
            f'    [InspectionOnly] {wp["name"]} REACHED. Waiting {PRE_TRIGGER_DELAY}s for camera buffer...'
        )

        # 1.5 sn bekle, sonra trigger publish et
        self._inspection_timer = self.create_timer(
            PRE_TRIGGER_DELAY,
            self._fire_trigger,
        )

    def _fire_trigger(self):
        """Pre-delay bitti — trigger publish et, sonra post-delay başlat."""
        if self._inspection_timer is not None:
            self._inspection_timer.cancel()
            self._inspection_timer = None

        wp = self.waypoints[self.current_wp_idx]

        trigger_msg = String()
        trigger_msg.data = wp["name"]
        self.trigger_pub.publish(trigger_msg)

        self.get_logger().info(
            f'    [InspectionOnly] >>> /yolo/inspection_trigger published: "{wp["name"]}"'
        )
        self.get_logger().info(
            f'    [InspectionOnly] Waiting {POST_TRIGGER_DELAY}s for YOLO inference + publish...'
        )

        # POST_TRIGGER_DELAY sonra bir sonraki WP'ye geç
        self._inspection_timer = self.create_timer(
            POST_TRIGGER_DELAY,
            self._advance_to_next_wp,
        )

    def _advance_to_next_wp(self):
        """Post-delay bitti — bir sonraki WP'yi başlat."""
        if self._inspection_timer is not None:
            self._inspection_timer.cancel()
            self._inspection_timer = None

        wp = self.waypoints[self.current_wp_idx]
        self.get_logger().info(
            f'    [InspectionOnly] {wp["name"]} inspection complete.'
        )

        self.current_wp_idx += 1
        self._send_next_waypoint()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = InspectionOnlyNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().info(
                '[InspectionOnly] Stopped by user.'
            )
    except RuntimeError as e:
        print(f'[InspectionOnly] Fatal error: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
