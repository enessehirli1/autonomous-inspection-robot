#!/usr/bin/env python3
"""
LanderPi Patrol Node — Phase 3.F (5-WP devriye + KKD trigger)
==============================================================

5-waypoint sonsuz devriye + WP4/WP5'te otomatik YOLO inspection trigger.

Layout v2 (factory_world_with_yolo_test.world ile uyumlu):
    WP1: ( +3.5, +3.0 ) — sağ üst, transit (dinamik yaw)
    WP2: ( +3.0, -3.0 ) — sağ alt, transit (dinamik yaw)
    WP3: ( -3.0, -3.0 ) — sol alt, transit (dinamik yaw)
    WP4: ( -1.0, +2.5 ) — KKD inspection: compliant billboard (yaw=+π/2)
    WP5: ( +1.0, +2.5 ) — KKD inspection: violation billboard (yaw=+π/2)

Mimari (Phase 3.F sequential goal pattern):
    - Her WP TEK-ELEMANLI FollowWaypoints goal'ü olarak ayrı gönderilir
    - Robot WP'ye ulaştığında _result_cb tetiklenir
    - inspection_yaw=None ise → direkt sonraki WP (transit, minimum bekleme)
    - inspection_yaw set ise → 1.5sn bekle → /yolo/inspection_trigger publish
                              → 1.5sn bekle → sonraki WP
    - 5 WP bitince cycle counter artar, yeniden WP1'den başlar (sonsuz loop)

YOLO Entegrasyonu:
    - Publisher: /yolo/inspection_trigger (std_msgs/String, payload = WP name)
    - yolo_detector_node bu trigger'ı alıp inference yapar
    - Sonuç /anomaly_report (JSON) ve /yolo/annotated_image olarak yayınlanır

Tez: Otonom Endüstriyel Denetim Robotu — Phase 3 (KKD entegrasyon)
"""

import math
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from nav2_msgs.action import FollowWaypoints
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import String


# Phase 3 5-WP layout v2 — WP1-WP3 statik baseline'dan, WP4-WP5 inspection
PATROL_WAYPOINTS = [
    {"name": "WP1",            "x":  3.5, "y":  3.0, "inspection_yaw": None},
    {"name": "WP2",            "x":  3.0, "y": -3.0, "inspection_yaw": None},
    {"name": "WP3",            "x": -3.0, "y": -3.0, "inspection_yaw": None},
    {"name": "WP4_compliant",  "x": -1.0, "y":  2.5, "inspection_yaw": 1.5708},
    {"name": "WP5_violation",  "x":  1.0, "y":  2.5, "inspection_yaw": 1.5708},
]

# Inspection WP'lerinde bekleme süreleri
PRE_TRIGGER_DELAY  = 1.5  # Kamera buffer yeni billboard ile dolsun
POST_TRIGGER_DELAY = 1.5  # YOLO inference + publish tamamlansın


class PatrolNode(Node):
    """
    Sonsuz 5-WP devriye orchestrator + KKD inspection trigger publisher.
    """

    def __init__(self):
        super().__init__('patrol_node')

        self.waypoints = PATROL_WAYPOINTS
        self.cycle_count = 0
        self.current_wp_idx = 0
        self._inspection_timer = None

        # ActionClient
        self._client = ActionClient(self, FollowWaypoints, 'follow_waypoints')

        # YOLO inspection trigger publisher
        self.trigger_pub = self.create_publisher(
            String, '/yolo/inspection_trigger', 10
        )

        self.get_logger().info(
            f'[PatrolNode] Started. {len(self.waypoints)} waypoints loaded (Phase 3.F: layout v2 + KKD trigger).'
        )
        self.get_logger().info('[PatrolNode] Waiting for /follow_waypoints action server...')

        if not self._client.wait_for_server(timeout_sec=30.0):
            self.get_logger().error(
                '[PatrolNode] Action server NOT available after 30s. Is Nav2 running?'
            )
            raise RuntimeError('waypoint_follower action server unavailable')

        self.get_logger().info(
            '[PatrolNode] Action server ready. Starting infinite patrol loop.'
        )

        # İlk cycle başlat
        self.cycle_count = 1
        self.current_wp_idx = 0
        self._send_next_waypoint()

    @staticmethod
    def _calculate_yaw(from_xy, to_xy):
        """from_xy noktasından to_xy yönüne bakacak yaw açısı (rad, ENU)."""
        return math.atan2(to_xy[1] - from_xy[1], to_xy[0] - from_xy[0])

    @staticmethod
    def _yaw_to_quaternion(yaw):
        return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))

    def _resolve_yaw(self, idx):
        """WP[idx] için yaw açısı: inspection_yaw varsa override, yoksa next-WP yönü."""
        wp = self.waypoints[idx]
        if wp.get("inspection_yaw") is not None:
            return wp["inspection_yaw"]
        # Dinamik mantık: bir sonraki WP'ye baksın
        n = len(self.waypoints)
        next_wp = self.waypoints[(idx + 1) % n]
        return self._calculate_yaw(
            (wp["x"], wp["y"]),
            (next_wp["x"], next_wp["y"])
        )

    def _build_pose_with_yaw(self, x, y, yaw):
        """PoseStamped oluştur, verilen yaw açısı ile."""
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
        """Bir sonraki WP'yi tek-elemanlı goal olarak gönder. Cycle bittiyse yeniden başlat."""
        if self.current_wp_idx >= len(self.waypoints):
            # Cycle tamamlandı
            self.get_logger().info(
                f'<<< [Cycle {self.cycle_count}] COMPLETE — all {len(self.waypoints)} waypoints reached'
            )
            self.cycle_count += 1
            self.current_wp_idx = 0

        wp = self.waypoints[self.current_wp_idx]
        yaw = self._resolve_yaw(self.current_wp_idx)
        pose = self._build_pose_with_yaw(wp["x"], wp["y"], yaw)

        goal_msg = FollowWaypoints.Goal()
        goal_msg.poses = [pose]

        is_inspection = wp.get("inspection_yaw") is not None
        tag = "INSPECT" if is_inspection else "TRANSIT"

        self.get_logger().info(
            f'>>> [Cycle {self.cycle_count}] WP {self.current_wp_idx + 1}/{len(self.waypoints)} '
            f'[{tag}] {wp["name"]} ({wp["x"]:+.2f}, {wp["y"]:+.2f}) yaw={yaw:.3f}'
        )

        future = self._client.send_goal_async(goal_msg)
        future.add_done_callback(self._goal_response_cb)

    def _goal_response_cb(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error(
                f'[Cycle {self.cycle_count}] WP {self.current_wp_idx + 1} goal REJECTED — retrying in 5s'
            )
            self.create_timer(5.0, self._retry_current_wp)
            return

        result_future = goal_handle.get_result_async()
        result_future.add_done_callback(self._result_cb)

    def _result_cb(self, future):
        """Robot WP'ye ulaştı. Inspection ise trigger sekansı, değilse direkt sonraki."""
        try:
            result = future.result().result
            missed = list(result.missed_waypoints)
        except Exception as e:
            self.get_logger().error(
                f'[Cycle {self.cycle_count}] Result fetch failed: {e} — retrying'
            )
            self.create_timer(5.0, self._retry_current_wp)
            return

        wp = self.waypoints[self.current_wp_idx]

        if missed:
            self.get_logger().warning(
                f'    [Cycle {self.cycle_count}] {wp["name"]} MISSED ({missed}) — skipping to next'
            )
            self.current_wp_idx += 1
            self._send_next_waypoint()
            return

        is_inspection = wp.get("inspection_yaw") is not None
        if is_inspection:
            self.get_logger().info(
                f'    [Cycle {self.cycle_count}] {wp["name"]} REACHED — pre-trigger wait {PRE_TRIGGER_DELAY}s...'
            )
            self._inspection_timer = self.create_timer(
                PRE_TRIGGER_DELAY,
                self._fire_trigger,
            )
        else:
            self.get_logger().info(
                f'    [Cycle {self.cycle_count}] {wp["name"]} REACHED (transit) — next'
            )
            self.current_wp_idx += 1
            self._send_next_waypoint()

    def _fire_trigger(self):
        """Pre-delay bitti — /yolo/inspection_trigger publish et."""
        if self._inspection_timer is not None:
            self._inspection_timer.cancel()
            self._inspection_timer = None

        wp = self.waypoints[self.current_wp_idx]

        trigger_msg = String()
        trigger_msg.data = wp["name"]
        self.trigger_pub.publish(trigger_msg)

        self.get_logger().info(
            f'    [Cycle {self.cycle_count}] >>> /yolo/inspection_trigger published: "{wp["name"]}"'
        )
        self.get_logger().info(
            f'    [Cycle {self.cycle_count}] post-trigger wait {POST_TRIGGER_DELAY}s for YOLO inference...'
        )

        self._inspection_timer = self.create_timer(
            POST_TRIGGER_DELAY,
            self._advance_to_next_wp,
        )

    def _advance_to_next_wp(self):
        """Post-delay bitti — sonraki WP'ye geç."""
        if self._inspection_timer is not None:
            self._inspection_timer.cancel()
            self._inspection_timer = None

        wp = self.waypoints[self.current_wp_idx]
        self.get_logger().info(
            f'    [Cycle {self.cycle_count}] {wp["name"]} inspection complete.'
        )

        self.current_wp_idx += 1
        self._send_next_waypoint()

    def _retry_current_wp(self):
        """Failure sonrası mevcut WP'yi tekrar dene."""
        self.get_logger().info(
            f'[Cycle {self.cycle_count}] Retrying WP {self.current_wp_idx + 1}...'
        )
        self._send_next_waypoint()


def main(args=None):
    rclpy.init(args=args)
    node = None
    try:
        node = PatrolNode()
        rclpy.spin(node)
    except KeyboardInterrupt:
        if node is not None:
            node.get_logger().info(
                f'[PatrolNode] Stopped by user. Total cycles completed: {node.cycle_count - 1}'
            )
    except RuntimeError as e:
        print(f'[PatrolNode] Fatal error: {e}')
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
