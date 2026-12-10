#!/usr/bin/env python3
"""
actor_collision_publisher.py — Phase 2C dynamic scenario (Job #2)

Synchronizes an invisible cylinder model with the walking_worker actor.
The cylinder provides LiDAR-visible collision geometry that the SDF <actor>
element lacks in Gazebo Classic 11 (known limitation: actor collision is
attached to animation root frame, not world frame).

Trajectory (matches factory_world_with_actor.world <actor> waypoints):
    t=0.0:   y=-2.5  (north end, A1)
    t=6.7:   y=-3.5  (south end, A2)
    t=7.2:   y=-3.5  (180° turn at A2)
    t=13.9:  y=-2.5  (north end, A1)
    t=14.5:  y=-2.5  (180° turn at A1)
    Loop period: 14.5 s
    Effective walking speed: 0.15 m/s (well below robot lateral max 0.20 m/s)

X-coordinate fixed at -1.7.
Z=0 to align cylinder with LiDAR ray-cast plane (z_lidar = 0.039 m).

Uses `gz topic -p /gazebo/default/pose/modify` for fast, async pose update.
Subprocess returns immediately (no timeout issues observed with `gz model -p`).
"""
import subprocess
import rclpy
from rclpy.node import Node


class ActorCollisionPublisher(Node):
    def __init__(self):
        super().__init__('actor_collision_publisher')

        # Parameters
        self.declare_parameter('model_name', 'actor_collision_proxy')
        self.declare_parameter('x_fixed', -1.7)
        self.declare_parameter('y_north', -2.5)
        self.declare_parameter('y_south', -3.5)
        self.declare_parameter('z_offset', 0.0)  # LiDAR plane alignment
        self.declare_parameter('loop_period_sec', 14.5)
        self.declare_parameter('update_hz', 10.0)

        self.model_name = self.get_parameter('model_name').value
        self.x_fixed = self.get_parameter('x_fixed').value
        self.y_north = self.get_parameter('y_north').value
        self.y_south = self.get_parameter('y_south').value
        self.z_offset = self.get_parameter('z_offset').value
        self.period = self.get_parameter('loop_period_sec').value
        self.update_hz = self.get_parameter('update_hz').value

        # Sim time sync with Gazebo
        self.set_parameters([rclpy.Parameter('use_sim_time', value=True)])

        self.warn_count = 0

        # Timer at 20Hz
        self.timer = self.create_timer(1.0 / self.update_hz, self.update_pose)

        self.get_logger().info(
            f'[ActorCollisionPublisher] Started. Model: {self.model_name}, '
            f'x={self.x_fixed}, y∈[{self.y_south}, {self.y_north}], '
            f'z={self.z_offset}, period={self.period}s, update={self.update_hz}Hz'
        )

    def compute_y(self, t):
        """Linear interpolation matching <actor> trajectory waypoints."""
        t = t % self.period

        if t <= 2.5:
            frac = t / 2.5
            return self.y_north + frac * (self.y_south - self.y_north)
        elif t <= 3.0:
            return self.y_south
        elif t <= 5.5:
            frac = (t - 3.0) / 2.5
            return self.y_south + frac * (self.y_north - self.y_south)
        else:
            return self.y_north

    def update_pose(self):
        # Use Gazebo sim_time directly — aligns with <actor> trajectory which
        # starts at sim_time=0 (auto_start, delay_start=0). This guarantees
        # phase-locked synchronization regardless of when this node is launched.
        now = self.get_clock().now()
        sim_time_sec = now.nanoseconds / 1e9
        y = self.compute_y(sim_time_sec)

        # gz topic -p /gazebo/default/pose/modify -m '...'
        msg = (
            f'name: "{self.model_name}" '
            f'position {{x: {self.x_fixed} y: {y} z: {self.z_offset}}} '
            f'orientation {{x: 0 y: 0 z: 0 w: 1}}'
        )

        try:
            result = subprocess.run(
                ['gz', 'topic', '-p', '/gazebo/default/pose/modify', '-m', msg],
                capture_output=True,
                text=True,
                timeout=2.0,
            )
            if result.returncode != 0:
                self.warn_count += 1
                if self.warn_count <= 5 or self.warn_count % 100 == 0:
                    self.get_logger().warning(
                        f'gz topic returned {result.returncode}: {result.stderr[:100]}'
                    )
        except subprocess.TimeoutExpired:
            self.warn_count += 1
            if self.warn_count <= 5 or self.warn_count % 100 == 0:
                self.get_logger().warning('gz topic command timed out')
        except FileNotFoundError:
            self.get_logger().error('gz command not found. Is Gazebo installed?')


def main(args=None):
    rclpy.init(args=args)
    node = ActorCollisionPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
