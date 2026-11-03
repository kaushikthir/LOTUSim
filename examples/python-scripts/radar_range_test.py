"""
Radar range test: stationary commandos at known, realistic ranges.

    bluerov2_heavy_0 (carries the FMCW radar) in the centre
    range_100  100 m north
    range_200  200 m east
    range_400  400 m south
    range_600  600 m west

Use it for the V0 check (lit review Sec. 5.2): each commando should
appear at its range, and each doubling of range should cost about
12 dB (R^-4). It is also the scene for judging blob shape at range.
PPI bearings are relative to the ROV's bow, so the four targets sit
90 deg apart but the whole picture may be rotated.

Run from this folder with the simulator already running:

    python3 radar_range_test.py
"""

import rclpy

import radar_test_scene
from radar_test_scene import (
    SPAWN_LATITUDE,
    SPAWN_LONGITUDE,
    RadarTestScene,
    offset_geo_point,
    wait_for_action,
)
from lotusim_msgs.action import MASCmdArray
from lotusim_msgs.msg import MASCmd as MASCmdMsg


# (name, north [m], east [m])
TARGETS = [
    ("range_100", 100.0, 0.0),
    ("range_200", 0.0, 200.0),
    ("range_400", -400.0, 0.0),
    ("range_600", 0.0, -600.0),
]

PPI_DISPLAY_RANGE_M = 800.0

STATIONARY_PARAMS = """
<lotus_param>
    <waypoint_follower>
        <follower>
            <loop>false</loop>
        </follower>
    </waypoint_follower>
</lotus_param>
"""


class RadarRangeTest(RadarTestScene):
    def spawn_commandos(self):
        goal = MASCmdArray.Goal()

        for name, north_m, east_m in TARGETS:
            command = MASCmdMsg()
            command.cmd_type = MASCmdMsg.CREATE_CMD
            command.model_name = "commando"
            command.vessel_name = name
            command.geo_point = offset_geo_point(
                SPAWN_LATITUDE,
                SPAWN_LONGITUDE,
                north_m=north_m,
                east_m=east_m,
            )
            command.sdf_string = STATIONARY_PARAMS

            goal.cmd.append(command)

            range_m = (north_m**2 + east_m**2) ** 0.5
            self.get_logger().info(
                f"Prepared {name}: {range_m:.0f} m "
                f"(north {north_m:+.0f} m, east {east_m:+.0f} m)"
            )

        self.mas_array_action_client.wait_for_server()
        return self.mas_array_action_client.send_goal_async(goal)


def main(args=None):
    rclpy.init(args=args)
    node = RadarRangeTest()

    try:
        if not wait_for_action(
            node, node.spawn_center_bluerov(), "bluerov2_heavy_0"
        ):
            return

        if not wait_for_action(
            node, node.spawn_commandos(), "range-test commandos"
        ):
            return

        radar_test_scene.PPI_DISPLAY_RANGE_M = PPI_DISPLAY_RANGE_M
        node.launch_ppi()

        node.get_logger().info(
            "Range test running: commandos at 100 / 200 / 400 / 600 m. "
            "Use +/- in the PPI to zoom. Press Ctrl+C to stop."
        )

        rclpy.spin(node)

    except KeyboardInterrupt:
        node.get_logger().info("Stopping radar range test")

    finally:
        node.stop_ppi()
        node.destroy_node()

        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
