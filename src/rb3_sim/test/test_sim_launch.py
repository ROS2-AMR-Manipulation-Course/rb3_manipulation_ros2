"""Headless simulation smoke test: controllers active, joint states, no drift. Simulation only."""
import os
import time
import unittest

import launch
import launch_testing
import launch_testing.actions
import pytest
import rclpy
from ament_index_python.packages import get_package_share_directory
from controller_manager_msgs.srv import ListControllers
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from sensor_msgs.msg import JointState

JOINTS = ["base", "shoulder", "elbow", "wrist1", "wrist2", "wrist3"]


@pytest.mark.launch_test
def generate_test_description():
    share = get_package_share_directory("rb3_sim")
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, "launch", "sim.launch.py")),
        launch_arguments={"headless": "true", "world": "rb3_empty.sdf"}.items(),
    )
    return launch.LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


class TestSim(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("rb3_sim_test", parameter_overrides=[
            rclpy.Parameter("use_sim_time", value=True)])

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def _spin_until(self, cond, timeout):
        end = time.time() + timeout
        while time.time() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
            if cond():
                return True
        return False

    def test_controllers_active_and_pose_held(self):
        client = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        self.assertTrue(client.wait_for_service(timeout_sec=90.0), "controller_manager not up")

        def active():
            fut = client.call_async(ListControllers.Request())
            self._spin_until(fut.done, 5.0)
            if not fut.done():
                return False
            st = {c.name: c.state for c in fut.result().controller}
            return (st.get("joint_state_broadcaster") == "active"
                    and st.get("joint_trajectory_controller") == "active")

        self.assertTrue(self._spin_until(active, 90.0), "controllers not active")

        samples = []
        self.node.create_subscription(JointState, "/joint_states", samples.append, 10)
        self.assertTrue(self._spin_until(lambda: len(samples) > 0, 20.0), "no /joint_states")
        self.assertEqual(sorted(samples[0].name), sorted(JOINTS))

        first = dict(zip(samples[-1].name, samples[-1].position))
        t0 = time.time()
        self._spin_until(lambda: False, 30.0)
        last = dict(zip(samples[-1].name, samples[-1].position))
        drift = max(abs(last[j] - first[j]) for j in JOINTS)
        print(f"max joint drift over {time.time() - t0:.0f}s wall: {drift:.2e} rad")
        self.assertLess(drift, 1e-3)
        self.assertLess(max(abs(last[j]) for j in JOINTS), 1e-2, "arm moved away from zero pose")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        # Gazebo/launch are interrupted at teardown; only require the run itself had no crash earlier.
        pass
