"""The deployed driver must retain the rclpy parameter services."""

import os
import unittest
from unittest.mock import patch

import rclpy
from rclpy.parameter import Parameter

from realman_robot_driver.realman_driver_node import RealManDriverNode


class DriverParameterTests(unittest.TestCase):
    def test_driver_keeps_parameter_services_after_adding_control_services(self):
        with patch.dict(os.environ):
            os.environ.pop("REALMAN_MIPO_PROFILE", None)
            rclpy.init()
            node = None
            try:
                node = RealManDriverNode(namespace="/r", parameter_overrides=[
                    Parameter("mock_mode", value=True), Parameter("auto_connect", value=False),
                    Parameter("robot_ip", value="127.0.0.1"),
                ])
                services = {node.resolve_service_name(service.srv_name) for service in node.services}
                self.assertIn("/r/realman_driver/get_parameters", services)
                self.assertIn("/r/realman_driver/set_parameters", services)
                self.assertIn("/r/stop", services)
            finally:
                if node is not None:
                    node.destroy_node()
                rclpy.shutdown()


if __name__ == "__main__":
    unittest.main()
