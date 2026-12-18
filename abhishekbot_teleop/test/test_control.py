"""Check the trial controller wiring and the two gripper command paths."""

from math import pi
from pathlib import Path
import unittest
from xml.etree import ElementTree as ET

from abhishekbot_teleop.drive_watchdog import expired, integrate, RADIUS, TRACK, wheel_rates
from abhishekbot_teleop.gripper_targets import plan
import xacro
import yaml


class ControlTests(unittest.TestCase):
    """Use the same Xacro and controller file as the simulation launch."""

    def setUp(self):
        """Expand the model without running Gazebo."""
        root = Path(__file__).resolve().parents[2]
        path = root / 'config/controllers.yaml'
        self.config = yaml.safe_load(path.read_text())
        doc = xacro.process_file(str(root / 'urdf/pde4430_mobile_robot.urdf.xacro'),
                                 mappings={'controllers': str(path)})
        self.robot = ET.fromstring(doc.toxml())
        self.assertEqual(self.robot.findtext('gazebo/plugin/parameters'), str(path))

    def test_controlled_joints(self):
        """Every moving joint reports position and velocity, including passive casters."""
        joints = self.robot.findall('ros2_control/joint')
        expected = {j.get('name') for j in self.robot.findall('joint') if j.get('type') != 'fixed'}
        self.assertEqual({j.get('name') for j in joints}, expected)
        for joint in joints:
            states = {s.get('name') for s in joint.findall('state_interface')}
            self.assertEqual(states, {'position', 'velocity'})
        self.assertEqual(len(self.robot.findall('gazebo/plugin')), 1)
        self.assertEqual(len(self.robot.findall('ros2_control/joint/command_interface')), 5)

    def test_drive(self):
        """Check controller type, wheel order, interfaces and speed."""
        cfg = self.config
        manager = cfg['controller_manager']['ros__parameters']
        expected = 'velocity_controllers/JointGroupVelocityController'
        self.assertEqual(manager['wheel_controller']['type'], expected)
        names = cfg['wheel_controller']['ros__parameters']['joints']
        self.assertEqual(names, ['left_wheel_joint', 'right_wheel_joint'])
        for name in names:
            joint = self.robot.find(f"ros2_control/joint[@name='{name}']")
            self.assertEqual(joint.find('command_interface').get('name'), 'velocity')
        left, right = wheel_rates(2., 0.)
        self.assertAlmostEqual(left * RADIUS, .50)
        self.assertEqual(left, right)
        self.assertLess(*wheel_rates(.2, .5))

    def test_axle_and_timeouts(self):
        """Check odometry during a quarter turn and the stale command guard."""
        arc = pi * TRACK / (4 * RADIUS)
        (x, y, yaw), _, _ = integrate((0., 0., 0.), -arc, arc)
        self.assertAlmostEqual(x, -.08)
        self.assertAlmostEqual(y, .08)
        self.assertAlmostEqual(yaw, pi / 2)
        self.assertFalse(expired(5.2, 91., 5., 90.9))
        self.assertTrue(expired(5.4, 91., 5., 90.9))
        self.assertTrue(expired(5.2, 121., 5., 90.9))

    def test_effort(self):
        """Both fingers resist contact and only the lift uses gravity compensation."""
        for lift, key in [(False, 'jaw_controller'), (True, 'lift_controller')]:
            cfg = self.config[key]['ros__parameters']
            names, ns, effort = plan(lift, 0., .12)
            self.assertEqual(names, cfg['joints'])
            self.assertEqual(cfg['command_interfaces'], ['effort'])
            self.assertGreaterEqual(ns, 1e9)
            self.assertEqual(len(names), len(effort))
            for name, bias in zip(names, effort):
                joint = self.robot.find(f"ros2_control/joint[@name='{name}']")
                self.assertEqual(joint.find('command_interface').get('name'), 'effort')
                self.assertEqual(bias > 0., lift)
                limit = self.robot.find(f"joint[@name='{name}']/limit")
                self.assertLessEqual(cfg['gains'][name]['u_clamp_max'] + bias,
                                     float(limit.get('effort')))

    def test_reject_invalid_goals(self):
        """Prevent invalid travel commands."""
        for target in (-.001, .121, float('nan'), float('inf')):
            with self.assertRaises(ValueError):
                plan(False, 0., target)
