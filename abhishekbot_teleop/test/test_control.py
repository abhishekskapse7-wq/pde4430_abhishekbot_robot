"""Check the trial controller wiring and the two gripper command paths."""

from pathlib import Path
import unittest
from xml.etree import ElementTree as ET

import xacro
import yaml

from abhishekbot_teleop.gripper_targets import plan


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
        """Only the wheel controller provides odometry."""
        drive = self.config['diff_drive_controller']['ros__parameters']
        self.assertFalse(drive['open_loop'])
        self.assertTrue(drive['enable_odom_tf'])
        for side in ('left', 'right'):
            name, = drive[side + '_wheel_names']
            joint = self.robot.find(f"ros2_control/joint[@name='{name}']")
            self.assertEqual(joint.find('command_interface').get('name'), 'velocity')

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
