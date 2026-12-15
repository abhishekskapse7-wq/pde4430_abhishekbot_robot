"""Check the empty fork mechanism without sending a base command."""

from math import isfinite
from time import monotonic


def main(args=None):
    """Stop the sequence if control, joint feedback or timing fails."""
    import rclpy
    from rclpy.duration import Duration
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import JointState
    from std_msgs.msg import Float64
    from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

    rclpy.init(args=args)
    node = rclpy.create_node('check_forks')
    log = node.get_logger()
    rails = [f'{side}_rail_{i}_joint' for side in ('left', 'right') for i in range(1, 4)]
    fingers = ['left_finger_joint', 'right_finger_joint']
    slide = ['gripper_lift_joint']
    forks = node.create_publisher(JointTrajectory, '/fork_controller/joint_trajectory', 1)
    jaws = node.create_publisher(Float64, '/gripper/position_cmd', 1)
    lift = node.create_publisher(Float64, '/gripper/lift_cmd', 1)
    latest = None

    def update(msg):
        """Retain the most recent measurement."""
        nonlocal latest
        latest = msg

    node.create_subscription(JointState, '/joint_states', update, qos_profile_sensor_data)

    def sample():
        """Use measured positions only after simulation time starts."""
        rclpy.spin_once(node, timeout_sec=0.1)
        now = node.get_clock().now().nanoseconds
        if latest is None or now <= 0:
            return None
        stamp = Time.from_msg(latest.header.stamp).nanoseconds
        if stamp <= 0 or not -100000000 <= now - stamp <= 500000000:
            return None
        pos = dict(zip(latest.name, latest.position))
        if not all(isfinite(pos.get(j, float('nan'))) for j in rails + fingers + slide):
            return None
        return stamp, pos

    def move(label, pub, target, duration, expected):
        """Require stable measured travel before advancing to the next step."""
        start, _ = sample() or (None, None)
        if start is None or not pub.get_subscription_count():
            raise RuntimeError('Missing feedback or controller before ' + label)
        log.info(label)
        if pub is forks:
            point = JointTrajectoryPoint(
                positions=[target] * len(rails),
                time_from_start=Duration(seconds=duration).to_msg())
            pub.publish(JointTrajectory(joint_names=rails, points=[point]))
        else:
            pub.publish(Float64(data=target))
        deadline = monotonic() + 100
        steady = None
        while monotonic() < deadline:
            obs = sample()
            if obs is None:
                raise RuntimeError('Joint feedback stale during ' + label)
            stamp, pos = obs
            elapsed = (stamp - start) / 1e9
            if elapsed < 0 or elapsed > duration + 3.0:
                break
            measured = [max(abs(pos[k] - goal) for k in group)
                        for group, goal in zip((rails, fingers, slide), expected)]
            if elapsed >= duration and max(measured) <= 0.003:
                if steady is None:
                    steady = stamp
                if stamp - steady >= 200000000:
                    log.info(f'Confirmed {label}. Lift {pos[slide[0]]*1000:.1f} mm.')
                    return
            else:
                steady = None
        raise RuntimeError('Travel unconfirmed during ' + label + '. Check joint states.')

    try:
        log.info('Waiting for fork feedback. Keep teleop and Nav2 off.')
        deadline = monotonic() + 120
        while monotonic() < deadline:
            obs = sample()
            if obs and all(p.get_subscription_count() for p in (forks, jaws, lift)):
                break
        else:
            raise RuntimeError('Missing joint states or command subscribers.')
        if any(abs(obs[1][j]) > 0.006 for j in rails + fingers + slide):
            raise RuntimeError('Expected a fresh start with open jaws and stowed forks.')
        move('Extend forks', forks, .114, 1.6, (.114, 0., 0.))
        move('Close jaws', jaws, .055, .6, (.114, .055, 0.))
        move('Raise forks', lift, .015, .4, (.114, .055, .015))
        move('Lower forks', lift, 0., .4, (.114, .055, 0.))
        move('Open jaws', jaws, 0., .6, (.114, 0., 0.))
        move('Retract forks', forks, 0., 1.6, (0., 0., 0.))
        log.info('FORK CHECK PASSED. Empty mechanism only.')
        return 0
    except RuntimeError as exc:
        log.error(str(exc))
        return 1
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
