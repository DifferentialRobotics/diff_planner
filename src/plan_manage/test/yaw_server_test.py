#!/usr/bin/env python3
"""Exercise the real 100 Hz server without a flight controller."""
import math
import threading
import time
import unittest

import rospy
import rostest
from std_msgs.msg import Empty
from quadrotor_msgs.msg import PositionCommand
from traj_utils.msg import PolyTraj, YawInPlace


def angle(value):
    return math.atan2(math.sin(value), math.cos(value))


class YawServerTest(unittest.TestCase):
    def setUp(self):
        self.samples = []
        self.lock = threading.Lock()
        self.command = rospy.Publisher('/yaw_test/command', YawInPlace, queue_size=10)
        self.trajectory = rospy.Publisher('/yaw_test/trajectory', PolyTraj, queue_size=10)
        self.heartbeat = rospy.Publisher('/yaw_test/heartbeat', Empty, queue_size=10)
        self.sub = rospy.Subscriber('/yaw_test/output', PositionCommand, self.record)
        self.timer = rospy.Timer(rospy.Duration(0.02), lambda _: self.heartbeat.publish(Empty()))
        deadline = time.monotonic() + 8
        while self.command.get_num_connections() == 0 and time.monotonic() < deadline:
            rospy.sleep(0.02)
        self.assertGreater(self.command.get_num_connections(), 0)
        rospy.sleep(1.2)

    def tearDown(self):
        self.timer.shutdown()
        self.sub.unregister()

    def record(self, msg):
        with self.lock:
            self.samples.append(msg)

    def latest(self):
        with self.lock:
            return self.samples[-1] if self.samples else None

    def wait_yaw(self, target, timeout=3):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            msg = self.latest()
            if msg is not None and abs(angle(msg.yaw - target)) < 1e-4 and msg.yaw_dot == 0:
                return msg
            rospy.sleep(0.01)
        self.fail('Yaw reference did not reach {}'.format(target))

    def request(self, start, target, rate):
        cmd = YawInPlace()
        cmd.start_yaw, cmd.target_yaw, cmd.max_yaw_rate = start, target, rate
        cmd.hold_position.x, cmd.hold_position.y, cmd.hold_position.z = 1., 2., 3.
        return cmd

    def test_rotation_and_preemption(self):
        # First command needs no prior position trajectory. Cross +pi on the short arc.
        cmd = self.request(math.radians(179), math.radians(-179), 0.5)
        self.command.publish(cmd)
        self.wait_yaw(cmd.target_yaw)
        with self.lock:
            samples = list(self.samples)
        self.assertTrue(any(m.yaw_dot > 0 for m in samples))
        self.assertTrue(all(abs(m.yaw_dot) <= 0.5 for m in samples))
        for msg in samples:
            self.assertEqual((msg.position.x, msg.position.y, msg.position.z), (1., 2., 3.))
            for vec in (msg.velocity, msg.acceleration, msg.jerk):
                self.assertEqual((vec.x, vec.y, vec.z), (0., 0., 0.))
        for prev, cur in zip(samples, samples[1:]):
            dt = (cur.header.stamp - prev.header.stamp).to_sec()
            self.assertLessEqual(abs(angle(cur.yaw - prev.yaw)), 0.5 * dt + 1e-4)

        # Duplicates do not reseed from start_yaw or interrupt progress.
        cmd.target_yaw = angle(cmd.target_yaw + 0.4)
        for _ in range(40):
            self.command.publish(cmd)
            rospy.sleep(0.025)
        self.wait_yaw(cmd.target_yaw)
        held = self.latest().yaw
        self.command.publish(cmd)
        rospy.sleep(0.1)
        self.assertAlmostEqual(self.latest().yaw, held, places=6)

        # Cancellation freezes the current reference.
        cmd.target_yaw = angle(held + 1.)
        self.command.publish(cmd)
        rospy.sleep(0.1)
        cmd.cancel = True
        self.command.publish(cmd)
        rospy.sleep(0.05)
        held = self.latest().yaw
        rospy.sleep(0.15)
        self.assertAlmostEqual(self.latest().yaw, held, places=6)
        self.assertEqual(self.latest().yaw_dot, 0.)

        # A valid new polynomial preempts yaw; yaw cannot steal active translation.
        traj = PolyTraj()
        traj.traj_id, traj.traj_order, traj.yaw_order = 7, 5, 5
        traj.start_time = rospy.Time.now()
        traj.duration = traj.yaw_duration = [0.5]
        traj.traj_timeout = 0.5
        traj.coef_x, traj.coef_y, traj.coef_z = [0.] * 5 + [4.], [0.] * 5 + [5.], [0.] * 5 + [6.]
        traj.coef_yaw = [0.] * 5 + [0.2]
        cmd.cancel = False
        self.command.publish(cmd)
        rospy.sleep(0.03)
        self.trajectory.publish(traj)
        rospy.sleep(0.08)
        self.command.publish(cmd)
        rospy.sleep(0.08)
        self.assertAlmostEqual(self.latest().yaw, 0.2, places=6)
        self.assertEqual(self.latest().position.x, 4.)
        rospy.sleep(0.5)

        # Lost heartbeat cancels pure yaw and holds the current reference.
        cmd = self.request(0.2, 1.5, 0.5)
        self.command.publish(cmd)
        rospy.sleep(0.05)
        self.timer.shutdown()
        rospy.sleep(0.65)
        held = self.latest().yaw
        rospy.sleep(0.12)
        self.assertAlmostEqual(self.latest().yaw, held, places=6)
        self.assertEqual(self.latest().yaw_dot, 0.)


if __name__ == '__main__':
    rospy.init_node('yaw_server_test')
    rostest.rosrun('diff_planner', 'yaw_server_integration', YawServerTest)
