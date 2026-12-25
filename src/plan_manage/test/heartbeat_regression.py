#!/usr/bin/env python3
"""Run against traj_server on an ISOLATED ROS master; no flight controller."""
import threading
import time
import unittest
import rospy
from std_msgs.msg import Empty
from quadrotor_msgs.msg import PositionCommand
from traj_utils.msg import PolyTraj


class HeartbeatRegression(unittest.TestCase):
    def test_timeout_and_recovery(self):
        received = []
        sub = rospy.Subscriber('/position_cmd', PositionCommand,
                               lambda msg: received.append(msg), queue_size=100)
        hb = rospy.Publisher('/traj_server/heartbeat', Empty, queue_size=1)
        yaw = rospy.Publisher('/planning/yaw', PositionCommand, queue_size=1)
        traj = rospy.Publisher('/traj_server/planning/trajectory', PolyTraj, queue_size=1)
        deadline = time.monotonic() + 10
        while min(hb.get_num_connections(), yaw.get_num_connections(), traj.get_num_connections()) == 0:
            self.assertLess(time.monotonic(), deadline, 'node did not connect')
            time.sleep(.05)
        running = threading.Event()
        running.set()
        alive = threading.Event()
        alive.set()

        def heartbeats():
            while alive.is_set():
                if running.is_set():
                    hb.publish(Empty())
                time.sleep(.03)
        worker = threading.Thread(target=heartbeats)
        worker.start()
        try:
            time.sleep(.2)
            # Normal user_command pre-alignment at A remains supported.
            y = PositionCommand()
            y.position.x, y.position.z, y.yaw = 5., 1., 1.
            yaw.publish(y)
            time.sleep(.2)
            self.assertTrue(received)
            self.assertAlmostEqual(received[-1].position.x, 5.)
            self.assertGreater(received[-1].yaw, 0.)
            # Flight is now at B; cached yaw still carries old A.
            t = PolyTraj()
            t.order, t.traj_id = 5, 82
            t.start_time = rospy.Time.now()
            t.duration = [10.]
            t.coef_x = [0.] * 6
            t.coef_y = [0.] * 6
            t.coef_z = [0.] * 5 + [1.]
            traj.publish(t)
            time.sleep(.2)
            self.assertAlmostEqual(received[-1].position.x, 0.)
            received.clear()
            running.clear()
            time.sleep(.8)
            self.assertTrue(all(abs(m.position.x) < 1e-6 for m in received), 'replayed A')
            count = len(received)
            # Commands arriving during outage must not arm recovery.
            yaw.publish(y)
            traj.publish(t)
            time.sleep(.15)
            self.assertEqual(len(received), count)
            running.set()
            time.sleep(.2)
            self.assertEqual(len(received), count, 'heartbeat revived old command')
            # A NEW yaw command after recovery is allowed.
            y.position.x = 2.
            yaw.publish(y)
            time.sleep(.2)
            self.assertGreater(len(received), count)
            self.assertAlmostEqual(received[-1].position.x, 2.)
            # Yaw-only mode must also obey heartbeat timeout.
            running.clear()
            time.sleep(.8)
            count = len(received)
            time.sleep(.2)
            self.assertEqual(len(received), count)
            running.set()
            time.sleep(.2)
            self.assertEqual(len(received), count)
            # A NEW trajectory after recovery is allowed.
            t.start_time = rospy.Time.now()
            traj.publish(t)
            time.sleep(.2)
            self.assertGreater(len(received), count)
            self.assertAlmostEqual(received[-1].position.x, 0.)
        finally:
            alive.clear()
            worker.join()
            sub.unregister()


if __name__ == '__main__':
    rospy.init_node('heartbeat_regression', anonymous=True)
    unittest.main()
