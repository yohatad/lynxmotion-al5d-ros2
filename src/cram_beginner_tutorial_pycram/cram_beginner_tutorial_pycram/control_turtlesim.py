"""ROS 2 interface to a turtlesim turtle (control-turtlesim.lisp of the Lisp tutorial).

Subscribes to the pose and the colour sensor of a turtle and keeps them in PyCRAM fluents,
publishes velocity commands and calls the set_pen service, all on PyCRAM's ROS 2 node.

=====================================  ===========================================================
Lisp                                   Python
=====================================  ===========================================================
``*turtle-pose*``, ``*color-value*``   ``Turtle.pose``, ``Turtle.color`` (:class:`~pycram.fluent.Fluent`)
``(init-ros-turtle "turtle1")``        ``Turtle('turtle1')``
``(send-vel-cmd lin ang)``             ``turtle.send_vel_cmd(lin, ang)``
``(call-set-pen r g b width off)``     ``turtle.call_set_pen(r, g, b, width, off)``
=====================================  ===========================================================
"""

import math
import threading

from pycram.fluent import Fluent


class Turtle:
    """Topics and services of one turtle.

    :param name: the turtle (``turtle1`` is the one turtlesim starts with)
    :param node: the ROS 2 node; PyCRAM's own node (spun in the background) by default
    """

    def __init__(self, name='turtle1', node=None):
        from geometry_msgs.msg import Twist
        from turtlesim.msg import Color, Pose
        from turtlesim.srv import SetPen

        if node is None:
            from pycram.ros import node
        self.node = node
        self.name = name
        self.pose = Fluent(name='turtle-pose')
        """Latest ``turtlesim/msg/Pose`` of the turtle (None until the first message)."""
        self.color = Fluent(name='color-value')
        """Latest ``turtlesim/msg/Color`` under the turtle."""
        self._twist = Twist
        self._set_pen = SetPen
        self._subscriptions = [
            node.create_subscription(Pose, f'/{name}/pose', self.pose.set_value, 10),
            node.create_subscription(Color, f'/{name}/color_sensor', self.color.set_value, 10)]
        self._cmd_vel = node.create_publisher(Twist, f'/{name}/cmd_vel', 10)
        self._pen_client = node.create_client(SetPen, f'/{name}/set_pen')

    def send_vel_cmd(self, lin, ang):
        """Publish one velocity command (m/s forward, rad/s about z); turtlesim drives 1 s."""
        message = self._twist()
        message.linear.x = float(lin)
        message.angular.z = float(ang)
        self._cmd_vel.publish(message)

    def call_set_pen(self, r, g, b, width, off, timeout=10.0):
        """Call the set_pen service and wait for the answer; False on timeout."""
        if not self._pen_client.wait_for_service(timeout_sec=timeout):
            return False
        done = threading.Event()
        future = self._pen_client.call_async(
            self._set_pen.Request(r=int(r), g=int(g), b=int(b), width=int(width), off=int(off)))
        future.add_done_callback(lambda _: done.set())
        return done.wait(timeout)

    def distance_to(self, goal):
        """Distance (m) from the turtle to ``goal`` = (x, y); infinite before the first pose."""
        pose = self.pose.get_value()
        if pose is None:
            return math.inf
        return math.hypot(goal[0] - pose.x, goal[1] - pose.y)

    def wait_for_pose(self, timeout=10.0):
        """Block until the first pose arrived; False if turtlesim does not run."""
        return bool(self.pose.wait_for(timeout))
