"""ROS 2 interface to a turtlesim turtle (control-turtlesim.lisp).

Subscribes to the pose and colour sensor of a turtle and keeps them in fluents, publishes
velocity commands and calls the set_pen service.

===================================  =========================================================
Lisp                                 Python
===================================  =========================================================
``*turtle-pose*``, ``*color-value*``  ``Turtle.pose``, ``Turtle.color`` (fluents)
``(init-ros-turtle "turtle1")``      ``Turtle(node, 'turtle1')``
``(send-vel-cmd lin ang)``           ``turtle.send_vel_cmd(lin, ang)``
``(call-set-pen r g b width off)``   ``turtle.call_set_pen(r, g, b, width, off)``
===================================  =========================================================
"""

import threading

from geometry_msgs.msg import Twist
from turtlesim.msg import Color, Pose
from turtlesim.srv import SetPen

from cram_my_beginner_tutorial.fluent import Fluent


class Turtle:
    """Topics and services of one turtle; callbacks are served by the node's executor."""

    def __init__(self, node, name='turtle1'):
        self.node = node
        self.name = name
        self.pose = Fluent(name='turtle-pose')
        """Latest ``turtlesim/msg/Pose`` of the turtle (None until the first message)."""
        self.color = Fluent(name='color-value')
        """Latest ``turtlesim/msg/Color`` under the turtle."""
        self._color_sub = node.create_subscription(
            Color, f'{name}/color_sensor', self.color.set, 10)
        self._pose_sub = node.create_subscription(Pose, f'{name}/pose', self.pose.set, 10)
        self._cmd_vel_pub = node.create_publisher(Twist, f'{name}/cmd_vel', 10)
        self._pen_client = node.create_client(SetPen, f'/{name}/set_pen')

    def send_vel_cmd(self, lin, ang):
        """Publish a velocity command (m/s forward, rad/s about z)."""
        message = Twist()
        message.linear.x = float(lin)
        message.angular.z = float(ang)
        self._cmd_vel_pub.publish(message)

    def call_set_pen(self, r, g, b, width, off, timeout=10.0):
        """Call the set_pen service and wait for the answer; returns False on timeout."""
        if not self._pen_client.wait_for_service(timeout_sec=timeout):
            return False
        request = SetPen.Request(r=int(r), g=int(g), b=int(b), width=int(width), off=int(off))
        done = threading.Event()
        future = self._pen_client.call_async(request)
        future.add_done_callback(lambda _: done.set())
        return done.wait(timeout)
