"""Start ROS and a turtle for interactive use (``roslisp-utilities:startup-ros`` in Lisp).

In the Lisp REPL the tutorial began with ``(start-ros-node "turtle1")`` and
``(init-ros-turtle "turtle1")``. In Python::

    from cram_my_beginner_tutorial.runtime import start
    turtle = start('turtle1')            # ROS node + executor thread + turtle interface

    from cram_my_beginner_tutorial.process_modules import drive, move, set_pen
    drive(turtle, 1.0, 0.5)
    set_pen(turtle, r=255, g=0, b=0, width=3)
    move(turtle, 2.0, 2.0)
"""

import threading
import time

from cram_my_beginner_tutorial.control_turtlesim import Turtle

_session = {}


def start(turtle_name='turtle1', node_name='cram_my_beginner_tutorial'):
    """Initialise rclpy once, spin a node in a background thread, return a :class:`Turtle`."""
    import rclpy
    from rclpy.executors import MultiThreadedExecutor

    if not rclpy.ok():
        rclpy.init()
    if 'node' not in _session:
        node = rclpy.create_node(node_name)
        executor = MultiThreadedExecutor(num_threads=2)
        executor.add_node(node)
        thread = threading.Thread(target=executor.spin, daemon=True)
        thread.start()
        _session.update(node=node, executor=executor, thread=thread)
    return Turtle(_session['node'], turtle_name)


def wait_for_pose(turtle, timeout=30.0):
    """Block until the first pose message arrived; returns False on timeout."""
    deadline = time.monotonic() + timeout
    while turtle.pose.value is None:
        if time.monotonic() > deadline:
            return False
        time.sleep(0.05)
    return True


def stop():
    """Shut the background executor and rclpy down."""
    import rclpy
    if 'executor' in _session:
        _session['executor'].shutdown()
        _session['node'].destroy_node()
        _session.clear()
    if rclpy.ok():
        rclpy.shutdown()
