"""Plans that drive the turtle to a goal (simple-plans.lisp).

``move_to_dq`` is the plan of the Lisp tutorial: turn until the turtle faces the goal, then
drive straight, and stop as soon as a fluent says the goal is reached. ``pursue`` runs the
driving loop and the ``wait-for`` side by side and stops both when the first one finishes,
like ``cpl:pursue``. The reached-fluent is recomputed on every pose message (62.5 Hz), not
at the 10 Hz of the loop.

Unlike the Lisp plan, which always drives at 3 m/s, the turtle slows down near the goal
(``speed`` at most ``slow_down`` times the distance). At full speed it covers 5 cm between
two pose messages and 30 cm between two loop steps, so on a busy computer late messages let it
drive past the 0.1 m circle, turn round and overshoot again until the timeout.
"""

import math
import threading
import time


def relative_angle_to(goal, pose):
    """Angle (rad) by which a turtle at ``pose`` must turn to face ``goal`` = (x, y, z)."""
    dx = goal[0] - pose.x
    dy = goal[1] - pose.y
    # the goal expressed in the turtle frame, then its bearing
    x = math.cos(pose.theta) * dx + math.sin(pose.theta) * dy
    y = -math.sin(pose.theta) * dx + math.cos(pose.theta) * dy
    return math.atan2(y, x)


def calculate_angular_cmd(goal, pose, ang_vel_factor=4.0):
    """Angular velocity command that turns the turtle towards ``goal``."""
    return ang_vel_factor * relative_angle_to(goal, pose)


def pursue(*forms):
    """Run every form in its own thread; return the result of the first one to finish.

    Each form is a function taking a ``threading.Event``: it must return soon after the
    event is set. When one form finishes, the event is set and the others are joined.
    """
    stop = threading.Event()
    results = []
    finished = threading.Condition()

    def run(form):
        value = form(stop)
        with finished:
            results.append(value)
            finished.notify_all()

    threads = [threading.Thread(target=run, args=(form,), daemon=True) for form in forms]
    for thread in threads:
        thread.start()
    try:
        with finished:
            finished.wait_for(lambda: results)
        return results[0]
    finally:
        stop.set()
        for thread in threads:
            thread.join()


def move_to_dq(turtle, goal, distance_threshold=0.1, timeout=60.0, heading_tolerance=0.00001,
               speed=3.0, slow_down=2.0):
    """Send velocity commands until the turtle is within ``distance_threshold`` of ``goal``.

    The forward speed is ``speed`` (m/s), reduced to ``slow_down`` times the distance to the
    goal when that is smaller (0.2 m/s at the threshold).

    :return: True when the goal was reached, False when ``timeout`` (s) expired first.
    """
    goal = (tuple(goal) + (0.0, 0.0, 0.0))[:3]
    reached = turtle.pose.derive(
        lambda pose: math.hypot(goal[0] - pose.x, goal[1] - pose.y) < distance_threshold,
        name='reached')

    def wait_for_reached(stop):
        # wait in short slices so that the form ends promptly once the other one has
        deadline = None if timeout is None else time.monotonic() + timeout
        while not stop.is_set():
            if reached.wait_for(timeout=0.05):
                return True
            if deadline is not None and time.monotonic() > deadline:
                return False
        return False

    def drive(stop):
        while not stop.is_set():
            pose = turtle.pose.value
            if pose is not None:
                # if the heading is not correct, turn first; otherwise go forward
                if abs(relative_angle_to(goal, pose)) > heading_tolerance:
                    turtle.send_vel_cmd(0.0, calculate_angular_cmd(goal, pose))
                else:
                    distance = math.hypot(goal[0] - pose.x, goal[1] - pose.y)
                    turtle.send_vel_cmd(min(speed, slow_down * distance), 0.0)
            stop.wait(0.1)   # (wait-duration 0.1)
        return False

    try:
        return pursue(wait_for_reached, drive)
    finally:   # unwind-protect
        turtle.send_vel_cmd(0.0, 0.0)
        turtle.pose.release(reached)
