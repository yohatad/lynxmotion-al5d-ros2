"""Named poses of the exercises (the ``defparameter`` poses of pick-and-place.lisp).

Base poses are ``(x, y, yaw)`` in the world frame (the Lisp ``map`` frame); look targets are
``(x, y, z)`` relative to the robot (``base_footprint``), exactly as in the Lisp code, because
they describe where the PR2 looks, not a place in the room.

The Lisp poses belong to the IAI kitchen of the CRAM bullet world. Here they are moved to the
apartment PyCRAM ships (``apartment.urdf``, the IAI apartment), keeping their role:

==============================================  ==============================================
Lisp (IAI kitchen)                              here (apartment)
==============================================  ==============================================
``*base-pose-near-table*``                      in front of the dining table
``*base-pose-near-table-towards-island*``       0.7 m to the left along the table (first
                                                alternative)
``*base-pose-near-sink-surface*``               0.7 m to the right along the table (second
                                                alternative)
``*base-pose-near-counter*``                    in front of the kitchen island
``*final-object-destination*``                  on the kitchen island
``*downward-look-coordinate*`` (and left/right)  unchanged (robot frame)
==============================================  ==============================================

Exercise 4 puts the bottle into the island's sink instead (:data:`BASE_POSE_NEAR_SINK`,
:data:`SINK_DESTINATION`): an arm holding the bottle from the top cannot lift it high enough to
set it down on the island top, but it can lower it into the sink.
"""

import math

# --- base poses (x, y, yaw) in the world frame ----------------------------------------------
# The dining table spans x 4.60 to 5.40 and y 3.20 to 4.80. From x 4.2 the PR2 reaches bottles at
# x 4.85; at x 5.15 they are out of reach.
BASE_POSE_NEAR_TABLE = (4.2, 3.6, 0.0)
BASE_POSE_NEAR_TABLE_TOWARDS_ISLAND = (4.2, 4.3, 0.0)
BASE_POSE_NEAR_SINK_SURFACE = (4.2, 2.9, 0.0)
# The island top spans x 2.29 to 3.20 and y 1.12 to 4.27; from x 1.65 the arms reach past its
# edge onto the top.
BASE_POSE_NEAR_COUNTER = (1.65, 2.5, 0.0)
BASE_POSE_NEAR_SINK = (1.75, 3.37, 0.0)
"""In front of the island's sink (x 2.35 to 2.74, y 3.15 to 3.58), for exercise 4."""

# --- surfaces (heights in m); the bottle's origin is at its base -----------------------------
DINING_TABLE_TOP = 0.722
"""Top of the dining table (``table_area_main`` ends at 0.73 m)."""
ISLAND_TOP = 0.946
"""Top of the kitchen island (``island_countertop``)."""
SINK_BOTTOM = 0.77
"""Bottom of the island's sink."""
CLEARANCE = 0.005
"""Gap between a surface and the bottle's base when the bottle is spawned or placed."""

# --- where the bottle goes, ((x, y, z), quaternion) in the world frame ------------------------
FINAL_OBJECT_DESTINATION = ((2.45, 2.5, ISLAND_TOP + CLEARANCE), (0.0, 0.0, 0.0, 1.0))
SINK_DESTINATION = ((2.42, 3.37, SINK_BOTTOM + CLEARANCE), (0.0, 0.0, 0.0, 1.0))

# --- look targets (x, y, z) relative to the robot (base_footprint), as in the Lisp code -------
DOWNWARD_LOOK_COORDINATE = (0.65335, 0.076, 0.758)
LEFT_DOWNWARD_LOOK_COORDINATE = (0.65335, 0.76, 0.758)
RIGHT_DOWNWARD_LOOK_COORDINATE = (0.65335, -0.76, 0.758)
FORWARD_LOOK_COORDINATE = (2.0, 0.0, 1.3)
"""``(looking (direction forward))``: straight ahead at about head height."""

LOOK_DIRECTIONS = (DOWNWARD_LOOK_COORDINATE, LEFT_DOWNWARD_LOOK_COORDINATE,
                   RIGHT_DOWNWARD_LOOK_COORDINATE)

# --- bottle positions of the four exercises, ((x, y, z), quaternion), world frame -------------
# In Lisp each exercise was called with a spawn pose, e.g. (move-bottle-exercise-1
# '((-1.0 0.75 0.860) (0 0 0 1))); these are the counterparts on the dining table. At x 4.85,
# seen from BASE_POSE_NEAR_TABLE, the downward look covers y up to about 4.32 and the left arm
# reaches up to about 4.44; the right arm does not reach y 4.3.
_ON_TABLE = DINING_TABLE_TOP + CLEARANCE
EXERCISE_BOTTLE_POSES = {
    # far left: seen only when looking left, and out of the right arm's reach
    1: ((4.85, 4.38, _ON_TABLE), (0.0, 0.0, 0.0, 1.0)),
    2: ((4.85, 3.30, _ON_TABLE), (0.0, 0.0, 0.0, 1.0)),   # to the robot's right
    3: ((4.85, 4.05, _ON_TABLE), (0.0, 0.0, 0.0, 1.0)),   # to the robot's left
    4: ((4.85, 3.65, _ON_TABLE), (0.0, 0.0, 0.0, 1.0)),   # straight ahead
}

TORSO_HEIGHT = 'HIGH'
"""``(moving-torso (joint-angle 0.3))``: 0.3 m is the PR2's highest torso position
(``TorsoState.HIGH``)."""
TORSO_ALTERNATIVES = ('LOW', 'MID')
"""``find-object2`` tries the torso at 0.1 and 0.2 m: the PR2's low and middle positions."""


def yaw_quaternion(yaw):
    """Quaternion (x, y, z, w) for a rotation of ``yaw`` radians about z."""
    return (0.0, 0.0, math.sin(yaw / 2.0), math.cos(yaw / 2.0))
