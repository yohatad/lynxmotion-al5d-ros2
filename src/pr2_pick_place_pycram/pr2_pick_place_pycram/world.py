"""The apartment with the PR2 and a bottle, in PyCRAM's world model.

PyCRAM ships the apartment and the PR2 (``resources/worlds``, ``resources/robots``) and the
bottle mesh (``Static_CokeBottle.stl``); their meshes come from ``iai_apartment`` and
``iai_pr2_description`` in ``~/cram/cram_ws``. PyCRAM's ontology has no bottle, so the bottle is
a ``Milk``: a drink container, which is what its perception and grasps know about.
"""

from pycrap.ontologies import Milk as Bottle

from pr2_pick_place_pycram import poses

BOTTLE = 'bottle'


def base_pose(x, y, yaw):
    """PyCRAM pose of the robot base at (x, y) turned by ``yaw``."""
    from pycram.datastructures.pose import PoseStamped
    return PoseStamped.from_list([x, y, 0.0], list(poses.yaw_quaternion(yaw)))


def make_world(gui=False):
    """World model with the apartment and the PR2 at the dining table; ``(world, robot)``."""
    from pycram.datastructures.enums import WorldMode
    from pycram.world_concepts.world_object import Object
    from pycram.worlds.bullet_world import BulletWorld
    from pycrap.ontologies import Apartment, Robot

    world = BulletWorld(WorldMode.GUI if gui else WorldMode.DIRECT)
    try:
        robot = Object('pr2', Robot, 'pr2.urdf', pose=base_pose(*poses.BASE_POSE_NEAR_TABLE))
        Object('apartment', Apartment, 'apartment.urdf')
    except BaseException:
        world.exit()        # otherwise the world's thread keeps the program alive
        raise
    return world, robot


def spawn_bottle(pose, name=BOTTLE):
    """Put a bottle at ``pose`` = ((x, y, z), quaternion); z is the height of its base."""
    from pycram.datastructures.pose import PoseStamped
    from pycram.world_concepts.world_object import Object
    (x, y, z), quaternion = pose
    return Object(name, Bottle, 'Static_CokeBottle.stl',
                  pose=PoseStamped.from_list([x, y, z], list(quaternion)))
