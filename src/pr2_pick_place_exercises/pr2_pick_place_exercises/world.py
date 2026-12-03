"""The PR2 in the apartment, with a bottle to move (setup.lisp / tutorial.lisp).

The Lisp exercises ran in the CRAM bullet world: a PR2 in the IAI kitchen, with a bottle spawned
on the kitchen table. CoraPlex has no IAI kitchen with matching coordinates, so the exercises use
the apartment world that CoraPlex itself is tested in (``coraplex.testing.setup_world``): a PR2,
the dining table where the bottle is spawned, and the kitchen island where it is put down.
"""

from dataclasses import dataclass

from semantic_digital_twin.semantic_annotations.mixins import IsPerceivable
from semantic_digital_twin.semantic_annotations.semantic_annotations import Bottle

#: Mesh of the bottle (iai_objects, in the CoraPlex ROS workspace)
BOTTLE_MESH = 'package://iai_objects/objects/Static_CokeBottle.stl'
#: Name of the bottle's body in the world
BOTTLE_BODY = 'bottle'
#: Height of the bottle in metres; its origin is at its base
BOTTLE_HEIGHT = 0.292


@dataclass(eq=False)
class DrinkBottle(Bottle, IsPerceivable):
    """A bottle the robot can perceive: the Lisp object type ``(:drink :bottle)``.

    CoraPlex's ``Bottle`` is not perceivable on its own, so detection could not find it.
    """


def make_world():
    """The apartment with the PR2 at its start pose; returns ``(world, robot)``."""
    from coraplex.testing import setup_world
    from semantic_digital_twin.robots.pr2 import PR2

    world = setup_world()
    return world, PR2.from_world(world)


def spawn_bottle(world, pose):
    """Put a bottle into ``world`` at ``pose`` = ``((x, y, z), (qx, qy, qz, qw))`` (``spawn-object``).

    The pose is in the world frame, like the ``map`` poses of the Lisp tutorial. A second call
    moves the existing bottle instead of adding another one.
    """
    from krrood_spatial_math.spatial_types import HomogeneousTransformationMatrix
    from semantic_digital_twin.specifications.connections import Connection6DoFSpecification
    from semantic_digital_twin.specifications.kinematic_structure_entities import (
        BodySpecification)
    from semantic_digital_twin.specifications.semantic_annotations import (
        SemanticAnnotationWithRootSpecification)

    (x, y, z), (qx, qy, qz, qw) = pose
    world_T_bottle = HomogeneousTransformationMatrix.from_xyz_quaternion(
        x, y, z, qx, qy, qz, qw, reference_frame=world.root)
    existing = world.get_semantic_annotations_by_type(DrinkBottle)
    if existing:
        existing[0].root.parent_connection.origin = world_T_bottle
        world.notify_state_change()
        return existing[0]

    # a free (6 DoF) connection, so that the gripper can carry the bottle away
    return SemanticAnnotationWithRootSpecification(
        name=BOTTLE_BODY,
        semantic_annotation_type=DrinkBottle,
        root_specification=BodySpecification.mesh(
            BOTTLE_BODY, BOTTLE_MESH, connection_specification=Connection6DoFSpecification()),
    ).spawn(world, parent=None, parent_T_self=world_T_bottle)
