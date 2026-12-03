"""The failure handling of the exercises, against a scripted robot (fast, no world model).

Each test scripts which steps fail and checks that the plan recovers the way the Lisp
``handle-failure`` / ``cpl:retry`` blocks did.
"""

import pytest

from pr2_pick_place_exercises import plans


class PerceptionFailed(Exception):
    pass


class GraspFailed(Exception):
    pass


@pytest.fixture(autouse=True)
def scripted_failures(monkeypatch):
    monkeypatch.setattr(plans, 'PERCEPTION_FAILURES', (PerceptionFailed,))
    monkeypatch.setattr(plans, 'MANIPULATION_FAILURES', (GraspFailed,))


class ScriptedSession:
    """Records the steps; ``detect`` and ``pick_up`` succeed only when the script says so."""

    def __init__(self, seen_after=0, seen_when=None, grasp_ok=None):
        self.events = []
        self._detects = 0
        self._seen_after = seen_after
        self._seen_when = seen_when          # optional predicate on the events so far
        self._grasp_ok = grasp_ok or (lambda arm, grasp: True)

    def log(self, kind, value, text=None):
        self.events.append((kind, value))

    def look_at(self, target, name=None):
        self.log('look', name)

    def look_forward(self):
        self.log('look', 'forward')

    def move_torso(self, state):
        self.log('torso', state)

    def go(self, base_pose, name=None):
        self.log('go', name)

    def park_arms(self):
        self.log('park', 'both')

    def detect(self, object_type):
        self._detects += 1
        visible = (self._seen_when(self.events) if self._seen_when
                   else self._detects > self._seen_after)
        if not visible:
            raise PerceptionFailed()
        self.log('detected', object_type.__name__)
        return 'bottle'

    def pick_up(self, perceived, arm, approach='FRONT', vertical=None):
        if not self._grasp_ok(arm, approach):
            raise GraspFailed()
        self.log('picked', (arm, approach))


def looks(session):
    return [value for kind, value in session.events if kind == 'look']


def test_find_object_sees_the_bottle_at_once():
    session = ScriptedSession(seen_after=0)
    assert plans.find_object(session) == 'bottle'
    assert looks(session) == ['downward']


def test_find_object_turns_the_head_left_then_right():
    session = ScriptedSession(seen_after=2)
    assert plans.find_object(session) == 'bottle'
    assert looks(session) == ['downward', 'forward', 'left', 'forward', 'right']


def test_find_object_gives_up_looking_forward():
    session = ScriptedSession(seen_after=99)
    with pytest.raises(plans.ObjectNowhereToBeFound):
        plans.find_object(session)
    assert looks(session)[-1] == 'forward'
    assert looks(session).count('forward') == 3


def test_find_object2_lowers_the_torso_when_nothing_is_seen():
    # visible only once the torso is at the middle height
    session = ScriptedSession(seen_when=lambda events: ('torso', 'MID') in events)
    assert plans.find_object2(session) == 'bottle'
    torso = [value for kind, value in session.events if kind == 'torso']
    assert torso == ['HIGH', 'LOW', 'MID']


def test_find_object2_exhausts_all_torso_heights():
    session = ScriptedSession(seen_after=99)
    with pytest.raises(plans.ObjectNowhereToBeFound):
        plans.find_object2(session)
    assert [v for k, v in session.events if k == 'torso'] == ['HIGH', 'LOW', 'MID']


def test_find_from_base_poses_moves_the_robot_until_found():
    session = ScriptedSession(seen_when=lambda events: ('go', 'near sink surface') in events)
    assert plans.find_from_base_poses(session, plans.find_object) == 'bottle'
    assert [v for k, v in session.events if k == 'go'] == [
        'near table towards island', 'near sink surface']


def test_find_from_base_poses_fails_when_all_places_are_tried():
    session = ScriptedSession(seen_after=99)
    with pytest.raises(plans.ObjectUnreachable):
        plans.find_from_base_poses(session, plans.find_object)


def test_pick_up_object_tries_the_grasps_in_lisp_order():
    session = ScriptedSession(grasp_ok=lambda arm, grasp: grasp == 'FRONT')
    assert plans.pick_up_object(session, 'bottle', 'RIGHT') == 'RIGHT'
    assert ('picked', ('RIGHT', 'FRONT')) in session.events
    # LEFT and RIGHT side grasps failed first, each followed by parking the arms
    assert session.events.count(('park', 'both')) == 2


def test_pick_up_object_switches_the_arm_once():
    session = ScriptedSession(grasp_ok=lambda arm, grasp: arm == 'LEFT' and grasp == 'BACK')
    assert plans.pick_up_object(session, 'bottle', 'RIGHT') == 'LEFT'


def test_pick_up_object_gives_up_after_both_arms():
    session = ScriptedSession(grasp_ok=lambda arm, grasp: False)
    with pytest.raises(plans.ObjectUnreachable):
        plans.pick_up_object(session, 'bottle', 'RIGHT')
