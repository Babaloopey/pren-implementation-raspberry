"""Which detectors the state machine wants on: bones only while searching, commands otherwise."""
from robot_core import dog_fsm
from robot_core.dog_fsm import DogFSM, perception_for, RobotPort


class FakeRobot(RobotPort):
    """Every awaited command finishes when the test calls done()."""

    def __init__(self):
        self.next_id = 0

    def _id(self, *_):
        self.next_id += 1
        return self.next_id

    move = turn = posture = head = behavior = _id


def run_until(fsm, robot, state, limit=20):
    for _ in range(limit):
        if fsm.state == state:
            return
        if fsm.wait_id is not None:
            fsm.on_done(fsm.wait_id, True, fsm.now)
    assert fsm.state == state


def test_grundpositionen_listen_bones_off():
    for s in dog_fsm.GRUNDPOSITIONEN:
        assert perception_for(s) == {'gesture': True, 'voice': True, 'bone': False}


def test_search_bones_on_commands_off():
    for s in dog_fsm.BONE_STATES:
        assert perception_for(s) == {'gesture': False, 'voice': False, 'bone': True}
    # after the contact: way back, nothing needed
    for s in (dog_fsm.SUCHE_BELLEN, dog_fsm.SUCHE_RUECKWEG, dog_fsm.SUCHE_ABBRUCH):
        assert perception_for(s) == {'gesture': False, 'voice': False, 'bone': False}


def test_behaviours_and_shutdown_all_off():
    for s in (dog_fsm.BRAV_MACHEN, dog_fsm.KUNSTSTUECK_MACHEN, dog_fsm.HIER_VORWAERTS_1,
              dog_fsm.AUSSCHALTEN, dog_fsm.AUS):
        assert not any(perception_for(s).values())


def test_every_state_is_covered():
    names = [v for k, v in vars(dog_fsm).items() if k.isupper() and isinstance(v, str)
             and v == k and k not in ('STAND', 'SIT', 'LIE', 'UP', 'DOWN', 'ACK', 'BARK')]
    for s in names:
        assert set(perception_for(s)) == {'gesture', 'voice', 'bone'}


def test_switches_follow_a_search():
    robot = FakeRobot()
    fsm = DogFSM(robot, log=lambda *_: None)
    seen = []
    fsm.on_state_change = lambda old, new: seen.append(perception_for(new)['bone'])
    fsm.start(0.0)
    run_until(fsm, robot, dog_fsm.STEHEN)
    assert seen[-1] is False
    fsm.on_search_button(1.0)
    assert fsm.state == dog_fsm.SUCHE_DREHEN and seen[-1] is True
    run_until(fsm, robot, dog_fsm.SUCHE_SCANNEN)
    assert seen[-1] is True
