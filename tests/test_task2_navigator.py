"""The search of Task 2, driven with a simulated clock. See ros_stand_ins.py."""

import math

import pytest
from ros_stand_ins import Message, load_script

PICK, PLACE = 26, 238


@pytest.fixture
def navigator():
    """The node in an empty room of 12 m x 12 m, with AMCL already converged."""
    node = load_script('task2_navigator').ArucoNavigator()
    cells = 240
    node._on_map(Message(data=[0] * cells * cells, info=Message(
        resolution=0.05, width=cells, height=cells,
        origin=Message(position=Message(x=-6.0, y=-6.0)))))
    node._on_amcl(Message(pose=Message(covariance=[0.0] * 36)))
    return node


def run(node, seconds):
    end = node.now + seconds
    while node.now < end:
        node._tick()  # what the node's own timer calls every 0.5 s
        node.now += 0.5


def see(node, marker_id):
    marker = Message(id=marker_id, pose=Message(pose=Message(
        position=Message(x=3.0, y=0.5, z=0.5), orientation=Message(w=1.0))))
    for _ in range(node.CONSISTENCY_COUNT):
        node._on_markers(Message(markers=[marker], header=Message(frame_id='base_footprint')))


def test_the_search_goes_on_when_the_place_marker_is_seen_first(navigator):
    run(navigator, 20)
    assert navigator.state == 'DISCOVER_PICK'
    see(navigator, PLACE)
    seen_at = navigator.now
    run(navigator, 300)
    assert navigator.state == 'DISCOVER_PICK'
    goals = navigator.action_clients['navigate_to_pose'].goals
    assert any(time > seen_at for time, _ in goals)
    last_command_time, _ = navigator.velocity_commands[-1]
    assert last_command_time > seen_at + 200


def test_a_place_marker_seen_first_is_not_searched_for_again(navigator):
    run(navigator, 20)
    see(navigator, PLACE)
    see(navigator, PICK)
    states = []
    while navigator.state != 'GOTO_PLACE' and len(states) < 20:
        run(navigator, 0.5)
        states.append(navigator.state)
    assert list(dict.fromkeys(states)) == ['GOTO_PICK', 'DISCOVER_PLACE', 'GOTO_PLACE']


def test_the_log_gives_the_angle_that_the_head_turns(navigator):
    run(navigator, 60)
    head_goals = navigator.action_clients['head_controller/follow_joint_trajectory'].goals
    pans = [goal.trajectory.points[0].positions[0] for _, goal in head_goals]
    logged = [line for line in navigator.log if line.startswith('Scanning')]
    assert logged == [f'Scanning: {abs(math.degrees(pan)):.0f} degrees {side}'
                      for pan, side in zip(filter(None, pans), ('left', 'right'))]
