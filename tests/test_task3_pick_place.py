"""The pick and place of Task 3, driven with a simulated clock. See ros_stand_ins.py."""

import shutil
from pathlib import Path

import pytest
from ros_stand_ins import Message, SimulatedTime, load_script

RECORDED_STATIONS = Path(__file__).parents[1] / 'maps' / 'found_markers.yaml'
PICK_STATION, PLACE_STATION = (1.23, -1.96), (1.29, -7.16)


@pytest.fixture
def script():
    return load_script('task3_pick_place')


@pytest.fixture
def robot(script, tmp_path, monkeypatch):
    """The node with the recorded station poses, AMCL converged and both cubes in view."""
    monkeypatch.setenv('HOME', str(tmp_path))
    monkeypatch.setenv('USERPROFILE', str(tmp_path))
    (tmp_path / 'tiago_ws').mkdir()
    shutil.copy(RECORDED_STATIONS, tmp_path / 'tiago_ws')

    node = script.TaskThreePickPlace()
    node.cubes_in_view = [582, 63]
    script.time = SimulatedTime(node, while_asleep=lambda: see_cubes(node))
    node._on_amcl(Message(pose=Message(covariance=[0.0] * 36)))
    return node


def see_cubes(node):
    node._on_cube_markers(Message(markers=[
        Message(id=cube, pose=Message(pose=Message(position=Message(x=0.6, y=0.1, z=0.8))))
        for cube in node.cubes_in_view]))


def test_the_cubes_are_carried_to_the_place_station_in_order(robot):
    robot.run()
    assert [(service, request.model2_name) for service, request in robot.service_calls[1:]] == [
        ('/ATTACHLINK', 'aruco_cube_exam_id63'), ('/DETACHLINK', 'aruco_cube_exam_id63'),
        ('/ATTACHLINK', 'aruco_cube_exam_id582'), ('/DETACHLINK', 'aruco_cube_exam_id582')]
    destinations = [goal.pose.pose.position
                    for _, goal in robot.action_clients['navigate_to_pose'].goals]
    assert [(round(p.x, 2), round(p.y, 2)) for p in destinations] == [
        PICK_STATION, PLACE_STATION] * 2
    assert 'TASK 3 COMPLETE.' in robot.log


def test_a_cube_that_is_not_there_ends_the_search_with_the_robot_at_rest(robot):
    robot.cubes_in_view = [582]
    robot.run()
    assert robot.state == 'DONE'
    assert [service for service, _ in robot.service_calls] == ['/reinitialize_global_localization']
    _, last_command = robot.velocity_commands[-1]
    assert last_command.angular.z == 0.0


def test_a_run_that_was_aborted_is_not_reported_as_complete(robot):
    robot.cubes_in_view = [63]
    robot.run()
    assert 'TASK 3 COMPLETE.' not in robot.log
    assert 'TASK 3 ABORTED: 1 of 2 cubes placed.' in robot.log


def test_a_link_that_gazebo_refuses_is_not_reported_as_attached(robot):
    robot.service_clients['/ATTACHLINK'].response = Message(
        success=False, message='Failed to find model')
    robot.run()
    assert 'Cube 63 attached.' not in robot.log
    assert any('Failed to find model' in line for line in robot.log)


@pytest.mark.usefixtures('robot')  # for the simulated clock
def test_ctrl_c_ends_the_node_without_an_error(script, monkeypatch):
    def interrupted_run(node):
        script.rclpy.shutdown()  # rclpy's own signal handler comes first
        raise KeyboardInterrupt

    monkeypatch.setattr(script.TaskThreePickPlace, 'run', interrupted_run)
    script.main()


def test_a_motion_that_keeps_failing_aborts_the_task_after_three_attempts(robot):
    robot.action_clients['arm_controller/follow_joint_trajectory'].error_code = -4
    robot.run()
    assert len(robot.action_clients['arm_controller/follow_joint_trajectory'].goals) == 3
    assert 'TASK 3 ABORTED: 0 of 2 cubes placed.' in robot.log


def test_a_gripper_that_stops_at_the_cube_has_not_failed(robot):
    robot.action_clients['gripper_controller/follow_joint_trajectory'].error_code = -5
    robot.run()
    assert 'TASK 3 COMPLETE.' in robot.log
