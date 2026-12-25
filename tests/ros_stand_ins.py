"""Small stand-ins for the ROS packages that the task nodes import.

They let a test run a node's own callbacks without ROS or Gazebo. The clock is
simulated, every action server accepts its goal and succeeds at once, and the
transform from the robot to the map is the identity.
"""

import importlib.util
import math
import sys
import types
from pathlib import Path

SCRIPTS = Path(__file__).parents[1] / 'tiago_exam' / 'scripts'


class Message:
    """A ROS message whose fields appear when they are first used."""

    def __init__(self, **fields):
        self.__dict__.update(fields)

    def __getattr__(self, name):
        if name.startswith('__'):
            raise AttributeError(name)
        value = 0.0 if name in ('x', 'y', 'z', 'w') else Message()
        setattr(self, name, value)
        return value


class Trajectory(Message):
    def __init__(self):
        super().__init__(points=[])


class Time:
    def __init__(self, nanoseconds=0):
        self.nanoseconds = nanoseconds

    def __sub__(self, other):
        return Time(self.nanoseconds - other.nanoseconds)

    def to_msg(self):
        return self.nanoseconds


class Future:
    def __init__(self, value):
        self._value = value

    def result(self):
        return self._value

    def add_done_callback(self, callback):
        callback(self)


class ActionClient:
    def __init__(self, node, action_type, name):
        self.goal_times = []
        self._node = node
        node.action_clients[name] = self

    def wait_for_server(self, timeout_sec=None):
        return True

    def send_goal_async(self, goal):
        self.goal_times.append(self._node.now)
        succeeded = Future(types.SimpleNamespace(status=4))
        return Future(types.SimpleNamespace(
            accepted=True, get_result_async=lambda: succeeded))


class Node:
    """Its time is ``now``, in seconds; a test moves it on."""

    def __init__(self, name):
        self.now = 0.0
        self.action_clients = {}
        self.velocity_command_times = []
        self._parameters = {}

    def create_publisher(self, message_type, topic, qos):
        return types.SimpleNamespace(
            publish=lambda message: self.velocity_command_times.append(self.now))

    def create_subscription(self, *args):
        pass

    def create_client(self, *args):
        return types.SimpleNamespace(
            wait_for_service=lambda timeout_sec: True,
            call_async=lambda request: None)

    def create_timer(self, period, callback):
        return types.SimpleNamespace(cancel=lambda: None)

    def declare_parameter(self, name, value):
        self._parameters[name] = value

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._parameters[name])

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: Time(int(self.now * 1e9)))

    def get_logger(self):
        def ignore(text, **options):
            pass
        return types.SimpleNamespace(info=ignore, warn=ignore, error=ignore)


class Vector:
    def __init__(self, x=0.0, y=0.0, z=0.0):
        self._values = (x, y, z)

    def x(self):
        return self._values[0]

    def y(self):
        return self._values[1]

    def z(self):
        return self._values[2]


class Rotation:
    """Rotations about the vertical axis only."""

    def __init__(self, yaw=0.0):
        self.yaw = yaw

    @staticmethod
    def Identity():
        return Rotation()

    @staticmethod
    def RotZ(yaw):
        return Rotation(yaw)

    @staticmethod
    def Quaternion(x, y, z, w):
        return Rotation(2 * math.atan2(z, w))

    def GetQuaternion(self):
        return 0.0, 0.0, math.sin(self.yaw / 2), math.cos(self.yaw / 2)


class Frame:
    def __init__(self, M, p):
        self.M = M
        self.p = p

    def __mul__(self, other):
        c, s = math.cos(self.M.yaw), math.sin(self.M.yaw)
        x, y, z = other.p.x(), other.p.y(), other.p.z()
        return Frame(
            Rotation(self.M.yaw + other.M.yaw),
            Vector(self.p.x() + c * x - s * y, self.p.y() + s * x + c * y, self.p.z() + z))


def _install(name, **content):
    module = types.ModuleType(name)
    module.__dict__.update(content)
    sys.modules[name] = module
    return module


def load_script(name):
    """The module ``tiago_exam/scripts/<name>.py``, imported with the stand-ins."""
    action = types.SimpleNamespace(Goal=Message)
    identity = Message(transform=Message(translation=Message(), rotation=Message(w=1.0)))

    rclpy = _install('rclpy', spin_until_future_complete=lambda *args, **options: None)
    rclpy.time = _install('rclpy.time', Time=Time)
    _install('rclpy.action', ActionClient=ActionClient)
    _install('rclpy.duration', Duration=lambda seconds: seconds)
    _install('rclpy.node', Node=Node)
    _install('rclpy.qos', QoSProfile=Message, QoSDurabilityPolicy=Message(),
             QoSReliabilityPolicy=Message())
    _install('PyKDL', Frame=Frame, Rotation=Rotation, Vector=Vector)
    _install('tf2_ros', TransformListener=lambda *args: None, Buffer=lambda: (
        types.SimpleNamespace(lookup_transform=lambda *args, **options: identity)))
    for module, content in {
        'aruco_msgs.msg': {'MarkerArray': Message},
        'control_msgs.action': {'FollowJointTrajectory': action},
        'geometry_msgs.msg': {'PoseStamped': Message, 'PoseWithCovarianceStamped': Message,
                              'Twist': Message},
        'nav2_msgs.action': {'NavigateToPose': action},
        'nav_msgs.msg': {'OccupancyGrid': Message},
        'sensor_msgs.msg': {'LaserScan': Message},
        'std_srvs.srv': {'Empty': types.SimpleNamespace(Request=Message)},
        'trajectory_msgs.msg': {'JointTrajectory': Trajectory, 'JointTrajectoryPoint': Message},
    }.items():
        _install(module.split('.')[0])
        _install(module, **content)

    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f'{name}.py')
    script = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(script)
    return script
