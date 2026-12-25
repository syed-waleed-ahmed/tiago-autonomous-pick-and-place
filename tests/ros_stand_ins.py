"""Small stand-ins for the ROS packages that the task nodes import.

They let a test run a node's own code without ROS or Gazebo. The clock is simulated,
every action server and service answers at once, with success unless a test says
otherwise, and the transform from the robot to the map is the identity.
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


class SimulatedTime:
    """In place of the module ``time``: a sleep only moves the node's clock on."""

    def __init__(self, node, while_asleep=lambda: None):
        self._node = node
        self._while_asleep = while_asleep

    def time(self):
        return self._node.now

    def sleep(self, seconds):
        self._node.now += seconds
        self._while_asleep()


class Future:
    """A future that is done from the start."""

    def __init__(self, value):
        self._value = value

    def done(self):
        return True

    def result(self):
        return self._value

    def add_done_callback(self, callback):
        callback(self)


class ActionClient:
    """Keeps every goal with the time it was sent, as ``(time, goal)``."""

    def __init__(self, node, action_type, name, **options):
        self.goals = []
        self.error_code = 0
        self._node = node
        node.action_clients[name] = self

    def wait_for_server(self, timeout_sec=None):
        return True

    def send_goal_async(self, goal):
        self.goals.append((self._node.now, goal))
        ended = Future(types.SimpleNamespace(
            status=4, result=types.SimpleNamespace(error_code=self.error_code)))
        return Future(types.SimpleNamespace(accepted=True, get_result_async=lambda: ended))


class Executor:
    def __init__(self, num_threads):
        pass

    def add_node(self, node):
        pass

    def spin(self):
        pass


class Context:
    """The state behind ``rclpy.ok()``. As in rclpy, a second shutdown is an error."""

    def __init__(self):
        self.is_up = True

    def shutdown(self):
        if not self.is_up:
            raise RuntimeError('rcl_shutdown already called on the given context')
        self.is_up = False

    def try_shutdown(self):
        self.is_up = False


class ServiceClient:
    def __init__(self, node, name):
        self.response = Message(success=True)
        self._node = node
        self._name = name

    def wait_for_service(self, timeout_sec=None):
        return True

    def call_async(self, request):
        self._node.service_calls.append((self._name, request))
        return Future(self.response)


class Node:
    """Keeps what the node sends and logs. Its time is ``now``, in seconds."""

    def __init__(self, name):
        self.now = 0.0
        self.action_clients = {}
        self.service_clients = {}
        self.service_calls = []
        self.velocity_commands = []
        self.log = []
        self._parameters = {}

    def create_publisher(self, message_type, topic, qos):
        return types.SimpleNamespace(
            publish=lambda message: self.velocity_commands.append((self.now, message)))

    def create_subscription(self, *args, **options):
        pass

    def create_client(self, service_type, name, **options):
        self.service_clients[name] = ServiceClient(self, name)
        return self.service_clients[name]

    def destroy_node(self):
        pass

    def create_timer(self, period, callback):
        return types.SimpleNamespace(cancel=lambda: None)

    def declare_parameter(self, name, value):
        self._parameters[name] = value

    def get_parameter(self, name):
        return types.SimpleNamespace(value=self._parameters[name])

    def get_clock(self):
        return types.SimpleNamespace(now=lambda: Time(int(self.now * 1e9)))

    def get_logger(self):
        def record(text, **options):
            self.log.append(text)
        return types.SimpleNamespace(info=record, warn=record, error=record)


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
    action = types.SimpleNamespace(Goal=Message, Result=Message(SUCCESSFUL=0))
    service = types.SimpleNamespace(Request=Message)
    identity = Message(transform=Message(translation=Message(), rotation=Message(w=1.0)))

    context = Context()
    rclpy = _install('rclpy', init=lambda: None, ok=lambda: context.is_up,
                     shutdown=context.shutdown, try_shutdown=context.try_shutdown,
                     spin_until_future_complete=lambda *args, **options: None)
    rclpy.time = _install('rclpy.time', Time=Time)
    _install('rclpy.action', ActionClient=ActionClient)
    _install('rclpy.callback_groups', ReentrantCallbackGroup=Message)
    _install('rclpy.duration', Duration=lambda seconds: seconds)
    _install('rclpy.executors', MultiThreadedExecutor=Executor)
    _install('rclpy.node', Node=Node)
    _install('rclpy.qos', QoSProfile=Message, QoSDurabilityPolicy=Message(),
             QoSReliabilityPolicy=Message())
    _install('PyKDL', Frame=Frame, Rotation=Rotation, Vector=Vector)
    _install('tf2_ros', TransformException=LookupError, TransformListener=lambda *args: None,
             Buffer=lambda: types.SimpleNamespace(
                 lookup_transform=lambda *args, **options: identity))
    for module, content in {
        'action_msgs.msg': {'GoalStatus': Message(STATUS_SUCCEEDED=4)},
        'aruco_msgs.msg': {'MarkerArray': Message},
        'control_msgs.action': {'FollowJointTrajectory': action},
        'geometry_msgs.msg': {'PoseStamped': Message, 'PoseWithCovarianceStamped': Message,
                              'Twist': Message},
        'linkattacher_msgs.srv': {'AttachLink': service, 'DetachLink': service},
        'nav2_msgs.action': {'NavigateToPose': action},
        'nav_msgs.msg': {'OccupancyGrid': Message},
        'sensor_msgs.msg': {'LaserScan': Message},
        'std_srvs.srv': {'Empty': service},
        'trajectory_msgs.msg': {'JointTrajectory': Trajectory, 'JointTrajectoryPoint': Message},
    }.items():
        _install(module.split('.')[0])
        _install(module, **content)

    spec = importlib.util.spec_from_file_location(name, SCRIPTS / f'{name}.py')
    script = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(script)
    return script
