"""real_robot with a simulator: ``module11-pycram ... --real`` moves real bricks in a headless Gazebo.

The simulator and the programs run in a ROS domain and a Gazebo partition of their own, so they do
not meet an arm that is running already.
"""

import math
import os
import signal
import subprocess
import sys
import threading
import time

import pytest

pytest.importorskip('lynxmotion_al5d_description.msg',
                    reason='the course workspace is not built or not sourced')

NS = '/lynxmotion_al5d'
DOMAIN = int(os.environ.get('PYCRAM_TEST_DOMAIN', '58'))


class Simulator:
    """The AL5D in a headless Gazebo, with the poses of the bricks as Gazebo reports them."""

    def __init__(self, log):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        self.env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), GZ_PARTITION=f'pycram_test_{os.getpid()}')
        self.process = subprocess.Popen(
            ['ros2', 'launch', 'lynxmotion_al5d_description', 'sim.launch.py', 'headless:=true',
             'camera_update_rate:=5.0'],
            env=self.env, stdout=log, stderr=subprocess.STDOUT, start_new_session=True)
        self.context = Context()
        rclpy.init(context=self.context, domain_id=DOMAIN)
        self.node = rclpy.create_node('pycram_gazebo_test', context=self.context)
        self.executor = SingleThreadedExecutor(context=self.context)
        self.executor.add_node(self.node)
        threading.Thread(target=self.executor.spin, daemon=True).start()

    def wait_for_arm(self, timeout=180.0):
        from controller_manager_msgs.srv import ListControllers
        client = self.node.create_client(ListControllers, f'{NS}/controller_manager/list_controllers')
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            assert self.process.poll() is None, 'the simulator stopped'
            if client.wait_for_service(1.0):
                answer = client.call_async(ListControllers.Request())
                for _ in range(50):
                    if answer.done():
                        break
                    time.sleep(0.1)
                if answer.done() and any(c.name == 'arm_controller' and c.state == 'active'
                                         for c in answer.result().controller):
                    return
            time.sleep(0.5)
        pytest.fail('the arm controller never became active')

    def spawn_brick(self, name, x, y, theta):
        """Put a brick at (x, y) m, turned by ``theta`` degrees; returns the list its poses go into."""
        from lynxmotion_al5d_description.msg import Pose
        track = []
        self.node.create_subscription(
            Pose, f'{NS}/{name}/pose',
            lambda m: track.append((m.position.x, m.position.y, m.position.z, m.orientation.yaw)), 10)
        subprocess.run(['ros2', 'run', 'lynxmotion_al5d_description', 'spawn_brick', '-c', 'red',
                        '-n', name, '-x', str(x), '-y', str(y), '-Y', str(math.radians(theta))],
                       env=self.env, check=True, capture_output=True, timeout=60)
        deadline = time.monotonic() + 20.0
        while len(track) < 20:          # it has come to rest
            assert time.monotonic() < deadline, f'no pose of {name} from the simulator'
            time.sleep(0.1)
        return track

    def remove_brick(self, name):
        subprocess.run(['ros2', 'run', 'lynxmotion_al5d_description', 'kill_brick', name],
                       env=self.env, check=True, capture_output=True, timeout=60)

    def run(self, *arguments):
        """Run ``module11-pycram <arguments> --real`` and wait until the bricks are at rest."""
        result = subprocess.run([sys.executable, '-m', 'module11_pycram.pick_and_place', *arguments, '--real'],
                                env=self.env, stdin=subprocess.DEVNULL, capture_output=True, text=True,
                                timeout=240)
        assert result.returncode == 0, result.stdout[-1500:] + result.stderr[-1500:]
        assert '[FAILED]' not in result.stdout
        time.sleep(2.0)
        return result.stdout

    def run_live(self, *arguments, on_line=None):
        """``run``, with ``on_line(line)`` called for every line of the output as it comes."""
        process = subprocess.Popen([sys.executable, '-m', 'module11_pycram.pick_and_place', *arguments, '--real'],
                                   env=dict(self.env, PYTHONUNBUFFERED='1'), stdin=subprocess.DEVNULL,
                                   stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        lines = []
        watchdog = threading.Timer(400.0, process.kill)     # it hangs: end it
        watchdog.start()
        try:
            for line in process.stdout:
                lines.append(line)
                if on_line is not None:
                    on_line(line)
            process.wait(timeout=60)
        finally:
            watchdog.cancel()
            if process.poll() is None:
                process.kill()
        output = ''.join(lines)
        assert process.returncode == 0, output[-3000:]
        time.sleep(2.0)
        return output

    def track(self, *names):
        """A dict that holds the latest (x, y, z) of each brick in ``names``, as Gazebo reports it."""
        from lynxmotion_al5d_description.msg import Pose
        poses = {}
        for name in names:
            self.node.create_subscription(
                Pose, f'{NS}/{name}/pose',
                lambda m, name=name: poses.__setitem__(name, (m.position.x, m.position.y, m.position.z)), 10)
        return poses

    def teleport(self, name, x, y, z=0.0005, yaw=0.0):
        """Put the brick ``name`` somewhere else at once: a failure the plan has to notice."""
        from lynxmotion_al5d_description.srv import TeleportAbsolute
        client = self.node.create_client(TeleportAbsolute, f'{NS}/{name}/teleport_absolute')
        assert client.wait_for_service(10.0), f'no teleport service for {name}'
        request = TeleportAbsolute.Request()
        request.pose.position.x, request.pose.position.y, request.pose.position.z = x, y, z
        request.pose.orientation.yaw = yaw
        answer = client.call_async(request)
        deadline = time.monotonic() + 10.0
        while not answer.done():
            assert time.monotonic() < deadline, f'teleporting {name} did not answer'
            time.sleep(0.02)
        assert answer.result().success, answer.result().message

    def close(self):
        self.executor.shutdown()
        self.context.try_shutdown()
        os.killpg(self.process.pid, signal.SIGINT)
        try:
            self.process.wait(20.0)
        except subprocess.TimeoutExpired:
            pass
        # gz sim outlives its launch: end what is left of the session
        subprocess.run(['pkill', '-KILL', '-s', str(self.process.pid)], check=False)


@pytest.fixture(scope='module')
def simulator(tmp_path_factory):
    with open(tmp_path_factory.mktemp('gazebo') / 'sim.log', 'w') as log:
        simulator = Simulator(log)
        try:
            simulator.wait_for_arm()
            yield simulator
        finally:
            simulator.close()


def assert_at(pose, x, y, theta):
    """The brick lies on the table at (x, y) m, its long side along ``theta`` degrees."""
    assert math.hypot(pose[0] - x, pose[1] - y) < 0.005, f'brick at {pose[:3]}'
    assert abs(pose[2]) < 0.002, f'brick not on the table: {pose[:3]}'
    turned = math.remainder(math.degrees(pose[3]) - theta, 180.0)
    assert abs(turned) < 5.0, f'brick turned by {turned:.0f} degrees too many'


@pytest.mark.parametrize('source, source_theta, destination, destination_theta', [
    ((-60, 175), 90, (60, 175), 0),
    ((-100, 220), 45, (100, 200), -30),
])
def test_the_brick_is_carried(simulator, source, source_theta, destination, destination_theta):
    track = simulator.spawn_brick('carried', source[0] / 1000, source[1] / 1000, source_theta)
    assert_at(track[-1], source[0] / 1000, source[1] / 1000, source_theta)
    try:
        simulator.run('pick-and-place',
                      '--source', *map(str, source), '--source-theta', str(source_theta),
                      '--destination', *map(str, destination),
                      '--destination-theta', str(destination_theta))
        assert max(pose[2] for pose in track) > 0.015, 'the brick was never lifted'
        assert_at(track[-1], destination[0] / 1000, destination[1] / 1000, destination_theta)
    finally:
        simulator.remove_brick('carried')


def test_the_shuttle_brings_the_brick_back(simulator):
    track = simulator.spawn_brick('shuttled', -0.060, 0.175, 90)
    try:
        simulator.run('shuttle')
        assert max(pose[0] for pose in track) > 0.055, 'the brick never got to the other side'
        assert_at(track[-1], -0.060, 0.175, 90)
    finally:
        simulator.remove_brick('shuttled')


def test_the_demo_runs_to_its_end(simulator):
    assert 'DemoAction' in simulator.run('demo')


def test_commands_in_words_build_a_tower(simulator):
    """``command --say ...``: the bricks are added, stacked and removed again in Gazebo."""
    from lynxmotion_al5d_description.msg import Pose
    poses = {}
    for colour in ('red', 'green', 'blue'):
        simulator.node.create_subscription(
            Pose, f'{NS}/{colour}/pose',
            lambda m, colour=colour: poses.__setitem__(colour, (m.position.x, m.position.y, m.position.z)), 10)
    try:
        output = simulator.run('command', '--say', 'setup', '--say', 'put red on blue',
                               '--say', 'put green on top of red')
        assert output.count('done:') == 2, output
        for colour, level in (('blue', 0), ('red', 1), ('green', 2)):
            x, y, z = poses[colour]
            assert math.hypot(x - 0.060, y - 0.160) < 0.005, f'{colour} at {poses[colour]}'
            assert abs(z - level * 0.0096) < 0.002, f'{colour} at height {z}'
    finally:
        simulator.run('command', '--say', 'clear')


def assert_near(pose, x, y, z):
    """The brick is at (x, y) m with its bottom at height z."""
    assert pose is not None, 'no pose from the simulator'
    assert math.hypot(pose[0] - x, pose[1] - y) < 0.006, f'at {pose}, not ({x}, {y})'
    assert abs(pose[2] - z) < 0.003, f'at height {pose[2]}, not {z}'


SEE = pytest.mark.parametrize('see', [(), ('--see',)], ids=['gazebo-poses', 'camera'])


@SEE
def test_the_tower_gets_built_seeing_or_not(simulator, see):
    poses = simulator.track('red', 'green', 'blue')
    try:
        output = simulator.run_live('command', *see, '--say', 'setup', '--say', 'stack blue red green at 0 210')
        assert 'done:' in output, output
        for colour, level in (('blue', 0), ('red', 1), ('green', 2)):
            assert_near(poses.get(colour), 0.0, 0.210, level * 0.0096)
    finally:
        simulator.run('command', '--say', 'clear')


@SEE
def test_a_missed_grasp_is_tried_again(simulator, see):
    """The brick is moved away while the arm is on its way: the gripper closes on nothing."""
    poses = simulator.track('red')
    moved = []

    def on_line(line):
        if 'plan: TransportAction red' in line and not moved:
            simulator.teleport('red', -0.060, 0.215, yaw=math.pi / 2)
            moved.append(line)

    try:
        output = simulator.run_live('command', *see, '--say', 'setup', '--say', 'move red to 0 215',
                                    on_line=on_line)
        assert moved, output
        assert 'nothing in the gripper' in output and 'attempt 2 of 3' in output, output
        assert_near(poses.get('red'), 0.0, 0.215, 0.0)
    finally:
        simulator.run('command', '--say', 'clear')


@SEE
def test_a_brick_that_slipped_is_picked_up_again(simulator, see):
    """The brick is taken out of the gripper on the way, as if it had slipped."""
    poses = simulator.track('red')
    done = threading.Event()

    def watch():
        while not done.is_set():
            if poses.get('red', (0, 0, 0))[2] > 0.03:       # lifted: take it away
                simulator.teleport('red', 0.0, 0.215, yaw=math.pi / 2)
                done.set()
            time.sleep(0.02)

    watcher = threading.Thread(target=watch, daemon=True)
    try:
        simulator.run('command', '--say', 'setup')
        watcher.start()
        output = simulator.run_live('command', *see, '--say', 'move red to 60 215')
        assert done.is_set(), output
        assert 'slipped out of the gripper' in output and 'attempt 2 of 3' in output, output
        assert_near(poses.get('red'), 0.060, 0.215, 0.0)
    finally:
        done.set()
        simulator.run('command', '--say', 'clear')


@SEE
def test_a_fallen_tower_is_planned_anew(simulator, see):
    """The brick under the destination is knocked away while the arm brings the next one."""
    poses = simulator.track('red', 'green', 'blue')
    knocked = []

    def on_line(line):
        if 'plan: TransportAction green' in line and not knocked:
            simulator.teleport('red', -0.050, 0.220, yaw=math.pi / 2)
            knocked.append(line)

    try:
        output = simulator.run_live('command', *see, '--say', 'setup', '--say', 'put red on blue',
                                    '--say', 'put green on top of red', on_line=on_line)
        assert knocked, output
        assert 'planning anew' in output, output
        assert_near(poses.get('red'), -0.050, 0.220, 0.0)
        assert_near(poses.get('green'), -0.050, 0.220, 0.0096)
    finally:
        simulator.run('command', '--say', 'clear')
