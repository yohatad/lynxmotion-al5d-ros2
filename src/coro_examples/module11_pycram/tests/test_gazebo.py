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
DOMAIN = 58


class Simulator:
    """The AL5D in a headless Gazebo, with the poses of the bricks as Gazebo reports them."""

    def __init__(self, log):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        self.env = dict(os.environ, ROS_DOMAIN_ID=str(DOMAIN), GZ_PARTITION=f'pycram_test_{os.getpid()}')
        self.process = subprocess.Popen(
            ['ros2', 'launch', 'lynxmotion_al5d_description', 'sim.launch.py', 'headless:=true'],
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
