"""
Swap slam_toolbox between mapping and localization on demand, on one map.

/localization (SetBool): true saves the map and replaces the mapping node with
localization_slam_toolbox_node; false replaces it with a mapping node that loads the same map and
adds to it. Only one slam_toolbox process exists at any time.

The session has a "current map" once a map is saved, or if one was loaded at launch.
/save_map (SetBool): saves over the current map; saves a new one if there is none.
It works while mapping only: the localization node cannot save. So the switch to localization
saves first, and the switch back to mapping does not.
/map_status (String, latched): what is happening to the map, for people.
/clear_map (Trigger): while mapping, empties the map in memory; while localizing, drops the recent
scans by loading the saved map again at the robot's pose. Saved map files are not touched.
"""

from datetime import datetime
import glob
import os
import shutil
import signal
import subprocess
import time

from action_msgs.msg import GoalStatus, GoalStatusArray
from action_msgs.srv import CancelGoal
from ament_index_python.packages import get_package_prefix, get_package_share_directory
from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav2_msgs.srv import ClearEntireCostmap
from rcl_interfaces.srv import GetParameters
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, LivelinessPolicy, QoSProfile, ReliabilityPolicy
from rclpy.service_introspection import ServiceIntrospectionState
from slam_toolbox.srv import Reset
from std_msgs.msg import String
from std_srvs.srv import SetBool, Trigger
import yaml

MAP_FILES = ('.yaml', '.pgm', '.posegraph', '.data')

# Latched, as on /twist_switch: a late listener learns the current mode.
STATE_QOS = QoSProfile(
    depth=2,
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    liveliness=LivelinessPolicy.AUTOMATIC,
    liveliness_lease_duration=Duration(seconds=1),
)


def map_stem(folder):
    """Return the file name, without extension, of the map in a folder ('map' if it has none)."""
    for path in sorted(glob.glob(os.path.join(folder, '*.yaml'))):
        stem = os.path.splitext(os.path.basename(path))[0]
        if stem != 'starting_pose':
            return stem
    return 'map'


def is_saved(folder):
    """Return True once every file of a save is in the folder and not empty."""
    names = [f'map{ext}' for ext in MAP_FILES] + ['starting_pose.yaml']
    paths = [os.path.join(folder, name) for name in names]
    return all(os.path.isfile(p) and os.path.getsize(p) > 0 for p in paths)


def merge_save(new, origin):
    """
    Move a complete save into the session's map folder, under that folder's file names.

    The files it replaces are first copied to <origin>/previous/<name of the new save>, so no
    version is ever lost. Filter masks are left alone: they may have been drawn by hand.
    """
    stem = map_stem(origin)
    names = [f'{stem}{ext}' for ext in MAP_FILES] + ['starting_pose.yaml']
    previous = os.path.join(origin, 'previous', os.path.basename(new))
    os.makedirs(previous, exist_ok=True)
    for name in names:
        if os.path.isfile(os.path.join(origin, name)):
            shutil.copy2(os.path.join(origin, name), previous)
    with open(os.path.join(new, 'map.yaml')) as f:
        info = yaml.safe_load(f)
    info['image'] = f'{stem}.pgm'
    with open(os.path.join(new, 'map.yaml'), 'w') as f:
        yaml.safe_dump(info, f)
    for ext in MAP_FILES:
        os.replace(os.path.join(new, f'map{ext}'), os.path.join(origin, f'{stem}{ext}'))
    os.replace(os.path.join(new, 'starting_pose.yaml'), os.path.join(origin, 'starting_pose.yaml'))
    shutil.rmtree(new)


class SlamSwap:
    """The /localization service of map_saver_node."""

    def __init__(self, node):
        """Create the service and the clients it calls."""
        self.localizing = False
        self._node = node
        self._child = None  # the slam_toolbox this node started, if any
        self._folder = None  # the session's map; '' once cleared: the next save starts a new one
        self._busy = False  # one map action at a time
        self._patrolling = False
        group = node.group

        def client(srv_type, name):
            return node.create_client(srv_type, name, callback_group=group)

        self._waypoint_follow = client(SetBool, 'waypoint_follow')
        self._cancel_goals = client(CancelGoal, 'navigate_to_pose/_action/cancel_goal')
        self._change_state = client(ChangeState, 'slam_toolbox/change_state')
        self._parameters = client(GetParameters, 'slam_toolbox/get_parameters')
        self._reset = client(Reset, 'slam_toolbox/reset')
        self._clear_costmaps = [
            client(ClearEntireCostmap, f'{name}_costmap/clear_entirely_{name}_costmap')
            for name in ('global', 'local')
        ]
        node.create_service(Trigger, 'clear_map', self._handle_clear, callback_group=group)
        self._status = node.create_publisher(String, 'map_status', STATE_QOS)
        self._first_status = node.create_timer(2.0, self._on_first_status, callback_group=group)
        # A cancelled goal only makes a patrol skip to its next waypoint, so know if one runs.
        node.create_subscription(
            GoalStatusArray, 'follow_waypoints/_action/status', self._on_patrol_status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL), callback_group=group,
        )
        service = node.create_service(SetBool, 'localization', self._handle, callback_group=group)
        service.configure_introspection(
            node.get_clock(), STATE_QOS, ServiceIntrospectionState.CONTENTS
        )

    def _on_patrol_status(self, message):
        running = (GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING)
        self._patrolling = any(s.status in running for s in message.status_list)

    async def _run(self, response, action, label):
        """Run one map action at a time, and report its outcome."""
        if self._busy:
            response.success, response.message = False, 'Map busy, try again'
            return response
        self._busy = True
        try:
            await self._resolve_folder()
            response.message = await action()
            response.success = True
            self._node.get_logger().info(response.message)
            self._show(response.message)
        except Exception as error:  # the caller gets the reason, and the node stays up
            response.success, response.message = False, f'{label} failed: {error}'
            self._node.get_logger().error(response.message)
            self._show(response.message)
        finally:
            self._busy = False
        return response

    def _show(self, note=''):
        """Publish the mode, the current map and the latest thing that happened to it."""
        mode = 'Localization' if self.localizing else 'Mapping'
        name = os.path.basename(self._folder) if self._folder else 'not saved yet'
        text = f'{mode} · Map {name}'
        if note:
            text += f' · {note} ({datetime.now():%H:%M})'
        self._status.publish(String(data=text))

    async def _on_first_status(self):
        """Say once, when slam_toolbox is up, which map the stack was started with."""
        if self._busy or not self._parameters.service_is_ready():
            return
        self._busy = True
        try:
            await self._resolve_folder()
            self._show()
            self._first_status.cancel()
        finally:
            self._busy = False

    async def _resolve_folder(self):
        """Take the map loaded at launch as the current one."""
        if self._folder is None:
            self._folder = await self._loaded_map() or ''

    async def handle_save(self, request, response):
        """/save_map: over the current map, or a new one if there is none."""
        if not request.data:
            response.success, response.message = True, 'No-op (set data: true to save).'
            return response
        if self.localizing:
            response.success, response.message = False, 'Save map works in Mapping only'
            return response
        return await self._run(response, self._save, 'Save')

    async def _handle(self, request, response):
        """/localization: change mode if asked for the other one."""
        async def switch():
            if request.data == self.localizing:
                return 'Already in Localization' if request.data else 'Already in Mapping'
            return await (self._to_localization() if request.data else self._to_mapping())

        return await self._run(response, switch, 'Switch')

    async def _handle_clear(self, _request, response):
        async def clear():
            await self._stop_navigation()
            message = await (self._reload_map() if self.localizing else self._empty_map())
            for costmap in self._clear_costmaps:
                if costmap.service_is_ready():
                    request = ClearEntireCostmap.Request()
                    await self._node.wait(costmap.call_async(request), 5.0)
            return message

        return await self._run(response, clear, 'Clear')

    async def _empty_map(self):
        self._show('Clearing the map')
        reply = await self._node.call(self._reset, Reset.Request(), 30.0)
        if reply.result != Reset.Response.RESULT_SUCCESS:
            raise RuntimeError('slam_toolbox did not reset')
        # Never write the new map over the one that was loaded.
        self._folder = ''
        return 'Map cleared'

    async def _reload_map(self):
        # Not the reset service: it would empty the loaded map too.
        self._show('Reloading the map')
        pose = await self._node.pose()
        await self.stop_slam()
        await self._start_slam('localization', pose)
        return 'Map reloaded'

    async def _stop_navigation(self):
        """Stop the patrol and the goal before the map changes. The drive mode stays as it is."""
        calls = [(self._cancel_goals, CancelGoal.Request())]
        if self._patrolling:
            calls.insert(0, (self._waypoint_follow, SetBool.Request(data=False)))
        for client, request in calls:
            if client.service_is_ready():
                await self._node.wait(client.call_async(request), 5.0)

    async def _loaded_map(self):
        """Return the folder of the map that slam_toolbox was launched with, or None."""
        request = GetParameters.Request(names=['map_file_name'])
        reply = await self._node.call(self._parameters, request, 30.0)
        path = reply.values[0].string_value if reply.values else ''
        return os.path.dirname(path) if path else None

    async def _save(self, doing='Saving the map'):
        """Save the map, over the current one if there is one, and wait until it is on disk."""
        current = self._folder
        self._show(doing)
        new = await self._node.save()
        if not is_saved(new):
            raise RuntimeError('the map was not saved; nothing changed')
        if current:
            merge_save(new, current)
            return 'Current map overwritten'
        self._folder = new
        return 'New map saved'

    async def _to_localization(self):
        await self._stop_navigation()
        await self._save('Switching to Localization: saving the map')
        pose = await self._node.pose()
        self._show('Switching to Localization: loading the map')
        await self.stop_slam()
        try:
            await self._start_slam('localization', pose)
        except Exception:
            await self.stop_slam()
            await self._start_slam('mapping', pose)
            raise
        self.localizing = True
        return 'Switched to Localization'

    async def _to_mapping(self):
        await self._stop_navigation()
        pose = await self._node.pose()
        self._show('Switching to Mapping: loading the map')
        await self.stop_slam()
        try:
            await self._start_slam('mapping', pose)
        except Exception:
            await self.stop_slam()
            await self._start_slam('localization', pose)
            raise
        self.localizing = False
        return 'Switched to Mapping'

    async def stop_slam(self):
        """Stop the slam_toolbox that runs: ours, or the one from the same launch."""
        if self._child is not None:
            # One that crashed is gone already.
            pids = [self._child.pid] if self._child.poll() is None else []
        else:
            # Siblings only, so that another stack on this computer is never touched.
            found = subprocess.run(
                ['pgrep', '-P', str(os.getppid()), '-f', r'lib/slam_toolbox/\w+_toolbox_node'],
                capture_output=True, text=True,
            )
            pids = [int(p) for p in found.stdout.split()]
        # Forced on purpose: the map is already on disk, and slam_toolbox can abort while it shuts
        # down (it publishes after its session closed), whose crash dump stalls the whole robot.
        for pid in pids:
            os.kill(pid, signal.SIGKILL)
        deadline = time.monotonic() + 15.0
        for pid in pids:
            while self._alive(pid) and time.monotonic() < deadline:
                await self._node.sleep(0.2)
        self._child = None
        # Let discovery forget the old node, so the next calls reach the new one.
        while self._change_state.service_is_ready() and time.monotonic() < deadline:
            await self._node.sleep(0.2)

    def _alive(self, pid):
        if self._child is not None and pid == self._child.pid:
            return self._child.poll() is None
        try:
            with open(f'/proc/{pid}/stat') as f:
                return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
        except FileNotFoundError:
            return False

    async def _start_slam(self, mode, pose):
        """Start one slam_toolbox on the session's map at the pose, and activate it."""
        node = self._node
        map_frame = node.get_parameter('map_frame').value
        binary = f"{'async' if mode == 'mapping' else 'localization'}_slam_toolbox_node"
        values = {
            'mode': mode,
            'use_lifecycle_manager': 'false',
            'use_sim_time': str(node.get_parameter('use_sim_time').value).lower(),
            'map_frame': map_frame,
            'odom_frame': f'{map_frame[:-3]}odom',
            'base_frame': node.get_parameter('base_frame').value,
            'map_file_name': os.path.join(self._folder, map_stem(self._folder)),
            'map_start_pose': '[' + ', '.join(f'{v:.4f}' for v in pose) + ']',
        }
        command = [
            os.path.join(get_package_prefix('slam_toolbox'), 'lib', 'slam_toolbox', binary),
            '--ros-args', '-r', '__node:=slam_toolbox', '-r', f'__ns:={node.get_namespace()}',
            '-r', '/map:=map', '-r', '/map_metadata:=map_metadata',
            '-r', '/diagnostics:=diagnostics',
            '--params-file', os.path.join(
                get_package_share_directory('lekiwi_navigation'),
                'config', 'nav2', 'slam_toolbox.yaml',
            ),
        ]
        for name, value in values.items():
            command += ['-p', f'{name}:={value}']
        # slam_toolbox can crash as it starts (a segmentation fault), so it gets a second try.
        for attempt in (1, 2):
            self._child = subprocess.Popen(command)
            try:
                for transition in (Transition.TRANSITION_CONFIGURE,
                                   Transition.TRANSITION_ACTIVATE):
                    await self._change(transition, mode)
                return
            except RuntimeError:
                if attempt == 2 or self._child.poll() is None:
                    raise
                node.get_logger().warning(f'The {mode} node crashed at start; starting it again')
                await self.stop_slam()

    async def _change(self, transition, mode):
        """Run one lifecycle transition of the new node, and give up at once if it exits."""
        client = self._change_state
        deadline = time.monotonic() + 100.0

        def check():
            if self._child.poll() is not None:
                raise RuntimeError(f'the {mode} node crashed')
            if time.monotonic() > deadline:
                raise RuntimeError(f'the {mode} node did not answer')

        while not client.service_is_ready():
            check()
            await self._node.sleep(0.2)
        request = ChangeState.Request()
        request.transition.id = transition
        future = client.call_async(request)
        while not await self._node.wait(future, 1.0):
            try:
                check()
            except RuntimeError:
                client.remove_pending_request(future)
                raise
        if not future.result().success:
            raise RuntimeError(f'the {mode} node did not start')

    def shutdown(self):
        """Stop the slam_toolbox this node started, when the stack stops."""
        if self._child is not None and self._child.poll() is None:
            self._child.send_signal(signal.SIGINT)
            try:
                self._child.wait(timeout=10.0)
            except subprocess.TimeoutExpired:
                self._child.kill()
