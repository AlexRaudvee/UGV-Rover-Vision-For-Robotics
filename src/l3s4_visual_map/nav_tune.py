#!/usr/bin/env python3
import argparse
from datetime import datetime
import json
import os
from pathlib import Path
import time

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import GetParameters, ListParameters, SetParameters
from rclpy.node import Node
import yaml

from corner_fixes import CORNER_RADIUS, COSTMAPS, FIXES

SHOW = {
    'controller_server': ['controller_plugins', 'CONTROLLER.plugin', 'CONTROLLER.primary_controller',
                          'PROGRESS.plugin', 'PROGRESS.movement_time_allowance', 'PROGRESS.required_movement_radius',
                          'CONTROLLER.angular_dist_threshold', 'CONTROLLER.rotate_to_heading_angular_vel',
                          'CONTROLLER.max_angular_accel', 'CONTROLLER.footprint_model.type',
                          'CONTROLLER.footprint_model.radius', 'CONTROLLER.footprint_model.vertices',
                          'CONTROLLER.min_obstacle_dist', 'CONTROLLER.inflation_dist', 'CONTROLLER.max_vel_x',
                          'CONTROLLER.max_vel_theta', 'GOAL.xy_goal_tolerance', 'GOAL.yaw_goal_tolerance'],
    'global_costmap/global_costmap': ['robot_radius', 'footprint', 'footprint_padding', 'resolution', 'plugins',
                                      'INFLATION.inflation_radius', 'INFLATION.cost_scaling_factor'],
    'local_costmap/local_costmap': ['robot_radius', 'footprint', 'footprint_padding', 'resolution', 'width',
                                    'height', 'plugins', 'INFLATION.inflation_radius',
                                    'INFLATION.cost_scaling_factor'],
    'planner_server': ['planner_plugins', 'GridBased.plugin', 'GridBased.tolerance', 'GridBased.use_astar',
                       'GridBased.allow_unknown'],
    'amcl': ['update_min_d', 'update_min_a', 'min_particles', 'max_particles', 'laser_likelihood_max_dist',
             'max_beams'],
}

READ = {
    ParameterType.PARAMETER_BOOL: 'bool_value', ParameterType.PARAMETER_INTEGER: 'integer_value',
    ParameterType.PARAMETER_DOUBLE: 'double_value', ParameterType.PARAMETER_STRING: 'string_value',
    ParameterType.PARAMETER_BYTE_ARRAY: 'byte_array_value', ParameterType.PARAMETER_BOOL_ARRAY: 'bool_array_value',
    ParameterType.PARAMETER_INTEGER_ARRAY: 'integer_array_value',
    ParameterType.PARAMETER_DOUBLE_ARRAY: 'double_array_value',
    ParameterType.PARAMETER_STRING_ARRAY: 'string_array_value',
}
CAST = {
    ParameterType.PARAMETER_BOOL: bool, ParameterType.PARAMETER_INTEGER: int,
    ParameterType.PARAMETER_DOUBLE: float, ParameterType.PARAMETER_STRING: str,
    ParameterType.PARAMETER_BOOL_ARRAY: lambda v: [bool(x) for x in v],
    ParameterType.PARAMETER_INTEGER_ARRAY: lambda v: [int(x) for x in v],
    ParameterType.PARAMETER_DOUBLE_ARRAY: lambda v: [float(x) for x in v],
    ParameterType.PARAMETER_STRING_ARRAY: lambda v: [str(x) for x in v],
}


def plain(kind, value):
    if kind in READ and kind not in (ParameterType.PARAMETER_BOOL, ParameterType.PARAMETER_INTEGER,
                                     ParameterType.PARAMETER_DOUBLE, ParameterType.PARAMETER_STRING):
        return list(value)
    return value


class Tuner(Node):
    def __init__(self, state_dir):
        super().__init__('nav_tune')
        self.state_dir = state_dir
        self.state_dir.mkdir(parents=True, exist_ok=True)
        self.backup_path = state_dir / 'nav_tune_backup.json'
        self.log_path = state_dir / 'nav_tune_log.txt'
        self.found = {}
        self.clients_by_name = {}
        self.declared = {}

    def node(self, name):
        if name in self.found:
            return self.found[name]
        deadline = time.time() + 4.
        while time.time() < deadline:
            for short, namespace in self.get_node_names_and_namespaces():
                full = namespace.rstrip('/') + '/' + short
                if full == '/' + name or full.endswith('/' + name):
                    self.found[name] = full
                    return full
            rclpy.spin_once(self, timeout_sec=.2)
        self.found[name] = None
        return None

    def call(self, node, kind, service, request):
        key = f'{node}/{service}'
        if key not in self.clients_by_name:
            client = self.create_client(kind, key)
            if not client.wait_for_service(timeout_sec=4.):
                self.destroy_client(client)
                raise RuntimeError(f'{node} does not answer {service}')
            self.clients_by_name[key] = client
        future = self.clients_by_name[key].call_async(request)
        rclpy.spin_until_future_complete(self, future, timeout_sec=6.)
        if not future.done() or future.result() is None:
            raise RuntimeError(f'{key} timed out')
        return future.result()

    def names(self, node):
        if node not in self.declared:
            reply = self.call(node, ListParameters, 'list_parameters', ListParameters.Request())
            self.declared[node] = set(reply.result.names)
        return self.declared[node]

    def get(self, node, names):
        out = {}
        for name in names:
            if name not in self.names(node):
                out[name] = (ParameterType.PARAMETER_NOT_SET, None)
                continue
            reply = self.call(node, GetParameters, 'get_parameters', GetParameters.Request(names=[name]))
            kind = reply.values[0].type if reply.values else ParameterType.PARAMETER_NOT_SET
            out[name] = (kind, plain(kind, getattr(reply.values[0], READ[kind])) if kind in READ else None)
        return out

    def first_string(self, node, names):
        for kind, value in self.get(node, names).values():
            if kind == ParameterType.PARAMETER_STRING and value:
                return value
            if kind == ParameterType.PARAMETER_STRING_ARRAY and value:
                return value[0]
        return None

    def prefix(self, node, placeholder):
        if placeholder == 'PROGRESS':
            name = self.first_string(node, ['progress_checker_plugin', 'progress_checker_plugins'])
            return name or self.by_suffix(node, '.movement_time_allowance')
        if placeholder == 'GOAL':
            name = self.first_string(node, ['goal_checker_plugins', 'goal_checker_plugin'])
            return name or self.by_suffix(node, '.xy_goal_tolerance')
        if placeholder == 'CONTROLLER':
            return self.first_string(node, ['controller_plugins'])
        if placeholder == 'INFLATION':
            plugins = self.get(node, ['plugins'])['plugins'][1] or []
            kinds = self.get(node, [f'{p}.plugin' for p in plugins])
            for plugin in plugins:
                if str(kinds[f'{plugin}.plugin'][1]).endswith('InflationLayer'):
                    return plugin
            return self.by_suffix(node, '.cost_scaling_factor')
        return None

    def by_suffix(self, node, suffix):
        for name in sorted(self.names(node)):
            if name.endswith(suffix):
                return name[:-len(suffix)]
        return None

    def resolve(self, node, name):
        head, _, rest = name.partition('.')
        if head in ('PROGRESS', 'GOAL', 'CONTROLLER', 'INFLATION'):
            prefix = self.prefix(node, head)
            return f'{prefix}.{rest}' if prefix else None
        return name

    def log(self, text):
        line = f'{datetime.now().isoformat(timespec="seconds")}  {text}'
        print(line)
        with open(self.log_path, 'a') as stream:
            stream.write(line + '\n')

    def set(self, node_name, name, value):
        node = self.node(node_name)
        if node is None:
            self.log(f'SKIP  {node_name} is not running')
            return False
        full = self.resolve(node, name)
        kind, old = self.get(node, [full])[full] if full else (ParameterType.PARAMETER_NOT_SET, None)
        if kind not in CAST:
            self.log(f'SKIP  {node} {full or name}: not a parameter of this setup')
            return False
        new = CAST[kind](value)
        backup = json.loads(self.backup_path.read_text()) if self.backup_path.exists() else {}
        backup.setdefault(f'{node}|{full}', dict(node=node, name=full, value=old))
        self.backup_path.write_text(json.dumps(backup, indent=2))
        message = ParameterValue(type=kind)
        setattr(message, READ[kind], new)
        reply = self.call(node, SetParameters, 'set_parameters',
                          SetParameters.Request(parameters=[Parameter(name=full, value=message)]))
        result = reply.results[0]
        now = self.get(node, [full])[full][1]
        state = 'OK   ' if result.successful and now == new else 'FAIL '
        reason = f' ({result.reason})' if result.reason else ''
        self.log(f'{state} {node} {full}: {old} -> {now}{reason}')
        return result.successful and now == new

    def show(self, save=True):
        snapshot = {}
        for node_name, names in SHOW.items():
            node = self.node(node_name)
            print(f'\n{node_name}: ' + ('NOT RUNNING' if node is None else node))
            if node is None:
                continue
            values = {}
            for name in names:
                full = self.resolve(node, name)
                kind, value = self.get(node, [full])[full] if full else (ParameterType.PARAMETER_NOT_SET, None)
                values[full or name] = value
                print(f'  {full or name:52s} {"-" if kind not in READ else value}')
            snapshot[node_name] = values
        self.warn(snapshot)
        if save:
            path = self.state_dir / f'nav_settings_{datetime.now():%Y%m%d_%H%M%S}.json'
            path.write_text(json.dumps(snapshot, indent=2))
            print(f'\nSaved these values to {path}')
        return snapshot

    def warn(self, snapshot):
        notes = []
        for costmap in COSTMAPS:
            values = snapshot.get(costmap, {})
            radius, footprint = values.get('robot_radius'), values.get('footprint')
            if (not footprint or footprint == '[]') and radius is not None and radius < CORNER_RADIUS:
                notes.append(f'{costmap} sees the rover as a {radius} m circle; its corners reach '
                             f'{CORNER_RADIUS} m. Try: apply footprint')
        radii = []
        for costmap in COSTMAPS:
            for key, value in snapshot.get(costmap, {}).items():
                if key.endswith('.inflation_radius'):
                    radii.append(value)
        if len(radii) == 2 and radii[0] != radii[1]:
            notes.append(f'Global and local inflation differ ({radii[0]} vs {radii[1]} m). Try: apply inflation')
        controller = snapshot.get('controller_server', {})
        for key, value in controller.items():
            if key.endswith('.movement_time_allowance') and value is not None and value <= 10:
                notes.append(f'Progress checker gives up after {value} s; turning on the spot does not count '
                             'as progress. Try: apply progress')
            if key.endswith('footprint_model.radius') and value is not None and value < CORNER_RADIUS:
                kind = controller.get(key.replace('radius', 'type'))
                if kind in (None, 'circular'):
                    notes.append(f'TEB checks obstacles with a {value} m circle (changing it needs a relaunch '
                                 'with a params file)')
        print('\nThings that can make corners fail:' if notes else '\nNo obvious corner problems in these values.')
        for note in notes:
            print(f'  - {note}')

    def restore(self):
        if not self.backup_path.exists():
            print('Nothing to restore: no changes were made with this tool')
            return
        backup = json.loads(self.backup_path.read_text())
        for entry in backup.values():
            self.set_exact(entry['node'], entry['name'], entry['value'])
        done = self.backup_path.with_name(f'nav_tune_backup_restored_{datetime.now():%Y%m%d_%H%M%S}.json')
        self.backup_path.rename(done)
        print(f'Restored {len(backup)} values (backup kept as {done.name})')

    def set_exact(self, node, name, value):
        kind = self.get(node, [name])[name][0]
        message = ParameterValue(type=kind)
        setattr(message, READ[kind], CAST[kind](value))
        result = self.call(node, SetParameters, 'set_parameters',
                           SetParameters.Request(parameters=[Parameter(name=name, value=message)])).results[0]
        self.log(f'{"OK   " if result.successful else "FAIL "} restore {node} {name} -> {value}')

    def clear(self):
        try:
            from nav2_msgs.srv import ClearEntireCostmap
        except ImportError:
            print('clear needs nav2_msgs: run it where Nav2 is installed (the rover)')
            return
        for costmap in COSTMAPS:
            short = costmap.split('/')[0]
            node = self.node(costmap)
            if node is None:
                continue
            namespace = node.rsplit('/', 1)[0]
            self.call(namespace, ClearEntireCostmap, f'clear_entirely_{short}', ClearEntireCostmap.Request())
            self.log(f'OK    cleared {short}')


def main():
    parser = argparse.ArgumentParser(
        description='Look at and change the Nav2 settings that matter for corners, while Nav2 runs')
    commands = parser.add_subparsers(dest='command', required=True)
    commands.add_parser('show', help='print the current values and likely corner problems')
    apply = commands.add_parser('apply', help='apply one or more fixes')
    apply.add_argument('fixes', nargs='+', choices=sorted(FIXES))
    one = commands.add_parser('set', help='set any parameter, e.g. set amcl update_min_a 0.15')
    one.add_argument('node')
    one.add_argument('name')
    one.add_argument('value')
    commands.add_parser('restore', help='put back every value changed with this tool')
    commands.add_parser('clear', help='clear both costmaps (removes false obstacle marks)')
    commands.add_parser('list', help='list the fixes')
    parser.add_argument('--state-dir', type=Path,
                        default=Path(os.environ.get('TRIAL_DIR', Path.home() / 'lab3_trials')))
    args = parser.parse_args()

    if args.command == 'list':
        for name, (text, changes) in FIXES.items():
            print(f'{name:13s} {text}')
            for node, param, value in changes:
                print(f'{"":13s}   {node} {param} = {value}')
        return
    rclpy.init()
    tuner = Tuner(args.state_dir)
    try:
        if args.command == 'show':
            tuner.show()
        elif args.command == 'apply':
            for fix in args.fixes:
                text, changes = FIXES[fix]
                tuner.log(f'APPLY {fix}: {text}')
                results = [tuner.set(node, name, value) for node, name, value in changes]
                print(f'  {sum(results)} of {len(results)} changes in place')
            print(f'Undo everything with: {Path(__file__).name} restore')
        elif args.command == 'set':
            tuner.log(f'SET   {args.node} {args.name} = {args.value}')
            tuner.set(args.node, args.name, yaml.safe_load(args.value))
        elif args.command == 'restore':
            tuner.restore()
        elif args.command == 'clear':
            tuner.clear()
    except RuntimeError as error:
        print(f'Error: {error}. Is Nav2 running, with the same ROS_DOMAIN_ID as this terminal?')
    finally:
        tuner.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
