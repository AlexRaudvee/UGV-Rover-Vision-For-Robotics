#!/usr/bin/env python3
import argparse
import csv
import json
import math
from pathlib import Path
import re
import sys

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / 'src' / 'l3s1_mapping'))
from l3s1_mapping.maze_route import load_map


RESULTS = {4: 'SUCCEEDED', 5: 'CANCELED', 6: 'ABORTED'}
EVENTS = {
    'no progress': r'failed to make progress',
    'recovery': r'running (spin|backup|back_up|wait|drive_on_heading|assisted_teleop)|turning .* for spin',
    'planning failed': r'failed to create plan|no valid path|failed to plan|could not find a path',
    'collision ahead': r'collision ahead|in collision',
    'infeasible trajectory': r'not feasible|infeasible',
    'goal failed': r'goal failed|goal was aborted|navigation failed|aborting',
}
MARKERS = {
    'no progress': ('X', 'tab:red'), 'recovery': ('v', 'tab:orange'), 'planning failed': ('P', 'tab:purple'),
    'collision ahead': ('D', 'tab:brown'), 'infeasible trajectory': ('d', 'tab:pink'), 'goal failed': ('x', 'k'),
}


def read_bag(path, topics):
    import rosbag2_py
    from rclpy.serialization import deserialize_message
    from rosidl_runtime_py.utilities import get_message

    storage = 'mcap' if path.suffix == '.mcap' or any(path.glob('*.mcap')) else 'sqlite3'
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id=storage),
                rosbag2_py.ConverterOptions('cdr', 'cdr'))
    types = {}
    for topic in reader.get_all_topics_and_types():
        if topic.name in topics:
            try:
                types[topic.name] = get_message(topic.type)
            except (AttributeError, ModuleNotFoundError, ValueError):
                print(f'  skipping {topic.name}: {topic.type} is not installed here')
    if not types:
        return
    reader.set_filter(rosbag2_py.StorageFilter(topics=list(types)))
    while reader.has_next():
        topic, data, stamp = reader.read_next()
        yield topic, deserialize_message(data, types[topic]), stamp * 1e-9


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def load_trial(path, odom_topics):
    status_topics = ['/navigate_to_pose/_action/status', '/navigate_through_poses/_action/status']
    feedback_topics = ['/navigate_to_pose/_action/feedback', '/navigate_through_poses/_action/feedback']
    topics = ['/amcl_pose', '/goal_pose', '/rosout', '/cmd_vel', *odom_topics, *status_topics, *feedback_topics]
    data = dict(amcl=[], goal_poses=[], logs=[], cmd=[], odom={name: [] for name in odom_topics}, goals={},
                recoveries={})
    first = last = None
    for topic, message, t in read_bag(path, topics):
        first = t if first is None else first
        last = t
        if topic == '/amcl_pose':
            pose = message.pose.pose
            data['amcl'].append((t, pose.position.x, pose.position.y, yaw_of(pose.orientation)))
        elif topic == '/goal_pose':
            data['goal_poses'].append((t, message.pose.position.x, message.pose.position.y))
        elif topic == '/rosout':
            data['logs'].append((t, message.name, message.msg))
        elif topic == '/cmd_vel':
            data['cmd'].append((t, message.linear.x, message.angular.z))
        elif topic in odom_topics and hasattr(message, 'twist'):
            pose, twist = message.pose.pose, message.twist.twist
            data['odom'][topic].append((t, pose.position.x, pose.position.y, yaw_of(pose.orientation),
                                        twist.linear.x, twist.angular.z))
        elif topic in status_topics:
            for status in message.status_list:
                key = bytes(status.goal_info.goal_id.uuid).hex()
                goal = data['goals'].setdefault(key, dict(action=topic.split('/')[1], start=t, end=None,
                                                          result='UNFINISHED'))
                if status.status in RESULTS and goal['end'] is None:
                    goal['end'], goal['result'] = t, RESULTS[status.status]
        elif topic in feedback_topics:
            key = bytes(message.goal_id.uuid).hex()
            data['recoveries'][key] = max(data['recoveries'].get(key, 0), message.feedback.number_of_recoveries)
    data['start'], data['end'] = first or 0., last or 0.
    data['amcl'] = np.array(data['amcl']).reshape(-1, 4)
    data['goal_poses'] = np.array(data['goal_poses']).reshape(-1, 3)
    data['cmd'] = np.array(data['cmd']).reshape(-1, 3)
    odom = [(name, np.array(rows)) for name, rows in data['odom'].items() if rows]
    data['odom_topic'], data['odom'] = odom[0] if odom else (None, np.empty((0, 6)))
    if len(data['amcl']):
        data['track'], data['track_label'] = data['amcl'], 'driven path (AMCL, map frame)'
    else:
        data['track'], data['track_label'] = data['odom'][:, :4], f'driven path ({data["odom_topic"]}, odometry frame)'
    return data


def goal_list(data):
    goals = sorted(data['goals'].items(), key=lambda item: item[1]['start'])
    if not goals and not len(data['goal_poses']):
        return [dict(key=None, action='whole recording', start=data['start'], end=data['end'], result='NO GOALS')]
    if not goals:
        times = list(data['goal_poses'][:, 0]) + [data['end']]
        return [dict(key=None, action='goal_pose', start=times[i], end=times[i + 1], result='UNKNOWN')
                for i in range(len(times) - 1)]
    out = []
    for key, goal in goals:
        goal = dict(goal, key=key)
        if goal['end'] is None:
            goal['end'] = data['end']
        out.append(goal)
    return out


def pose_at(track, t):
    if not len(track):
        return None
    index = max(int(np.searchsorted(track[:, 0], t, side='right')) - 1, 0)
    return track[index, 1:3]


def stuck_spans(track, start, end, seconds, distance, angle):
    inside = track[(track[:, 0] >= start) & (track[:, 0] <= end)]
    if len(inside) < 2:
        return []
    keep = np.r_[True, np.diff(np.floor(inside[:, 0] * 5)) > 0]
    t, x, y = inside[keep, 0], inside[keep, 1], inside[keep, 2]
    yaw = np.unwrap(inside[keep, 3])
    spans = []
    for i in range(len(t)):
        j = int(np.searchsorted(t, t[i] + seconds))
        if j >= len(t):
            break
        moved = np.hypot(x[i:j + 1] - x[i], y[i:j + 1] - y[i]).max()
        turned = np.abs(yaw[i:j + 1] - yaw[i]).max()
        if moved < distance and turned < angle:
            if spans and t[i] <= spans[-1][1]:
                spans[-1][1] = t[j]
            else:
                spans.append([t[i], t[j]])
    return spans


def stuck_kind(cmd, start, end):
    if not len(cmd):
        return 'no command data'
    inside = cmd[(cmd[:, 0] >= start) & (cmd[:, 0] <= end)]
    if not len(inside):
        return 'waiting'
    commanded = (np.abs(inside[:, 1]) > .02) | (np.abs(inside[:, 2]) > .1)
    return 'blocked' if commanded.mean() >= .5 else 'waiting'


def median_share(ratio, mask):
    return round(float(np.median(ratio[mask])), 2) if mask.sum() >= 10 else None


def turn_response(cmd, odom):
    if len(cmd) < 2 or len(odom) < 2:
        return None, None
    t, v, w = cmd.T
    earlier = np.interp(t - .5, t, w)
    steady = (np.abs(w) > .2) & (np.abs(earlier) > .2) & (np.sign(w) == np.sign(earlier))
    ratio = np.interp(t, odom[:, 0], odom[:, 5]) / np.where(steady, w, 1.)
    return median_share(ratio, steady & (np.abs(v) < .02)), median_share(ratio, steady & (np.abs(v) >= .02))


STUCK_STYLE = {
    'blocked': ('red', 'stuck, wheels commanded (blocked or slipping)'),
    'waiting': ('darkorange', 'stuck, nothing commanded (controller stopped)'),
    'no command data': ('gray', 'stuck (no /cmd_vel recorded)'),
}


def events_from_logs(logs):
    found = []
    for t, node, text in logs:
        for kind, pattern in EVENTS.items():
            if re.search(pattern, text, re.IGNORECASE):
                found.append((t, kind, node, text))
                break
    return found


def analyse(path, args):
    print(f'Reading {path}')
    data = load_trial(path, args.odom_topic)
    motion = data['odom'][:, :4] if len(data['odom']) else data['amcl']
    goals = goal_list(data)
    events = events_from_logs(data['logs'])
    rows = []
    for number, goal in enumerate(goals, 1):
        before = data['goal_poses'][data['goal_poses'][:, 0] <= goal['start'] + 1.]
        target = before[-1, 1:3] if len(before) else None
        spans = stuck_spans(motion, goal['start'], goal['end'], args.stuck_seconds, args.stuck_distance,
                            math.radians(args.stuck_angle))
        spans = [(start, end, stuck_kind(data['cmd'], start, end)) for start, end in spans]
        track = data['track']
        path_xy = track[(track[:, 0] >= goal['start']) & (track[:, 0] <= goal['end']), 1:3]
        final = pose_at(track, goal['end'])
        in_goal = [e for e in events if goal['start'] <= e[0] <= goal['end']]
        goal.update(number=number, target=target, spans=spans)
        rows.append(dict(
            goal=number, action=goal['action'], result=goal['result'],
            goal_x=None if target is None else round(float(target[0]), 3),
            goal_y=None if target is None else round(float(target[1]), 3),
            start_s=round(goal['start'] - data['start'], 1), duration_s=round(goal['end'] - goal['start'], 1),
            driven_m=round(float(np.sum(np.hypot(*np.diff(path_xy, axis=0).T))), 2) if len(path_xy) > 1 else 0.,
            final_error_m=None if target is None or final is None else round(float(np.linalg.norm(final - target)), 3),
            stuck_episodes=len(spans), stuck_s=round(sum(end - start for start, end, _ in spans), 1),
            stuck_blocked=sum(kind == 'blocked' for _, _, kind in spans),
            stuck_waiting=sum(kind == 'waiting' for _, _, kind in spans),
            recoveries=data['recoveries'].get(goal.get('key'), sum(e[1] == 'recovery' for e in in_goal)),
            no_progress_messages=sum(e[1] == 'no progress' for e in in_goal),
            planning_failures=sum(e[1] == 'planning failed' for e in in_goal),
        ))
    return data, goals, events, rows


def plot_map(out, name, map_yaml, data, goals, events):
    fig, ax = plt.subplots(figsize=(11, 7))
    if map_yaml:
        pixels, _, resolution, origin = load_map(map_yaml)
        height, width = pixels.shape
        ax.imshow(pixels, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
                  extent=[origin[0], origin[0] + width * resolution, origin[1], origin[1] + height * resolution])
    track = data['track']
    if len(track):
        ax.plot(track[:, 1], track[:, 2], '-', color='tab:blue', lw=1.2, label=data['track_label'])
        ax.plot(*track[0, 1:3], 's', color='tab:blue', ms=8, label='start of recording')
    kinds = set()
    for goal in goals:
        if goal['target'] is not None:
            color = 'tab:green' if goal['result'] == 'SUCCEEDED' else 'tab:red'
            ax.plot(*goal['target'], '*', color=color, ms=14, mec='k')
            ax.annotate(str(goal['number']), goal['target'], xytext=(6, 6), textcoords='offset points',
                        fontsize=11, weight='bold')
        for start, _, kind in goal['spans']:
            where = pose_at(track, start)
            if where is not None:
                ax.plot(*where, 'o', ms=13, mfc='none', mec=STUCK_STYLE[kind][0], mew=2)
                kinds.add(kind)
    if any(goal['target'] is not None for goal in goals):
        ax.plot([], [], '*', color='tab:green', ms=12, mec='k', label='goal reached')
        ax.plot([], [], '*', color='tab:red', ms=12, mec='k', label='goal not reached')
    for kind in sorted(kinds):
        color, label = STUCK_STYLE[kind]
        ax.plot([], [], 'o', ms=11, mfc='none', mec=color, mew=2, label=label)
    for kind, (marker, color) in MARKERS.items():
        spots = [pose_at(track, t) for t, k, _, _ in events if k == kind]
        spots = [s for s in spots if s is not None]
        if spots:
            spots = np.array(spots)
            ax.plot(spots[:, 0], spots[:, 1], marker, color=color, ms=8, ls='none', label=kind)
    if len(track):
        ax.set_xlim(track[:, 1].min() - 1, track[:, 1].max() + 1)
        ax.set_ylim(track[:, 2].min() - 1, track[:, 2].max() + 1)
    ax.set_aspect('equal')
    ax.set_xlabel('x [m]')
    ax.set_ylabel('y [m]')
    ax.set_title(f'Trial {name}')
    ax.legend(loc='upper left', bbox_to_anchor=(1.01, 1), fontsize=8)
    fig.savefig(out / f'{name}_map.png', dpi=200, bbox_inches='tight')
    plt.close(fig)


def plot_timeline(out, name, data, goals, events):
    odom = data['odom']
    if not len(odom):
        return
    t0 = data['start']
    cmd = data['cmd']
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(12, 5), sharex=True)
    top.plot(odom[:, 0] - t0, odom[:, 4], lw=.8, label=f'measured ({data["odom_topic"]})')
    bottom.plot(odom[:, 0] - t0, odom[:, 5], lw=.8, color='tab:purple', label=f'measured ({data["odom_topic"]})')
    if len(cmd):
        top.plot(cmd[:, 0] - t0, cmd[:, 1], '--', lw=.7, color='gray', label='commanded (/cmd_vel)')
        bottom.plot(cmd[:, 0] - t0, cmd[:, 2], '--', lw=.7, color='gray', label='commanded (/cmd_vel)')
    for goal in goals:
        color = {'SUCCEEDED': 'tab:green', 'NO GOALS': 'white'}.get(goal['result'], 'tab:red')
        for ax in (top, bottom):
            ax.axvspan(goal['start'] - t0, goal['end'] - t0, color=color, alpha=.08)
            for start, end, kind in goal['spans']:
                ax.axvspan(start - t0, end - t0, color=STUCK_STYLE[kind][0], alpha=.3)
        top.annotate(str(goal['number']), (goal['start'] - t0, 1), xycoords=('data', 'axes fraction'),
                     xytext=(2, -12), textcoords='offset points', weight='bold')
    for t, kind, _, _ in events:
        marker, color = MARKERS[kind]
        top.plot(t - t0, 0, marker, color=color, ms=7)
    top.set_ylabel('forward speed [m/s]')
    bottom.set_ylabel('turn rate [rad/s]')
    bottom.set_xlabel('time [s]')
    top.legend(loc='upper right', fontsize=8)
    top.set_title(f'Trial {name}: goals shaded (green reached, red not); stuck: red = wheels commanded, '
                  'orange = nothing commanded')
    fig.savefig(out / f'{name}_timeline.png', dpi=200, bbox_inches='tight')
    plt.close(fig)


def write_csv(path, rows):
    if not rows:
        return
    with open(path, 'w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    parser = argparse.ArgumentParser(description='Figures and numbers from recorded Nav2 trials')
    parser.add_argument('bags', type=Path, nargs='+', help='trial bag folders from record_trial.sh, or .mcap files')
    parser.add_argument('--map', type=Path, help='map YAML used in the trial (drawn behind the path)')
    parser.add_argument('--output', type=Path, help='output folder (default: next to the bags)')
    parser.add_argument('--odom-topic', nargs='+', default=['/odom', '/odom_raw'],
                        help='nav_msgs/Odometry topics to try, first one found is used')
    parser.add_argument('--stuck-seconds', type=float, default=8., help='no motion for this long is stuck [s]')
    parser.add_argument('--stuck-distance', type=float, default=.05, help='moving less than this is no motion [m]')
    parser.add_argument('--stuck-angle', type=float, default=10., help='turning less than this is no motion [deg]')
    args = parser.parse_args()

    out = args.output or args.bags[0].resolve().parent / 'reports'
    out.mkdir(parents=True, exist_ok=True)
    summary = []
    for bag in args.bags:
        name = bag.resolve().stem if bag.suffix == '.mcap' else bag.resolve().name
        data, goals, events, rows = analyse(bag, args)
        plot_map(out, name, args.map, data, goals, events)
        plot_timeline(out, name, data, goals, events)
        write_csv(out / f'{name}_goals.csv', rows)
        write_csv(out / f'{name}_events.csv', [
            dict(time_s=round(t - data['start'], 2), kind=kind, node=node, message=text)
            for t, kind, node, text in events])
        total = dict(
            trial=name, map=args.map.name if args.map else None, duration_s=round(data['end'] - data['start'], 1),
            goals=sum(r['result'] != 'NO GOALS' for r in rows),
            reached=sum(r['result'] == 'SUCCEEDED' for r in rows),
            not_reached=sum(r['result'] not in ('SUCCEEDED', 'NO GOALS') for r in rows),
            stuck_episodes=sum(r['stuck_episodes'] for r in rows),
            stuck_blocked=sum(r['stuck_blocked'] for r in rows),
            stuck_waiting=sum(r['stuck_waiting'] for r in rows),
            stuck_s=round(sum(r['stuck_s'] for r in rows), 1),
            recoveries=sum(r['recoveries'] for r in rows),
            no_progress_messages=sum(r['no_progress_messages'] for r in rows),
            planning_failures=sum(r['planning_failures'] for r in rows),
            driven_m=round(sum(r['driven_m'] for r in rows), 2),
        )
        on_spot, driving = turn_response(data['cmd'], data['odom'])
        total.update(turn_rate_on_spot_share=on_spot, turn_rate_while_driving_share=driving)
        (out / f'{name}_summary.json').write_text(json.dumps(dict(summary=total, goals=rows), indent=2))
        summary.append(total)
        print(f'  {total}')
        for row in rows:
            print(f'    goal {row["goal"]}: {row["result"]}, {row["duration_s"]} s, '
                  f'stuck {row["stuck_episodes"]}x ({row["stuck_s"]} s: {row["stuck_blocked"]} commanded, '
                  f'{row["stuck_waiting"]} not commanded), recoveries {row["recoveries"]}')
    write_csv(out / 'trials_summary.csv', summary)
    print(f'Wrote figures and tables to {out}')


if __name__ == '__main__':
    main()
