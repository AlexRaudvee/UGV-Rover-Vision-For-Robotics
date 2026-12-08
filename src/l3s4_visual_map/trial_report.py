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

    storage = 'mcap' if any(path.glob('*.mcap')) else 'sqlite3'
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
    topics = ['/amcl_pose', '/goal_pose', '/rosout', *odom_topics, *status_topics, *feedback_topics]
    data = dict(amcl=[], goal_poses=[], logs=[], odom={name: [] for name in odom_topics}, goals={}, recoveries={})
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
        elif topic in odom_topics:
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
    odom = [np.array(rows) for rows in data['odom'].values() if rows]
    data['odom'] = odom[0] if odom else np.empty((0, 6))
    return data


def goal_list(data):
    goals = sorted(data['goals'].items(), key=lambda item: item[1]['start'])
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
        path_xy = data['amcl'][(data['amcl'][:, 0] >= goal['start']) & (data['amcl'][:, 0] <= goal['end']), 1:3]
        final = pose_at(data['amcl'], goal['end'])
        in_goal = [e for e in events if goal['start'] <= e[0] <= goal['end']]
        goal.update(number=number, target=target, spans=spans)
        rows.append(dict(
            goal=number, action=goal['action'], result=goal['result'],
            goal_x=None if target is None else round(float(target[0]), 3),
            goal_y=None if target is None else round(float(target[1]), 3),
            start_s=round(goal['start'] - data['start'], 1), duration_s=round(goal['end'] - goal['start'], 1),
            driven_m=round(float(np.sum(np.hypot(*np.diff(path_xy, axis=0).T))), 2) if len(path_xy) > 1 else 0.,
            final_error_m=None if target is None or final is None else round(float(np.linalg.norm(final - target)), 3),
            stuck_episodes=len(spans), stuck_s=round(sum(b - a for a, b in spans), 1),
            recoveries=data['recoveries'].get(goal.get('key'), sum(e[1] == 'recovery' for e in in_goal)),
            no_progress_messages=sum(e[1] == 'no progress' for e in in_goal),
            planning_failures=sum(e[1] == 'planning failed' for e in in_goal),
        ))
    return data, goals, events, rows


def plot_map(out, name, map_yaml, data, goals, events):
    pixels, _, resolution, origin = load_map(map_yaml)
    height, width = pixels.shape
    fig, ax = plt.subplots(figsize=(11, 7))
    ax.imshow(pixels, cmap='gray', vmin=0, vmax=255, interpolation='nearest',
              extent=[origin[0], origin[0] + width * resolution, origin[1], origin[1] + height * resolution])
    track = data['amcl']
    if len(track):
        ax.plot(track[:, 1], track[:, 2], '-', color='tab:blue', lw=1.2, label='driven path (AMCL)')
    for goal in goals:
        if goal['target'] is not None:
            color = 'tab:green' if goal['result'] == 'SUCCEEDED' else 'tab:red'
            ax.plot(*goal['target'], '*', color=color, ms=14, mec='k')
            ax.annotate(str(goal['number']), goal['target'], xytext=(6, 6), textcoords='offset points',
                        fontsize=11, weight='bold')
        for start, _ in goal['spans']:
            where = pose_at(track, start)
            if where is not None:
                ax.plot(*where, 'o', ms=13, mfc='none', mec='red', mew=2)
    ax.plot([], [], '*', color='tab:green', ms=12, mec='k', label='goal reached')
    ax.plot([], [], '*', color='tab:red', ms=12, mec='k', label='goal not reached')
    ax.plot([], [], 'o', ms=11, mfc='none', mec='red', mew=2, label='stuck (no motion)')
    for kind, (marker, color) in MARKERS.items():
        spots = [pose_at(track, t) for t, k, _, _ in events if k == kind]
        spots = [s for s in spots if s is not None]
        if spots:
            spots = np.array(spots)
            ax.plot(spots[:, 0], spots[:, 1], marker, color=color, ms=8, ls='none', label=kind)
    if len(track):
        ax.set_xlim(track[:, 1].min() - 1, track[:, 1].max() + 1)
        ax.set_ylim(track[:, 2].min() - 1, track[:, 2].max() + 1)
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
    fig, (top, bottom) = plt.subplots(2, 1, figsize=(12, 5), sharex=True)
    top.plot(odom[:, 0] - t0, odom[:, 4], lw=.8)
    bottom.plot(odom[:, 0] - t0, odom[:, 5], lw=.8, color='tab:purple')
    for goal in goals:
        color = 'tab:green' if goal['result'] == 'SUCCEEDED' else 'tab:red'
        for ax in (top, bottom):
            ax.axvspan(goal['start'] - t0, goal['end'] - t0, color=color, alpha=.08)
            for start, end in goal['spans']:
                ax.axvspan(start - t0, end - t0, color='red', alpha=.3)
        top.annotate(str(goal['number']), (goal['start'] - t0, 1), xycoords=('data', 'axes fraction'),
                     xytext=(2, -12), textcoords='offset points', weight='bold')
    for t, kind, _, _ in events:
        marker, color = MARKERS[kind]
        top.plot(t - t0, 0, marker, color=color, ms=7)
    top.set_ylabel('forward speed [m/s]')
    bottom.set_ylabel('turn rate [rad/s]')
    bottom.set_xlabel('time [s]')
    top.set_title(f'Trial {name}: goals shaded (green reached, red not), stuck periods in red')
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
    parser.add_argument('map', type=Path, help='map YAML used in the trial')
    parser.add_argument('bags', type=Path, nargs='+', help='trial bag folders from record_trial.sh')
    parser.add_argument('--output', type=Path, help='output folder (default: next to the bags)')
    parser.add_argument('--odom-topic', nargs='+', default=['/odom', '/odom/odom_raw'])
    parser.add_argument('--stuck-seconds', type=float, default=8., help='no motion for this long is stuck [s]')
    parser.add_argument('--stuck-distance', type=float, default=.05, help='moving less than this is no motion [m]')
    parser.add_argument('--stuck-angle', type=float, default=10., help='turning less than this is no motion [deg]')
    args = parser.parse_args()

    out = args.output or args.bags[0].resolve().parent / 'reports'
    out.mkdir(parents=True, exist_ok=True)
    summary = []
    for bag in args.bags:
        name = bag.resolve().name
        data, goals, events, rows = analyse(bag, args)
        plot_map(out, name, args.map, data, goals, events)
        plot_timeline(out, name, data, goals, events)
        write_csv(out / f'{name}_goals.csv', rows)
        write_csv(out / f'{name}_events.csv', [
            dict(time_s=round(t - data['start'], 2), kind=kind, node=node, message=text)
            for t, kind, node, text in events])
        total = dict(
            trial=name, map=args.map.name, duration_s=round(data['end'] - data['start'], 1), goals=len(rows),
            reached=sum(r['result'] == 'SUCCEEDED' for r in rows),
            not_reached=sum(r['result'] != 'SUCCEEDED' for r in rows),
            stuck_episodes=sum(r['stuck_episodes'] for r in rows),
            stuck_s=round(sum(r['stuck_s'] for r in rows), 1),
            recoveries=sum(r['recoveries'] for r in rows),
            no_progress_messages=sum(r['no_progress_messages'] for r in rows),
            planning_failures=sum(r['planning_failures'] for r in rows),
            driven_m=round(sum(r['driven_m'] for r in rows), 2),
        )
        (out / f'{name}_summary.json').write_text(json.dumps(dict(summary=total, goals=rows), indent=2))
        summary.append(total)
        print(f'  {total}')
        for row in rows:
            print(f'    goal {row["goal"]}: {row["result"]}, {row["duration_s"]} s, '
                  f'stuck {row["stuck_episodes"]}x ({row["stuck_s"]} s), recoveries {row["recoveries"]}')
    write_csv(out / 'trials_summary.csv', summary)
    print(f'Wrote figures and tables to {out}')


if __name__ == '__main__':
    main()
