#!/usr/bin/env python3
import argparse
from pathlib import Path

import yaml

from corner_fixes import FILE_ONLY_FIXES, FIXES


ALL_FIXES = {**FIXES, **FILE_ONLY_FIXES}


def section(tree, node):
    current = tree
    for part in node.split('/'):
        if not isinstance(current, dict) or part not in current:
            return None
        current = current[part]
    return current.get('ros__parameters') if isinstance(current, dict) else None


def locate(params, dotted):
    current, parts = params, dotted.split('.')
    for i in range(len(parts)):
        rest = '.'.join(parts[i:])
        if rest in current:
            return current, rest
        if isinstance(current.get(parts[i]), dict):
            current = current[parts[i]]
        else:
            return current, rest
    return current, parts[-1]


def value_of(params, dotted):
    container, key = locate(params, dotted)
    return container.get(key)


def first(value):
    if isinstance(value, list):
        return value[0] if value else None
    return value


def resolve(params, name):
    head, _, rest = name.partition('.')
    if head == 'PROGRESS':
        prefix = first(params.get('progress_checker_plugin')) or first(params.get('progress_checker_plugins'))
    elif head == 'CONTROLLER':
        prefix = first(params.get('controller_plugins'))
    elif head == 'INFLATION':
        prefix = next((p for p in params.get('plugins', [])
                       if str(value_of(params, f'{p}.plugin')).endswith('InflationLayer')), None)
    else:
        return name
    return f'{prefix}.{rest}' if prefix else None


def uses_teb(tree):
    params = section(tree, 'controller_server') or {}
    controller = first(params.get('controller_plugins'))
    if not controller:
        return False
    kinds = [value_of(params, f'{controller}.plugin'), value_of(params, f'{controller}.primary_controller')]
    return any('teb' in str(kind).lower() for kind in kinds)


def main():
    parser = argparse.ArgumentParser(
        description='Write a NEW Nav2 parameter file: a copy of yours with the corner fixes in it')
    parser.add_argument('base', type=Path, help='the parameter file Nav2 runs with now (it is not changed)')
    parser.add_argument('output', type=Path, help='the new parameter file to write')
    parser.add_argument('--fixes', nargs='+', choices=sorted(ALL_FIXES),
                        default=['progress', 'turn_accel', 'inflation', 'footprint', 'teb_footprint'])
    args = parser.parse_args()
    if args.output.resolve() == args.base.resolve():
        parser.error('output must be a new file, not the base file')

    tree = yaml.safe_load(args.base.read_text())
    for fix in args.fixes:
        text, changes = ALL_FIXES[fix]
        print(f'{fix}: {text}')
        if fix == 'teb_footprint' and not uses_teb(tree):
            print('  SKIP: the controller in this file is not TEB')
            continue
        for node, name, value in changes:
            params = section(tree, node)
            if params is None:
                print(f'  SKIP {node}: not in {args.base.name}')
                continue
            full = resolve(params, name)
            if full is None:
                print(f'  SKIP {node} {name}: this setup has no such plugin')
                continue
            container, key = locate(params, full)
            old = container.get(key)
            container[key] = value
            print(f'  {node} {full}: {old} -> {value}')
    args.output.write_text(yaml.safe_dump(tree, sort_keys=False, default_flow_style=None))
    print(f'Wrote {args.output} (fixes: {" ".join(args.fixes)}); {args.base} is unchanged')


if __name__ == '__main__':
    main()
