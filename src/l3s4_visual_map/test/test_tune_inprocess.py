import importlib.util
import sys
import threading

import rclpy
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node

sys.path.insert(0, sys.argv[2])
sys.path.insert(0, sys.argv[1].rsplit('/', 1)[0])
import fake_nav2_defs as fake

spec = importlib.util.spec_from_file_location('nav_tune', sys.argv[1])
nav_tune = importlib.util.module_from_spec(spec)
spec.loader.exec_module(nav_tune)

rclpy.init()
nodes = []
for (name, namespace), params in fake.STOCK.items():
    node = Node(name, namespace=namespace)
    for key, value in params.items():
        node.declare_parameter(key, value)
    node.add_on_set_parameters_callback(fake.reject_small_turn_updates)
    nodes.append(node)
executor = MultiThreadedExecutor()
for node in nodes:
    executor.add_node(node)
threading.Thread(target=executor.spin, daemon=True).start()

nav_tune.rclpy.init = lambda *a, **k: None
nav_tune.rclpy.try_shutdown = lambda *a, **k: None


def run(*argv):
    print(f'\n===== nav_tune.py {" ".join(argv)}', flush=True)
    sys.argv = ['nav_tune.py', '--state-dir', sys.argv_state, *argv]
    nav_tune.main()


sys.argv_state = sys.argv[3]
run('show')
run('apply', 'progress', 'inflation', 'footprint', 'turning', 'localization')
run('set', 'amcl', 'update_min_a', '0.01')
run('set', 'amcl', 'does_not_exist', '3')
run('set', 'amcl', 'max_beams', '90')
run('set', 'local_costmap/local_costmap', 'inflation_layer.inflation_radius', '1')
run('show')
run('restore')
values = {n.get_fully_qualified_name(): {p: n.get_parameter(p).value for p in fake.STOCK_KEYS.get(n.get_name(), [])}
          for n in nodes}
print('\n===== values after restore', values)
expected = {('amcl', 'update_min_a'): 0.2, ('amcl', 'max_beams'): 60, ('amcl', 'update_min_d'): 0.25,
            ('local_costmap', 'footprint'): '[]', ('local_costmap', 'inflation_layer.inflation_radius'): 0.55,
            ('global_costmap', 'inflation_layer.inflation_radius'): 0.3,
            ('controller_server', 'progress_checker.movement_time_allowance'): 10.0,
            ('controller_server', 'FollowPath.rotate_to_heading_angular_vel'): 1.8}
by_name = {n.get_name(): n for n in nodes}
bad = [(k, by_name[k[0]].get_parameter(k[1]).value) for k, v in expected.items()
       if by_name[k[0]].get_parameter(k[1]).value != v]
print('RESTORE CHECK:', 'all original values back' if not bad else f'NOT RESTORED {bad}')
run('restore')
executor.shutdown()
