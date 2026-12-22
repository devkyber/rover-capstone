"""Compile Astra's deterministic probe with the production selector methods.

The fixture replaces ROS transport and the clock, not the inspection policy.
Full DDS arbitration and the Nav2 path follower need their integration tests.
"""
from pathlib import Path
import sys


def generate(node, template):
    if '@FIXTURE@' in template:
        fixture = Path(__file__).with_name('depth_inspection.cpp.in').read_text()
        template = template.replace('@FIXTURE@', fixture[:fixture.index('// Astra 16')])
    state = node[node.index('  struct Inspection {'):
                 node.index('\n};\n\nvoid Escape::setup_view')]
    methods = node[node.index('void Escape::cancel_view'):
                   node.index('int run_selector(')]
    methods = methods.replace('Escape::', '').replace('bool stop)', 'bool stop = true)')
    demand = node[node.index('  void note_demand('):node.index('  void event(')]
    smoothed = node[node.index('  void on_smoothed('):node.index('  void hold_behavior(')]
    join = node[node.index('void Escape::join_view'):node.index('std::optional<Points> Escape::arc_targets')]
    objects = node[node.index('void Escape::on_objects'):node.index('void Escape::on_camera')]
    return (template.replace('@STATE@', state).replace('@METHODS@', methods)
            .replace('@DEMAND@', demand).replace('@SMOOTHED@', smoothed)
            .replace('@JOIN@', join.replace('Escape::', ''))
            .replace('@OBJECTS@', objects.replace('Escape::', '')))


if __name__ == '__main__':
    node, template, output = map(Path, sys.argv[1:])
    output.write_text(generate(node.read_text(), template.read_text()))
