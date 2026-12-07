"""Generate the ARGoS scenes and shared marker positions from the planner coordinates."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET

ROOT = Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT / 'planner'))
from scene import BASE, DEPOT, MINERALS, NUM_ROBOTS, STARTS, occupancy, xy  # noqa: E402


def coordinates(p):
    return ','.join(f'{n:.9f}' for n in xy(p))


def make(layout, gui):
    root = ET.Element('argos-configuration')
    node = ET.SubElement
    framework = node(root, 'framework')
    node(framework, 'system', threads='0')
    node(framework, 'experiment', length='0', ticks_per_second='30', random_seed='7')
    plugin = './build/libgroup2'
    controller = node(node(root, 'controllers'), 'group2_drive', id='drive', library=plugin)
    node(node(controller, 'actuators'), 'differential_steering', implementation='default')
    node(node(controller, 'sensors'), 'positioning', implementation='default')
    node(controller, 'params')
    node(root, 'loop_functions', library=plugin, label='group2_loop', layout=layout)
    arena = node(root, 'arena', size='50,50,2', center='0,0,1')
    node(arena, 'floor', id='floor', source='loop_functions', pixels_per_meter='10')
    for i in range(NUM_ROBOTS):
        p = STARTS[i]
        bot = node(arena, 'e-puck', id=f'ep{i}')
        node(bot, 'body', position=coordinates(p) + ',0', orientation='0,0,0')
        node(bot, 'controller', config='drive')
    # One static box per horizontal run of blocked 1 m cells.
    blocked = occupancy(layout)
    for y in range(50):
        x = 0
        while x < 50:
            if (x, y) not in blocked:
                x += 1
                continue
            start = x
            while (x, y) in blocked:
                x += 1
            obstacle = node(arena, 'box', id=f'wall_{start}_{y}', size=f'{x - start},1,0.45', movable='false')
            node(obstacle, 'body', position=f'{(start + x) / 2 - 25},{y - 24.5},0', orientation='0,0,0')
    node(node(root, 'physics_engines'), 'dynamics2d', id='dyn2d')
    node(root, 'media')
    if gui:
        view = node(node(root, 'visualization'), 'qt-opengl')
        node(
            node(node(view, 'camera'), 'placements'),
            'placement',
            index='0',
            position='0,0,65',
            look_at='0,0,0',
            up='0,1,0',
            lens_focal_length='25',
        )
    ET.indent(root)
    name = layout + ('' if gui else '_headless') + '.argos'
    ET.ElementTree(root).write(ROOT / 'experiments' / name, encoding='unicode')


if __name__ == '__main__':
    assert len(STARTS) == NUM_ROBOTS, f'Expected {NUM_ROBOTS} starts, got {len(STARTS)}'
    for name in ('reference', 'rectangle', 'triangle'):
        for gui in (True, False):
            make(name, gui)
    with (ROOT / 'src' / 'scene.hpp').open('w') as f:
        f.write('#pragma once\n#include "bridge.hpp"\nnamespace foraging {\n')
        f.write('constexpr Point base{' + coordinates(DEPOT) + '};\n')
        for key, points in [('minerals', MINERALS), ('starts', STARTS)]:
            f.write('constexpr Point ' + key + '[] = {' + ','.join('{' + coordinates(p) + '}' for p in points) + '};\n')
        f.write('}\n')
