"""Read W01 firmware constants without importing torch or executing vendor code."""
import ast
from pathlib import Path
import sys


def constants(path):
    for item in ast.parse(path.read_text()).body:
        if isinstance(item, ast.AnnAssign) and isinstance(item.value, (ast.Tuple, ast.List, ast.Constant, ast.UnaryOp)):
            yield item.target.id, ast.literal_eval(item.value)
        elif isinstance(item, ast.Assign) and isinstance(item.value, (ast.Constant, ast.UnaryOp)):
            yield item.targets[0].id, ast.literal_eval(item.value)


root = Path(sys.argv[1])
config = dict(constants(root / 'joint_soft_limits.py'))
tables = dict(constants(root / 'firmware_lookup_tables.py'))
print('#pragma once')
print('#include "hand.hpp"')
print('namespace wave {')
for name, key in [('lower', 'HAND_SOFT_LIMIT_LOWER'), ('upper', 'HAND_SOFT_LIMIT_UPPER')]:
    assert len(config[key]) == 22
    print('inline constexpr Joints', name, '=', '{', ', '.join(map(str, config[key])), '};', sep=' ')
print('inline constexpr double min_angle_deg =', config['LOOKUP_TABLE_MIN_ANGLE_DEG'], ';')
print('inline constexpr double step_deg =', config['LOOKUP_TABLE_ANGLE_STEP_DEG'], ';')
print('inline constexpr int count =', tables['LOOKUP_TABLE_SIZE'], ';')
print('struct Lookup { int side, flex; double range[count][2]; };')
print('inline constexpr Lookup lookups[] = {')
for side, flex, name in config['_LOOKUP_JOINTS']:
    assert len(tables[name]) == tables['LOOKUP_TABLE_SIZE']
    print('{%d, %d, {' % (side, flex))
    for low, high in tables[name]:
        print('{%s, %s},' % (low, high))
    print('}},')
print('};\n}')
