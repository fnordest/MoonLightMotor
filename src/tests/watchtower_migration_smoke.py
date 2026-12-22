#!/usr/bin/env python3
import copy
import importlib.util
from pathlib import Path

path = Path(__file__).resolve().parents[1] / 'motor' / 'migrate_watchtower_programs.py'
spec = importlib.util.spec_from_file_location('migration', path)
m = importlib.util.module_from_spec(spec)
spec.loader.exec_module(m)
old = {'Kinematics': {'$patch': 'replace', 'ClockLayer': {'type': 'KinLayer', 'layoutName': 'Clock', 'masterDriverName': 'H', 'Tower': {
    'type': 'Watchtower', '$patch': 'replace', 'enabled': True, 'hours': 3, 'minutes': 25, 'returnSpeedPercent': 42,
    'crazySpeedPercent': 85, 'crazyMinDegrees': 17, 'crazyMaxDegrees': 720, 'crazyPauseMs': 500, 'crazyDurationSec': 30,
    'gravityScript': 'Gravity.mls', 'gravityCenterDeg': 181, 'gravityDamping': 25, 'gravityHourMs': 2100, 'gravityMinuteMs': 2500,
}}}}
snapshot = copy.deepcopy(old)
new, log = m.migrate(old, {'Gravity', 'Crazy'})
assert old == snapshot and len(log) == 2
before = old['Kinematics']['ClockLayer']['Tower']
after = new['Kinematics']['ClockLayer']['Tower']
for kind, (base, keys) in m.FIELDS.items():
    program = after[base + '-2']
    assert program['type'] == kind and program['enabled']
    for key in keys:
        assert key not in after and program[key] == before[key]
assert after['hours'] == 3 and after['minutes'] == 25 and after['returnSpeedPercent'] == 42
assert new['Kinematics']['ClockLayer']['masterDriverName'] == 'H'
assert m.migrate(new) == (new, [])
print('PASS: all legacy values moved, global name collisions handled, parent controls and original preserved, migration idempotent')
conflict = copy.deepcopy(old)
conflict['Kinematics']['ClockLayer']['Tower']['Existing'] = {'type': 'GravityProgram', 'gravityDamping': 80}
try:
    m.migrate(conflict)
except ValueError:
    pass
else:
    raise AssertionError('must refuse mixed old/new configuration')
print('PASS: existing program conflict refused rather than overwritten')
