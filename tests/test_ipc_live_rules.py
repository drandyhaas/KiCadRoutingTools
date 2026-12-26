#!/usr/bin/env python3
"""The rules a step writes into the project file reach the open KiCad as well, those and no others; and what the user has
changed in Board Setup reaches the plugin before he saves.

KiCad keeps the rules it loaded: its DRC grades and its filler fills by them, and the user's next save writes them over the
project file. `kicad_ipc_adapter.set_live_rules` hands KiCad 11 what a step changed in that file. On a stand-in KiCad with the
commands of KiCad 11.0.0-rc1 this checks:

  1. the minimums and the class sizes a step lowered are KiCad's; its other minimums, severities and exclusions stand;
  2. what the user changed in Board Setup and has not saved (the file does not have it) stands as well;
  3. a class the step declared anew is there with its sizes, its other settings the Default class's, and its patterns;
  4. a KiCad 10 answers that it has no such command, whether or not anything is new: the user is told to reload, and no more;
  5. a KiCad that refuses the values: told to reload, and why;
  6. a severity the user had the step lower is in the file alone: told to reload;
  7. a board that is no KiCad (a stand-in): told to reload, quietly.

And the other way round, `take_live_rules`, which reads the open KiCad's rules wherever the plugin reads the open board:

  8. a minimum, a class's size, a new class and the nets put into it, changed in Board Setup and not saved, are in the project
     file, and so in what the plugin reads; a rule the file never stated stays unstated, the rest of the file as it was;
  9. nothing changed: the file is not written;
 10. a KiCad that was not given a step's rules is behind the file: nothing is taken from it; nor from a KiCad 10.

Needs kipy; exits 77 with SKIP: without it.
"""
import contextlib
import io
import json
import os
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path[:0] = [ROOT, os.path.join(ROOT, 'py_router')]
FAILS = []


def check(name, ok, detail=''):
    print(('  [ok] ' if ok else '  [FAIL] ') + name + ('' if ok or not detail else '  -- ' + str(detail)))
    if not ok:
        FAILS.append(name)


def project(rules, classes, patterns=(), severities=None):
    return {'board': {'design_settings': {'rules': dict(rules), 'rule_severities': dict(severities or {})}},
            'net_settings': {'classes': [dict(c) for c in classes],
                             'netclass_patterns': [{'pattern': p, 'netclass': c} for p, c in patterns]}}


def main():
    try:
        from kipy.errors import ApiError
        from kipy.project import Project
        from kipy.proto.common.commands import project_commands_pb2 as PC
        from kipy.proto.common.envelope_pb2 import ApiStatusCode
        from kipy.proto.common.types import DocumentSpecifier
        from kipy.project_types import NetClass
    except ImportError:
        print("SKIP: kipy not importable -- run under a python with kicad-python (KiCad's, or the plugin's venv)")
        return 77
    import kicad_ipc_adapter as A
    said = A._rule_messages()
    nm = lambda mm: int(round(mm * 1e6))                                                     # noqa: E731
    SPOKES = b'\x70\x02'               # min_resolved_spokes 2, a minimum the adapter's message does not name

    class KiCad:
        """KiCad 11's side of the four commands: what it holds, by the names of its own messages."""

        def __init__(self, rules, classes, version=11, refuses=None):
            self.rules = said['BoardDesignRules'](severities=[b'\x08\x05\x10\x01'], exclusions=[b'\x12\x01x'])
            self.rules.constraints.MergeFromString(SPOKES)
            for key, mm in rules.items():
                getattr(self.rules.constraints, A._MINIMUMS[key][0]).value_nm = nm(mm)
            self.classes, self.patterns, self.version, self.refuses = {}, {}, version, refuses
            self.nets = {}
            for c in classes:
                n = NetClass(None)
                n.proto.name = c['name']
                n.priority = c.get('priority', 7)
                for key, attr in A._CLASS_SIZES:
                    if key in c:
                        A._set_class_size(n, attr, nm(c[key]))         # (no via stated: an empty stack, as KiCad sends it)
                self.classes[c['name']] = n.proto

        def send(self, cmd, answer):
            name = cmd.DESCRIPTOR.full_name
            if self.version < 11 and not isinstance(cmd, (PC.GetNetClasses, PC.SetNetClasses)):
                raise ApiError(f'KiCad returned error: no handler available for request of type {name}',
                               code=ApiStatusCode.AS_UNHANDLED)
            if self.refuses and name.endswith(self.refuses):
                raise ApiError(f'KiCad returned error: {name} refused')
            if name == 'kiapi.board.commands.GetBoardDesignRules':
                assert DocumentSpecifier.FromString(cmd.board).board_filename == 'b.kicad_pcb'
                return answer(rules=self.rules)
            if name == 'kiapi.board.commands.SetBoardDesignRules':
                # (what a message leaves out of the two lists KiCad drops: measured)
                self.rules.severities[:], self.rules.exclusions[:] = cmd.rules.severities, cmd.rules.exclusions
                # (a minimum the message does not state it sets to 0: measured)
                self.rules.constraints.CopyFrom(cmd.rules.constraints)
                return answer(rules=self.rules)
            if name == 'kiapi.common.commands.GetNetClasses':
                return answer(net_classes=self.classes.values())
            if name == 'kiapi.common.commands.SetNetClasses':
                self.classes.update({c.name: c for c in cmd.net_classes})
                return answer()
            spec = DocumentSpecifier().project.FromString(cmd.project)
            if name == 'kiapi.common.commands.GetNetClassAssignments':
                assert spec.path == os.path.join('/there', '')
                return answer(assignments=[{'net': n, 'netclasses': c} for n, c in self.nets.items()],
                              pattern_assignments=[{'pattern': p, 'netclass': c} for p, c in self.patterns.items()])
            assert name == 'kiapi.common.commands.SetNetClassAssignments', name
            if spec.path != os.path.join('/there', ''):
                raise ApiError(f'KiCad returned error: the requested project b is not open at path {spec.path}')
            assert (spec.name, cmd.merge_mode) == ('b', 1), (spec, cmd.merge_mode)
            for p in cmd.pattern_assignments:
                assert p.netclass in self.classes, 'a pattern for a class KiCad does not have'
                self.patterns[p.pattern] = p.netclass
            return answer()

        def has(self, key):
            return getattr(self.rules.constraints, A._MINIMUMS[key][0]).value_nm / 1e6

        def size(self, name, attr):
            return getattr(NetClass(self.classes[name]), attr) / 1e6

    class Board:
        """as far as set_live_rules asks a kipy Board"""

        def __init__(self, kicad):
            self._kicad = kicad
            self._doc = DocumentSpecifier(board_filename='b.kicad_pcb')
            self._doc.project.name, self._doc.project.path = 'b', '/there'

        def get_project(self):
            return Project(self._kicad, self._doc)

    d = tempfile.mkdtemp()
    pro = os.path.join(d, 'b.kicad_pro')
    RULES = {'min_clearance': 0.2, 'min_track_width': 0.2, 'min_hole_to_hole': 0.25}
    DEFAULT = {'name': 'Default', 'priority': 7, 'clearance': 0.2, 'track_width': 0.25, 'via_diameter': 0.6, 'via_drill': 0.3}
    FAST = {'name': 'Fast', 'priority': 0, 'clearance': 0.3, 'track_width': 0.2}

    def step(kicad, after, before=None, stand_in=False):
        """the file as it was, a step's write of it, and what the adapter answers"""
        with open(pro, 'w') as f:
            json.dump(before or project(RULES, [DEFAULT, FAST]), f)
        was = A.read_rules(pro)
        with open(pro, 'w') as f:
            json.dump(after, f)
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            left = A.set_live_rules(pro, was, object() if stand_in else Board(kicad))
        return left, out.getvalue()

    lower = project({**RULES, 'min_clearance': 0.1, 'min_track_width': 0.09},
                    [{**DEFAULT, 'clearance': 0.1}, {**FAST, 'via_diameter': 0.5}])
    k = KiCad(RULES, [DEFAULT, FAST])
    lists = list(k.rules.severities), list(k.rules.exclusions)
    left, out = step(k, lower)
    check("1. the minimums and the class size the step lowered are KiCad's",
          (left, k.has('min_clearance'), k.has('min_track_width'), k.size('Default', 'clearance')) == ('', 0.1, 0.09, 0.1),
          (left, out, k.has('min_clearance'), k.has('min_track_width')))
    check("1. ...a via's size too that KiCad's class did not state",
          k.size('Fast', 'via_diameter') == 0.5, (left, out))
    check("1. ...the rest of its rules stand",
          (k.has('min_hole_to_hole'), k.size('Default', 'track_width'), k.size('Fast', 'clearance')) == (0.25, 0.25, 0.3)
          and (list(k.rules.severities), list(k.rules.exclusions)) == lists
          and SPOKES in k.rules.constraints.SerializeToString(), k.rules)

    k = KiCad({**RULES, 'min_hole_to_hole': 0.5}, [{**DEFAULT, 'track_width': 0.4}, {**FAST, 'clearance': 0.45}])
    left, out = step(k, lower)
    check("2. what the user changed in Board Setup and has not saved stands",
          (left, k.has('min_hole_to_hole'), k.size('Default', 'track_width'), k.size('Fast', 'clearance'))
          == ('', 0.5, 0.4, 0.45), (left, k.has('min_hole_to_hole'), k.size('Default', 'track_width')))
    check("2. ...and the step's values are there", (k.has('min_clearance'), k.size('Default', 'clearance')) == (0.1, 0.1))

    rung = {**DEFAULT, 'name': 'rung', 'priority': 3, 'clearance': 0.11, 'via_diameter': 0.45}
    k = KiCad(RULES, [DEFAULT, FAST])
    left, out = step(k, project(RULES, [DEFAULT, FAST, rung], [('S1', 'rung'), ('S2', 'rung')]))
    check("3. the class the step declared is KiCad's, the rest of it the Default's, with its patterns",
          left == '' and 'rung' in k.classes and k.patterns == {'S1': 'rung', 'S2': 'rung'}
          and (k.size('rung', 'clearance'), k.size('rung', 'via_diameter'), k.size('rung', 'track_width'),
               k.classes['rung'].priority, list(k.classes['rung'].constituents)) == (0.11, 0.45, 0.25, 3, ['rung']),
          (left, out, k.classes, k.patterns))
    check("3. ...and the Default class is as it was", (k.classes['Default'].name, k.size('Default', 'clearance')) == ('Default', 0.2))

    k = KiCad(RULES, [DEFAULT, FAST], version=10)
    A._RULES_LEFT[0] = False
    left, out = step(k, lower)
    check("4. a KiCad 10: told to reload, and no more", 'reload the project' in left and not out and k.has('min_clearance') == 0.2
          and A._RULES_LEFT[0], (left, out))
    left, out = step(k, project(RULES, [DEFAULT, FAST]))
    check("4. ...also where a later step changed nothing", 'reload the project' in left and not out, (left, out))

    left, out = step(KiCad(RULES, [DEFAULT, FAST], refuses='SetNetClasses'), lower)
    check("5. a KiCad that refuses: told to reload, and why", 'reload the project' in left and 'SetNetClasses refused' in out, (left, out))

    k = KiCad(RULES, [DEFAULT, FAST])
    left, out = step(k, project({**RULES, 'min_clearance': 0.1}, [DEFAULT, FAST], severities={'courtyards_overlap': 'ignore'}))
    check("6. a severity only the file has: told to reload", 'reload the project' in left and k.has('min_clearance') == 0.1, (left, out))

    left, out = step(None, lower, stand_in=True)
    check("7. a stand-in: told to reload, quietly", 'reload the project' in left and not out, (left, out))

    A.get_board_full_path = lambda *a, **k: os.path.join(d, 'b.kicad_pcb')

    def read(kicad, saved, ahead=False):
        """the project as last saved, then what the adapter takes from the open KiCad: (it says, the file, was it written)"""
        with open(pro, 'w') as f:
            json.dump(saved, f)
        os.utime(pro, (1, 1))
        A._RULES_LEFT[0] = ahead
        out = io.StringIO()
        with contextlib.redirect_stdout(out):
            got = A.take_live_rules(Board(kicad))
        with open(pro) as f:
            return got, json.load(f), os.stat(pro).st_mtime != 1, out.getvalue()

    saved = {**project({'min_clearance': 0.2, 'min_track_width': 0.2}, [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.25}, FAST],
                       [('/USB*', 'Fast')], {'courtyards_overlap': 'error'}), 'kicad_routing_tools': {'records_rev': 4}}
    k = KiCad({'min_clearance': 0.15, 'min_track_width': 0.2, 'min_hole_to_hole': 0.25},
              [{**DEFAULT, 'clearance': 0.17}, {**FAST, 'via_diameter': 0.5}, {'name': 'Fine', 'priority': 2, 'clearance': 0.1}])
    k.patterns, k.nets = {'/USB*': 'Fast', '/DDR*': 'Fine'}, {'/CLK': ['Fast', 'Fine']}
    got, now, wrote, out = read(k, saved)
    want = json.loads(json.dumps(saved))
    want['board']['design_settings']['rules']['min_clearance'] = 0.15
    want['net_settings']['classes'][0]['clearance'] = 0.17
    want['net_settings']['classes'][1]['via_diameter'] = 0.5
    want['net_settings']['classes'].append({'name': 'Fine', 'priority': 2, 'clearance': 0.1})
    want['net_settings']['netclass_patterns'].append({'netclass': 'Fine', 'pattern': '/DDR*'})
    want['net_settings']['netclass_assignments'] = {'/CLK': ['Fast', 'Fine']}
    check('8. what the user changed in Board Setup is in the project file, and nothing else', wrote and now == want, (got, now))
    check('8. ...and said', 'min_clearance 0.2 -> 0.15' in out and 'the class Fine' in out, out)
    got, now, wrote, out = read(k, now)
    check('9. nothing changed: the file is not written', (got, wrote, out) == ([], False, ''), (got, wrote, out))
    zero = json.loads(json.dumps(saved))
    zero['net_settings']['classes'][0]['clearance'] = 0
    stock = KiCad({'min_clearance': 0.2, 'min_track_width': 0.2}, [{**DEFAULT, 'clearance': 0.2}, FAST])
    stock.patterns = {'/USB*': 'Fast'}
    got, now, wrote, out = read(stock, zero)
    check("9. ...nor for KiCad's stock size where the file says 0", (got, wrote) == ([], False), (got, wrote))
    got, now, wrote, out = read(k, saved, ahead=True)
    check("10. a KiCad without a step's rules: nothing is taken", (got, wrote, out) == ([], False, ''), (got, wrote, out))
    k.version = 10
    got, now, wrote, out = read(k, saved)
    check('10. ...nor from a KiCad 10, quietly', (got, wrote, out) == ([], False, ''), (got, wrote, out))

    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
