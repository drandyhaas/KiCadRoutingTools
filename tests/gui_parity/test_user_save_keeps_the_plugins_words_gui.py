#!/usr/bin/env python3
"""What a step wrote into the project is still there after the user has saved in KiCad, and what he changed in Board Setup
reaches the plugin before he has: on a REAL KiCad.

KiCad writes the project file from what it holds. A step's rules and the plugin's records, written into the file alone, were
gone with the user's next save. The plugin gives KiCad both (`set_live_rules`, `keep_live_records`); what KiCad does with them
only a KiCad can say, so this gate needs one: the api-server lane (run_api_server_lane.py, KiCad 11 on). Beside the stand-in
it is SKIPPED (exit 77); tests/test_ipc_live_rules.py and tests/test_ipc_records_survive_save.py check the plugin's half there.

On kicad_files/splitflap_driver.kicad_pcb with a project of its own, KiCad's own Save after each:

  1. the control: records and rules written into the file alone are gone, and the file is KiCad's again;
  2. a step's writeback (gui_utils.apply_drc_settings_fix, persist_live_tool_records) and a net class declared anew: the
     minimums, the classes' sizes, the class and its patterns, the protected nets are all in what KiCad has saved, and every
     other rule stands as it was;
  3. the other way round: a minimum, a class's clearance and a new class with a net of its own, changed in KiCad and not
     saved, are what the plugin reads with the open board (take_live_rules), and what the next step finds in the project file.

    python3 tests/gui_parity/run_api_server_lane.py --kicad-cli <KiCad 11>/kicad-cli --filter user_save
"""
import contextlib
import io
import json
import os
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
REPO = os.path.dirname(os.path.dirname(HERE))
sys.path[:0] = [REPO, os.path.join(REPO, 'py_router'), HERE]
BOARD = os.path.join(REPO, 'kicad_files', 'splitflap_driver.kicad_pcb')
FAILS = []
NETS = {'/MOTOR_A_PHASE_A': 'pair', '/MOTOR_A_PHASE_B': 'pair'}


def check(name, ok, detail=''):
    print(('  PASS: ' if ok else '  FAIL: ') + name + ('' if ok or not detail else f'  -- {detail}'))
    if not ok:
        FAILS.append(name)


def main():
    if not os.environ.get('KRT_IPC_API_SERVER'):
        print("SKIP: needs a real KiCad behind the board (run_api_server_lane.py): the stand-in has no save of KiCad's")
        return 77
    import fake_ipc_board
    import kicad_ipc_adapter as A
    import protected_nets
    import tool_records
    from kicad_routing_plugin import gui_utils, result_apply
    d = tempfile.mkdtemp()
    path, pro = os.path.join(d, 'b.kicad_pcb'), os.path.join(d, 'b.kicad_pro')
    with open(BOARD, encoding='utf-8') as f, open(path, 'w', encoding='utf-8') as g:
        g.write(f.read())
    with open(pro, 'w') as f:
        json.dump({'board': {'design_settings': {'rules': {'min_clearance': 0.2, 'min_track_width': 0.2, 'min_hole_to_hole': 0.25}}},
                   'meta': {'filename': 'b.kicad_pro', 'version': 3},
                   'net_settings': {'classes': [{'name': 'Default', 'clearance': 0.2, 'track_width': 0.25, 'via_diameter': 0.6, 'via_drill': 0.3}],
                                    'meta': {'version': 4}}}, f)
    board = fake_ipc_board.install(path)

    def user_save():
        """Cmd+S: KiCad's own save of the open board, its project beside it"""
        with A.begin_commit(board, 'an edit') as c:
            c.add(A.make_track(c.net_map, 60, 40 + user_save.n, 61, 40 + user_save.n, 0.3, 'F.Cu', net_name='GND'))
        user_save.n += 0.5
        board._board.save()
        return A.read_rules(pro), (tool_records.effective_namespace(path) or {}).get(protected_nets.PRO_KEY) or {}
    user_save.n = 0

    first, _ = user_save()
    with open(pro) as f:
        alone = json.load(f)
    alone[tool_records.NAMESPACE] = {protected_nets.PRO_KEY: NETS, tool_records.REV_KEY: 1}
    alone['board']['design_settings']['rules']['min_clearance'] = 0.11
    with open(pro, 'w') as f:
        json.dump(alone, f)
    rules, nets = user_save()
    check("1. written into the file alone they are gone after KiCad's save (the control)",
          nets == {} and rules['minimum', 'min_clearance'] == first['minimum', 'min_clearance'] != 0.11,
          (nets, rules['minimum', 'min_clearance']))

    said = io.StringIO()
    protected_nets.note_protection_candidates(NETS)
    with contextlib.redirect_stdout(said):
        gui_utils.apply_drc_settings_fix(dict(clearance=0.127, track_width=0.13, via_size=0.45, via_drill=0.2, hole_to_hole_clearance=0.2,
                                              board_edge_clearance=0.3))
        gui_utils.persist_live_tool_records()
        wrote = A.read_rules(pro)
        result_apply.apply_classes([({'name': 'fine', 'sizes': {'clearance': 0.1, 'via_diameter': 0.4}, 'patterns': ['+3V3', '/CLOCK_IN']}, 'fine declared')])
    rules, nets = user_save()
    # (KiCad has no word in its API for these two, nor a rule of its own by the third's name)
    ours = {k: v for k, v in wrote.items() if first.get(k) != v and k[-1] not in ('microvia_diameter', 'microvia_drill', 'min_via_drill')}
    lost = {k: (v, rules.get(k)) for k, v in ours.items() if not A._same_rule(v, rules.get(k))}
    check(f'2. the {len(ours)} rules the step wrote are in what KiCad has saved', len(ours) >= 6 and not lost, lost or ours)
    check('2. ...every other rule as it was', all(A._same_rule(v, rules.get(k)) for k, v in first.items() if k not in ours and k[0] != 'severity'),
          {k: (v, rules.get(k)) for k, v in first.items() if k not in ours and k[0] != 'severity' and not A._same_rule(v, rules.get(k))})
    check('2. ...the class declared anew, its sizes and its patterns',
          (rules.get(('class', 'fine', 'clearance')), rules.get(('class', 'fine', 'via_diameter'))) == (0.1, 0.4)
          and {k[1] for k in rules if k[0] == 'pattern' and k[2] == 'fine'} == {'+3V3', '/CLOCK_IN'},
          {k: v for k, v in rules.items() if 'fine' in k})
    check('2. ...the protected nets', nets == NETS, nets)
    check('2. ...and nobody is told to reload', 'reload' not in said.getvalue(), said.getvalue()[-900:])
    # the user in Board Setup, not saved: KiCad holds it, the file does not
    from kipy.proto.common.types import MapMergeMode
    from google.protobuf.empty_pb2 import Empty
    said, kicad, doc = A._rule_messages(), board._kicad, board._doc.SerializeToString()
    held = kicad.send(said['GetBoardDesignRules'](board=doc), said['BoardDesignRulesResponse']).rules
    held.constraints.min_track_width.value_nm = 171000
    keep = held.constraints.SerializeToString()
    held.DiscardUnknownFields()
    held.constraints.ParseFromString(keep)
    kicad.send(said['SetBoardDesignRules'](board=doc, rules=held), said['BoardDesignRulesResponse'])
    live = board.get_project()
    default = next(c for c in live.get_net_classes() if c.name == 'Default')
    theirs = A._class_like(default, 'theirs', 5)
    theirs.clearance, default.clearance = 310000, 230000
    live.set_net_classes([default, theirs])
    kicad.send(said['SetNetClassAssignments'](
        project=A._live_project(board).document.project.SerializeToString(), merge_mode=MapMergeMode.MMM_MERGE,
        pattern_assignments=[{'pattern': '/SENSOR_A', 'netclass': 'theirs'}]), Empty)
    before = A.read_rules(pro)
    from kicad_parser import build_pcb_data_from_board
    with contextlib.redirect_stdout(io.StringIO()):
        pcb = build_pcb_data_from_board(board)
    rules = A.read_rules(pro)
    check('3. changed in KiCad and not saved: the plugin reads it with the open board',
          before['class', 'Default', 'clearance'] != 0.23 and pcb.netclass_params['Default']['clearance'] == 0.23
          and pcb.netclass_params.get('theirs', {}).get('clearance') == 0.31 and pcb.net_to_class.get('/SENSOR_A') == 'theirs',
          (pcb.netclass_params, pcb.net_to_class.get('/SENSOR_A')))
    check('3. ...and the project file has it for the step', rules['minimum', 'min_track_width'] == 0.171
          and rules['class', 'Default', 'clearance'] == 0.23 and ('pattern', '/SENSOR_A', 'theirs') in rules
          and ('pattern', '/CLOCK_IN', 'fine') in rules, {k: v for k, v in rules.items() if before.get(k) != v})
    print('VERDICT: ' + ('FAIL: ' + '; '.join(FAILS) if FAILS else "what a step wrote outlives KiCad's own save, and what the user changed reaches the plugin before one"))
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
