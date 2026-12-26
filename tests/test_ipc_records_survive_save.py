#!/usr/bin/env python3
"""The plugin's records are still there after the user has saved in KiCad.

KiCad's save writes the project file from what it loaded, so everything the plugin had written there under
`kicad_routing_tools` (the protected nets, the impedances a pair was routed at, ...) was gone with the user's next save, and a
later step ripped what it should have kept. `kicad_ipc_adapter.keep_live_records` gives KiCad the records as a text variable
of the project: KiCad writes those into the board as properties at each save (measured, 11.0.0-rc1), and there tool_records
reads them. On a stand-in KiCad that saves as KiCad does this checks:

  1. without it the user's save drops the records (the control);
  2. with it they are read back from the board after the save, each net's name whole, whatever stands in it;
  3. the project file is as the plugin wrote it, though KiCad saves its project as it takes a variable, and the user's own
     text variables stand;
  4. the same records are not sent twice, new ones are;
  5. where there are none nothing is sent; a KiCad that refuses is said so; a board that is no KiCad's is left quietly;
  6. a project that carries the variable gets a later step's records there too, so that the next save writes those;
  7. KiCad writes the project alone (it does so for a copy of the board, and for a setting changed), the board not: the
     records are read from the project's variable, and the next writer goes on from them.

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


def main():
    try:
        from kipy.errors import ApiError
        from kipy.project import Project
        from kipy.proto.common.commands import project_commands_pb2 as PC
        from kipy.proto.common.types import DocumentSpecifier, DocumentType
    except ImportError:
        print("SKIP: kipy not importable -- run under a python with kicad-python (KiCad's, or the plugin's venv)")
        return 77
    import kicad_ipc_adapter as A
    import tool_records as T

    class KiCad:
        """KiCad's project: what it loaded, and its text variables; a save writes both files from them."""

        def __init__(self, d, refuses=False):
            self.pro, self.pcb = os.path.join(d, 'b.kicad_pro'), os.path.join(d, 'b.kicad_pcb')
            self.loaded, self.variables, self.sent, self.refuses = {'board': {'x': 1}}, {'REV': 'B'}, 0, refuses
            self.save()

        def save_project(self):
            with open(self.pro, 'w') as f:
                json.dump({**self.loaded, 'text_variables': self.variables}, f, indent=2)

        def save(self):
            """the user's"""
            self.save_project()
            with open(self.pcb, 'w') as f:
                f.write('(kicad_pcb\n\t(setup)\n' + ''.join(
                    f'\t(property "{k}" "{T.kicad_escape(v)}")\n' for k, v in self.variables.items()) + ')\n')

        def send(self, cmd, answer):
            assert isinstance(cmd, PC.SetTextVariables) and cmd.document.type == DocumentType.DOCTYPE_PROJECT, cmd
            if self.refuses or cmd.document.project.path != os.path.join(os.path.dirname(self.pro), ''):
                raise ApiError(f'KiCad returned error: the requested project b is not open at path {cmd.document.project.path}')
            self.sent += 1
            self.variables.update(cmd.variables.variables)
            self.save_project()                 # (as KiCad does)
            return answer()

    class Board:
        def __init__(self, kicad):
            self._kicad = kicad
            self._doc = DocumentSpecifier(board_filename='b.kicad_pcb')
            self._doc.project.name, self._doc.project.path = 'b', os.path.dirname(kicad.pro)

        def get_project(self):
            return Project(self._kicad, self._doc)

    def plugin_writes(k, records):
        """as every writer of the plugin's does"""
        proj = T.load_project(k.pro)
        proj.setdefault(T.NAMESPACE, {}).update(records)
        T.stamp_revision(proj)
        with open(k.pro, 'w') as f:
            json.dump(proj, f, indent=2)

    def kept(k):
        ns = T.effective_namespace(k.pcb)
        return {n: v for n, v in ns.items() if n != T.REV_KEY}

    NETS = {'protected_nets': {'/a "quoted" net': 'pair', '/back\\slash': 'pair', '/OhmΩ': 'group'}}
    k = KiCad(tempfile.mkdtemp())
    plugin_writes(k, NETS)
    check('1. the plugin has written them', kept(k) == NETS, kept(k))
    k.save()
    check("1. ...and the user's save drops them (the control)", kept(k) == {}, kept(k))

    k = KiCad(tempfile.mkdtemp())
    plugin_writes(k, NETS)
    with open(k.pro) as f:
        ours = f.read()
    got = A.keep_live_records(k.pro, Board(k))
    with open(k.pro) as f:
        check('3. the project file is as the plugin wrote it', got is True and f.read() == ours, got)
    k.save()
    check('2. they are read back after the save, each name whole', kept(k) == NETS, kept(k))
    check("3. ...and the user's own text variables stand", k.variables.get('REV') == 'B', k.variables)

    n = k.sent
    plugin_writes(k, {})
    A.keep_live_records(k.pro, Board(k))
    n1 = k.sent
    A.keep_live_records(k.pro, Board(k))
    check('4. the same records are not sent twice', (n, n1, k.sent) == (1, 2, 2), (n, n1, k.sent))
    more = {'net_impedance': {'/a "quoted" net': {'ohms': 90}}}
    plugin_writes(k, more)
    A.keep_live_records(k.pro, Board(k))
    k.save()
    check('4. ...new ones are, beside the old', kept(k) == {**NETS, **more}, kept(k))

    k = KiCad(tempfile.mkdtemp())
    check('5. none: nothing is sent', A.keep_live_records(k.pro, Board(k)) is True and k.sent == 0, k.sent)
    k = KiCad(tempfile.mkdtemp(), refuses=True)
    plugin_writes(k, NETS)
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        got = A.keep_live_records(k.pro, Board(k))
    check('5. a KiCad that refuses: said so', got is False and 'is not open at path' in out.getvalue(), (got, out.getvalue()))
    out = io.StringIO()
    with contextlib.redirect_stdout(out):
        got = A.keep_live_records(k.pro, object())
    check("5. a board that is no KiCad's: quietly", got is False and not out.getvalue(), (got, out.getvalue()))

    k = KiCad(tempfile.mkdtemp())
    plugin_writes(k, NETS)
    A.keep_live_records(k.pro, Board(k))
    k.save()
    plugin_writes(k, more)                      # (a step of the command line, with no KiCad to tell)
    with open(k.pro) as f:
        k.loaded = json.load(f)                 # (the user opens the project again)
    k.variables = k.loaded.pop('text_variables')
    k.loaded.pop(T.NAMESPACE)
    k.save()
    check('6. a later step without KiCad: its records are there after the next save too', kept(k) == {**NETS, **more}, kept(k))

    k = KiCad(tempfile.mkdtemp())
    plugin_writes(k, NETS)
    A.keep_live_records(k.pro, Board(k))
    k.save_project()
    check('7. KiCad has written the project alone: the records are there', kept(k) == NETS, kept(k))
    plugin_writes(k, more)
    check('7. ...and the next step adds to them', kept(k) == {**NETS, **more}, kept(k))

    print('FAILED: ' + '; '.join(FAILS) if FAILS else 'PASS')
    return 1 if FAILS else 0


if __name__ == '__main__':
    sys.exit(main())
