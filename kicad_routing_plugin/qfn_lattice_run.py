"""
KiCad Routing Tools - the Fanout tab's QFN lattice option, wx-free.

With "Lattice fanout (experimental)" ticked on the QFN panel, the Fanout tab
runs awx/qfn_lattice.py for the selected part instead of qfn_fanout: as a
CHILD PROCESS on a snapshot of the open board, in a work folder of its own
(child_run, as the Bus and Autorouter tabs run their CLIs), and then makes
the open board match the output (result_apply). The command is the CLI's own,
so a GUI run and a terminal run of the same arguments are the same run, and
with REDO_MANIFEST in KiCad's environment the same redo-manifest line. The
lattice's awx modules are never imported into KiCad's process.

This module is the part of that which needs no wx, so it is tested on its own:

  build_argv       the CLI's command line for one part and its partners
  parse_partners   the Partner parts field's text as references
  summary_lines    the run's --json-out as lines for the log and the message
"""

import ast
import json
import os
import re

from .bus_progress import AWX_DIR, _num

QFN_LATTICE_SCRIPT = os.path.join(AWX_DIR, 'qfn_lattice.py')

#: The size flags the lattice takes, in the order they are passed: plan /
#: shared-panel name -> flag. An omitted one is the board's Default net class,
#: as the CLI resolves it.
SIZE_FLAGS = (('clearance', '--clearance'), ('track_width', '--track-width'),
              ('via_size', '--via-size'), ('via_drill', '--via-drill'))


def _cli_escalation():
    """(default, choices) of qfn_lattice.py's --escalation, read from its
    source -- not imported: the lattice's modules are the child's. The
    lattice's own default ('off'), never the routing tabs' Escalation."""
    try:
        with open(QFN_LATTICE_SCRIPT, encoding='utf-8') as fh:
            tree = ast.parse(fh.read())
        for node in ast.walk(tree):
            if (isinstance(node, ast.Call) and isinstance(node.func, ast.Attribute)
                    and node.func.attr == 'add_argument' and node.args
                    and isinstance(node.args[0], ast.Constant)
                    and node.args[0].value == '--escalation'):
                kw = {k.arg: ast.literal_eval(k.value) for k in node.keywords
                      if k.arg in ('default', 'choices')}
                if kw.get('default') and kw.get('choices'):
                    return str(kw['default']), tuple(str(c) for c in kw['choices'])
    except (OSError, SyntaxError, ValueError):
        pass
    return 'off', ('off', 'board', 'fab')


DEFAULT_ESCALATION, ESCALATIONS = _cli_escalation()


def parse_partners(text):
    """The Partner parts field as references, in order, each once: spaces or
    commas between them (a plan's list arrives space-joined)."""
    out = []
    for ref in re.split(r'[\s,;]+', str(text or '').strip()):
        if ref and ref not in out:
            out.append(ref)
    return out


def build_argv(python, board, out, part, partners=(), escalation=None, cap_room=False,
               sizes=None, json_out=None, script=QFN_LATTICE_SCRIPT):
    """qfn_lattice.py's command line, as a terminal would type it.

    PART is the part the run is for (the first --component); PARTNERS the
    other row parts its lanes head for (a --component each, in order; the
    part itself and repeats dropped). ESCALATION is passed only where it is
    not the lattice's own default ('off'); CAP_ROOM is --cap-room. SIZES:
    SIZE_FLAGS name -> mm, a size that is None omitted. JSON_OUT: --json-out."""
    if not part:
        raise ValueError("the lattice needs a part (--component)")
    argv = [python, '-u', '-X', 'utf8', script, board, out, '--component', str(part)]
    for ref in partners or ():
        if ref and ref != part and ('--component', ref) not in zip(argv, argv[1:]):
            argv += ['--component', str(ref)]
    for name, flag in SIZE_FLAGS:
        v = (sizes or {}).get(name)
        if v is not None:
            argv += [flag, _num(v)]
    if escalation and str(escalation) != DEFAULT_ESCALATION:
        if str(escalation) not in ESCALATIONS:
            raise ValueError(f"escalation {escalation!r}: one of {', '.join(ESCALATIONS)}")
        argv += ['--escalation', str(escalation)]
    if cap_room:
        argv.append('--cap-room')
    if json_out:
        argv += ['--json-out', json_out]
    return argv


#: The child-python probe, run in a child, never in KiCad's process: the
#: lattice's modules load under it -- they need numpy, shapely and the Rust
#: router's LatticeState, and their source parses under KiCad's own 3.9
#: (tests/test_kicad_python_syntax.py) -- with pcbnew kept out, as the bus step's probe
#: keeps it. Each problem a PROBLEM: line, the last line OK or NOT OK, in the
#: bus probe's format (bus_progress.probe_verdict reads both).
PROBE = r"""
import os, sys
awx, pyr, script = sys.argv[1], sys.argv[2], sys.argv[3]
print('python %d.%d.%d' % sys.version_info[:3], flush=True)
bad = 0
try:
    compile(open(script, encoding='utf-8').read(), script, 'exec')
except SyntaxError as e:
    bad += 1
    print('PROBLEM: %s does not parse under this Python %d.%d (%s, line %s)'
          % (os.path.basename(script), sys.version_info[0], sys.version_info[1], e.msg, e.lineno), flush=True)
sys.path[:0] = [awx, pyr]
try:
    import swig_compat
    swig_compat.keep_pcbnew_out()
except Exception:
    pass
try:
    import lattice_qfn  # noqa: F401  (and the lattice's other modules, numpy, shapely, grid_router.LatticeState)
except SyntaxError as e:
    bad += 1
    print('PROBLEM: %s does not parse under this Python %d.%d (%s, line %s)'
          % (os.path.basename(e.filename or '?'), sys.version_info[0], sys.version_info[1], e.msg, e.lineno),
          flush=True)
except BaseException as e:
    bad += 1
    print('PROBLEM: the lattice does not load: ' + (str(e) or type(e).__name__).replace('\n', ' | '), flush=True)
print('NOT OK' if bad else 'OK', flush=True)
sys.exit(3 if bad else 0)
"""


def probe_argv(python):
    return [python, '-c', PROBE, AWX_DIR, os.path.join(os.path.dirname(AWX_DIR), 'py_router'),
            QFN_LATTICE_SCRIPT]


def read_summary(path):
    """The run's --json-out: {parts, escalation, via_protection, ...}, or None."""
    try:
        with open(path, encoding='utf-8') as fh:
            got = json.load(fh)
    except (OSError, ValueError):
        return None
    return got if isinstance(got, dict) else None


def summary_lines(summary):
    """One line a part -- its lanes, how many leave, the ones with no way, its
    vias -- and the net class an escalation declared, from read_summary."""
    if not summary:
        return []
    out = []
    for ref, r in (summary.get('parts') or {}).items():
        no_way = list(r.get('no_way') or [])
        lanes = int(r.get('lanes') or 0)
        line = (f"{ref}: {lanes} lane(s), {lanes - len(no_way)} out, {len(no_way)} with no way, "
                f"{r.get('vias', 0)} via(s)")
        if no_way:
            line += f" -- no way: {', '.join(str(n) for n in no_way[:8])}" + (
                f" and {len(no_way) - 8} more" if len(no_way) > 8 else '')
        out.append(line)
    esc = summary.get('escalation') or {}
    cls = esc.get('class') or {}
    for ref, d in esc.items():
        if ref != 'class':
            out.append(f"{ref} laid at a lower rung: {_sizes_text((d or {}).get('sizes'))}")
    if cls:
        out.append(f"net class lattice_rung declared on {cls.get('nets', 0)} net(s): "
                   f"{_sizes_text(cls.get('sizes'))}")
    return out


def _sizes_text(sz):
    sz = sz or {}
    return ', '.join(f"{k} {sz[k]:g}" for k in ('clearance', 'track_width', 'via_diameter', 'via_drill')
                     if isinstance(sz.get(k), (int, float)))
