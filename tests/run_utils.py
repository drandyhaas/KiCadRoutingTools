"""
Shared utilities for test scripts.
"""
from __future__ import annotations

import os
import re
import shlex
import subprocess
import sys

# Get the root directory (parent of tests/)
TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
ROOT_DIR = os.path.dirname(TESTS_DIR)

#: Where the #522 reorg put the CLIs. Same order as krt_capabilities._TOOL_DIRS,
#: which is the resolver this delegates to.
_TOOL_DIRS = ('', 'py_router', 'py_tools', 'py_placer')


def tool(name):
    """Absolute path to a shipped CLI, wherever the #522 reorg put it.

    RAISES when the tool is absent, and that is the whole point.

    Commit ee860796 moved route.py, check_drc.py, place_optimize.py and the
    rest out of the repo root into py_router/ py_tools/ py_placer/. EIGHTEEN
    tests kept spawning `os.path.join(ROOT, 'route.py')`. Python exits 2 with
    `can't open file ...: [Errno 2]` on STDERR, and those tests all assert on
    STDOUT -- so the whole class surfaced as a bare AssertionError with an
    empty message that reads exactly like a product failure. They sat red long
    enough that several of them rotted into FALSE PASSES underneath: five of
    test_soft_joint's ten checks "passed" only because the subprocess produced
    no output at all, and test_457_startup_checks' `returncode == 1` passed
    because ModuleNotFoundError also exits 1.

    So a missing tool must fail HERE, naming what it looked for and where,
    rather than three frames away inside a subprocess. A static lint cannot do
    this job: a test that builds `os.path.join(ROOT, script)` with `script` a
    variable (test_431_board_gates did) knows the bad path
    only at runtime. This function is the gate.
    """
    try:
        sys.path.insert(0, ROOT_DIR)
        from krt_capabilities import _tool_path       # the shipped resolver
        p = _tool_path(ROOT_DIR, name)
    except Exception:                                  # pragma: no cover
        p = os.path.join(ROOT_DIR, name)
    if not os.path.isfile(p):
        raise FileNotFoundError(
            f'{name!r} is not in this checkout. Looked in: '
            + ', '.join(repr(os.path.join(d, name) or name)
                        for d in _TOOL_DIRS)
            + '. If a tool moved, fix the caller -- do not hardcode a new path.')
    return p


def tool_env(env=None):
    """An environment whose PYTHONPATH reaches every package the reorg made.

    The sibling defect to `tool`: a subprocess probe launched with
    `PYTHONPATH=ROOT` alone cannot `import kicad_parser` or `import
    startup_checks` any more, because both moved into py_router/. The child
    dies with ModuleNotFoundError and the parent reports whatever that exit
    code happens to collide with.
    """
    env = dict(os.environ if env is None else env)
    parts = [os.path.join(ROOT_DIR, d) if d else ROOT_DIR
             for d in _TOOL_DIRS]
    prev = env.get('PYTHONPATH')
    if prev:
        parts.append(prev)
    env['PYTHONPATH'] = os.pathsep.join(parts)
    return env


def run(cmd: str, unbuffered: bool = False) -> None:
    """Run a command string and print output.

    Commands are executed from the project root directory, so paths like
    'python3 py_router/route.py' and 'kicad_files/...' work correctly.

    Args:
        cmd: Command string to run (will be parsed using shell-style splitting)
        unbuffered: If True, add -u flag to python commands

    It ASSERTS NOTHING: a failing command prints a line and the caller carries
    on. A chain test built on it is green whatever its steps did -- use
    `run_step` for a step whose success the test means to claim.
    """
    if unbuffered and cmd.startswith('python3 '):
        cmd = 'python3 -u ' + cmd[8:]
    print(f"\n>>> {cmd}")
    args = shlex.split(cmd)
    result = subprocess.run(args, cwd=ROOT_DIR)
    if result.returncode != 0:
        print(f"Command failed with exit code {result.returncode}")


# ---------------------------------------------------------------------------
# Refusal assertions -- "it failed" is not "it failed for the reason I meant"
# ---------------------------------------------------------------------------
#
# A NEGATIVE CONTROL THAT CANNOT DISTINGUISH ITS OWN BREAKAGE FROM THE DEFECT IT
# TESTS WILL EVENTUALLY REPORT A FALSE CLEAN. This is the same defect class the
# tools themselves keep exhibiting -- an instrument that can fail two ways and
# reports one -- and it is easier to hit in a test, because a test's failure
# path is the path nobody looks at.
#
# Observed, all in one session, every one reporting "the guard held" or "the
# feature is absent" when neither was true:
#
#   * a negative control exited 1 from a ModuleNotFoundError (the copy under
#     test lived in a temp dir with no sys.path entry) -- read as "the gate
#     refused";
#   * a probe called a function name that does not exist and reported the
#     feature missing;
#   * evidence passed as `<(echo '{...}')`, whose fd is gone by the time a
#     Windows child opens it -- read as "the stage never mentions it";
#   * a section splitter matched the wrong header and reported zero mentions;
#   * an assertion that `--deadline 0` must always produce a partial, which is
#     false on a board with no work to abandon.
#
# `check` separates the two outcomes. An ACCIDENT (import error,
# traceback, argparse usage, missing file) is reported as a BROKEN TEST, never
# as a satisfied guard.

_ACCIDENTS = (
    'Traceback (most recent call last)', 'ModuleNotFoundError', 'ImportError',
    'SyntaxError', 'IndentationError', 'NameError', 'AttributeError',
    'No such file or directory', 'unrecognized arguments',
    'error: argument', 'command not found', 'Errno 2',
)


def _accident(out: str):
    for a in _ACCIDENTS:
        if a in out:
            return a
    return None


def check(argv, *, refuse=None, code=None, accept=False, timeout=900,
          cwd=None, allow=(), env=None):
    """Run `argv`; assert it refused FOR THE STATED REASON, or accepted.

    refuse : substring the refusal must contain -- the reason, not just failure.
    code   : exact exit code, when the contract names one.
    accept : assert success instead (exit 0 and no traceback).
    allow  : accident substrings that are legitimate here (e.g. a test that
             deliberately feeds a bad argument and wants argparse's message).
    env    : the child's environment; None inherits this process's (#1117:
             a sitecustomize injection rig needs its own PYTHONPATH).

    Returns the CompletedProcess. Raises AssertionError with the output on any
    mismatch -- including a failure that happened for an unrelated reason,
    which is reported as a broken test rather than a passing assertion.
    """
    r = subprocess.run([str(a) for a in argv], capture_output=True, text=True,
                       encoding='utf-8', errors='replace',
                       cwd=cwd or ROOT_DIR, timeout=timeout, env=env)
    out = (r.stdout or '') + (r.stderr or '')
    tail = out[-1200:]
    acc = _accident(out)
    if acc and acc not in allow:
        raise AssertionError(
            f"BROKEN TEST, not a satisfied guard: the command died from "
            f"{acc!r}, which is unrelated to what this check asserts. "
            f"A control that cannot tell its own breakage from the defect it "
            f"tests reports a false clean.\n  argv: {argv}\n{tail}")
    if accept:
        if r.returncode != 0:
            raise AssertionError(f"expected success, got exit "
                                 f"{r.returncode}\n  argv: {argv}\n{tail}")
        return r
    if r.returncode == 0:
        raise AssertionError(f"expected a REFUSAL, got exit 0 -- the guard did "
                             f"not hold\n  argv: {argv}\n{tail}")
    if code is not None and r.returncode != code:
        raise AssertionError(f"expected exit {code}, got {r.returncode}\n"
                             f"  argv: {argv}\n{tail}")
    if refuse and refuse not in out:
        raise AssertionError(
            f"it failed, but NOT for the stated reason. Expected the output to "
            f"mention {refuse!r}.\n  argv: {argv}\n{tail}")
    return r


def evidence(path, what='evidence'):
    """Assert a file exists and is non-empty BEFORE it is used as input.

    The `<(echo ...)` process-substitution trap: the fd is gone by the time a
    native Windows child opens it, so the stage refuses for a reason that has
    nothing to do with what is being tested, and the test reads that refusal as
    its answer. Materialise evidence to a real file and check it here.
    """
    if not os.path.isfile(path):
        raise AssertionError(f"{what} does not exist: {path} -- a check whose "
                             f"INPUT is missing tests nothing")
    if os.path.getsize(path) == 0:
        raise AssertionError(f"{what} is empty: {path}")
    return path


def run_step(argv, *, outputs=(), findings_ok=False):
    """Run one step of a CLI chain and ASSERT it worked. `run()` never did.

    `argv` is the script and its arguments (`['py_router/route.py', src,
    out, ...]`), run as `sys.executable -X utf8 ...` from the repo root, with
    its output echoed live and kept. The step FAILS -- AssertionError naming
    the reason and the output's tail -- when:

      * it exits non-zero (a checker passed `findings_ok=True` may also exit
        1, its "found something" verdict, which it has printed);
      * its output carries a traceback or another `_ACCIDENTS` marker, so a
        crash that still exits 0 or 1 is not read as a verdict;
      * any path in `outputs` is missing, empty, or older than the step --
        a file left by an earlier run is not evidence this one wrote it.

    Returns (returncode, output).
    """
    argv = [str(a) for a in argv]
    before = {p: (os.path.getmtime(p) if os.path.exists(p) else None)
              for p in outputs}
    print(f"\n>>> {' '.join(argv)}", flush=True)
    proc = subprocess.Popen([sys.executable, '-X', 'utf8'] + argv,
                            cwd=ROOT_DIR, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT, text=True,
                            encoding='utf-8', errors='replace')
    lines = []
    for line in proc.stdout:
        print(line, end='', flush=True)
        lines.append(line)
    rc = proc.wait()
    out = ''.join(lines)
    acc = _accident(out)
    allowed = (0, 1) if findings_ok else (0,)
    if acc or rc not in allowed:
        why = f"its output carries {acc!r}" if acc else f"it exited {rc}"
        raise AssertionError(f"STEP FAILED -- {why}:\n  {' '.join(argv)}\n"
                             f"{out[-1500:]}")
    for p in outputs:
        evidence(p, f"output of {os.path.basename(argv[0])}")
        if before[p] is not None and os.path.getmtime(p) <= before[p]:
            raise AssertionError(f"{p} was not rewritten by this step "
                                 f"(it predates it) -- {' '.join(argv)}")
    return rc, out


def corpus_boards(pattern: str = 'kicad_files/*.kicad_pcb'):
    """The boards git TRACKS under kicad_files/ -- the fixed set any count or
    "silent on every board" claim is actually about.

    Nested projects (``kicad_files/rf_test_board/``) are not this set: some
    ``git ls-files`` builds treat ``*`` as matching ``/``, so the default
    pattern is filtered to one path segment under ``kicad_files/``.

    A plain glob of that directory is not that set. `kicad_files/` accumulates
    GENERATED boards (routed/fanout/plane outputs, several of them gitignored),
    so the same glob returns 22 entries on a clean clone, 27 on a lightly used
    one, and 33+ on a machine that has run the suite for a while. Any threshold
    pinned against it is therefore only right in ONE working copy, and it fails
    on a clean checkout and in CI -- which is a test bug that reports as a
    product bug, and reads as machine-dependent flake.

    Returns [] when git cannot answer (a tarball export, no git on PATH);
    callers must SKIP rather than grade against a set they cannot identify.

    `tests/test_orbit_fit_noop.py` discovered this and carried the only copy;
    it lives here so a second caller cannot re-derive it slightly differently.
    """
    try:
        p = subprocess.run(['git', 'ls-files', '-z', pattern],
                           cwd=ROOT_DIR, capture_output=True, text=True,
                           timeout=60)
        if p.returncode == 0:
            # git ls-files treats '*' as matching '/' on some versions, so
            # kicad_files/*.kicad_pcb would otherwise pick up nested example
            # projects (rf_test_board/). The corpus is the top-level boards.
            out = []
            for n in p.stdout.split('\0'):
                if not n:
                    continue
                rel = n.replace('\\', '/')
                if pattern == 'kicad_files/*.kicad_pcb' and rel.count('/') != 1:
                    continue
                out.append(os.path.join(ROOT_DIR, n))
            return sorted(out)
    except Exception:                                            # noqa: BLE001
        pass
    return []


#: A dotted key path as a SKILL spells one: `pin_order.rows[].span_mm`,
#: `windows[0].ratio`, `arrangement.sides[<layer>].offset_mm`. Written here
#: rather than in the one gate that needs it because the next gate that
#: resolves a documented key against real output should not re-derive the
#: grammar slightly differently -- `tests/test_895_boundary_criteria.py`
#: carried eight of these as hand-written lambdas (it was deleted in
#: ecd673eb).
_PATH_SEGMENT = re.compile(r'^[a-z][a-z0-9_]*$')
_PATH_BRACKET = re.compile(r'\[[^\]]*\]')
#: Rejected outright: these are FILE NAMES, and `conn.txt` / `route.py` /
#: `placed.kicad_pro` all parse as two-segment paths otherwise.
_PATH_NOT_A_KEY = ('.py', '.md', '.json', '.jsonl', '.txt', '.log', '.sh',
                   '.png', '.csv', '.gz', '.kicad_pcb', '.kicad_pro',
                   '.kicad_prl', '.kicad_dru', '.sexp')
#: Characters that mean this is prose, a command, a path or an expression --
#: not a key. `<` and `>` are legal, as the placeholder in `sides[<layer>]`.
_PATH_REJECT_CHARS = set(' \t/\\:`"\'()=,;|&%$#!?+')
#: Descend one LIST element (`rows[]`, `windows[0]`).
LIST_STEP = '[]'
#: Descend one value of a dict the DOCUMENT keys (`sides[<layer>]`,
#: `blocking_by.<component>`). Kept apart from LIST_STEP because collapsing
#: them lets `checklist[].mm` resolve against `checklist.b_body_seam.mm` --
#: a path with a segment missing, reported as correct.
ANY_STEP = '[*]'


def parse_json_path(text):
    """Segments for `text`, or None when it is not a key path at all.

    Grammar, all four forms taken from how the skills actually spell keys:

      * `a.b`            -- plain
      * `rows[]`, `[0]`  -- LIST_STEP, descend one list element
      * `sides[<layer>]`, `<component>` -- ANY_STEP, descend one value of a
        dict whose keys are data (a layer, a ref, a component name)
      * `state_*`, `oob_*` -- a PREFIX family, `('pre', 'state_')`

    Returns None for the things a naive `word.word` regex sweeps in: a file
    name, a path, an expression, anything carrying whitespace or quoting.
    Deciding that HERE keeps the callers' failure lists readable -- a gate that
    reports forty library modules as unresolved keys is a gate nobody reads.

    A trailing `: value` is stripped (`no_outline: true` is a claim about the
    key `no_outline`), and a leading `.` is left to the caller: in a table it
    is a CONTINUATION of the row above (`outline.cutouts` / `.edge_contours`),
    which only the caller knows the prefix for.
    """
    if not text or not isinstance(text, str):
        return None
    text = text.strip()
    if ':' in text:
        text = text.split(':', 1)[0].strip()      # `unplaced: true`
    if not text or text.lower().endswith(_PATH_NOT_A_KEY):
        return None
    if _PATH_REJECT_CHARS & set(text):
        return None
    if text.count('<') != text.count('>'):
        return None
    if text.startswith('.') or text.endswith('.'):
        return None
    out = []
    for raw in text.split('.'):
        if not raw:
            return None
        if raw.startswith('<') and raw.endswith('>'):
            out.append(ANY_STEP)                  # `blocking_by.<component>`
            continue
        brackets = _PATH_BRACKET.findall(raw)
        name = _PATH_BRACKET.sub('', raw)
        if name.endswith('*'):
            stem = name[:-1]
            if not stem or not _PATH_SEGMENT.match(stem.rstrip('_') or 'x'):
                return None
            out.append(('pre', stem))
        elif name:
            if not _PATH_SEGMENT.match(name):
                return None
            out.append(name)
        elif not brackets:
            return None
        for b in brackets:
            out.append(ANY_STEP if '<' in b else LIST_STEP)
    return out or None


def resolve_json_path(doc, segments):
    """Does `doc` actually carry the path `segments` names?

    Every branch is followed, so `parts[].body_mm` is satisfied when ANY
    element carries it -- which is what a doc means when it writes `[]`.
    LIST_STEP descends only lists and ANY_STEP only dict values (plus lists,
    since `rows[<n>]` is legal prose for a list): a `[]` that also descended a
    dict made `checklist[].mm` resolve against `checklist.b_body_seam.mm`, so a
    path with a segment MISSING read as correct.
    """
    nodes = [doc]
    for seg in segments:
        nxt = []
        for node in nodes:
            if seg == LIST_STEP:
                if isinstance(node, list):
                    nxt.extend(node)
            elif seg == ANY_STEP:
                if isinstance(node, dict):
                    nxt.extend(node.values())
                elif isinstance(node, list):
                    nxt.extend(node)
            elif isinstance(seg, tuple):          # ('pre', 'state_')
                if isinstance(node, dict):
                    nxt.extend(v for k, v in node.items()
                               if isinstance(k, str) and k.startswith(seg[1])
                               and k != seg[1])
            elif isinstance(node, dict) and seg in node:
                nxt.append(node[seg])
        if not nxt:
            return False
        nodes = nxt
    return True
