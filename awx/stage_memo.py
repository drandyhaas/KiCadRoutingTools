"""stage_memo -- a stage the whole route runs IN THIS PROCESS (whole_route's INPROC: the bus step's) answered from an
earlier run of the same stage on the same inputs, in the same process: the outputs that run wrote copied to this
run's places, its log written as it was, its exit code returned -- nothing of the stage run again.

A loop round whose re-solve gave the plan a round before had (the repair holding every lane but one, the one freed
solved back to where it was) ran the geometry, the embedding, the polish, the audits, the pairs' snap and the snap
of that same plan again, byte for byte the same outputs, and the lay of the loop's other rounds snapped that plan
again for each such round. A memory bus's loop rounds 4 and 5 were round 3's so: 948 s of its 2448 s loop.

Same inputs, judged as stage_cache.py judges a stage, by what the run READ: the script by its content, its
arguments (a named file by its content, a declared output by its place in the list), the SETTINGS it asked for
(awx_settings: every name it read and its value -- a file a value names by its content; a copy of them all, every
value), every file it opened for reading by its content, every path it looked for and did not find still absent, and
every directory it listed listing the same. A run that wrote a file it did not declare, crashed, or read a file that
changed while it ran is not kept. Two readings make a run's inputs another's:
  - a JSON file named (in the arguments or a setting) is read less its `firm_broken` and `soft_broken` (whole_solve's
    record of the cuts its plan broke: the loop's driver reads them, no stage does) -- a re-solve that broke another
    cut gives the same plan;
  - a file read or looked for beside a named file -- its stem's sidecar (SOLVE.vals.json beside SOLVE.json, a board's
    .plan.json and project) -- is held to its counterpart beside this run's file, by content.
Nothing else is taken as the same. Kept for one chain (whole_route.chain resets it), in memory, the outputs copied
under its directory; never across processes."""
import hashlib
import json
import os
import shutil
import sys
import time

import awx_settings

# settings that name the session, not anything a stage reads (stage_cache's; BUS_EVENTS: the file a stage tells its
# progress to)
_VOLATILE = {'BUS_EVENTS', 'BUS_STEP_PID', '_', 'OLDPWD', 'PWD', 'SHLVL', 'TERM_SESSION_ID', 'SECURITYSESSIONID', 'COLUMNS', 'LINES',
             'SSH_AUTH_SOCK', 'LaunchInstanceID', 'AI_AGENT', 'COLORTERM', 'OSLogRateLimit', 'GIT_EDITOR'}
_VOLATILE_PREFIX = ('CLAUDE', '__CF', 'XPC_', 'TERM_PROGRAM')
_SOLVE_META = ('firm_broken', 'soft_broken')       # (see the docstring)
_SKIP_EXT = ('.py', '.pyc', '.so', '.dylib', '.pyd')
_WRITE_FLAGS = os.O_WRONLY | os.O_RDWR | os.O_APPEND | os.O_CREAT | os.O_TRUNC


def _volatile(k):
    return k in _VOLATILE or k.startswith(_VOLATILE_PREFIX)


class _Hashes:
    """file content hashes, kept by the file's (size, mtime, ctime, inode): a 20 MB bench is read by every stage"""

    def __init__(self):
        self.seen = {}

    def _k(self, path, how):
        try:
            st = os.stat(path)
        except OSError:
            return None
        return (os.path.abspath(path), st.st_size, st.st_mtime_ns, st.st_ctime_ns, st.st_ino, how)

    def raw(self, path):
        k = self._k(path, 'raw')
        if k is None:
            return None
        h = self.seen.get(k)
        if h is None:
            hh = hashlib.sha256()
            with open(path, 'rb') as f:
                for chunk in iter(lambda: f.read(1 << 20), b''):
                    hh.update(chunk)
            h = self.seen[k] = hh.hexdigest()
        return h

    def named(self, path):
        """a NAMED file by content -- a JSON object less the solve's own record of its broken cuts"""
        if not path.endswith('.json'):
            return self.raw(path)
        k = self._k(path, 'json')
        if k is None:
            return None
        h = self.seen.get(k)
        if h is None:
            try:
                doc = json.load(open(path))
            except (OSError, ValueError):
                doc = None
            if isinstance(doc, dict) and any(m_ in doc for m_ in _SOLVE_META):
                doc = {k_: v_ for k_, v_ in doc.items() if k_ not in _SOLVE_META}
                h = 'json:' + hashlib.sha256(json.dumps(doc, sort_keys=True).encode()).hexdigest()
            else:
                h = self.raw(path)
            self.seen[k] = h
        return h


def _stem(path):
    b = os.path.basename(path)
    for ext in ('.kicad_pcb', '.json'):
        if b.endswith(ext):
            return os.path.join(os.path.dirname(path), b[:-len(ext)])
    return os.path.splitext(path)[0]


class Memo:
    def __init__(self, root):
        self.root = os.path.abspath(root)
        self.entries = []
        self.h = _Hashes()
        self.n = 0
        self.saved = 0.0           # (seconds of the stages answered, as their first runs took them)
        self.hits = 0
        self.unkept = {}           # {script: why its run was not kept} (the last of each)

    # ---- the key -------------------------------------------------------------------------------------------
    def _pieces(self, v):
        """a value as the key sees it: [(kind, its text or its named file's content, the file)]"""
        out = []
        for piece in str(v).split(','):
            p = piece[1:] if piece.startswith('@') else piece
            if p and os.path.isfile(p):
                out.append(('file', self.h.named(p), os.path.abspath(p)))
            else:
                out.append(('text', piece, None))
        return out

    def _key(self, args, outs, env, names):
        """(the key, {slot: the file it names}) -- the arguments and the settings `names` read"""
        outs_ = [os.path.abspath(o) for o in outs]
        key, files = [], {}
        for i, a in enumerate(args):
            pre, val = '', a
            if a.startswith('--') and '=' in a:
                pre, val = a.split('=', 1)
            if os.path.abspath(val) in outs_:
                key.append(('out', pre, outs_.index(os.path.abspath(val))))
                continue
            pc = self._pieces(val)
            key.append(('arg', pre, tuple((t, h) for t, h, _p in pc)))
            files.update({('a', i, j): p for j, (t, h, p) in enumerate(pc) if t == 'file'})
        ks = sorted(k_ for k_ in (env if '*' in names else names) if k_ != '*' and not _volatile(k_))
        for k_ in ks:
            if k_ not in env:
                key.append(('env', k_, None))
                continue
            pc = self._pieces(env[k_])
            key.append(('env', k_, tuple((t, h) for t, h, _p in pc)))
            files.update({('e', k_, j): p for j, (t, h, p) in enumerate(pc) if t == 'file'})
        return tuple(key), files

    # ---- one run ---------------------------------------------------------------------------------------------
    def run(self, outs, script, args, logp, env, runner):
        """the stage `script ARGS` (its declared outputs `outs`, its log `logp`) under `env`: answered from an earlier
        run of it on the same inputs, else run (`runner()`, its exit code) and recorded"""
        try:
            got = self._lookup(outs, script, args, logp, env)
        except Exception:                                   # (a memo that cannot judge runs the stage)
            got = None
        if got is not None:
            return got
        return self._record(outs, script, args, logp, env, runner)

    def _lookup(self, outs, script, args, logp, env):
        sid = (os.path.basename(script), self.h.raw(script))
        for e in reversed(self.entries):
            if e['script'] != sid or len(e['outs']) != len(outs) or len(e['args']) != len(args):
                continue
            key, files = self._key(args, outs, env, e['names'])
            if key != e['key'] or set(files) != set(e['files']):
                continue
            # (a named file here another than that run's: what that run read or looked for beside it, read beside
            # this one)
            moved = [(_stem(e['files'][s]) + '.', _stem(files[s]) + '.') for s in files
                     if e['files'][s] != files[s]]
            named_old = {e['files'][s] for s in files if e['files'][s] != files[s]}

            def here(p):
                for a, b in moved:
                    if p.startswith(a):
                        return b + p[len(a):]
                return p
            if any(self.h.raw(here(p)) != sig for p, sig in e['read'].items() if p not in named_old):
                continue
            if any(os.path.exists(here(p)) for p in e['absent']):
                continue
            if any((sorted(os.listdir(d)) if os.path.isdir(d) else None) != ls for d, ls in e['lists'].items()):
                continue
            if not all(src is None or (os.path.isfile(src) and self.h.raw(src) == hh) for src, hh in e['saved']):
                continue
            for (src, _hh), dst in zip(e['saved'], outs):
                if src is None:
                    if os.path.exists(dst):
                        os.remove(dst)
                else:
                    shutil.copyfile(src, dst)
            if logp is not None:
                shutil.copyfile(e['log'], logp)
            self.hits += 1
            self.saved += e['secs']
            return e['rc']
        return None

    def _record(self, outs, script, args, logp, env, runner):
        import stage_cache as sc
        reads, lists, writes, names = set(), {}, set(), set()
        real_listdir, real_scandir = os.listdir, os.scandir

        def note_list(p):
            if isinstance(p, (str, bytes, os.PathLike)):
                ap = os.path.abspath(os.fsdecode(p))
                try:
                    lists[ap] = sorted(real_listdir(ap))
                except OSError:
                    lists[ap] = None

        def listdir(p='.'):
            note_list(p)
            return real_listdir(p)

        def scandir(p='.'):
            note_list(p)
            return real_scandir(p)

        def hook(event, a):
            if event != 'open' or not a or not isinstance(a[0], (str, bytes, os.PathLike)):
                return
            p = os.path.abspath(os.fsdecode(a[0]))
            if len(a) > 1 and isinstance(a[1], str):
                w = any(c in a[1] for c in 'wax+')
            else:
                w = len(a) > 2 and isinstance(a[2], int) and bool(a[2] & _WRITE_FLAGS)
            (writes if w else reads).add(p)
        _HOOK[0] = hook
        awx_settings._WATCH.append(names)
        os.listdir, os.scandir = listdir, scandir
        t0 = time.time()
        try:
            with sc.recording() as rec:
                rc = runner()
        finally:
            os.listdir, os.scandir = real_listdir, real_scandir
            awx_settings._WATCH.remove(names)
            _HOOK[0] = None
        secs = time.time() - t0
        try:
            why = self._keep(outs, script, args, logp, env, rc, secs, reads, rec, lists, writes, names)
        except Exception as exc:
            why = f'{type(exc).__name__}: {exc}'
        if why:
            self.unkept[os.path.basename(script)] = why
        return rc

    def _keep(self, outs, script, args, logp, env, rc, secs, reads, rec, lists, writes, names):
        """the run recorded -- or why not"""
        outs_ = {os.path.abspath(o) for o in outs}
        logp_ = os.path.abspath(logp) if logp else None
        ev_ = env.get('BUS_EVENTS')
        side = {os.path.abspath(ev_)} if ev_ else set()       # (the step's events: what it reported, not its outputs)
        mine = outs_ | ({logp_} if logp_ else set()) | side
        root_ = self.root + os.sep
        # (a module's byte code, written when a stage first imports it, is the interpreter's, not the stage's)
        odd = sorted(w for w in writes if w not in mine and not w.startswith(root_)
                     and os.sep + '__pycache__' + os.sep not in w and not w.endswith(_SKIP_EXT))
        if odd:
            return f'wrote {odd[0]}' + (f' and {len(odd) - 1} more' if len(odd) > 1 else '')
        if logp_ is None or not os.path.isfile(logp_):
            return 'no log'
        with open(logp_, errors='replace') as f:
            if 'Traceback (most recent call last)' in f.read():
                return 'crashed'
        keep = lambda p: p not in mine and not p.startswith(root_) and not p.endswith(_SKIP_EXT)   # noqa: E731
        files = {p for p in reads | rec['read'] if keep(p) and os.path.isfile(p)}
        if any(os.stat(p).st_mtime_ns >= rec['t0'] for p in files):
            return 'a file it read changed while it ran'
        absent = sorted(p for p in (rec['absent'] | reads) if keep(p) and not os.path.exists(p))
        key, nfiles = self._key(args, outs, env, names)
        os.makedirs(self.root, exist_ok=True)
        self.n += 1
        saved = []
        for j, o in enumerate(outs):
            if os.path.isfile(o):
                dst = os.path.join(self.root, f'{self.n}.{j}.out')
                shutil.copyfile(o, dst)
                saved.append((dst, self.h.raw(dst)))
            else:
                saved.append((None, None))
        lg = os.path.join(self.root, f'{self.n}.log')
        shutil.copyfile(logp_, lg)
        self.entries.append({
            'script': (os.path.basename(script), self.h.raw(script)), 'outs': list(outs), 'args': list(args),
            'names': sorted(names), 'key': key, 'files': nfiles,
            'read': {p: self.h.raw(p) for p in sorted(files)}, 'absent': absent,
            'lists': {d: ls for d, ls in lists.items() if not (d + os.sep).startswith(root_)},
            'saved': saved, 'log': lg, 'rc': rc, 'secs': secs})
        return None


# the open-audit hook (one, installed once: an audit hook cannot be removed) -- forwards to the run being recorded
_HOOK = [None]


def _audit(event, a):
    h = _HOOK[0]
    if h is not None:
        h(event, a)


sys.addaudithook(_audit)

MEMO = None


def reset(root):
    """a new memo for a chain, its outputs kept under `root` (emptied)"""
    global MEMO
    if os.path.isdir(root):
        shutil.rmtree(root, ignore_errors=True)
    MEMO = Memo(root)
    return MEMO


def done():
    """the chain's memo let go, its kept outputs removed: (stages answered, their seconds, {script: why unkept})"""
    global MEMO
    m, MEMO = MEMO, None
    if m is None:
        return 0, 0.0, {}
    shutil.rmtree(m.root, ignore_errors=True)
    return m.hits, m.saved, m.unkept
