#!/usr/bin/env python3
"""RELEASE GATE: the documentation says what the programs do, as far as a program can tell.

    python3 -X utf8 tests/release/check_docs.py               # under a minute, one line a finding, exit 1 where there is one
    python3 -X utf8 tests/release/check_docs.py --self-test   # shows that each kind of fault is found, in a second

A mandatory step before a release -- see docs/release-pipeline.md. It reads every markdown file of the repository but the
historical ones (HISTORY) and looks up in the code what they name:

  flag       a `--flag` that no tool has, or that the tool of the command does not take
  default    a default an option table quotes that is not the parser's
  constant   a constant quoted with its module and its value that has another value there
  file       a file the repository does not have
  variable   an environment variable (KICAD_..., KRT_..., BUS_..., AWX_...) that no code reads
  name       a function, a class, a method, a constant or a field that the code does not have
  silent     a tool, or an option of a tool, that no document names
  link       a link between the documents, or to a heading in one, that leads nowhere
  table      a tool missing from README.md's tables, or a page missing from its table of documents or from docs/README.md
  exception  a word in one of the tables of exceptions below that no document needs any more
  parser     a tool that ends before it reads its command line (a package is missing): nothing said of its options is checked

WHAT IT DOES NOT SEE is whether a sentence is true. That is the second half of the step: go through the commits since the last
release and read what the documents say of each.

THE TRUTH IS THE PARSER, not a scan for add_argument: every tool is started in a process of its own with argparse stopped at
the moment it would read the command line, and its options, defaults and help are written down there (parser_of). So a flag a
helper module adds, a sub-command's and a composed one count, and one that only a comment still names does not.

WHERE AN OLDER TEST ALREADY ASKS, IT IS CALLED AND NOT COPIED: tests/test_doc_flag_liveness.py (flags and scripts of the skills
and the configuration page) and tests/test_doc_constants.py (constants quoted by value), whose own functions are then asked
about the documents they leave out.

AN EXCEPTION IS WRITTEN HERE WITH ITS REASON, in one of the tables below, or the finding is mended. A sentence that says a thing
is gone ("was removed", "no longer exists": GONE) names it rightly and is no finding.
"""
import argparse
import collections
import concurrent.futures
import contextlib
import fnmatch
import io
import json
import os
import re
import subprocess
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))

# ---- what is not read, and what may stand though the code does not have it -- each with its reason

#: Documents that tell how something was, and stay as they were written.
HISTORY = {
    'tests/fixtures/': 'what a fixture is, as it was made',
    'tests/stress/modal_sweep/PREREG_': 'an experiment written down before it was run',
    'docs/design-rules-proposal.md': 'an audit and its decisions, historical by its own words',
    'awx/boards/NOTICE.md': 'the licences of the boards',
}
#: ...and the part of a living document that does so: from this heading to the end.
HISTORY_FROM = {'rust_router/README.md': '## Version History'}

#: Options of other programs, which the documents quote in their commands.
FOREIGN_FLAGS = {
    'git, gh, glab, curl, pip, cargo': '''--oneline --name-status --abbrev --tags --dirty --amend --no-edit --date
        --force-with-lease --pathspec-from-file --workflow --state --search --hostname --target-branch --source-branch
        --remove-source-branch --description --proto --tlsv1 --fail --release --break-system-packages''',
    'kicad-cli': '''--format --severity-all --refill-zones --all-track-errors --exit-code-violations --no-board-body
        --subst-models''',
    'the agents\' own command lines (claude, opencode)': '--agent --variant --dangerously-skip-permissions',
    'a stand-in for any option': '--flag',
}
#: Names in backticks that are not names of the code, by what they are.
NOT_OF_THE_CODE = {
    'examples of net, pin and part names': '''LVDS0_P LVDS0_N DQS0_t DQS0_c _t_X _c_X LVDS_CLK_P LVDS_CLK_N USB_DPLUS
        USB_DMINUS IO_L10_N_35 RF_HF RFO_HF ColdFire load_a load_b load_c SOC_ROOM RAM_ROOM CUT_REF''',
    'fields of an answer an agent writes (the skills\' own contracts)': '''polarity_swappable rf_candidates rf_nets
        agent_wall_clock_s thinking_driving_s wall_clock_total_s step_wall''',
    'folders, files and fields of a stress run on its own machine': 'board_step6_route diff_groupA peak_footprint',
    'GitLab\'s own names': 'started_at head_pipeline merge_request_event',
}
#: A dotted name whose first word is also a module here, and means something else.
NOT_A_MODULE = {
    'rules': 'the `rules` section of a .kicad_pro',
    'impedance': 'a component of board_score\'s JSON',
    'design_rules': 'a key of JSON_SUMMARY',
    'legality': 'a key of render_placement\'s JSON',
    'timing': 'a key of a stress run\'s result',
}
#: Files a document names that a run makes, a reader has, or another repository holds.
NOT_OF_THE_REPO = {
    'what a run writes': '''agent_narrative.md FINDINGS.md REPORT.md plan.sh fetch_setN.py prep_setN.sh redo_commands.sh''',
    'the reader\'s own': 'my_example.py test_x.py file1.py file2.py',
    'another repository\'s': 'validate.sh',
    'the movies\' release check, which comes with a branch of its own': 'check_movies.py',
}
#: Tools whose options need no document: their --help is one.
OPTIONS_IN_HELP = {
    'tests/': 'the test and measuring scripts: tests/README.md and tests/stress/ say what each is for',
    'awx/': 'the benches and pictures the bus step is developed with',
    'movie3d/record.py': 'called by movie3d/make_movie.py',
    '.claude/skills/': 'the skills\' own helper scripts, run as their skill writes them out',
    'rust_router/': 'a bench of the crate',
    'py_router/palette_audit.py': 'for work on the renderers\' colours: docs/utilities.md says so and sends to its --help',
    'py_tools/trial_power_crossing.py': 'docs/utilities.md sends to its --help',
    'py_placer/trial_pair_series.py': 'docs/utilities.md sends to its --help',
}
#: ...but these of them a user runs himself.
USERS_OWN = ('awx/route_bus.py', 'awx/qfn_lattice.py')
#: Options no document has to name.
SILENT_FLAGS = {
    'argparse\'s own': '--help',
    'said by one tool to another': '--plan-checked',
    'the old bus mode of route.py, taken and not used (retired_flags.py says so)': '--bus --bus-detection-radius --bus-min-nets',
}
#: Tools whose command line cannot be read from outside: their options are those their text gives argparse (by_hand).
NOT_READ = {
    'tests/gui_parity/replay_plan_vs_run.py': 'starts itself again under KiCad\'s Python',
}
#: Tools README.md's tables need not name.
NOT_IN_TABLES = {
    'tests/': 'tests/README.md lists them',
    'awx/': 'awx/README.md lists them',
    'movie3d/': 'movie3d/README.md lists them',
    '.claude/skills/': 'their skill lists them',
    'rust_router/': 'rust_router/README.md lists them',
}

#: A sentence that says a thing is gone, beside those test_doc_flag_liveness._ABSENT knows.
GONE = re.compile(r'(?:was|were|been) (?:replaced|renamed|retired)|\brenamed (?:from|to)|\b(?:is|are|both) (?:gone|retired)', re.I)
ENV = re.compile(r'\b(?:KICAD|KRT|BUS|AWX)_[A-Z][A-Z0-9_]*[A-Z0-9]\b')
FLAG = re.compile(r'(?<![\w-])--[a-z][a-z0-9]*(?:[-_][a-z0-9]+)*')
FILE = re.compile(r'(?<![\w./*<>{}~$-])((?:[\w.-]+/)*[\w-]+\.(?:py|rs|sh|md|toml|yml|yaml|txt|json))\b(?![*<{(])')
#: A name of the code in backticks: with a call's parenthesis, dotted, in CamelCase, or with an underscore.
NAME = re.compile(r'(?<![\w./<{*$-])([A-Za-z_]\w*(?:\.[A-Za-z_]\w*)*)(\()?(?![\w*>}/-]|\.\w)')
#: Endings of files, so that `x.kicad_pcb` is no attribute of x.
ENDINGS = set('py rs md json jsonl txt toml sh yml yaml kicad_pcb kicad_pro kicad_dru kicad_prl kicad_sch kicad_mod png svg mp4 '
              'gif log npz html zip csv step wrl so pyd prof'.split())
CODE = ('.py', '.rs', '.sh', '.toml', '.yml', '.yaml', '.json', '.txt', '.cfg', '.ini', '.html', '.js', '.css', '.bat')


class Exceptions(set):
    """the words of an exceptions table {reason: words}; `used`: those a document needed"""

    def __init__(self, table):
        super().__init__(w for text in table.values() for w in text.split())
        self.used = set()

    def __contains__(self, word):
        if not super().__contains__(word):
            return False
        self.used.add(word)
        return True


# ---- what is compared: the documents, the code, the tools

class Repo:
    """`docs` {path: its text}, `code` {path: its text}, `files` (every path), `tools` {path: {option: {default, help, hidden,
    others: the option's other spellings}}}, `scope` {tool: the doors it is declared for}, `unread` {tool: why its command line
    could not be read}. Made of the working tree (of_tree), or of a few lines for the self-test"""

    def __init__(self, docs, code, files, tools, scope, unread=()):
        self.docs, self.code, self.files, self.tools, self.scope = docs, code, set(files), tools, scope
        self.unread = dict(unread)
        self.foreign, self.not_code, self.not_repo = (Exceptions(t) for t in (FOREIGN_FLAGS, NOT_OF_THE_CODE, NOT_OF_THE_REPO))
        self.base = collections.defaultdict(list)
        for f in sorted(self.files):
            self.base[os.path.basename(f)].append(f)
        self.words = collections.defaultdict(set)
        for f, text in code.items():
            for w in set(re.findall(r'[A-Za-z_]\w*', re.sub(r'\\[nrt]', ' ', text))):
                self.words[w].add(f)
        self.by_hand = {f: by_hand(text) for f, text in code.items() if f.endswith('.py')}
        self.lines = {f: living(f, text) for f, text in docs.items()}

    @property
    def flags(self):
        return {o for opts in self.tools.values() for o in opts}


def by_hand(text):
    """the options of a script that its first parser does not have: those it looks for in sys.argv itself, those of a parser it makes
    later (place_pose has one a verb) or of a test that is not started, and the parameters of a modal entry point, which modal makes
    options of"""
    got = set(re.findall(r'''add_argument\(\s*(?:["'][^"']+["']\s*,\s*)*["'](--[a-z][\w-]*)["']''', text))
    if 'sys.argv' in text:
        got |= set(re.findall(r'''["'](--[a-z][\w-]*)=?["']''', text))
    for m in re.finditer(r'\.local_entrypoint\(\)\s*\n(?:@.*\n)*(?:async )?def \w+\(([^)]*)\)', text):
        got |= {'--' + p.replace('_', '-') for p in re.findall(r'(\w+)\s*[:=]', re.sub(r'=[^,]*', '=', m.group(1)))}
    return got


def living(path, text):
    """the document's lines [(number, line, whether in a code block)] as far as it is no history"""
    out, fence, until = [], False, HISTORY_FROM.get(path)
    for n, line in enumerate(text.split('\n'), 1):
        if until and line.startswith(until):
            break
        if line.lstrip().startswith(('```', '~~~')):
            fence = not fence
            continue
        out.append((n, line, fence))
    return out


def tracked():
    """every file of the repository, as git has it (new ones not yet added too)"""
    r = subprocess.run(['git', 'ls-files', '--cached', '--others', '--exclude-standard'], cwd=ROOT, capture_output=True, text=True)
    files = [f for f in r.stdout.split('\n') if f and os.path.isfile(os.path.join(ROOT, f))]
    if r.returncode or len(files) < 100:
        sys.exit(f'BROKEN GATE: git lists {len(files)} files here ({r.stderr.strip()}): nothing to check')
    return files


def of_tree():
    files = tracked()

    def read(f):
        with open(os.path.join(ROOT, f), encoding='utf-8', errors='replace') as fh:
            return fh.read()
    docs = {f: read(f) for f in files if f.endswith('.md') and not f.startswith(tuple(HISTORY))}
    # (this script's own tables are no code: a name excepted here would be found here)
    code = {f: read(f) for f in files if f.endswith(CODE) and not f.startswith('kicad_files/')
            and os.path.getsize(os.path.join(ROOT, f)) < 4_000_000 and os.path.join(ROOT, f) != os.path.abspath(__file__)}
    sys.path.insert(0, ROOT)
    import krt_registry
    rows = krt_registry.registry(ROOT)
    scope = {r['path']: r['scope'] or [] for r in rows}
    named = set(scope) | {f for f, text in code.items() if f.endswith('.py') and 'ArgumentParser(' in text
                          and not os.path.basename(f).startswith(('test_', '__init__'))}
    with concurrent.futures.ThreadPoolExecutor(8) as pool:
        got = dict(zip(sorted(named), pool.map(parser_of, sorted(named))))
    tools, unread = {}, {}
    for f, (opts, why) in got.items():
        has_one = 'ArgumentParser(' in code[f] and f not in NOT_READ
        if opts is None and has_one:
            opts, why = parser_of(f, 300)              # (once more by itself: the machine may have been busy)
        if opts is not None:
            tools[f] = opts
        elif has_one:
            unread[f] = why
    if len(tools) < 100 or len(docs) < 30:
        sys.exit(f'BROKEN GATE: {len(tools)} parsers and {len(docs)} documents found: too few to be the repository')
    return Repo(docs, code, files, tools, scope, unread)


def parser_of(tool, seconds=60):
    """({option: {default, help, hidden, others}}, '') of the tool's parser, sub-commands included, or (None, why) where it came to
    none. The tool runs in a process of its own up to the moment it reads its command line (`--parser-of`)"""
    with tempfile.TemporaryDirectory() as tmp:
        out = os.path.join(tmp, 'parser.json')
        try:
            r = subprocess.run([sys.executable, '-X', 'utf8', os.path.abspath(__file__), '--parser-of', os.path.join(ROOT, tool), out],
                               cwd=tmp, stdin=subprocess.DEVNULL, capture_output=True, text=True, encoding='utf-8', errors='replace',
                               timeout=seconds, env=dict(os.environ, KRT_NO_BANNER='1'))
        except subprocess.TimeoutExpired:
            return None, f'not at its command line after {seconds} s'
        if not os.path.exists(out):
            return None, f'exit {r.returncode} before it: ' + (r.stderr.strip().split('\n') or [''])[-1][:200]
        with open(out, encoding='utf-8') as fh:
            return json.load(fh), ''


def write_parser(tool, out):
    """(the child of parser_of) run the file `tool` with argparse stopped at its first command line, and write its options to `out`"""
    import runpy

    def options(parser):
        got = {}
        for a in parser._actions:
            if isinstance(a, argparse._SubParsersAction):
                for sub in a.choices.values():
                    got = {**options(sub), **got}
                continue
            value = a.default if isinstance(a.default, (bool, int, float, str, list, tuple, type(None))) else str(a.default)
            for o in a.option_strings:
                if o.startswith('--'):
                    got[o] = dict(default=value, help='' if a.help in (None, argparse.SUPPRESS) else str(a.help),
                                  hidden=a.help == argparse.SUPPRESS, others=[x for x in a.option_strings if x != o])
        return got

    def stop(self, *_a, **_k):
        with open(out, 'w', encoding='utf-8') as fh:
            json.dump(options(self), fh, default=str)
        os._exit(0)
    for name in ('parse_args', 'parse_known_args', 'parse_intermixed_args'):
        setattr(argparse.ArgumentParser, name, stop)
    sys.argv = [tool]
    sys.path.insert(0, os.path.dirname(tool))
    runpy.run_path(tool, run_name='__main__')


# ---- the questions: each -> [(kind, place, what)]

def _gone(lines, k):
    """whether the sentence round the line `k` says that what it names is gone"""
    import test_doc_flag_liveness as flags
    said = ' '.join(line for _n, line, _f in lines[max(0, k - 2):k + 3])
    return bool(flags._ABSENT.search(said) or GONE.search(said))


def spans(line, fence):
    """what a line has in code: the whole line in a code block, else what stands in backticks"""
    return [line] if fence else re.findall(r'`([^`\n]+)`', line)


def check_flags(repo):
    """a flag no tool has; in a command (`tool.py ... --flag`), one that tool does not take"""
    takes = {name: {o for p in paths for o in (*repo.tools.get(p, ()), *repo.by_hand.get(p, ()))}
             for name, paths in repo.base.items() if name.endswith('.py')}
    out = []
    for f, lines in repo.lines.items():
        # (a flag in a sentence or a table: any parser's, or one of a script the document names)
        known = repo.flags.union(*(takes.get(name + '.py', ()) for name in set(re.findall(r'\w+', repo.docs[f]))))
        for k, (n, line, fence) in enumerate(lines):
            for span in spans(line, fence):
                tool = None
                # (a quoted argument that holds flags of its own is another command's)
                for tok in re.split(r'[\s|;&()]+', re.sub(r'(["\'])(?:(?!\1).)*--(?:(?!\1).)*\1', ' ', span)):
                    tok = tok.strip('\'"`,:')
                    name = os.path.basename(tok)
                    if name.endswith('.py'):
                        tool = name if takes.get(name) else None
                        continue
                    if name in ('git', 'gh', 'kicad-cli', 'glab', 'curl', 'pip', 'modal', 'cargo', 'claude', 'opencode'):
                        tool = None
                    m = FLAG.match(tok)
                    if not m or m.end() < len(re.split(r'[=\[\]{}/.…]', tok)[0]):
                        continue                 # (no flag, or the beginning of a family of them)
                    if m.group(0) not in (takes[tool] if tool else known) and not _gone(lines, k) and m.group(0) not in repo.foreign:
                        out.append(('flag', f'{f}:{n}', f'{tool} does not take {m.group(0)}' if tool else f'no tool has {m.group(0)}'))
    return out


def _numbers(text):
    return re.findall(r'(?<![\w.])-?\d+(?:\.\d+)?(?![\w.]*\d)', text)


def _quotes(cell, opt):
    """whether the table cell `cell` says the default of the parser's option `opt`"""
    v, low = opt['default'], cell.lower()
    if isinstance(v, bool):
        return bool(re.search(r'\bon\b|true|enabled|yes', low)) if v else bool(re.search(r'\boff\b|false|disabled|\bno\b|none|auto|^[-–—]?$', low))
    if isinstance(v, (int, float)):
        return any(abs(float(x) - v) < 1e-9 for x in _numbers(cell)) or not v and bool(re.search(r'\boff\b|none|^[-–—]$', low))
    if isinstance(v, str) and v:
        return v.lower() in low
    if isinstance(v, list) and v:
        return all(str(x) in cell for x in v)
    # (no default of its own: a number the document gives has to be in the help, which says what stands in for it)
    return all(re.search(r'(?<![0-9.])' + re.escape(x) + r'(?![0-9])', opt['help']) for x in _numbers(cell)[-1:]) or not opt['help']


def check_defaults(repo):
    """a default an option table quotes, against the parser: that of the tool the heading over the table names, else any that has the flag"""
    out, rows = [], 0
    for f, lines in repo.lines.items():
        heads, col = [], None
        for n, line, fence in lines:
            if fence:
                continue
            m = re.match(r'(#{1,6}) (.*)', line)
            if m:
                level = len(m.group(1))
                heads = [h for h in heads if h[0] < level] + [(level, re.findall(r'\b([a-z]\w*\.py)\b', m.group(2)))]
            if not line.startswith('|'):
                col = None
                continue
            cells = [c.strip() for c in re.split(r'(?<!\\)\|', line.strip().strip('|'))]
            if col is None:
                col = next((i for i, c in enumerate(cells) if c.lower().strip('* `') == 'default'), -1)
                continue
            flag = FLAG.search(cells[0])
            if col < 1 or not flag or len(cells) <= col or set(''.join(cells)) <= set('-: '):
                continue
            here = [t for _l, ts in heads for t in ts]
            have = {t: o[flag.group(0)] for t, o in repo.tools.items() if flag.group(0) in o}
            mine = {t: o for t, o in have.items() if os.path.basename(t) in here} or have
            rows += 1
            if mine and not any(_quotes(cells[col].strip('`* '), o) for o in mine.values()):
                real = ', '.join(sorted({f"{o['default']!r} in {os.path.basename(t)}" for t, o in mine.items()})[:3])
                out.append(('default', f'{f}:{n}', f'{flag.group(0)}: the table says {cells[col]!r}, the parser {real}'))
    return out, rows


def check_names(repo):
    """a file, an environment variable, or a function, class, constant or field the code does not have"""
    out = []
    tops = {f.split('/')[0] for f in repo.files if '/' in f}
    for f, lines in repo.lines.items():
        for k, (n, line, fence) in enumerate(lines):
            at, wrong = f'{f}:{n}', []
            for w in ENV.findall(line):
                if w not in repo.words and not any(x.startswith(w) for x in repo.words):
                    wrong.append(('variable', at, f'nothing reads {w}'))
            for span in spans(line, fence):
                for path in FILE.findall(span):
                    path = re.sub(r'^\.+/', '', path)
                    name = os.path.basename(path)
                    if path.endswith(('.json', '.txt')) and path.split('/')[0] not in tops:
                        continue                 # (what a run writes beside its board)
                    held = [x for x in repo.base.get(name, ()) if ('/' + x).endswith('/' + path.replace('../', ''))]
                    if not held and name not in repo.not_repo:
                        there = repo.base.get(name)
                        wrong.append(('file', at, f'no {path} here' + (f' (it is {there[0]})' if there else '')))
                if fence:
                    continue                     # (a code block's names are its own language's; its files and flags are asked above)
                for name, call in NAME.findall(span):
                    parts = name.split('.')
                    last = parts[-1]
                    if last in ENDINGS or ENV.fullmatch(last):
                        continue
                    if len(parts) > 1 and parts[0] + '.py' in repo.base and parts[0] not in NOT_A_MODULE:
                        mods = repo.base[parts[0] + '.py']          # (...and the package of that name)
                        inside = [x for x in repo.code if x in mods or f'/{parts[0]}/' in x]
                        if not any(re.search(r'\b' + parts[1] + r'\b', repo.code[x]) for x in inside):
                            wrong.append(('name', at, f'{mods[0]} has no {parts[1]}'))
                    elif not {last, last + 's'} & repo.words.keys() and len(last) > 3 and (
                            call or '_' in last.strip('_') or re.match(r'[A-Z]\w*[a-z][A-Z]', last)) and last not in repo.not_code:
                        wrong.append(('name', at, f'the code has no {name}{"()" if call else ""}'))
            if wrong and not _gone(lines, k):
                out += wrong
    return list(dict.fromkeys(out))


def check_silent(repo):
    """a tool no document names; an option no document names that also names its tool"""
    out, quiet = [], Exceptions(SILENT_FLAGS)
    text = {f: '\n'.join(line for _n, line, _f in lines) for f, lines in repo.lines.items()}
    for t in sorted(repo.tools):
        named = [s for s in text.values() if re.search(r'(?<![\w/])(?:[\w.-]+/)*' + re.escape(os.path.basename(t)) + r'(?!\w)', s)]
        if not named:
            if t in repo.scope:
                out.append(('silent', t, 'no document names this tool'))
            continue
        if t.startswith(tuple(OPTIONS_IN_HELP)) and t not in USERS_OWN:
            continue
        said = {w for s in named for w in FLAG.findall(s) + re.findall(r'(?<![\w-])-[a-zA-Z](?![\w-])', s)}
        for o, opt in sorted(repo.tools[t].items()):
            # (`--x` and `--no-x` are one switch: either names it)
            pair = '--' + o[5:] if o.startswith('--no-') else '--no-' + o[2:]
            if not opt['hidden'] and o not in quiet and not {o, *opt['others'], *({pair} & repo.tools[t].keys())} & said:
                out.append(('silent', t, f'no document that names this tool names its {o}'))
    return out


def check_parsers(repo):
    """a tool whose command line could not be read: nothing the documents say of its options is known to be true"""
    return [('parser', t, f'its command line cannot be read: {why}') for t, why in sorted(repo.unread.items())]


def anchors(lines):
    """the anchors GitHub gives the headings of a document"""
    out, seen = set(), collections.Counter()
    for _n, line, fence in lines:
        out |= set(re.findall(r'<a (?:name|id)="([^"]+)"', line))
        m = None if fence else re.match(r'#{1,6}\s+(.*?)\s*#*$', line)
        if m:
            s = re.sub(r'\[([^\]]*)\]\([^)]*\)', r'\1', m.group(1)).replace('`', '').strip().lower()
            s = re.sub(r'[^\w\- ]', '', s).replace(' ', '-')
            out.add(s if not seen[s] else f'{s}-{seen[s]}')
            seen[s] += 1
    return out


def check_links(repo):
    """a link to a file or a heading that is not there"""
    # (a heading in a document's history may be linked too)
    heads = {f: anchors([(0, line, False) for line in text.split('\n')]) for f, text in repo.docs.items()}
    out = []
    for f, lines in repo.lines.items():
        for n, line, fence in lines:
            if fence:
                continue
            bare = re.sub(r'`[^`]*`', '', line) if '](' not in line else line
            for target in re.findall(r'\]\(\s*<?([^)\s>]+)', bare) + re.findall(r'<(?:img|a)\b[^>]*?(?:src|href)="([^"]+)"', bare):
                if re.match(r'[a-z][a-z0-9+.-]*:|//', target):
                    continue
                path, _hash, anchor = target.partition('#')
                there = os.path.normpath(os.path.join(os.path.dirname(f), path)) if path else f
                if path and there not in repo.files and not any(x.startswith(there + '/') for x in repo.files):
                    out.append(('link', f'{f}:{n}', f'{target}: no such file'))
                elif anchor and there in heads and anchor not in heads[there]:
                    out.append(('link', f'{f}:{n}', f'{target}: no such heading'))
    return out


def check_tables(repo):
    """a tool README.md's tables do not name; a page its table of documents, or docs/README.md, does not link"""
    out = []
    rows = [line for _n, line, fence in repo.lines.get('README.md', ()) if line.startswith('|') or fence and re.search(r'[├└│]', line)]
    named = {w for line in rows for w in re.findall(r'[\w*]+\.py\b', line)}
    for t in sorted(repo.scope):
        if t.startswith(tuple(NOT_IN_TABLES)):
            continue
        if not any(fnmatch.fnmatch(os.path.basename(t), w) for w in named):
            out.append(('table', 'README.md', f'no table names {t}'))
    for index in ('README.md', 'docs/README.md'):
        linked = set()
        for page in (index, 'docs/python-api.md'):          # (the API pages are linked from their own overview)
            for _n, line, _f in repo.lines.get(page, ()):
                linked |= {os.path.normpath(os.path.join(os.path.dirname(page), x)) for x in re.findall(r'\]\(([^)#\s]+)', line)}
        for f in sorted(repo.docs):
            if f.startswith('docs/') and f != 'docs/README.md' and f not in linked:
                out.append(('table', index, f'does not link {f}'))
    return out


def older_tests(repo):
    """test_doc_flag_liveness and test_doc_constants as they are, then their own questions of the documents they leave out"""
    import test_doc_constants as constants
    import test_doc_flag_liveness as flags
    out = []
    for test in (flags, constants):
        said = io.StringIO()
        with contextlib.redirect_stdout(said):
            failed = test.main()
        if failed:
            name = os.path.relpath(test.__file__, ROOT)
            fails = re.findall(r'^\s*FAIL\s\s(.*(?:\n {8}.*)?)', said.getvalue(), re.M) or ['exit 1']
            out += [('flag' if test is flags else 'constant', name, re.sub(r'\s+', ' ', x)) for x in fails]
    return out + check_constants([f for f in repo.docs if f.replace('/', os.sep) not in constants.DOCS])


def check_constants(docs):
    """a constant a table quotes as `NAME` (`module.py`) | 300 s, against its module: test_doc_constants' question of these documents"""
    import test_doc_constants as constants
    out = []
    for f in docs:
        for const, module, quoted in constants.rows_in(f):
            real, why = constants._defined_value(module, const)
            if real != float(quoted):
                out.append(('constant', f, f'{const} is quoted as {quoted}: {why or f"{module} has {real:g}"}'))
    return out


def findings(repo):
    """every finding [(kind, place, what)], and how many defaults were compared"""
    defaults, rows = check_defaults(repo)
    return (check_parsers(repo) + check_flags(repo) + defaults + check_names(repo) + check_silent(repo) + check_links(repo)
            + check_tables(repo), rows)


def unused(repo):
    """(after findings) the exceptions no document needed: a table that only grows says less each release"""
    me = os.path.relpath(os.path.abspath(__file__), ROOT)
    return [('exception', me, f'nothing needs {w} in {name}') for name, words in (
        ('FOREIGN_FLAGS', repo.foreign), ('NOT_OF_THE_CODE', repo.not_code), ('NOT_OF_THE_REPO', repo.not_repo))
        for w in sorted(set.difference(set(words), words.used))]


def main():
    if len(sys.argv) == 4 and sys.argv[1] == '--parser-of':
        return write_parser(*sys.argv[2:])
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--self-test', action='store_true', help='show, on a few lines made for it, that each kind of fault is found')
    ap.add_argument('--only', nargs='+', metavar='KIND', help='print these kinds alone')
    args = ap.parse_args()
    sys.path.insert(0, os.path.join(ROOT, 'tests'))
    if args.self_test:
        return self_test()
    repo = of_tree()
    found, rows = findings(repo)
    found += unused(repo) + older_tests(repo)
    if args.only:
        found = [x for x in found if x[0] in args.only]
    for kind, place, what in sorted(set(found)):
        print(f'{kind:9s} {place}: {what}')
    print(f'{len(set(found))} finding(s) in {len(repo.docs)} documents ({len(repo.tools)} tools with {len(repo.flags)} options, '
          f'{rows} quoted defaults)')
    return 1 if found else 0


# ---- the self-test

GOOD = {
    'README.md': '''# A project
| Tool | Purpose |
|---|---|
| `paint.py` | paints ([how](docs/paint.md#options)) |

[the index](docs/README.md) [the page](docs/paint.md)
''',
    'docs/README.md': '# Index\n[Painting](paint.md)\n',
    'docs/paint.md': '''# Painting with `paint.py`
```bash
python3 tools/paint.py --colour blue
```
`brush.stroke()` reads `KICAD_PAINT_DRY` and fills `Paint_box`.

## Options
| Option | Default | What |
|---|---|---|
| `--colour` | `red` | which |
| `--coats` | 2 | how many |

The options of a paint can are read by hand: `can.py --shake`.

This last sentence names an option rightly, though no tool has it:

`--spray` was removed.
''',
}
CODE_OF_IT = {
    'tools/paint.py': 'import brush\nPaint_box = 1\n',
    'tools/can.py': "import sys\nif '--shake' in sys.argv:\n    print('shaken')\n",
    'tools/brush.py': "import os\ndef stroke():\n    return os.environ.get('KICAD_PAINT_DRY')\n",
}
OPTIONS_OF_IT = {'--colour': dict(default='red', help='', hidden=False, others=[]),
                 '--coats': dict(default=2, help='', hidden=False, others=[])}

#: (the kind, the file, the text to change, what it becomes, a piece of the finding's line)
FAULTS = [
    ('flag', 'docs/paint.md', '--colour blue', '--color blue', 'paint.py does not take --color'),
    ('flag', 'docs/paint.md', 'and fills', '(or `--sparkle`) and fills', 'no tool has --sparkle'),
    ('flag', 'docs/paint.md', '--shake', '--stir', 'can.py does not take --stir'),
    ('default', 'docs/paint.md', '| 2 |', '| 3 |', "the table says '3', the parser 2"),
    ('default', 'docs/paint.md', '| `red` |', '| `green` |', "the parser 'red'"),
    ('file', 'docs/paint.md', '`Paint_box`', '`Paint_box` of `tools/palette.py`', 'no tools/palette.py here'),
    ('variable', 'docs/paint.md', 'KICAD_PAINT_DRY', 'KICAD_PAINT_WET', 'nothing reads KICAD_PAINT_WET'),
    ('name', 'docs/paint.md', 'brush.stroke()', 'brush.dab()', 'tools/brush.py has no dab'),
    ('name', 'docs/paint.md', 'Paint_box', 'Paint_bucket', 'the code has no Paint_bucket'),
    ('silent', 'docs/paint.md', '| `--coats` | 2 | how many |\n', '', 'names its --coats'),
    ('link', 'README.md', 'paint.md#options', 'paint.md#choices', 'no such heading'),
    ('link', 'docs/README.md', '(paint.md)', '(paints.md)', 'paints.md: no such file'),
    ('table', 'README.md', '| `paint.py` |', '| paint |', 'no table names tools/paint.py'),
    ('table', 'docs/README.md', '[Painting](paint.md)', 'Painting', 'does not link docs/paint.md'),
]


def self_test():
    """each kind of fault found where it is put, and nothing found where there is none"""
    import test_doc_constants as constants

    def project(docs, unread=()):
        return Repo(docs, CODE_OF_IT, [*docs, *CODE_OF_IT], {'tools/paint.py': OPTIONS_OF_IT}, {'tools/paint.py': ['routing']}, unread)

    def ask(docs, unread=()):
        return findings(project(docs, unread))[0]
    fails = [f'a clean project must have no finding, got {x}' for x in ask(GOOD)]
    for kind, f, old, new, said in FAULTS:
        if GOOD[f].count(old) < 1:
            fails.append(f'the fault {said!r} cannot be made: {old!r} is not in {f}')
            continue
        got = ask({**GOOD, f: GOOD[f].replace(old, new)})
        if not any(k == kind and said in f'{place}: {what}' for k, place, what in got):
            fails.append(f'{kind}: {said!r} not found, got {got}')
    # the parsers are read from the tools themselves: one with a sub-command, a composed option and a hidden one
    with tempfile.TemporaryDirectory() as tmp:
        tool = os.path.join(tmp, 'verbs.py')
        with open(tool, 'w', encoding='utf-8') as fh:
            fh.write('import argparse\np = argparse.ArgumentParser()\nfor n in ("ink",):\n    p.add_argument(f"--{n}", default=7)\n'
                     's = p.add_subparsers().add_parser("set")\ns.add_argument("--rot", type=float)\n'
                     's.add_argument("--old", help=argparse.SUPPRESS)\np.parse_args()\nraise SystemExit("ran on")\n')
        got, _why = parser_of(tool)
        # ...and one that ends before it reads its command line is said, with its last words
        with open(tool, 'w', encoding='utf-8') as fh:
            fh.write('import argparse\nimport no_such_module\nargparse.ArgumentParser().parse_args()\n')
        none, why = parser_of(tool)
        # a constant quoted right and quoted wrong, in the form test_doc_constants reads
        page, name, module = os.path.join(tmp, 'page.md'), 'EXACT_FILL_TIMEOUT', 'py_router/kicad_exact_fill.py'
        real = constants._defined_value(module, name)[0]
        quoted = []
        for number in (real, 1 + (real or 0)):
            with open(page, 'w', encoding='utf-8') as fh:
                fh.write(f'| Constant | Value |\n|---|---|\n| `{name}` (`{module}`) | {number or 0:g} s |\n')
            quoted.append(check_constants([page]))
    if not got or got.get('--ink', {}).get('default') != 7 or '--rot' not in got or not got.get('--old', {}).get('hidden'):
        fails.append(f'the parser of a tool with a sub-command was read as {got}')
    if none is not None or 'no_such_module' not in why or [k for k, *_ in ask(GOOD, {'tools/can.py': why})] != ['parser']:
        fails.append(f'a tool that ends before its command line was read as {none} ({why})')
    if real is None or [len(x) for x in quoted] != [0, 1]:
        fails.append(f'constant: {name} quoted as it is and one more gave {quoted}')
    # an exception a document needs, and one that none does
    page = GOOD['docs/paint.md'].replace('## Options', '`git log --oneline` lists the coats.\n\n## Options')
    drawn = project({**GOOD, 'docs/paint.md': page})
    wrong, needless = findings(drawn)[0], {what.split()[2] for _k, _p, what in unused(drawn)}
    if wrong or '--oneline' in needless or '--name-status' not in needless:
        fails.append(f'exception: with --oneline in use, {wrong} and {sorted(needless)} not needed')
    kinds = {k for k, *_ in FAULTS} | {'parser', 'constant', 'exception'}
    if fails:
        print('SELF-TEST FAILED:')
        for x in fails:
            print('  -', x)
        return 1
    print(f'self-test OK: a clean project has no finding; {len(FAULTS) + 3} faults of {len(kinds)} kinds ({", ".join(sorted(kinds))}) are '
          'each found; a tool\'s own parser is read, sub-commands and hidden options too')
    return 0


if __name__ == '__main__':
    sys.exit(main())
