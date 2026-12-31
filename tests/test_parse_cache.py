"""parse_kicad_pcb's content-keyed cache: a hit equals a fresh parse, is an
independent object, says what the parse said, and a changed file re-parses. A
copy of a board under another name is the same text; and a run of several
processes shares its parses in a folder (shared_parses), as the autorouter's
steps do."""
import contextlib
import io
import os
import shutil
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'py_router'))

import kicad_parser  # noqa: E402

BOARD = os.path.join(HERE, '..', 'kicad_files', 'esp_prog.kicad_pcb')


@contextlib.contextmanager
def _board():
    """A private copy of the board, with the cache on and empty."""
    saved = os.environ.pop('KRT_PARSE_CACHE', None)
    kicad_parser.clear_parse_cache()
    tmp = tempfile.mkdtemp(prefix='t_parse_cache_')
    try:
        dst = os.path.join(tmp, 'b.kicad_pcb')
        shutil.copyfile(BOARD, dst)
        yield dst
    finally:
        kicad_parser.clear_parse_cache()
        if saved is None:
            os.environ.pop('KRT_PARSE_CACHE', None)
        else:
            os.environ['KRT_PARSE_CACHE'] = saved
        shutil.rmtree(tmp, ignore_errors=True)


def _fresh(path):
    os.environ['KRT_PARSE_CACHE'] = '0'
    try:
        return kicad_parser.parse_kicad_pcb(path)
    finally:
        del os.environ['KRT_PARSE_CACHE']


def _quiet(fn, *args, **kwargs):
    out, err = io.StringIO(), io.StringIO()
    with contextlib.redirect_stdout(out), contextlib.redirect_stderr(err):
        result = fn(*args, **kwargs)
    return result, out.getvalue(), err.getvalue()


def test_hit_equals_fresh_parse_and_is_independent():
    with _board() as board:
        first = kicad_parser.parse_kicad_pcb(board)
        hit = kicad_parser.parse_kicad_pcb(board)
        assert hit is not first
        assert repr(hit) == repr(_fresh(board))
        # Mutating one copy must not reach the next parse.
        hit.segments.clear()
        hit.nets.clear()
        again = kicad_parser.parse_kicad_pcb(board)
        assert again.segments and again.nets
        assert repr(again) == repr(first)


def test_changed_file_reparses():
    with _board() as board:
        before = kicad_parser.parse_kicad_pcb(board)
        with open(board, encoding='utf-8') as f:
            text = f.read()
        i = text.rindex(')')
        seg = ('  (segment (start 1 1) (end 2 2) (width 0.2) (layer "F.Cu") '
               '(net 0) (uuid "00000000-0000-0000-0000-00000000c0de"))\n')
        with open(board, 'w', encoding='utf-8') as f:
            f.write(text[:i] + seg + text[i:])
        after = kicad_parser.parse_kicad_pcb(board)
        assert len(after.segments) == len(before.segments) + 1
        assert repr(after) == repr(_fresh(board))


@contextlib.contextmanager
def _counted():
    """[the boards really parsed inside]"""
    real, seen = kicad_parser._parse_kicad_pcb, []

    def counting(path, guide_layer, keepout_layer):
        seen.append(os.path.basename(path))
        return real(path, guide_layer, keepout_layer)
    kicad_parser._parse_kicad_pcb = counting
    try:
        yield seen
    finally:
        kicad_parser._parse_kicad_pcb = real


def test_a_copy_under_another_name_is_the_same_text():
    with _board() as board, _counted() as seen:
        copy = os.path.join(os.path.dirname(board), 'copy.kicad_pcb')
        shutil.copyfile(board, copy)
        a, b = kicad_parser.parse_kicad_pcb(board), kicad_parser.parse_kicad_pcb(copy)
        again = kicad_parser.parse_kicad_pcb(board)
        assert seen == ['b.kicad_pcb'], seen
        # (each named by its own path: what is read beside a board is read by it)
        assert (a.source_path, b.source_path, again.source_path) == tuple(
            os.path.abspath(p) for p in (board, copy, board))
        assert repr(b) == repr(_fresh(copy))


def test_processes_of_a_run_share_their_parses():
    with _board() as board, _counted() as seen:
        folder = os.path.join(os.path.dirname(board), 'parses')
        kicad_parser.parse_kicad_pcb(board)                 # (outside: kept nowhere)
        kicad_parser.clear_parse_cache()
        with kicad_parser.shared_parses(folder):
            first, said, err = _quiet(kicad_parser.parse_kicad_pcb, board)
            assert len(seen) == 2 and len(os.listdir(folder)) == 1
            kicad_parser.clear_parse_cache()                # (as another process begins)
            back, said2, err2 = _quiet(kicad_parser.parse_kicad_pcb, board)
            assert len(seen) == 2 and repr(back) == repr(first)
            assert (said2, err2) == (said, err)
            kicad_parser.clear_parse_cache()
            kicad_parser.parse_kicad_pcb(board, guide_layer='User.3')
            assert len(seen) == 3 and len(os.listdir(folder)) == 2
            # a file there that is no parse, and a folder that is gone: the board is parsed
            for f in os.listdir(folder):
                with open(os.path.join(folder, f), 'wb') as h:
                    h.write(b'no parse')
            kicad_parser.clear_parse_cache()
            assert repr(kicad_parser.parse_kicad_pcb(board)) == repr(first)
            assert len(seen) == 4
            shutil.rmtree(folder)
            kicad_parser.clear_parse_cache()
            kicad_parser.parse_kicad_pcb(board)
            assert len(seen) == 5
        # another process, told of the folder, reads what this one keeps there
        with kicad_parser.shared_parses(folder):
            kicad_parser.clear_parse_cache()
            kicad_parser.parse_kicad_pcb(board)
            assert len(seen) == 6
            code = ('import sys; sys.path.insert(0, sys.argv[1]); import kicad_parser as k\n'
                    'k._parse_kicad_pcb = None\n'          # (a parse would be an error)
                    'print(len(k.parse_kicad_pcb(sys.argv[2]).footprints))')
            argv = [sys.executable, '-c', code, os.path.dirname(kicad_parser.__file__), board]
            env = {**os.environ, kicad_parser.PARSE_STORE: folder}
            r = subprocess.run(argv, env=env, capture_output=True, text=True)
            assert r.stdout.split()[-1:] == [str(len(first.footprints))], r.stderr[-400:]
            r = subprocess.run(argv, env=dict(os.environ), capture_output=True, text=True)
            assert r.returncode and "'NoneType' object is not callable" in r.stderr, r.stderr[-400:]
        kicad_parser.clear_parse_cache()
        kicad_parser.parse_kicad_pcb(board)                 # (outside again)
        assert len(seen) == 7


def test_the_autorouters_steps_share_their_parses():
    """A run of autoroute.py names one folder to itself and its steps, a text
    a step parsed is read back by the next, and the folder goes with the run;
    one the user named stays."""
    import autoroute
    with _board() as board:
        was = os.environ.pop(kicad_parser.PARSE_STORE, None)
        try:
            seen = []

            @autoroute._shares_its_parses()
            def run():
                seen.append(os.environ[kicad_parser.PARSE_STORE])
                step = subprocess.run([sys.executable, '-X', 'utf8', '-c', 'import sys; sys.path.insert(0, sys.argv[1]); import kicad_parser; '
                                       'kicad_parser.parse_kicad_pcb(sys.argv[2])', os.path.join(HERE, '..', 'py_router'), board],
                                      env=autoroute._child_env(), capture_output=True, text=True)
                assert step.returncode == 0, step.stderr
                assert len(os.listdir(seen[-1])) == 1
                real, kicad_parser._parse_kicad_pcb = kicad_parser._parse_kicad_pcb, None      # (it is not parsed again)
                try:
                    return kicad_parser.parse_kicad_pcb(board)
                finally:
                    kicad_parser._parse_kicad_pcb = real
            assert run().footprints
            assert not os.path.exists(seen[0]) and kicad_parser.PARSE_STORE not in os.environ
            mine = tempfile.mkdtemp(prefix='t_mine_')
            os.environ[kicad_parser.PARSE_STORE] = mine
            kicad_parser.clear_parse_cache()
            assert run().footprints
            assert seen[1] == mine and os.path.isdir(mine) and os.environ[kicad_parser.PARSE_STORE] == mine
            shutil.rmtree(mine)
        finally:
            os.environ.pop(kicad_parser.PARSE_STORE, None)
            if was is not None:
                os.environ[kicad_parser.PARSE_STORE] = was


def test_the_folder_of_parses_is_bounded():
    """Past its size the parses nobody asked for the longest go; the one just
    written stays, however large."""
    with _board() as board:
        folder, size = tempfile.mkdtemp(prefix='t_bound_'), kicad_parser._PARSE_STORE_BYTES
        try:
            with kicad_parser.shared_parses(folder):
                names = []
                for k in range(4):
                    with open(board, 'a') as f:
                        f.write(' ')
                    kicad_parser.parse_kicad_pcb(board)
                    new = [n for n in os.listdir(folder) if n not in names]
                    names += new
                    os.utime(os.path.join(folder, new[0]), ns=(k, k))
                    if k == 2:
                        # (room for two; the first is asked for again)
                        kicad_parser._PARSE_STORE_BYTES = int(2.5 * os.path.getsize(os.path.join(folder, names[0])))
                        os.utime(os.path.join(folder, names[0]), ns=(9, 9))
                assert sorted(os.listdir(folder)) == sorted([names[0], names[3]]), os.listdir(folder)
                kicad_parser._PARSE_STORE_BYTES = 1
                with open(board, 'a') as f:
                    f.write(' ')
                kicad_parser.parse_kicad_pcb(board)
                assert len(os.listdir(folder)) == 1
        finally:
            kicad_parser._PARSE_STORE_BYTES = size
            shutil.rmtree(folder, ignore_errors=True)


def test_an_answer_about_a_board_is_kept_for_the_run():
    """kept: asked once by all of a run's processes, for the board's bytes and
    its project's and rules'; not where there is no folder, nor one not good."""
    with _board() as board:
        folder, asked = os.path.join(os.path.dirname(board), 'parses'), []
        ask = lambda what='links', good=lambda a: True: kicad_parser.kept(         # noqa: E731
            lambda: (what, kicad_parser.board_key(board)), lambda: (asked.append(what), len(asked))[1], good)
        assert ask() == 1 and ask() == 2, 'no folder: asked each time'
        with kicad_parser.shared_parses(folder):
            assert ask() == 3 and ask() == 3
            say = ("import kicad_parser as k; print(k.kept(lambda: ('links', k.board_key(%r)), lambda: 'anew'))" % board)
            other = subprocess.run([sys.executable, '-c', say], capture_output=True, text=True,
                                   env={**os.environ, 'PYTHONPATH': os.path.dirname(kicad_parser.__file__), kicad_parser.PARSE_STORE: folder})
            assert other.stdout.strip() == '3', (other.stdout, other.stderr)
            assert ask('check') == 4, 'another question'
            for ext in ('.kicad_pro', '.kicad_dru', '.kicad_pcb'):
                before = len(asked)
                with open(board[:-len('.kicad_pcb')] + ext, 'a', encoding='utf-8') as f:
                    f.write('\n')
                assert ask() == before + 1 == ask(), ext
            assert ask('none', lambda a: False) != ask('none', lambda a: False)
            assert not [f for f in os.listdir(folder) if not f.endswith(('.kept', '.parse'))]


def test_layer_arguments_are_part_of_the_key():
    with _board() as board:
        a = kicad_parser.parse_kicad_pcb(board)
        b = kicad_parser.parse_kicad_pcb(board, guide_layer='User.3')
        assert len(kicad_parser._PARSE_CACHE) == 2
        assert repr(a.nets) == repr(b.nets)


def test_hit_repeats_what_the_parse_printed():
    real = kicad_parser._parse_kicad_pcb

    def noisy(path, guide_layer, keepout_layer):
        print('NOTE: out')
        print('WARNING: err', file=sys.stderr)
        return real(path, guide_layer, keepout_layer)
    with _board() as board:
        kicad_parser._parse_kicad_pcb = noisy
        try:
            _, out1, err1 = _quiet(kicad_parser.parse_kicad_pcb, board)
            _, out2, err2 = _quiet(kicad_parser.parse_kicad_pcb, board)
        finally:
            kicad_parser._parse_kicad_pcb = real
        assert out1 == out2 == 'NOTE: out\n'
        assert err1 == err2
        assert err1.startswith('WARNING: err\n')


def test_other_threads_output_is_not_replayed():
    """Another thread printing while the parse runs is not the parse's
    output: a hit must not say it again."""
    import threading
    real = kicad_parser._parse_kicad_pcb

    def busy(path, guide_layer, keepout_layer):
        t = threading.Thread(target=lambda: print('OTHER THREAD'))
        t.start()
        t.join()
        print('NOTE: parse')
        return real(path, guide_layer, keepout_layer)
    with _board() as board:
        kicad_parser._parse_kicad_pcb = busy
        try:
            _, out1, _ = _quiet(kicad_parser.parse_kicad_pcb, board)
            _, out2, _ = _quiet(kicad_parser.parse_kicad_pcb, board)
        finally:
            kicad_parser._parse_kicad_pcb = real
        assert 'OTHER THREAD' in out1 and 'NOTE: parse' in out1
        assert out2 == 'NOTE: parse\n', repr(out2)


def test_stream_swapped_during_the_parse_is_kept():
    """A stream something else installed while the parse ran stays
    installed: the tee puts back only its own."""
    real = kicad_parser._parse_kicad_pcb
    mine = io.StringIO()

    def swapping(path, guide_layer, keepout_layer):
        sys.stdout = mine
        return real(path, guide_layer, keepout_layer)
    with _board() as board:
        kicad_parser._parse_kicad_pcb = swapping
        before = sys.stdout
        try:
            kicad_parser.parse_kicad_pcb(board)
            assert sys.stdout is mine
        finally:
            sys.stdout = before
            kicad_parser._parse_kicad_pcb = real


def test_off_switch():
    with _board() as board:
        os.environ['KRT_PARSE_CACHE'] = '0'
        try:
            kicad_parser.parse_kicad_pcb(board)
        finally:
            del os.environ['KRT_PARSE_CACHE']
        assert not kicad_parser._PARSE_CACHE


TESTS = [
    test_hit_equals_fresh_parse_and_is_independent,
    test_changed_file_reparses,
    test_a_copy_under_another_name_is_the_same_text,
    test_processes_of_a_run_share_their_parses,
    test_the_autorouters_steps_share_their_parses,
    test_the_folder_of_parses_is_bounded,
    test_an_answer_about_a_board_is_kept_for_the_run,
    test_layer_arguments_are_part_of_the_key,
    test_hit_repeats_what_the_parse_printed,
    test_other_threads_output_is_not_replayed,
    test_stream_swapped_during_the_parse_is_kept,
    test_off_switch,
]


if __name__ == '__main__':
    failed = 0
    for t in TESTS:
        try:
            _quiet(t)
            print(f"PASS  {t.__name__}")
        except Exception as e:  # noqa: BLE001 - report every test
            failed += 1
            print(f"FAIL  {t.__name__}: {type(e).__name__}: {e}")
    print("FAIL" if failed else "PASS")
    sys.exit(1 if failed else 0)
