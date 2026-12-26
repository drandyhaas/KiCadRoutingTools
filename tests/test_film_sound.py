#!/usr/bin/env python3
"""A film drawn frame by frame, with its captions narrated (awx/film_sound.py, route_movie.py --sound): the
timing, with lines given as voiced (no voice spoken) and no sound mixed.

  python3 tests/test_film_sound.py

This pins:

1. a scene whose line fits in it keeps its own frames: nothing is held;
2. a line longer than its scene holds the scene's last frame when the next scene starts, until LEAD + the line +
   GAP have passed since the scene's start (and close() does the same for the last scene);
3. a caption with no line, or the same caption again, holds nothing and starts no new scene;
4. cues land in the scene where they were made, at their frame's place in it, and scenes() gives each scene its
   line (at LEAD) and its stage;
5. route_movie.step_lines names each step and its router events, from its trace.
"""
import json
import os
import shutil
import sys
import tempfile

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, 'awx'))
sys.path.insert(0, os.path.join(ROOT, 'py_router'))

if not shutil.which('ffmpeg'):
    print('test_film_sound: SKIP (no ffmpeg)')
    sys.exit(0)

from PIL import Image  # noqa: E402

import film_sound as F  # noqa: E402
import whole_movie_sound as S  # noqa: E402

FPS = 10


def voiced(words, secs):
    """a line as narrate keeps it: (t, words, path, i0, i1, until), `secs` long once trimmed"""
    return (0.0, words, '', 0, int(secs * S.SR), None)


def frame(c):
    return Image.new('RGB', (64, 48), (c, c, c))


def main():
    out = os.path.join(tempfile.mkdtemp(prefix='test_film_sound_'), 'film.mp4')
    lines = {'a': 'short line', 'b': 'a long line', 'c': 'never shown'}
    film = F.SoundFilm(out, FPS, lines, voiced={'short line': voiced('short line', 0.5),
                                                 'a long line': voiced('a long line', 3.0),
                                                 'never shown': voiced('never shown', 1.0)}, mix=False)
    # 1: 'a' needs LEAD + 0.5 + GAP = 1.3 s = 13 frames; it gets 20
    film.stage = 'one'
    film.caption = 'a'
    film.add(frame(10), 20)
    film.cue('tick', 0.2)
    # 2: 'b' needs LEAD + 3.0 + GAP = 3.8 s = 38 frames; it gets 10, so 28 are held when 'c-less' starts
    film.caption = 'b'
    film.add(frame(20), 10)
    n_before = film.n
    film.stage = 'two'
    film.caption = 'quiet'            # 3: no line here
    assert film.n - n_before == 28, (film.n, n_before)
    film.add(frame(30), 5)
    film.caption = 'quiet'            # the same caption again: no new scene, nothing held
    film.cue('ping', 0.9)
    film.add(frame(40), 5)
    film.caption = 'b'                # 'b' again, at the end: close() holds for it
    film.add(frame(50), 2)
    path = film.close()
    assert path == out and os.path.isfile(out)
    assert film.n == 20 + 38 + 10 + 38, film.n

    scenes = film.scenes()
    assert [s.key for s in scenes] == ['a', 'b', 'quiet', 'b'], [s.key for s in scenes]
    assert [round(s.secs * FPS) for s in scenes] == [20, 38, 10, 38]
    assert [s.stage for s in scenes] == ['one', 'one', 'two', 'two']
    # 4: the cue made at frame 20 of 'a' (its last) lands at the end of 'a'; the ping halfway through 'quiet'
    assert scenes[0].cues == [(1.0, 'tick', 0.2)], scenes[0].cues
    assert scenes[2].cues == [(0.5, 'ping', 0.9)], scenes[2].cues
    assert scenes[0].said[0][0] == S.LEAD and scenes[0].said[0][1][1] == 'short line'
    assert scenes[2].said == []
    print('  timing: lines held to their length, cues in their scenes')

    # 5: step_lines
    import route_movie
    d = tempfile.mkdtemp(prefix='test_film_sound_run_')
    for name in ('step01_planes', 'step03_route'):
        open(os.path.join(d, name + '.kicad_pcb'), 'w').close()
    json.dump({'events': [{'event': k} for k in ('plan', 'route', 'route', 'rip')]}, open(os.path.join(d, 'step03_route_routetrace.json'), 'w'))
    sl = route_movie.step_lines([os.path.join(d, 'step01_planes.kicad_pcb'), os.path.join(d, 'step03_route.kicad_pcb')])
    assert sl['step01_planes'] == 'Step 1, planes.', sl
    assert sl['step03_route'] == 'Step 3, route: 1 laid as planned, 2 routed, 1 ripped.', sl
    assert 'input' in sl and 'final' in sl
    print('  route_movie.step_lines: each step named, its events counted')
    print('test_film_sound: PASS')


if __name__ == '__main__':
    main()
