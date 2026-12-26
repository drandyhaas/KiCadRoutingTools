#!/usr/bin/env python3
"""The release check of the movies (tests/release/check_movies.py) can itself be trusted: its own logic, on made-up boards
and films, and the boards its real run is made on, which other tests here make.

    python3 tests/test_movie_gate.py

The check runs before a release only; what it reads of a run and of a movie changes with every change to either.
"""
import os
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from run_utils import check                                              # noqa: E402

GATE = os.path.join(HERE, 'release', 'check_movies.py')
said = check([sys.executable, '-X', 'utf8', GATE, '--self-test'], accept=True).stdout
assert said.startswith('self-test OK: '), said
# (a folder with something in it is refused: what lies there would be held in place of a new run's)
check([sys.executable, '-X', 'utf8', GATE, '--workdir', HERE], refuse='is not empty', code=2)
print('PASS: the release check of the movies holds on made-up runs')
