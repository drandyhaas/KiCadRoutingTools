#!/usr/bin/env python3
"""film_sound.py -- sound for a film drawn frame by frame: its captions narrated, effects cued as things happen,
music under it all, made by whole_movie_sound (the whole-route film's sound) and mixed onto the film.

A film that draws its frames in order (route_movie.py --sound, or any script's) cannot be re-timed afterwards the
way whole_movie.py fits its scenes to their narration (whole_movie_sound.fit). So SoundFilm keeps the film as long
as its narration needs while it is being drawn:

- `film.caption = text` starts a SCENE. If `lines` gives the caption a line, it is spoken from the scene's start
  (LEAD after it), and when the next scene starts the last frame is HELD until the line is done (GAP before the next).
  Every line is spoken up front (whole_movie_sound.narrate), so its length is known before the first frame.
- `film.stage = name` names the stage the next scenes belong to: a new stage rings its bell, a scene of the same stage
  a breath of air (whole_movie_sound.timeline).
- `film.cue(kind, x)` puts an effect (whole_movie_sound.effect: tick, blip, pluck, ping, thump, swell, snap, ...)
  at the present frame; x its colour (the pitch of a ping, the size of a thump).
- `film.add(img, times)` draws frames; close() writes the film, then the voice, effects and music stems
  (whole_movie_sound.score) and mixes them onto it (whole_movie_sound.mux, brought to LUFS loudness).

The voice is whole_movie_sound.DEFAULT_VOICE (Kokoro-82M's am_puck, offline; installed into the cache on first use),
or any voice whole_movie_sound.narrate takes. Needs ffmpeg, numpy and scipy.
"""
import os
import subprocess
import tempfile

import whole_movie_sound as S

LUFS = -16.0                 # the mix's integrated loudness


class _Scene:
    """one caption's stretch of film, in the shape whole_movie_sound.score wants: already as long as its line
    needs, so never fitted (knots None, span = secs)"""

    def __init__(self, key, stage, secs):
        self.key, self.stage, self.secs = key, stage, secs
        self.says, self.cues, self.knots, self.said, self.captions = [], [], None, [], []

    @property
    def span(self):
        return self.secs


class SoundFilm:
    """frames in, a film with its sound out (see the module's doc). `voiced` gives lines already spoken, {words:
    (t, words, path, i0, i1, until)} as whole_movie_sound.narrate keeps them, in place of speaking them (tests)"""

    def __init__(self, out, fps, lines=None, voice=S.DEFAULT_VOICE, voiced=None, mix=True):
        self.out, self.fps, self.n, self.size = out, fps, 0, None
        self.lines = dict(lines or {})
        self.stage, self._caption = 'film', ''
        self.segs = []                              # [first frame, caption, stage, [(frame, kind, x, frames)]]
        self.last, self.proc, self.mix = None, None, mix
        self.work = tempfile.mkdtemp(prefix='film_sound_')
        self.video = os.path.join(self.work, 'video.mp4')
        self.voiced = dict(voiced or {})
        todo = [w for w in dict.fromkeys(self.lines.values()) if w not in self.voiced]
        if todo:
            sc = _Scene('lines', 'lines', 1.0)
            sc.says = [(0.0, w) for w in todo]
            S.narrate([sc], self.work, voice=voice)
            self.voiced.update({v[1]: v for v in sc.voiced})

    # ------------------------------------------------------------------------------- scenes and cues
    @property
    def caption(self):
        return self._caption

    @caption.setter
    def caption(self, text):
        if self.segs and text == self._caption:
            return
        self._hold_for_line()
        self._caption = text
        self.segs.append([self.n, text, self.stage, []])

    def need(self, text):
        """film seconds the caption's line needs from its scene's start: LEAD, the line, GAP (0 with no line)"""
        v = self.voiced.get(self.lines.get(text))
        return 0.0 if v is None else S.LEAD + (v[4] - v[3]) / S.SR + S.GAP

    def _hold_for_line(self):
        if self.segs and self.last is not None:
            start, text = self.segs[-1][0], self.segs[-1][1]
            more = int(round(self.need(text) * self.fps)) - (self.n - start)
            if more > 0:
                self._write(self.last, more)

    def cue(self, kind, x=0.5, frames=0):
        if not self.segs:
            self.segs.append([self.n, self._caption, self.stage, []])
        self.segs[-1][3].append((self.n, kind, x, frames))

    # --------------------------------------------------------------------------------------- frames
    def add(self, img, times=1):
        img = img.convert('RGB')
        if self.size is None:
            self.size = img.size
        elif img.size != self.size:
            img = img.resize(self.size)
        if not self.segs:
            self.segs.append([self.n, self._caption, self.stage, []])
        self.last = img.tobytes()
        self._write(self.last, times)

    def _write(self, raw, times):
        if self.proc is None:
            w, h = self.size
            self.proc = subprocess.Popen(
                ['ffmpeg', '-v', 'error', '-y', '-f', 'rawvideo', '-pix_fmt', 'rgb24', '-s', f'{w}x{h}',
                 '-r', f'{self.fps:g}', '-i', '-', '-vf', 'pad=ceil(iw/2)*2:ceil(ih/2)*2', '-c:v', 'libx264',
                 '-pix_fmt', 'yuv420p', '-crf', '23', '-movflags', '+faststart', self.video], stdin=subprocess.PIPE)
        for _ in range(times):
            self.proc.stdin.write(raw)
        self.n += times

    def scenes(self):
        """the film's scenes as whole_movie_sound wants them, each its line and its cues"""
        out = []
        bounds = [s[0] for s in self.segs] + [self.n]
        for (start, text, stage, cues), end in zip(self.segs, bounds[1:]):
            if end <= start:
                continue
            sc = _Scene(text[:24] or '-', stage, (end - start) / self.fps)
            v = self.voiced.get(self.lines.get(text))
            if v is not None:
                sc.said = [(S.LEAD, v)]
            sc.cues = [((f - start) / (end - start), k, x) + (((f + d - start) / (end - start),) if d else ())
                       for f, k, x, d in cues]
            out.append(sc)
        return out

    def close(self, hold=0.0):
        """hold the last frame `hold` seconds, finish the film and mix its sound onto it; returns its path"""
        if self.last is None:
            return None
        self._hold_for_line()
        if hold > 0:
            self._write(self.last, max(1, int(round(hold * self.fps))))
        self.proc.stdin.close()
        if self.proc.wait() != 0:
            raise RuntimeError(f'ffmpeg failed writing {self.video}')
        if not self.mix:
            os.replace(self.video, self.out)
            return self.out
        stems = S.score(self.scenes(), self.work)
        S.mux('ffmpeg', self.video, stems, self.out, lufs=LUFS)
        return self.out
