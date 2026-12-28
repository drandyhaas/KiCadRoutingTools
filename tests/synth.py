"""#382 E7: canonical synthetic-object builders for tests.

~28 test scripts hand-roll their own `_pad()` / `_seg()` / `_via()` / `_pcb()`
helpers, each repeating the full dataclass constructor with slightly different
defaults. These are the ONE shared set: real kicad_parser dataclasses, sensible
defaults, everything overridable by keyword (and passthrough **kw for the long
tail of optional fields like rect_rotation, drill offsets, roundrect_rratio).

A test migrates by importing the builder it needs::

    from synth import make_pad, make_seg, make_via, make_pcb, make_net

Existing tests keep working unchanged; adopt these incrementally.
"""
from __future__ import annotations

import contextlib
import os
import sys

# So `import synth` and the kicad modules resolve when a test file adds tests/
# to sys.path (the existing convention) or runs from the repo root.
_TESTS_DIR = os.path.dirname(os.path.abspath(__file__))
_ROOT = os.path.dirname(_TESTS_DIR)
if _ROOT not in sys.path:
    sys.path.insert(0, _ROOT)

from kicad_parser import Pad, Segment, Via, Net, PCBData


def make_pad(net_id: int = 1, x: float = 0.0, y: float = 0.0, *,
             ref: str = 'U1', num: str = '1', net_name: str = '',
             size_x: float = 0.5, size_y: float = 0.5, shape: str = 'rect',
             layers=('F.Cu',), local_x: float = 0.0, local_y: float = 0.0,
             drill: float = 0.0, pad_type: str = 'smd', **kw) -> Pad:
    """A Pad with all required fields filled. SMD 0.5x0.5 rect on F.Cu by
    default; pass drill>0 / pad_type='thru_hole' for through-hole."""
    return Pad(component_ref=ref, pad_number=num, global_x=x, global_y=y,
               local_x=local_x, local_y=local_y, size_x=size_x, size_y=size_y,
               shape=shape, layers=list(layers), net_id=net_id,
               net_name=net_name, drill=drill, pad_type=pad_type, **kw)


def make_seg(x1: float, y1: float, x2: float, y2: float, *,
             layer: str = 'F.Cu', net_id: int = 1, width: float = 0.2,
             **kw) -> Segment:
    """A track Segment (0.2 mm wide on F.Cu by default)."""
    return Segment(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=width,
                   layer=layer, net_id=net_id, **kw)


def make_via(x: float, y: float, *, net_id: int = 1, size: float = 0.5,
             drill: float = 0.3, layers=('F.Cu', 'B.Cu'), **kw) -> Via:
    """A through Via (0.5/0.3 spanning F.Cu-B.Cu by default)."""
    return Via(x=x, y=y, size=size, drill=drill, layers=list(layers),
               net_id=net_id, **kw)


def make_net(net_id: int, name: str = '', **kw) -> Net:
    """A Net."""
    return Net(net_id=net_id, name=name, **kw)


def make_pcb(*, nets=None, footprints=None, vias=None, segments=None,
             pads_by_net=None, board_info=None, **kw) -> PCBData:
    """A PCBData; every container defaults to empty. Pass what the test needs."""
    return PCBData(board_info=board_info, nets=nets or {},
                   footprints=footprints or {}, vias=list(vias or []),
                   segments=list(segments or []), pads_by_net=pads_by_net or {},
                   **kw)


# --- board TEXT builders (#726) ----------------------------------------------
#
# The dataclass builders above make a PCBData directly, which is the wrong
# tool for anything about PARSING or WRITING: those act on .kicad_pcb text and
# the whole question is what the text becomes. `tests/test_457_writer_precision`
# grew its own `_board`/`_fp` pair for that; these are the shared version, and
# they differ in the one way #726 needs -- a block's uuid is independent of its
# reference, so two blocks can legitimately claim one reference (or one uuid).

@contextlib.contextmanager
def pairs_left_to_the_method():
    """Every BGA fan-out in the block lays no pair ahead of its method (`bga_fanout.pair_ways`): the methods' own pairs are
    what is tested then, which a pair goes to that has no straight way out side by side."""
    import bga_fanout
    had, bga_fanout._lay_pairs_first = bga_fanout._lay_pairs_first, lambda *a, **k: ([], [], [])
    try:
        yield
    finally:
        bga_fanout._lay_pairs_first = had


def footprint_text(ref, x=0.0, y=0.0, *, rot=None, uuid=None, name='test:FP',
                   layer='F.Cu', pads=1, pad_net=0, locked=False,
                   ref_property=True, extra=''):
    """One `(footprint ...)` block as KiCad writes it.

    `ref=None` emits NO Reference node at all (the reference-LESS footprint:
    a locked NPTH drill dot, of which thunderscope has 86). `ref=''` emits an
    EMPTY one, which is what esp_prog's three logo blocks carry -- the parser's
    `[^"]+` treats both the same way, and that is deliberate.

    `ref_property=False` emits the KiCad 6/7 `(fp_text reference ...)` form
    instead of the 8+ `(property "Reference" ...)` one. No tracked corpus board
    uses it, so it can only be covered synthetically (#78).
    """
    uid = uuid if uuid is not None else 'uuid-%s' % (ref or 'none')
    at = '(at %s %s%s)' % (x, y, '' if rot is None else ' ' + str(rot))
    if ref is None:
        refnode = ''
    elif ref_property:
        refnode = '\t\t(property "Reference" "%s"\n\t\t\t(at 0 0)\n\t\t)\n' % ref
    else:
        refnode = ('\t\t(fp_text reference "%s"\n\t\t\t(at 0 0)\n'
                   '\t\t\t(layer "F.SilkS")\n\t\t)\n' % ref)
    body = ['\t(footprint "%s"\n\t\t(layer "%s")\n\t\t(uuid "%s")\n\t\t%s\n'
            % (name, layer, uid, at)]
    if locked:
        body.append('\t\t(locked yes)\n')
    body.append(refnode)
    body.append(extra)
    for i in range(pads):
        body.append('\t\t(pad "%d" smd rect\n\t\t\t(at %s 0)\n\t\t\t'
                    '(size 0.6 0.8)\n\t\t\t(layers "F.Cu")\n\t\t\t'
                    '(net %d "N%d")\n\t\t\t(uuid "%s-p%d")\n\t\t)\n'
                    % (i + 1, 0.5 + i, pad_net, pad_net, uid, i + 1))
    body.append('\t)\n')
    return ''.join(body)


def board_text(footprints, *, version=20241229, nets=(0,)):
    """A minimal but REAL .kicad_pcb around `footprints` (a text blob)."""
    head = ['(kicad_pcb\n\t(version %d)\n\t(generator "synth")\n' % version]
    for n in nets:
        head.append('\t(net %d "%s")\n' % (n, '' if n == 0 else 'N%d' % n))
    head.append('\t(gr_rect\n\t\t(start 0 0)\n\t\t(end 200 200)\n'
                '\t\t(layer "Edge.Cuts")\n\t\t(uuid "edge")\n\t)\n')
    return ''.join(head) + footprints + ')\n'


def write_board(text, path=None):
    """`board_text(...)` on disk; returns the path. Caller cleans up."""
    import tempfile
    if path is None:
        fd, path = tempfile.mkstemp(suffix='.kicad_pcb')
        os.close(fd)
    with open(path, 'w', encoding='utf-8') as fh:
        fh.write(text)
    return path


class RoutingBoard:
    """A small routable .kicad_pcb as TEXT (#1261): footprints with one pad
    each, tracks and vias that may carry `(locked yes)` in KiCad's canonical
    token position, and a rectangular outline. `layers` names the copper
    stack. Uuids are deterministic (`uid` overrides one) so a test can find
    an item again in the routed output."""

    _IDS = {'F.Cu': 0, 'In1.Cu': 1, 'In2.Cu': 2, 'B.Cu': 31}

    def __init__(self, w=40, h=30, layers=('F.Cu', 'B.Cu')):
        self.w, self.h, self.layers = w, h, list(layers)
        self.nets = ['']
        self.items = []
        self._n = 0

    def _uid(self):
        self._n += 1
        return 'synth-%04d' % self._n

    def net(self, name):
        if name not in self.nets:
            self.nets.append(name)
        return self.nets.index(name)

    def pad(self, ref, x, y, net, sx=0.8, sy=0.8, tht=False):
        n = self.net(net)
        if tht:
            pad = ('(pad "1" thru_hole circle (at 0 0) (size %s %s) (drill 0.8) '
                   '(layers "*.Cu" "*.Mask") (net %d "%s") (uuid "%s"))'
                   % (sx, sy, n, net, self._uid()))
        else:
            pad = ('(pad "1" smd rect (at 0 0) (size %s %s) (layers "F.Cu" '
                   '"F.Mask") (net %d "%s") (uuid "%s"))'
                   % (sx, sy, n, net, self._uid()))
        self.items.append(
            '  (footprint "synth:P" (layer "F.Cu") (uuid "%s") (at %s %s)\n'
            '    (property "Reference" "%s" (at 0 -2 0) (layer "F.SilkS") '
            '(uuid "%s")\n      (effects (font (size 0.5 0.5) (thickness 0.1))))\n'
            '    %s\n  )' % (self._uid(), x, y, ref, self._uid(), pad))

    def seg(self, x1, y1, x2, y2, net, w=0.3, layer='F.Cu', locked=False,
            uid=None):
        self.items.append(
            '  (segment (start %s %s) (end %s %s) (width %s)%s (layer "%s") '
            '(net %d) (uuid "%s"))'
            % (x1, y1, x2, y2, w, ' (locked yes)' if locked else '', layer,
               self.net(net), uid or self._uid()))

    def via(self, x, y, net, size=0.5, drill=0.3, locked=False, uid=None):
        self.items.append(
            '  (via (at %s %s) (size %s) (drill %s)%s (layers "F.Cu" "B.Cu") '
            '(net %d) (uuid "%s"))'
            % (x, y, size, drill, ' (locked yes)' if locked else '',
               self.net(net), uid or self._uid()))

    def ring(self, pts, net, w=0.2, layer='F.Cu', locked=False):
        for (x1, y1), (x2, y2) in zip(pts, list(pts[1:]) + [pts[0]]):
            self.seg(x1, y1, x2, y2, net, w=w, layer=layer, locked=locked)

    def text(self):
        lay = ' '.join('(%d "%s" signal)' % (self._IDS[l], l) for l in self.layers)
        out = ['(kicad_pcb (version 20241229) (generator "synth") '
               '(generator_version "9.0")\n'
               '  (general (thickness 1.6) (legacy_teardrops no))\n'
               '  (paper "A4")\n'
               '  (layers %s (37 "F.SilkS" user) (39 "F.Mask" user) '
               '(38 "B.Mask" user) (44 "Edge.Cuts" user))\n'
               '  (setup (pad_to_mask_clearance 0))' % lay]
        out += ['  (net %d "%s")' % (i, n) for i, n in enumerate(self.nets)]
        out += self.items
        out.append('  (gr_rect (start 0 0) (end %s %s) (layer "Edge.Cuts") '
                   '(stroke (width 0.1) (type solid)) (fill none) '
                   '(uuid "synth-edge"))' % (self.w, self.h))
        return '\n'.join(out) + '\n)\n'


def locked_items(path):
    """Every `(locked yes)` track/via line of a board written in the
    single-line form RoutingBoard emits -- the output writer copies input
    copper verbatim, so a locked item that survived comes back byte-identical."""
    with open(path, encoding='utf-8') as fh:
        text = fh.read()
    import re
    return sorted(re.findall(r'\((?:segment|via) [^\n]*\(locked yes\)[^\n]*\)',
                             text))


def with_partner_pads(src, dst, origin, *, cols=1, pitch=1.0):
    """Write `src` to `dst` with a partner pad for every net that has ONE pad
    on the board, and return the partnered net names (#1342).

    The synthetic QFN fixtures name nets that exist only on the package --
    no real board does that, and the fanouts skip such a net as an NC pin
    (bga_fanout since #122, qfn_fanout since #1342), because it has nothing
    to connect to. A test that fans those nets gives each one somewhere to
    go: one `synth:PARTNER` footprint whose pads sit on a grid at `origin`
    (`cols` per row, `pitch` apart) -- keep it clear of the escapes under
    test. Each pad keeps the board's net dialect (`(net N "name")` or the
    name-only form). Siblings (.kicad_pro, ...) are carried when dst differs.
    """
    import contextlib
    import io
    import re
    from kicad_parser import parse_kicad_pcb
    with contextlib.redirect_stdout(io.StringIO()), \
            contextlib.redirect_stderr(io.StringIO()):
        pcb = parse_kicad_pcb(src)
        if os.path.abspath(src) != os.path.abspath(dst):
            from copy_board import copy_board
            copy_board(src, dst)
    names = sorted(pcb.nets[nid].name for nid, pads in pcb.pads_by_net.items()
                   if nid and len(pads) == 1 and nid in pcb.nets)
    with open(src, encoding='utf-8') as fh:
        text = fh.read()
    pads = []
    for i, name in enumerate(names):
        m = re.search(r'\(net (\d+) "%s"\)' % re.escape(name), text)
        net = ('(net %s "%s")' % (m.group(1), name) if m
               else '(net "%s")' % name)
        pads.append('\t\t(pad "%d" smd rect (at %s %s) (size 0.5 0.5) '
                    '(layers "F.Cu" "F.Mask") %s)\n'
                    % (i + 1, round((i % cols) * pitch, 6),
                       round((i // cols) * pitch, 6), net))
    if pads:
        block = ('\t(footprint "synth:PARTNER" (layer "F.Cu") '
                 '(uuid "13421342-0000-4000-8000-000000001342") (at %s %s)\n'
                 '\t\t(property "Reference" "TP_PARTNER" (at 0 -1 0) '
                 '(layer "F.SilkS"))\n%s\t)\n' % (origin[0], origin[1],
                                                 ''.join(pads)))
        i = text.rstrip().rfind(')')
        text = text[:i] + block + text[i:]
    with open(dst, 'w', encoding='utf-8') as fh:
        fh.write(text)
    return names
