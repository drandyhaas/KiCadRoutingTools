#!/usr/bin/env python3
"""Every in-place layer rewrite of a board segment is announced.

single_ended_routing's foreign-copper cache no longer hashes every segment's
layer per check (#803's digest); it keys on kicad_parser's count of noted
rewrites instead. So a function that assigns `<x>.layer = ...` on a segment
that is in a board's list must call kicad_parser.note_segment_layer_edit(),
or the cache serves the old layer. This walks py_router's AST and fails on any
function that assigns a `.layer` (other than on `self`) and neither calls
note_segment_layer_edit() nor is listed below with the reason it needs not.

    python3 tests/test_segment_layer_edits_noted.py
"""
import ast
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
PKG = os.path.join(ROOT, 'py_router')

#: (path under py_router, function) -> why its `.layer` writes are not a
#: board segment's layer changing under a live cache.
NOT_BOARD_SEGMENTS = {
    ('bga_fanout/__init__.py', 'connect_adjacent_same_net_pads'):
        'FanoutRoute records, turned into tracks later',
    ('bga_fanout/layer_assignment.py', 'assign_layers_smart'):
        'FanoutRoute records, turned into tracks later',
    ('bga_fanout/layer_balance.py', 'rebalance_layers'):
        'FanoutRoute records, turned into tracks later',
    ('bga_fanout/reroute.py', 'resolve_collisions'):
        'FanoutRoute records, turned into tracks later',
    ('bga_fanout/reroute.py', 'repair_pad_crossings'):
        'FanoutRoute legs, turned into tracks later',
    ('bga_fanout/flip_frame.py', 'to_front_frame'):
        "a fresh deep copy (frame_copy, its caches dropped), turned before any use",
    ('stub_layer_switching.py', 'stub_clear_of_foreign_pads'):
        'copy.copy of the segments, never in a board',
}


def layer_writers():
    """(path, function, line) of every function storing to `<x>.layer`, x not
    self, and whether it calls note_segment_layer_edit."""
    out = []
    for dirpath, _dirs, files in os.walk(PKG):
        for name in files:
            if not name.endswith('.py'):
                continue
            path = os.path.join(dirpath, name)
            rel = os.path.relpath(path, PKG).replace(os.sep, '/')
            tree = ast.parse(open(path, encoding='utf-8').read(), path)
            for fn in ast.walk(tree):
                if not isinstance(fn, (ast.FunctionDef, ast.AsyncFunctionDef)):
                    continue
                writes = [node.lineno for node in ast.walk(fn)
                          if isinstance(node, ast.Attribute) and node.attr == 'layer'
                          and isinstance(node.ctx, ast.Store)
                          and not (isinstance(node.value, ast.Name) and node.value.id == 'self')]
                if not writes:
                    continue
                noted = any(isinstance(c, ast.Call) and (
                    (isinstance(c.func, ast.Name) and c.func.id == 'note_segment_layer_edit')
                    or (isinstance(c.func, ast.Attribute) and c.func.attr == 'note_segment_layer_edit'))
                    for c in ast.walk(fn))
                out.append((rel, fn.name, writes[0], noted))
    return out


def main():
    fails = []
    found = layer_writers()
    seen = set()
    for rel, fn, line, noted in found:
        seen.add((rel, fn))
        if noted or (rel, fn) in NOT_BOARD_SEGMENTS:
            continue
        fails.append(f"py_router/{rel}:{line} {fn}() rewrites a .layer in place without "
                     f"note_segment_layer_edit()")
    for key in NOT_BOARD_SEGMENTS:
        if key not in seen:
            fails.append(f"stale entry: py_router/{key[0]} {key[1]}() no longer writes a .layer")
    noted = sorted(f"{rel}:{fn}" for rel, fn, _l, n in found if n)
    print(f"  {len(found)} function(s) write a .layer; noted: {', '.join(noted)}")
    if 'stub_layer_switching.py:apply_stub_layer_switch' not in noted \
            or 'stub_layer_switching.py:revert_stub_layer_switch' not in noted:
        fails.append("the stub layer switch and its revert must note their rewrites")
    for f in fails:
        print("  FAIL " + f)
    if fails:
        return 1
    print("PASS: every in-place segment layer rewrite is noted")
    return 0


if __name__ == '__main__':
    sys.exit(main())
