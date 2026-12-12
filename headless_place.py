#!/usr/bin/env python3
"""Run KiCad Routing Tools placement without opening KiCad."""

KRT_TOOL = {'scope': [], 'kind': 'actor'}

import argparse
import contextlib
import os
import subprocess
import sys
import threading


ROOT_DIR = os.path.dirname(os.path.abspath(__file__))
for path in (ROOT_DIR, os.path.join(ROOT_DIR, "py_router"),
             os.path.join(ROOT_DIR, "py_placer"),
             os.path.join(ROOT_DIR, "py_tools")):
    if path not in sys.path:
        sys.path.insert(0, path)

from kicad_routing_plugin.ai_backend import (  # noqa: E402
    DATASHEET_DIR_ENV, BACKENDS, BACKEND_IDS, consume_jsonl,
    datasheet_scratch, extract_result_line)
from kicad_routing_plugin.placement_run import (  # noqa: E402
    KEEP_RUNS, PLACEMENT_ALLOWED_TOOLS, PLACEMENT_SUPPORTED_BACKENDS,
    build_placement_prompt, create_workdir, parse_placement_result, prune_runs,
    scan_workdir_outputs, stage_inputs)


HEADLESS_BACKEND_IDS = tuple(
    backend_id for backend_id in BACKEND_IDS
    if backend_id in PLACEMENT_SUPPORTED_BACKENDS)
MODE_IDS = {"place": "place", "full": "place_route"}


def prepare_run(board, backend_id, mode, model=None, effort=None, extra="",
                datasheet_dir=None):
    """Stage an immutable input copy and return the prepared agent command."""
    board = os.path.abspath(board)
    if not os.path.isfile(board):
        raise ValueError(f"board not found: {board}")
    if not board.lower().endswith(".kicad_pcb"):
        raise ValueError("board must be a .kicad_pcb file")

    backend = BACKENDS[backend_id]
    cli = backend.find_cli()
    if cli is None:
        raise ValueError(backend.not_found_message())

    run_mode = MODE_IDS[mode]
    workdir = create_workdir(board, run_mode)
    staged = stage_inputs(workdir, board, board)
    prompt = build_placement_prompt(
        backend, workdir, staged, run_mode, extra=extra)
    cmd = backend.build_cmd(
        cli, prompt, model=model, effort=effort,
        allowed_tools=PLACEMENT_ALLOWED_TOOLS, add_dirs=(workdir,),
        datasheet_dir=datasheet_dir or workdir, working_dir=workdir)
    stdin_payload = None
    if os.name == "nt" and cmd[0].lower().endswith((".cmd", ".bat")):
        cmd, stdin_payload = backend.stdin_prompt(cmd, prompt)
    return backend, workdir, cmd, stdin_payload


def run_agent(backend, cmd, stdin_payload, datasheets=None):
    """Stream one backend run and return its final response text."""
    state = backend.stream_state()
    scratch = (contextlib.nullcontext(datasheets) if datasheets
               else datasheet_scratch())
    with scratch as datasheets:
        process = subprocess.Popen(
            cmd, cwd=ROOT_DIR,
            env=dict(os.environ, **{DATASHEET_DIR_ENV: datasheets}),
            stdin=(subprocess.PIPE if stdin_payload is not None
                   else subprocess.DEVNULL),
            stdout=subprocess.PIPE, stderr=subprocess.PIPE,
            text=True, encoding="utf-8", errors="replace", bufsize=1)
        if stdin_payload is not None:
            process.stdin.write(stdin_payload)
            process.stdin.close()

        stderr_chunks = []
        stderr_thread = threading.Thread(
            target=lambda: stderr_chunks.append(process.stderr.read()),
            daemon=True)
        stderr_thread.start()
        try:
            consume_jsonl(
                process.stdout, state,
                on_text=lambda text: print(text, end="", flush=True))
        except KeyboardInterrupt:
            process.terminate()
            process.wait()
            raise
        process.wait()
        stderr_thread.join(timeout=5)

    result, error = state.finish(process.returncode, "".join(stderr_chunks))
    if error:
        raise RuntimeError(error + backend.auth_hint(error))
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(
        description="Auto-place a .kicad_pcb file with a headless AI backend.")
    parser.add_argument("--board", required=True, help="Input .kicad_pcb file")
    parser.add_argument("--backend", choices=HEADLESS_BACKEND_IDS, default="codex")
    parser.add_argument("--mode", choices=tuple(MODE_IDS), default="place",
                        help="place = placement only; full = placement + routing")
    parser.add_argument("--model", help="Backend model; omit for its default")
    parser.add_argument("--effort", help="Reasoning effort; omit for default")
    parser.add_argument("--extra", default="", help="Extra placement instructions")
    args = parser.parse_args(argv)

    try:
        with datasheet_scratch() as datasheets:
            backend, workdir, cmd, stdin_payload = prepare_run(
                args.board, args.backend, args.mode, args.model, args.effort,
                args.extra, datasheet_dir=datasheets)
            print(f"backend: {backend.label}")
            print(f"workdir: {workdir}")
            print("input: input.kicad_pcb (staged copy; original is not modified)\n")
            result_text = run_agent(
                backend, cmd, stdin_payload, datasheets=datasheets)
    except KeyboardInterrupt:
        print("\nCancelled. Partial artifacts remain in the workdir.", file=sys.stderr)
        return 130
    except (OSError, RuntimeError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 1

    outputs, errors = parse_placement_result(extract_result_line(result_text or ""))
    if outputs is None:
        outputs = scan_workdir_outputs(workdir)
    for note in errors:
        print(f"NOTE: {note}", file=sys.stderr)
    print("\n=== RESULT ===")
    print(f"status: {outputs.get('status')}")
    print(f"board: {outputs.get('board') or '(none)'}")
    print(f"report: {outputs.get('report') or '(none)'}")
    if outputs.get("blocking") is not None:
        print(f"blocking: {outputs['blocking']}")
    if outputs.get("summary"):
        print(f"summary: {outputs['summary']}")
    prune_runs(workdir, args.board, KEEP_RUNS)
    return 0 if outputs.get("board") else 2


if __name__ == "__main__":
    raise SystemExit(main())
