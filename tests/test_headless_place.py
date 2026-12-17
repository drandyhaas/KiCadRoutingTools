"""Headless placement runner contracts (no agent CLI or KiCad required)."""

import json
import os
import shutil
import sys
import tempfile


ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), ".."))
sys.path.insert(0, ROOT)

import headless_place  # noqa: E402


FAILURES = []


def check(name, condition, detail=""):
    print(f"[{'ok' if condition else 'FAIL'}] {name}")
    if not condition:
        FAILURES.append(f"{name}: {detail}")


tmp = tempfile.mkdtemp(prefix="krt_headless_place_test_")
try:
    board = os.path.join(tmp, "demo.kicad_pcb")
    project = os.path.join(tmp, "demo.kicad_pro")
    original = "(kicad_pcb (version 20260206))\n"
    with open(board, "w", encoding="utf-8") as stream:
        stream.write(original)
    with open(project, "w", encoding="utf-8") as stream:
        stream.write("{}\n")

    saved = {}
    for backend_id in headless_place.HEADLESS_BACKEND_IDS:
        backend = headless_place.BACKENDS[backend_id]
        saved[backend_id] = backend.find_cli
        backend.find_cli = lambda backend_id=backend_id: backend_id
    try:
        codex, codex_wk, codex_cmd, codex_stdin = headless_place.prepare_run(
            board, "codex", "place", effort="high")
        agy, agy_wk, agy_cmd, agy_stdin = headless_place.prepare_run(
            board, "agy", "full", effort="high")
    finally:
        for backend_id, find_cli in saved.items():
            headless_place.BACKENDS[backend_id].find_cli = find_cli

    check("Codex placement command", codex.id == "codex"
          and "workspace-write" in codex_cmd
          and "sandbox_workspace_write.network_access=true" in codex_cmd
          and codex_stdin is None,
          str(codex_cmd))
    check("Agy full command", agy.id == "agy"
          and "auto" in agy_cmd
          and "--dangerously-skip-permissions" in agy_cmd
          and agy_stdin is None,
          str(agy_cmd))
    check("Claude Code is available headlessly",
          "claude" in headless_place.HEADLESS_BACKEND_IDS)
    check("modes use separate workdirs", codex_wk != agy_wk)
    check("board staged, never edited in place",
          open(board, encoding="utf-8").read() == original
          and os.path.isfile(os.path.join(codex_wk, "input.kicad_pcb")))
    check("project sibling staged",
          os.path.isfile(os.path.join(codex_wk, "input.kicad_pro")))

    event = {"type": "item.completed", "item": {
        "type": "agent_message", "text": "RESULT=stream-ok"}}
    code = ("import json; print(json.dumps('not-an-object')); "
            "print(json.dumps(" + repr(event) + "))")
    result = headless_place.run_agent(
        headless_place.BACKENDS["codex"], [sys.executable, "-c", code], None)
    check("runner streams backend JSONL", result == "RESULT=stream-ok", result)
finally:
    shutil.rmtree(tmp, ignore_errors=True)

if FAILURES:
    for failure in FAILURES:
        print("FAIL:", failure)
    raise SystemExit(1)
print("All headless placement runner tests passed.")
