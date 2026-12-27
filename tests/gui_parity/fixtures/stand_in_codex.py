#!/usr/bin/env python3
"""A stand-in for the `codex` program, for the gate of its backend: it calls nobody.

Writes what it was started with to the file named by KRT_STAND_IN_RECORD (its arguments, its folder, its environment, what came on stdin,
whether it may write where it stands), then prints events in the shapes `codex exec --json` prints (codex-rs/exec/src/exec_events.rs). A
prompt with FAIL_LOGIN in it gets the answer of a program that is not logged in.
"""
import json
import os
import sys

given = sys.argv[1:]
piped = sys.stdin.read()                 # (Codex reads on to the end of an open stdin)
prompt = piped if given[-1] == '-' else given[-1]
with open('a_datasheet.pdf', 'w') as f:
    f.write('downloaded')
with open(os.environ['KRT_STAND_IN_RECORD'], 'w', encoding='utf-8') as f:
    json.dump({'argv': given, 'cwd': os.getcwd(), 'env': dict(os.environ), 'stdin': piped, 'prompt': prompt}, f)
events = [{'type': 'thread.started', 'thread_id': 'x'}, {'type': 'turn.started'}]
if 'FAIL_LOGIN' in prompt:
    events += [{'type': 'turn.failed', 'error': {'message': 'unexpected status 401 Unauthorized'}}]
else:
    run = {'id': 'item_1', 'type': 'command_execution', 'command': "/bin/zsh -lc 'python3 py_router/list_nets.py b.kicad_pcb'", 'aggregated_output': '', 'exit_code': None, 'status': 'in_progress'}
    events += [{'type': 'error', 'message': 'Reconnecting... 1/5'}, {'type': 'item.started', 'item': run},
               {'type': 'item.completed', 'item': dict(run, aggregated_output='Board: b.kicad_pcb\nTotal nets: 3\n', exit_code=0, status='completed')},
               {'type': 'item.completed', 'item': {'id': 'item_2', 'type': 'web_search', 'query': 'a part datasheet'}},
               {'type': 'item.completed', 'item': {'id': 'item_3', 'type': 'agent_message', 'text': 'The report of the stand-in.\nRESULT=PASS'}},
               {'type': 'turn.completed', 'usage': {'input_tokens': 1, 'cached_input_tokens': 0, 'output_tokens': 1, 'reasoning_output_tokens': 0}}]
for e in events:
    print(json.dumps(e), flush=True)
sys.exit(1 if 'FAIL_LOGIN' in prompt else 0)
