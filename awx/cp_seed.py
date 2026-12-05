"""cp_seed.solver(): a CP-SAT solver under the bus step's seed.

Every solve of a whole-route round -- the joint ends and their checks, the arrays' plans, the round's solve and the
loop's re-solves -- searches under ONE seed, BUS_SEED, so a round is one draw: the same board and seed give the same
plan, and another seed another plan. A round that leaves nets open is followed by round 1 again under the next seed
(whole_route.chain). Unset, a solver keeps CP-SAT's own default seed, and round 1 is what it has always been.

CP-SAT is imported by solver() itself: a driver that reads only DEFAULT (whole_route) imports this module before
its dependency gate (startup_checks.check_bus_dependencies) has run, and a missing ortools must reach that gate.

solve_apart(): one solve in a PROCESS OF ITS OWN, its answer read back -- for a solve the library may die in. CP-SAT
9.15 ends the process, on Linux, in two of the whole solve's first-plan searches: a one-worker search stopped at its
first solution, where glibc reports the heap corrupted ("corrupted size vs. prev_size") from the destructor of the
solver's disjunctive precedences as the search is taken down; and a four-worker search with the objective set aside,
a segmentation fault in a worker's clause propagation. In the caller's process that ends the whole bus step, every
stage of it; in its own, the solve has no answer and the caller goes on as it does with no plan.

A HINTED MODEL A WORKER FINDS INFEASIBLE AS IT LOADS IT, in a deterministic search of several workers (interleave_search,
num_workers > 1): CP-SAT 9.15 aborts the process ("Check failed: heuristics.fixed_search != nullptr", from
QuickSolveWithHint). The worker's load stops at the proof before it builds its search strategies, and its hint search
runs next all the same: that search's only guard is the problem's SYNCHRONIZED status, which a deterministic search
brings up to date between batches, not within one. A repair's model, most of its lanes held, is one such model; the
abort ended two bus steps with nothing routed. The solver's own log says it first -- the worker's "#Done ... [loading]"
line, written as it proves it -- so the solver() gives watches for that line in such a solve and stops the search
there: the hint search sees the stop and returns, and the solve answers INFEASIBLE, the answer the proof gave. Only a
proof made while loading writes that line; no other solve is touched, and its answer is the same, its log read
(log_search_progress on, to no output of its own) for that solve alone. Every deterministic search of several
workers is such a solve, hinted or not: each is given a hint, an empty one where its model has none, as the bus
step's searches were measured with (Solver.solve's note)."""
import json
import os
import re
import subprocess
import sys
import tempfile

import awx_settings

DEFAULT = 1             # CP-SAT's own random_seed when none is given: round r runs under DEFAULT + r - 1

_LOADING = re.compile(r'#Done\b.*\[loading\]')      # a worker's proof made as it loaded the model (its log line)
_CLASS = None


def _solver_class():
    """CpSolver, its solve() stopped at a proof made while loading the model in a deterministic hinted search of
    several workers (the module's note); built once, as CP-SAT is imported only when a solver is asked for"""
    global _CLASS
    if _CLASS is None:
        from ortools.sat.python import cp_model

        class Solver(cp_model.CpSolver):
            def solve(self, model, solution_callback=None):
                p = self.parameters
                if not (p.interleave_search and p.num_workers > 1):
                    return super().solve(model, solution_callback)
                # (EVERY such search watched, its model given a hint -- an empty one where it has none. READING a
                # model's solution_hint makes one, and this test once read it to ask whether there was one: every bus
                # step since ran such searches with CP-SAT's quick hint search in each worker's first chunk, and the
                # unhinted ones unwatched -- a model a worker proved infeasible as it loaded it aborted, the bus with
                # it. The search kept as the steps were measured with it: without the hint search a 45-net bus's
                # first solve planned 32 vias for 25)
                model.proto.solution_hint                   # noqa: B018  (made where there was none)
                was_log, was_out, was_cb = p.log_search_progress, p.log_to_stdout, self.log_callback

                def watch(line):
                    if was_cb is not None:
                        was_cb(line)
                    if _LOADING.match(line):
                        self.stop_search()
                if not was_log:
                    p.log_search_progress, p.log_to_stdout = True, False
                self.log_callback = watch
                try:
                    return super().solve(model, solution_callback)
                finally:
                    self.log_callback = was_cb
                    if not was_log:
                        p.log_search_progress, p.log_to_stdout = was_log, was_out
        _CLASS = Solver
    return _CLASS


def solver():
    """a CpSolver, its random_seed BUS_SEED's when the step gives one (stopped at a proof made while loading the model
    where a deterministic hinted search would abort there: the module's note)"""
    s = _solver_class()()
    v = awx_settings.get('BUS_SEED')
    if v not in (None, ''):
        s.parameters.random_seed = int(v)
    return s


class Apart:
    """solve_apart's answer, read as a solver's is: `status` (CP-SAT's, UNKNOWN where the process died -- `died` its
    exit code then), Value(a variable or a linear expression) from every variable's value, StatusName()"""
    def __init__(self, status, values, died=None):
        self.status, self.values, self.died = status, values, died

    def Value(self, e):
        from ortools.sat.python import cp_model_helper
        f = cp_model_helper.FlatIntExpr(e)
        return f.offset + sum(c * self.values[v.index] for v, c in zip(f.vars, f.coeffs))

    def StatusName(self, status=None):
        if self.died is not None:
            return 'UNKNOWN: the solver\'s process died, ' + (f'signal {-self.died}' if self.died < 0
                                                                else f'exit {self.died}')
        return (self.status if status is None else status).name


def solve_apart(model, s):
    """(an Apart, its status): `model` solved under the solver `s`'s parameters in a process of its own -- the same
    model and parameters, so the same answer `s.Solve(model)` gives here. A process that dies (the library's crash)
    leaves status UNKNOWN and no values, its last lines on stderr"""
    from ortools.sat.python import cp_model
    with tempfile.TemporaryDirectory() as d:
        mf, pf, of = (os.path.join(d, n) for n in ('model.txt', 'parameters.txt', 'answer.json'))
        if not model.export_to_file(mf):
            raise RuntimeError(f'solve_apart: the model was not written to {mf}')
        with open(pf, 'w', encoding='utf-8') as f:
            f.write(str(s.parameters))
        p = subprocess.run([sys.executable, '-c', 'import sys, cp_seed; cp_seed._apart(*sys.argv[1:])', mf, pf, of],
                           cwd=os.path.dirname(os.path.abspath(__file__)), capture_output=True, text=True,
                           errors='replace')
        if p.returncode != 0 or not os.path.isfile(of):
            print(f'solve_apart: the solver\'s process ended {p.returncode} with no answer; its last lines:\n'
                  + '\n'.join((p.stderr or '').strip().splitlines()[:6]), file=sys.stderr)
            return Apart(cp_model.UNKNOWN, None, died=p.returncode or 1), cp_model.UNKNOWN
        with open(of, encoding='utf-8') as f:
            r = json.load(f)
    st = type(cp_model.UNKNOWN)(r['status'])
    return Apart(st, r['values']), st


def _apart(mf, pf, of):
    """(solve_apart's process) the model and the parameters read, solved, the answer written"""
    from ortools.sat.python import cp_model
    m, s = cp_model.CpModel(), _solver_class()()
    with open(mf, encoding='utf-8') as f:
        if not m.Proto().parse_text_format(f.read()):
            sys.exit(f'solve_apart: {mf} is no model')
    with open(pf, encoding='utf-8') as f:
        if not s.parameters.parse_text_format(f.read()):
            sys.exit(f'solve_apart: {pf} are no parameters')
    st = s.Solve(m)
    vals = ([s.Value(m.GetIntVarFromProtoIndex(i)) for i in range(len(m.Proto().variables))]
            if st in (cp_model.OPTIMAL, cp_model.FEASIBLE) else None)
    with open(of + '.part', 'w', encoding='utf-8') as f:
        json.dump({'status': int(st), 'values': vals}, f)
    os.replace(of + '.part', of)
