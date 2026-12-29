# Documentation index

Use this index to find instructions for the current checkout. Start with the
[project README](../README.md#quick-start) to install the tools.

## Choose a task

| Task | Start here |
|---|---|
| Install or use the KiCad plugin | [Plugin installation](../README.md#installation) |
| Route a whole board with one command | [The autorouter](utilities.md#deterministic-plan-router-autoroutepy) |
| Route a board step by step from the command line | [CLI workflow](../README.md#command-line-interface), then [Configuration](configuration.md) |
| Route with an AI plan or replay a saved plan | [Claude skills and plans](claude-skills.md) |
| Place parts by function | [Placement guide](../py_placer/placement/README.md) |
| Declare connector positions and mechanical facts | [Design brief](design-brief.md) |
| Grade a declared floorplan | [Floorplan intent](floorplan-intent.md) |
| Check a routed board or render it | [Utilities](utilities.md) |
| Make a 3D placement or routing movie | [3D movie guide](../movie3d/README.md) |
| Use the modules from Python | [Python API overview](python-api.md) |
| Contribute a fix or report a board failure | [Contributing](../CONTRIBUTING.md) |
| Run tests | [Test guide](../tests/README.md) and [GUI parity gates](../tests/gui_parity/README.md) |
| Build or publish a release | [Rust router](../rust_router/README.md) and [Release pipeline](release-pipeline.md) |

## Routing references

| Topic | Reference |
|---|---|
| CLI options and defaults | [Configuration](configuration.md) |
| User-layer guide paths | [Guide corridors](configuration.md#guide-corridor-options-preferred-route) |
| How all nets of a run are planned together, with an example | [All nets planned together](planning-together.md) |
| Engine structure and data flow | [Routing architecture](routing-architecture.md) |
| Differential pairs | [Differential pairs](differential-pairs.md) |
| Bus routing | [Bus routing](bus-routing.md) |
| Ordering and rip-up | [Net ordering](net-ordering.md), [Rip-up and reroute](rip-up-reroute.md) |
| Chains of route steps | [Deferred audits](deferred-audits.md) |
| The nets of a memory arriving together, the two lines of a fast pair, or nets of a rule equally long, on the finished board | [Matched lengths](matched-lengths.md) |
| Length and delay in a route step | [Length matching](length-matching.md) |
| Power traces and planes | [Power nets](power-nets.md), [Plane routing](route-plane.md) |
| What an agent found out of the board's parts, as every step reads it: antennas, crystals, switch nodes, hot pads | [What the parts are, on record](circuit-record.md) |
| Crystals, antennas and coils: what the routing steps do for them by themselves | [Crystals, antennas and quiet ground](crystals-and-antennas.md) |
| The lines by which a chip reads a current over a resistor | [Current-sense lines](current-sense-lines.md) |
| Package escape routing | [BGA fanout](../py_router/bga_fanout/README.md), [QFN fanout](../py_router/qfn_fanout/README.md) |
| How the bus step works inside | [awx](../awx/README.md) |

The [Python API overview](python-api.md) links to the parser, writer, geometry,
routing configuration, net analysis, and impedance references.

## Resolve conflicting instructions

Documentation describes the checked-out code. When the two disagree, use these
sources to establish the current contract and update the affected reference:

- A tool's parser and `--help` define its accepted CLI options. `krt_registry.py`
  lists the runnable tools and `krt_capabilities.py` inspects their options.
- `py_router/routing_defaults.py` owns shared routing defaults.
  `py_router/routing_config.py` defines `GridRouteConfig` fields. A CLI can resolve
  omitted values from the board, so a field initializer alone does not establish
  the effective value for a run.
- `requirements.txt` lists Python dependencies.
- `VERSION` defines the project release. `rust_router/Cargo.toml` defines the
  native module version, which can stay behind during Python-only patch releases.
  [Release pipeline](release-pipeline.md) explains the relationship.
- [CLAUDE.md](../CLAUDE.md) contains contributor and agent working conventions.
  Use the API pages for module signatures and the feature guides for user workflows.

## Historical material

[Design-rule proposal](design-rules-proposal.md) records the original audit,
decisions, and implementation exceptions. Its pre-implementation audit is
historical. Use [Configuration](configuration.md) and the
[routing configuration API](api-routing-config.md) for current behavior.

Fixture READMEs, stress-run reports, and preregistrations describe their named
boards or experiments. Their commands and measurements are scoped to that
context. A dated benchmark is not a performance guarantee for this checkout.

## Verify documentation changes

Run these checks from the repository root with the CLI dependencies and native
router installed:

```bash
python3 -X utf8 tests/release/check_docs.py
python3 -X utf8 tests/test_431_skill_commands.py
python3 -X utf8 tests/run_doc_examples.py
```

`check_docs.py` (under a minute; a step before every
[release](release-pipeline.md#3-the-documentation-says-what-the-programs-do)) reads every
Markdown file but the historical ones. It looks up in the code each option, default, file, environment variable and
function they name, follows each link, and names every option and tool that no page
mentions. It runs `test_doc_flag_liveness.py` and `test_doc_constants.py` as well. The
second test checks the commands of the skills, the third the examples and field tables of
the API pages, except for signature listings and incomplete fragments.

None of them can tell whether a sentence is true, nor what the plugin does. Compare changed
claims with the source, and run the feature's own checks when behavior changes.
