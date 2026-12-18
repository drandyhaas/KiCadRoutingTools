# RF net labels

Acceptable net **names** for RF routing. Source of truth:
`py_router/rf_nets.py` (`is_rf_net_name`, `DEFAULT_NET_PATTERN`). Broader API
context: [RF nets](api-rf.md).

A leading `/` on a KiCad net name is optional (`RF_in` and `/RF_in` match
the same way).

## Strict RF routing nets

Used by `route_rf` and by `collect_rf_nets`. Default pattern `RF_*`
(`DEFAULT_NET_PATTERN`): the bare name must start with `RF_`.

| Pattern / example | Notes |
|-------------------|--------|
| `RF_*` | Default; overridable via `rf_rules.toml` `net_pattern` or `--net-pattern` |
| `RF_in`, `RF_att`, `RF_out`, `RF_PA`, … | Typical path names |
| `/RF_in` | Same as `RF_in` |

Routing also requires a KiCad net-class named `RF_<freq>` in RF notation
(unit letter = decimal point), for example `RF_145M`, `RF_435M`, `RF_2G4`,
`RF_10G`, or dual-band `RF_145_435M`. An `RF_*` net with no such class is
an error; there is no default frequency. See [RF nets](api-rf.md).

## Broader RF-stage nets (can membership only)

`is_rf_stage_net_name` (in `rf_cans`) includes strict `RF_*` routing nets plus
common front-end path names used when suggesting / seating shield-can members.
