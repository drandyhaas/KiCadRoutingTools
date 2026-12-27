"""Flags a routing CLI no longer has and still takes, so that a recorded command or an old script runs: they do nothing,
and the run says so in one line.

THE OLD BUS MODE of route.py: it found groups of nets by where their ends lie and routed each beside one planned way.
The bus step (awx/route_bus.py) routes a board's buses."""

#: the value of --ordering that went with it: the default's order, the groups it found moved to the front
BUS_ORDERING = 'bus'


def add_bus_mode(parser):
    """The bus mode's flags on `parser`"""
    parser.add_argument('--bus', action='store_true', help='taken and not used (a recorded chain may have it): the bus '
                                                           'mode is gone; awx/route_bus.py routes buses')
    parser.add_argument('--bus-detection-radius', type=float, metavar='MM', help='taken and not used, as --bus')
    parser.add_argument('--bus-min-nets', type=int, metavar='N', help='taken and not used, as --bus')


def drop_bus_mode(args, tool, default_ordering=None):
    """What `args` holds of the bus mode is named in one line and forgotten: --ordering bus is `default_ordering`"""
    gone = []
    for flag, name in (('--bus', 'bus'), ('--bus-detection-radius', 'bus_detection_radius'), ('--bus-min-nets', 'bus_min_nets')):
        if getattr(args, name):
            gone.append(flag)
        delattr(args, name)
    if default_ordering is not None and args.ordering == BUS_ORDERING:
        args.ordering = default_ordering
        gone.append(f'--ordering {BUS_ORDERING} (the order is {default_ordering})')
    if gone:
        print(f'{tool}: {", ".join(gone)}: taken and not used -- the bus mode is gone; the bus step, '
              f'awx/route_bus.py, routes a board\'s buses')
