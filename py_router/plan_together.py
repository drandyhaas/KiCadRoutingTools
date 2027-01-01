"""A RUN'S NETS PLANNED TOGETHER (KICAD_PLAN_TOGETHER=0: not): whole routes for the run's signal nets, found with one
another in view, before any of them is routed.

Routed one after another, each net takes the way that is best for it alone, and the ways close regions on one
another: a track crosses in front of a neighbour's stub and seals it, two tracks fence a pad between them. Each net
routes alone; together some stay open, whatever the order, and ripping one for another trades which.

Here every net's whole route is found with all the others' before any is laid:

- THE BOARD is the router's own: the run's base obstacle map (every pad, track, via, hole, edge and guarded pour of
  the nets not planned, each at its clearance), and the copper the planned nets already have, each open to its own
  net alone. The keep-outs that bind some nets and not others are on no base map (net_keepouts: a rule area a rule
  of the board closes to the nets it names, an edge connector's finger strip and its contact fingers, a net's own
  edge floor): the router stamps them into its map while a net they bind routes, and each search of the plan is
  given them through the same call, on the plan's own tables.
  THE GROUND ROUND A NET TIE IS ITS NETS' (_tie_ground). A tie draws a bridge of copper between its pads that belongs to no net:
  the map closes it to every net, its pads' own included, and the router takes it off for the time it routes a net the tie joins.
  Read as built, the map sealed such a pad from its own net: of a board's 170 nets thirty-six had no way or were laid short of
  one and left to the search among the others' routes, 171 vias where 117 do. So a cell the map closes for the bridge alone is the
  net's whose pad on the tie is the nearest. What any other part draws -- a tab, an antenna -- stays closed to every net, that of
  the pad it is drawn round too: KiCad lets a tied net touch the bridge, and no net other drawn copper.
  A PAD THAT LIES ON ANOTHER PART'S (PCBData.overlaid_pads: a net tie's on the shunt it measures, a module's footprint over the
  header it plugs into) HAS ITS WAY OUT ACROSS THAT ONE PAD, as in the router's search (obstacle_cache.overlaid_cells): what that pad
  alone closes is open to the net while it is searched, and a step there as much dearer (over_pads, across). Read as any other net's,
  the shunts' pads sealed the six sense lines of a motor driver: no way in the plan, so they were the search's, after every route
  stood, and one of them squeezed past its shunt's corner 0.045 mm off where 0.1 is asked.
  ONE READING OF A VIA'S AND A TRACK'S REACH, whichever table holds it: a cell is closed where its centre is nearer
  the copper than the reach (the copper's half width, the clearance, half a track), and A CELL AT EXACTLY THE REACH IS
  OPEN -- a track there stands exactly the clearance off, which the board's rules allow (routing_utils.GRID_TIE_EPS).
  The plan's map is built with each via stamped so (plan_base: build_base_obstacle_map's `via_exact`), as a pad and a
  track's capsule are on every map, and the planned nets' own copper is painted so (_paint). The router's own map closes a
  via's ground a quarter cell wider, the reach rounded up to whole cells, for its search's diagonal steps, which are
  tested on their two end cells alone; a step of the plan's search is taken only between two cells free to the net
  on either side of it, so the plan needs neither. Read both ways -- a planned net's via exact, any other net's
  wider -- a net's way between two vias two reaches apart was open or closed by WHICH nets were planned: a net an
  earlier step had finished closed it, and the same board read with and without that step's copper named a net
  with no way that no copper of the step stood near. And the painted reach, compared `<=` on cell centres counted
  from the board's origin, closed the cell at exactly the reach on one side of a via and left it open on the other.
  AN AXIS STEP is taken on its two end cells alone, and round copper off the grid -- a via, a track's end, a pad's
  corner -- can pass between two open centres: the reach's chord along the grid line falls between them. So on every
  table a track's steps are taken on, the reach also closes both ends of such a step (routing_utils.axis_gap_cells;
  on-grid copper has none). Measured: a via at (108.26, 120.674), its reach 0.375 mm on a 0.1 mm grid, left the
  cells (108.2, 120.3) and (108.3, 120.3) open at 0.3788 and 0.3761 mm; a route of the plan ran between them 0.374
  mm off the via, another route a pitch below it, and KiCad graded the via 1 um inside the clearance.
  A RULE REGION IS READ BY EVERY TABLE (_Regions). A `.kicad_dru` clearance or track_width rule scoped by a rule
  area or by a part's courtyard is held by position (area_clearance): in the region, and within its ring -- where
  the run's own search holds every stamp at the region's values -- two pieces of copper keep the region's clearance
  where that is above the run's, and a track is drawn at the region's track_width minimum where that is above the
  run's track. The base map is the router's and holds them for the nets not planned. The plan's own tables read
  them too, by a cell's CLASS (0 outside every such region): the planned nets' own copper is painted at the wider
  reach over the cells that ask it (_paint), a route's ground reaches as far as the pair of classes asks -- a track
  from a track, a via from a track, a via from a via, the larger of the two classes' clearances, each track at its
  own class's width (plan_routes' `past`) -- and what is kept is judged as drawn at the same reaches, a run cut
  where its class changes, as the run splits a track at a region's edge. Compared at the run's one pitch, two
  routes planned side by side through a region stood a pitch apart inside it, nearer than its clearance, and the
  board failed the rule. A board with no such region has no classes, and every table is as it was.
  EACH NET KEEPS ITS NET CLASS'S CLEARANCE, and two nets the larger of their two, as KiCad has it. So the tables are made once
  for each clearance the plan's nets keep (`AT`: one on most boards, two where a class asks more): the board, the other
  nets' own copper and every route's ground, each as far as a net of that clearance has to stand off it. A net is searched on the
  tables of its own, and what is kept is judged as drawn at the clearance of the two. Read at the run's clearance alone, the via
  of a supply's pad stood at that from the signals, and a signal from the supply's pads, where the supply's class asks more;
  and the board, read at the largest, held every signal as far off every other pad. A net of such a class with no pour was left to
  the search: on a board with 87 of 88 nets in one no plan was made, and it has 164 vias with one for 227 without.
  SO IS A RULE BETWEEN KINDS OF COPPER (_Kinds): a `.kicad_dru` clearance rule may ask more of a via or of a pad and a track than
  of two tracks. The planned nets' own pads are painted at what it asks, a via's reach from a track and from a via is made of it,
  and two tracks keep their nets' clearance. A plan that painted the pads at the clearance alone laid tracks 0.14 mm from pads
  whose rule asks 0.2; and one that asked only whether any two items have to stand farther apart left every net out.
  AND A RULE'S WIDTH (at_rule_width): where a track_width minimum above the run's track binds the most of the nets on some layer
  routed, the plan is made at it, and the run draws each track as its layer asks. A net of a wider minimum is found at the
  plan's track with so much more clearance as it is wider (rule_width). Left out, a memory's hundred lines, whose class has a
  width of its own, were the search's, and the board was still open after an hour.
- A ROUTE runs from the largest piece of its net's copper to the net's other pieces, one leg after another: a leg
  from any point of the copper and of the legs before it to any point of the nearest piece left. A via of a leg before
  it is the net's copper on every layer, and no via of a later leg stands within the drill hole-to-hole floor of it:
  two vias of one net may touch, their drills may not (the base map holds the floor from every via and hole already
  on the board, the net's own included).
- THE ROUTES ARE NEGOTIATED: a route is priced for each cell it takes within a track pitch of another route (a via for
  the routes in its reach), and for each cell that was shared in a round before. A route is found again while it
  shares a cell. TO CROSS ANOTHER'S TRACK IS TO SHARE THE CELLS ROUND IT, no more: in the first round that costs half of
  what the way under it costs, two vias (CROSSING), so a route crosses where it likes and the rounds settle which of the two
  goes under. The price grows by a third from round to round (RISE), so two routes that each want the other's ground
  give way where it costs them least; the history sends them round ground that stays contested. So some nineteen routes of
  twenty come to stand on ground of their own, and the last are placed one at a time:
- WHO IS LEFT IS PLACED (place). The rounds move every route on shared ground at once, and the last dozen can go round and
  round: ten routes for forty rounds, a third of a plan's time. So the rounds end once a few of them found no fewer, and
  those left wait in a queue. The first is found on the ground as it stands; it may stand on another's at that one's price,
  lifts it, and the lifted one waits. A route's ground is dearer each time it has been placed. Who still needs another's
  ground after TURNS placings is left, and the others settle.
- WHERE A NET IS LEFT SO, THE ROUNDS GO ON from where they ended, with patience (STALL_ON, IDLE_ON), and who is left is placed once
  more: the better of the two stands. Of 90 nets of a board six had no whole route, then one; no other board pays for it. (Not in a pass
  that one at finer sizes follows.)
- EACH VIA OF A ROUTE PLACED HAS ITS OWN SIZE, the run's or the fab floor's (`small`), whichever is cheaper at its place --
  the floor's costs SMALL vias more -- and keeps the room of that size and no more. Held to the run's via, and the floor's
  given the run's room, six balls and three supply pins with one strip for their vias had no way beside one another; with
  thirty small ones among some ninety vias every route of that board was placed.
- WHAT IS KEPT stands as drawn: each route clear of every route kept before it at the track pitch, a via its reach
  from a track, two vias their spacing, and its own vias the drill hole-to-hole floor apart. Of the routes still on
  one another's ground after the rounds, as many as can stand together are kept; the rest, and any net with no way at
  all, are left to the router's search.

A route kept is routed by its plan: the run takes it at the net's turn in place of a search (single_ended_loop), so
it is committed, tidied, checked and written as any route the run found itself. The planned nets go first and are not
ripped for a net searched after them. A net with a plane (kicad_parser.plane_net_ids: a pour on an inner layer) is
planned pad by pad (THE SUPPLY PADS, below); one poured on the outer layers alone is a net of tracks. A net of a
width an impedance asks is not planned (the router lays it at its own size); nor is a net a
rule of the board keeps off a layer (net_keepouts.banned_layers)
or a keep-away rule prices (keep_away): the router's search holds the first by the net's own layer costs and prices
the second on its own cost map, and the plan has neither. Whatever is kept is asked the keep-outs once more AS DRAWN, the
board's and those that bind its net alone (check_drc.copper_keepout_gate, what the router's own ends are asked): a route with
a track or a via in one is left to the search, a supply pad's via to the plane step. The piece from a pad's middle to the
way's end, which the base map does not ask, is not drawn there where the way ends on the pad anyway (_idle_joints).

EVERY OTHER NET IS IN THE PLAN FROM ITS FIRST ROUND, a supply without a pour and a net of sixty pads as much as a signal.
Left out of it, such a net was the search's, after the planned routes: over the recorded chains of thirty boards the plan
laid 97 of a hundred signals and hardly one of those ended open, and nearly every net that did was one it did not hold,
its pad with room for a via when the run began and shut in by the run's own tracks when its turn came. What had kept
them out, and what does not any more:
- MANY PADS. A route taken up is found again whole, and a tree of sixty legs whole for one cell of one leg: a plan of
  111 nets took 494 s for 167 s with two such nets in it and lost six routes it had. A LEG IS WHAT GIVES WAY (negotiate,
  standing): the legs on shared ground are taken up and found again from the rest of the tree. A leg is asked for the
  MAX_PADS - 1 pieces nearest the tree, the next ones only where those have no way: asked for all sixty, its window was
  the whole net's box. And a tree whose first piece is walled in begins on the next.
- A WIDTH OF ITS OWN (--power-nets-widths; the ties of a poured net; a net class wider than the run's track). It is found at
  the run's track, so that it has a way wherever a track has one; a step where its width has no room -- nearer the walls, a
  planned net's copper or another route than that width keeps -- costs NECK more; and it is DRAWN at its width where it fits
  beside all the plan lays and narrower, down to the run's track, where not (draw_wide: rail_widths.widen_rails, the
  finishing step's own rule). Drawn at its width wherever it ran, one such net stood in 20 clearance violations. A width
  that is held from end to end is the router's (_held_wide).
- ...AND ITS ROOM IS HELD (room_of): the cells nearer its line than its width keeps, and the places of vias there, are as
  much dearer to every other net. Nothing told the others: they were laid a pitch from a supply's line, and over a
  corpus the supplies lost their width on two thirds more of their length than net by net. A designer draws the supplies
  first, and wide: so the trees among them are found before any other net, as if alone, and hold their room until their
  turn, when the legs that something stands on are found again; and at the end who still stands in such a room, and each
  supply something stands beside, is asked once more for ground no other holds (make_room).
- IT CAN BE KEPT IN PART, SO IT GIVES WAY FIRST (yields). A signal's leg lost is a signal lost; a tree's is one pad for the
  search. So a yielding net is not in the rounds: it is placed when no signal and no supply pad waits, its ground costs the
  others a fifth of a signal's, and it gives up only the legs another stands on. On equal terms one leg of a memory's
  supply cost four of its data lanes.
- ...BUT FOR A LEG THE BOARD DEPENDS ON (`firsts`, held_first: a capacitor and the pin it serves). A tree's legs were all one, so
  the few millimetres between the two went to the first signal that wanted them, and the capacitor joined its supply far round.
  Such a leg is found before any route, clear of the ones before it (hold_firsts); its ground costs every other net HOLD times a
  signal's for as long as the plan runs, and its own net nothing (own_free); and its net's route begins with it, as long as no
  other stands there (begins_with). It is held, not laid: a net with no other way crosses it.
- A ROUTE THAT REACHES SOME OF ITS NET'S PIECES is kept for those it reaches: laid as the net's copper before the run
  routes anything, the net then finished from it by the run's search at its turn -- first among the nets searched -- and
  held as the planned routes are (plan_run's `_planned_parts`).
KICAD_PLAN_MAX_PADS, for a step that runs the plan for its own ends, leaves the nets of more pads out.

A NET OR A SUPPLY PAD WITH NO WAY AT THE RUN'S VIA IS ASKED WITH THE FAB FLOOR'S (search_own, `small`): a ball whose one
place for a via lies between two lanes takes the smaller one and nothing larger. Read "no way", it was the later passes',
which found that place under the plan's own tracks. In the rounds only such a net has it, in the placing every one, where
it is cheaper; the run says so as for any narrowing. Not under a policy or a rule that forbids it.

THE SUPPLY PADS. A pad of a poured net that no via joins to a pour of its net, and that stands on no layer the net pours
on, needs one, and laid after the signals it stands where a signal ran: one of the two is given up. So such a pad's via is a
route of the plan too (plan_routes' `taps`), from the pad to a layer its net pours on within TAP_REACH, and a via and
a signal give way to one another before either is laid. (KICAD_PLAN_TAPS=0, for a step that runs the plan for its own
ends: the nets alone.) A PLANE CLOSED TO THE ROUTES (a layer cost below 0: the autorouter's first pass keeps the signals
off the ground planes) takes its own net's vias all the same (plan_routes' `shut`). Read as no layer at all, it left the
most numerous supply pads of a board to the plane step, after every signal, and most of the nets a planned pass left open
were that ground.

TAPS OF ONE NET ARE NO FOES (siblings): each is found with its net's other taps near it lifted, a step on their copper
costing KIN of a step and a via at theirs next to nothing, so two pins side by side share one way out and one via. Each on
ground of its own, two such pins ran two tracks a pitch apart round the corner of a part, across the one way out of the
signal pin between them. AND A PAD WITH NO PLACE FOR A VIA WITHIN TAP_REACH has a way further off (farther): to its net's pour
within WIN_MM, or to any copper of its net a via joins to it. A PIN BESIDE THE LARGE PAD OF ITS OWN PART (a thermal pad, of
the pin's net) may end on that as well (large_pads), and as a rule it does: a third of a millimetre of track in the place of
a via in a pin, beside the way out of the pin next to it. Of 1286 such pins on 171 boards the designers gave 9 a via in the
pin, the plan 310. A FINGER OF A CARD'S EDGE has its via straight ahead, in its own
column past its inner end (net_keepouts.derive_finger_bands: no via stands among the fingers).

THE PADS THE PLAN'S OWN ROUTES STRAND. A pad on a layer
its net pours on is left to that pour -- and the routes the plan lays across the pour part the pad's ground from the
rest. Measured: a pad in a row of a small part's pads, the pour reaching it by the strip along the row alone, and the
route from the next pad of the row laid along that strip. The plane step finds the pad on an island when every route
stands, takes routes up to give it a via, and a route taken up could not always be put back: the board shipped with a
signal open for a supply pad. So the plan judges its own routes after its rounds (cut_judge: the plane
step's own reading of the fill, made of the board with the plan's copper added, on the fill that is SURE to be made -- no
channel thinner than the fill's least width credited: the default reading credited a patch KiCad's own fill left out) and
the rounds run again from what it gives, a pass at a time:
     - an island of pads, with no via and no place left for one that keeps the spacing
       from every route, is given a via to another layer its net pours on, an inner one first; the routes give way to
       it. An island with such a place is the router's search's to join, as it is without the plan;
     - a via the plan gave a pad, which the plan's own routes then fenced off its pour -- a track either side of it
       on the pour's own layer, the strip between closed at both ends -- is found again outside them. Measured: the
       pad read as joined, so no step repaired it, and KiCad reported it open;
     - a pad of a net with ONE pour has no other layer to take a via to: it is given copper of its own layer, to the
       pour beyond the cut or to the other copper of its net. Measured: the pad the plane step most often gave a via
       by taking a signal up;
     - so is a pad WITH a via of its own, or a plated one, which a route has closed off from its pour: it stands in every
       pour of the net and is joined to none. It was passed over for joined, and shipped open;
     - a via may land on any piece of its net's pour that two or more of the net's pads stand over, not on the
       largest piece alone. Measured: a pour in two large pieces, the pads over the second with no via at all;
     - ...AND SUCH A PIECE IS ITSELF JOINED TO THE POUR'S MAIN BODY BY THE PLAN (piece_joins) -- a piece two or
       more pads stand over, the one this reading made the pour's own ground; a sliver round one pad's via is left
       as it was. A piece of a pour
       that is not its main body joins its pads to one another and to nothing else: read as the pour's own ground
       and no more, its join was no route of the plan -- the net is poured, so it is no net of the plan's, and its
       pads have their vias, so none is a pad with no via -- and it was left to the net's own search, asked after
       two hundred routes. A rail's piece under an array, two balls and a capacitor on it, then had its one corridor
       to the rest crossed by two signals the plan had laid, and the rail shipped open; on the plan's other grid the
       same two signals kept to their columns and the search got through. The join is a start as a pad's via is:
       from the copper of the net that stands in the piece (its vias and plated pads, read by the fill model; or
       the pads over it where none does yet) to the main body of one of the net's pours, within TAP_REACH and the
       piece's own gap to it, or to copper of the net that stands in a main body -- negotiated with the signals,
       and kept or left to the plane step as a via is. Named 'NET at PART.PAD piece'. Several pieces of one net are
       joined one after another, the nearest first, each to the main body or to a piece joined before it.
A run whose nets ALL have a pour (the supplies of a finished board, laid again into their areas) is planned for its pads'
copper alone.
KICAD_PLAN_TAPS_PADS="PART.PAD, ..." names pads outright: each has its copper from the plan's first round. It is
what a second run of the same step is given for the pads the first left stranded after ALL its routes -- the
search's too, and the repairs', which a plan cannot foresee (the chain does it: autoroute.feed_back).
"""
import copy
import functools
import math
import heapq
import itertools
import os
import time
import collections
import contextlib
import types

import numpy as np
from freed_memory import give_back

import env_knobs
from kicad_dru import pad_kind
from progress_stages import loops, tick, ticking, upto
from routing_defaults import OVERLAID_PAD_COST, PLAN_ENDED, PLAN_OVER

SQ2 = math.sqrt(2.0)
INF = float('inf')
ROUNDS = 60
STALL = 3              # ...and end sooner where this many found no fewer routes on shared ground: who is left is placed
STALL_ON = 30          # ...so many where the placing left a net in others' way, and the rounds go on from where they ended
IDLE_ON = 0.6          # ...or, if that is sooner, so much of the work of all rounds before (the routes found) with none better
STALL_LATE = 8         # ...and a pass after the first (the supply pads' vias found again, the routes give way to
                       # them) where this many found no fewer routes on shared ground than the pass before left
# What a route pays for standing on another's ground, by what it takes to part the two (the module's text):
SQUEEZE = 5            # a via among another route's tracks costs 1/SQUEEZE of a via for each such route
CROSSING = 0.5         # the way across another route's track costs, in the first round, so much of the way under it, two vias.
                       # Above 1 no route crosses another, not even for a round, so no round asks which of the two goes
                       # under: it is the one found later. (A step onto another's line cost 600 steps a cell: over a quarter
                       # more signal vias on 24 boards, the nets between two parts diving under one another in a row.) Far
                       # below 1 the rounds only get longer: at a twelfth two thirds more search, for ways 1 % cheaper
RISE = 1.3             # ...and each round so much of the round before
PLACE = 10.0           # ...and in the placing a step on another route's ground costs this many steps more, times how often
                       # that route has been placed: a crossing about as much as a way 3 mm longer
TURNS = 10             # a supply's route placed this often in a pass, a signal's twice this, that still needs another's ground is left
LANE = 10              # ground of a LANE (copper laid before, which gives way only if laid again) costs LANE times a route's
CROSS = 600            # ...and a step onto its line so many cells within its pitch: nothing crosses what does not move
KEPT = set()           # the names of the nets the run routed by its plan: no lap of it rips one (a top-level
                       # batch_route empties it as it starts: the GUI runs every step in one process)
TAP_REACH = 1.0        # (mm) how far from its pad a supply pad's via may stand
LARGE = 4.0            # a pad this many times a pin's area is a large one beside it (large_pads)...
TIE_MM = 2.0           # ...(mm) and a way to it longer than this is none: a pin's ground by a thin track round a corner is worse than a via
JOIN_MM = 2.0          # (mm) two pads of a net left to the search this near on one layer: a join the plan keeps clear
MAX_PADS = 6           # a tree of more pads gives way first, and a leg of it is asked for this many less one at a time
CUT_PASSES = 4         # the most passes that give a via to the supply pads the routes cut off their pour
WALL = 1.0e6           # another route's ground, priced for a search asked for a way that keeps off every route
NOTHING = np.zeros(0, dtype=np.int32)      # what a route reaches, by kind, is the sorted cells of an array (stamp): here none


def _sorted_cells(cells):
    """a set of cells as a sorted array: as one of Python's numbers a cell took a hundred bytes, and the places the vias of a large board's supply pads may stand
    at were half a gigabyte"""
    out = np.fromiter(cells, dtype=np.int32, count=len(cells))
    out.sort()
    return out


def _each_once(cells):
    """the array `cells` sorted, each of them once. (In place: np.unique took twice as long and three times the room)"""
    cells.sort()
    return cells[np.append(True, cells[1:] != cells[:-1])] if len(cells) else cells


def _joined_cells(some):
    """the cells of several such arrays, each once"""
    return some[0] if len(some) == 1 else _each_once(np.concatenate(some)) if some else NOTHING


def among(cells, its):
    """of each of `cells` (an array), whether it is one of the sorted `its`"""
    if not len(its):
        return np.zeros(len(cells), dtype=bool)
    return its[np.minimum(np.searchsorted(its, cells), len(its) - 1)] == cells


def _holds(cells, u):
    """whether the cell `u` is among those of a set, or of a sorted array"""
    if isinstance(cells, np.ndarray):
        k = int(np.searchsorted(cells, u))
        return k < len(cells) and int(cells[k]) == u
    return u in cells
SHUT = 100.0           # a step along a plane no route may take, of its own net's vias alone, costs so many steps
HOLD = 4               # the ground of a leg that stands first (held_first) costs every other net so many times what a signal's does:
                       # to cross it is dearer from the first round on than to go under it
KIN = 0.1              # a step on the copper of its own net's other tap costs a supply pad's way so much of a step
SMALL = 1.0            # a via at a place the run's own via does not fit costs so much of a via more
NECK = 3.0             # a step where a net of a width of its own has no room for it costs so much of a step more, and so does
                       # any other net's step in the room such a net's route has (its via there as much as the stretch
                       # that loses its width by it): a tight spot of a third of a millimetre is drawn narrow a
                       # millimetre either side of it (rail_widths: no wide island), so a way round it is worth more than
                       # the spot is long. At 1 half as much again stayed narrow; at 8 more than at 3: so much of the
                       # ground is dear that the ways go where they can
WIN_MM = 5.0           # (mm) a search's window: the box of its targets and of the net's copper within this of the
                       # nearest to them, this much wider each side...
WIN_SPAN = 0.5         # ...or this share of the box's longer side, the larger -- and one more of it for each two
                       # rounds a route has stood on shared ground (WIN_GROW): a way round is within reach of a
                       # route the rounds cannot settle, a route they settle is searched near its own
WIN_GROW = 2
WIN_MAX = 4            # ...up to this many times the first margin


def under_disc(rows, cols, disc, W, H):
    """The cells under a DISC, (columns, rows) off its middle, round each of the cells at ROWS and COLS, sorted and each once, as row * W +
    column; a row of the board's is one of H, the layers one after the other, and no cell lies beyond its layer's rim. Taken by the disc's
    rows, each one run of cells, and the runs that meet put together: with every cell of every disc written out, a supply's way of ten
    thousand cells at a width of some millimetres took 14 GB."""
    if not len(rows):
        return np.zeros(0, dtype=np.int64)
    dy = np.unique(disc[:, 1])
    half = np.asarray([disc[disc[:, 1] == q, 0].max() for q in dy.tolist()])
    y, a, b = rows[:, None] + dy[None, :], cols[:, None] - half[None, :], cols[:, None] + half[None, :]
    on = (y // H == rows[:, None] // H) & (b >= 0) & (a < W)
    first, past = y[on] * (W + 1) + np.maximum(a[on], 0), y[on] * (W + 1) + np.minimum(b[on], W - 1) + 1
    order = np.argsort(first, kind='stable')
    first, past = first[order], np.maximum.accumulate(past[order])
    new = np.flatnonzero(np.concatenate(([True], first[1:] > past[:-1])))
    first, past = first[new], past[np.append(new[1:] - 1, len(past) - 1)]
    long = past - first
    cells = np.repeat(first - (np.cumsum(long) - long), long) + np.arange(int(long.sum()))
    return cells // (W + 1) * W + cells % (W + 1)


def _on(layers_of, name):
    return name in layers_of or '*.Cu' in layers_of


def _reach(r, h, steps=True):
    """THE CELLS {(di, dj)} ROUND A PLACE THAT KEEP LESS THAN `r` (mm) FROM IT, on a grid of `h`: those nearer, and with `steps`
    those between which a diagonal step passes nearer -- two cells just past the reach, the line from one to the other
    inside it. A via's reach of 7.80 cells has such a pair at 7.81: the routes stood clear of one another cell by cell, and of
    a board's 110 planned nets 34 fell when they were judged as drawn, each a micrometre too near a via."""
    k = int(r / h) + 2
    far = lambda i, j: math.hypot(i, j) * h >= r - 1e-9                                                     # noqa: E731
    all_ = [(i, j) for i in range(-k, k + 1) for j in range(-k, k + 1)]
    out = {c for c in all_ if not far(*c)}
    for i, j in all_ if steps else ():
        for a in (1, -1):
            # (the foot of the perpendicular on the step (i, j) - (i + a, j + 1) lies between its ends, and how far it is)
            if far(i, j) and far(i + a, j + 1) and 0 < -(i * a + j) < 2 and abs(i - a * j) / SQ2 * h < r - 1e-6:
                out |= {(i, j), (i + a, j + 1)}
    return out


def _both(a, b):
    """two tables of the nets' reaches as one: 0 where neither has any, a net's id where it alone has, -1 where two have. The table `a` is that one from then on"""
    a = a.astype(np.promote_types(a.dtype, b.dtype), copy=False)
    free = a == 0
    a[~free & (b != 0) & (a != b)] = -1
    np.copyto(a, b, where=free)
    return a


def _least(a):
    """the table `a` in the least numbers that hold its values, storage of its own"""
    return a.astype(np.int16 if not a.size or a.min() >= -32768 and a.max() <= 32767 else np.int32)


class _Regions:
    """THE BOARD'S RULE REGIONS ON THE PLAN'S GRID (the module's text): a `.kicad_dru` clearance or track_width rule
    scoped by a rule area or by a part's courtyard (area_clearance), where it sets a clearance above the run's or a
    track_width minimum above the run's track. `cls` [nL, H, W]: a cell's CLASS -- 0 outside every such region, else
    the index in `c` (clearance) and `w` (the width a track is drawn at) of the values held there: in the region and
    within its ring, where the run's own search holds every stamp at the region's values. `vcls` [H, W]: a via
    place's, the largest over the layers (a via stands on each). Two pieces of copper keep the larger of their two
    classes' clearances, each at its own class's width: `tt` two tracks' centres, `vt` a via's (class first) and a
    track's, `vv` two vias', these no less than a rule between kinds of copper asks (`kinds`, _Kinds). Class 0 pairs are
    the run's own pitch and reaches, to the bit."""

    def __init__(self, c, w, cls, vcls, via, vv_floor, start, kinds=None, off=0.0):
        # (`off`: how far a hole_clearance rule holds a track off a via's centre, _hole_reach)
        self.c, self.w, self.cls, self.vcls = c, w, cls, vcls
        self.via, self.vv_floor, self.start, self.kinds, self.off = via, vv_floor, start, kinds, off
        self.k_vt, self.k_vv = (kinds.vt, kinds.vv) if kinds is not None else (0.0, 0.0)
        self.K = len(c)
        self.flat = cls.reshape(-1)
        self.vflat = vcls.reshape(-1)

    def at(self, c, win=None):
        """the regions as two nets read them that keep the clearance `c` outside: none asks less inside. `win`: over a window of the
        cells (its first column and row, and how many)"""
        i, j, w, h = win or (0, 0, *self.cls.shape[:0:-1])
        return _Regions([max(v, c) for v in self.c], self.w, self.cls[:, j:j + h, i:i + w], self.vcls[j:j + h, i:i + w], self.via,
                        self.vv_floor, self.start, self.kinds, self.off)

    def tt(self, a, b):
        if a == 0 and b == 0:
            return self.w[0] + self.c[0]
        return max(self.c[a], self.c[b]) + (self.w[a] + self.w[b]) / 2.0

    def vt(self, a, b):
        cc = self.c[0] if a == 0 and b == 0 else max(self.c[a], self.c[b])
        return max(self.via / 2.0 + max(cc, self.k_vt), self.off) + self.w[b] / 2.0

    def vv(self, a, b):
        cc = self.c[0] if a == 0 and b == 0 else max(self.c[a], self.c[b])
        r = max(self.via + max(cc, self.k_vv), self.vv_floor)
        if self.start:
            r = max(r, 2 * max(self.via / 2.0 + max(cc, self.k_vt), self.off) + max(self.w[a], self.w[b]))
        return r

    def widest(self):
        ks = range(self.K)
        return max(max(self.tt(a, b), self.vt(a, b), self.vv(a, b)) for a in ks for b in ks)

    def rings(self, fn, base, h, W, steps=True):
        """{a: [(b, the offsets past `base` and inside fn(a, b))]}: what a pair of classes (a, b) reaches past the
        plain reach `base`, as flat cell offsets (_reach)"""
        out = {}
        for a in range(self.K):
            rows = []
            for b in range(self.K):
                r = fn(a, b)
                if r <= base + 1e-12:
                    continue
                offs = [dj * W + di for di, dj in _reach(r, h, steps) - _reach(base, h, steps)]
                if offs:
                    rows.append((b, np.asarray(offs, dtype=np.int64)))
            out[a] = rows
        return out

    def of_points(self, li, pts, h, I0, J0):
        """the strictest class the points `pts` [(x, y)] stand in on layer `li`"""
        nH, nW = self.cls.shape[1:]
        k = 0
        for x, y in pts:
            i, j = int(round(x / h)) - I0, int(round(y / h)) - J0
            if 0 <= i < nW and 0 <= j < nH and self.cls[li, j, i] > k:
                k = int(self.cls[li, j, i])
        return k


def _plan_regions(config, layers, track, clearance, via, h, I0, J0, W, H, start=False, kinds=None):
    """the run's rule regions as the plan reads them (_Regions), or None where no region sets a clearance above
    `clearance` or a track_width minimum above `track` on a layer of `layers` -- the plan as it is without one"""
    area = getattr(config, 'area_clearance', None)
    # (...and a LAYER of a clearance of its own above the run's is such a region from edge to edge)
    ruled = getattr(config, 'layer_clearances', None) or {}
    rows = [((ruled[name], track), [li], None) for li, name in enumerate(layers) if ruled.get(name, 0.0) > clearance + 1e-9]
    for r in area.regions if area is not None else ():
        if r.ring <= 0:
            continue
        c = r.value if r.value is not None and r.value > clearance + 1e-9 else clearance
        m = getattr(r, 'min_width', None)
        w = m if m is not None and m > track + 1e-9 else track
        on = [li for li, name in enumerate(layers) if name in r.layers]
        if (c, w) != (clearance, track) and on:
            rows.append(((c, w), on, r))
    if not rows:
        return None
    import shapely
    vals = [(clearance, track)] + sorted({v for v, _on, _r in rows})
    cls = np.zeros((len(layers), H, W), dtype=np.int8)
    X = (np.arange(W) + I0) * h
    Y = (np.arange(H) + J0) * h
    for v, on, r in sorted(rows, key=lambda t: t[0]):
        k = vals.index(v)
        if r is None:
            cls[on] = np.maximum(cls[on], k)
            continue
        zone = r.polygon.buffer(r.ring)
        x0, y0, x1, y1 = zone.bounds
        a0, a1 = max(int(math.floor(x0 / h)) - I0, 0), min(int(math.ceil(x1 / h)) - I0, W - 1)
        b0, b1 = max(int(math.floor(y0 / h)) - J0, 0), min(int(math.ceil(y1 / h)) - J0, H - 1)
        if a0 > a1 or b0 > b1:
            continue
        gx, gy = np.meshgrid(X[a0:a1 + 1], Y[b0:b1 + 1])
        inside = shapely.contains_xy(zone, gx, gy)
        for li in on:
            sub = cls[li, b0:b1 + 1, a0:a1 + 1]
            sub[inside & (sub < k)] = k
    if not cls.any():
        return None
    drill = getattr(config, 'via_drill', 0.0) or 0.0
    vv_floor = max(drill + (getattr(config, 'hole_to_hole_clearance', 0.0) or 0.0), _hole_reach(config, drill, 'via') + via / 2.0)
    return _Regions([v[0] for v in vals], [v[1] for v in vals], cls, cls.max(axis=0), via, vv_floor, start, kinds,
                    _hole_reach(config, drill))


class _Kinds:
    """WHAT THE BOARD ASKS BETWEEN TWO KINDS OF COPPER (the module's text): a `.kicad_dru` clearance rule may ask more of a
    via, or of a pad, and a track than two tracks keep -- in the rules file most used for one fab 0.2 mm where two tracks
    keep 0.127. `tt`: the most a rule asks of two tracks of two of the nets `nids`, `vt` of a via and a track, `vv` of two
    vias, 0.0 where the clearances the two nets keep are enough (`keep` {net id: that clearance}); `pad`: what a pad keeps."""

    def __init__(self, asks, nids, keep):
        self.asks, self.keep, self.rules, self.memo = asks, keep, asks.cfg.scoped_clearance, {}
        alike = collections.defaultdict(list)
        for nid in sorted(nids):
            alike[asks.group_key(nid)].append(nid)
        self.reps = [nid for its in alike.values() for nid in its[:2]]
        self.tt, self.vt, self.vv = (max(v) for v in zip((0.0,) * 3, *itertools.starmap(
            self.past, itertools.combinations(self.reps, 2))))

    def ask(self, a, b, kinds, c, layers=None):
        """the clearance items of the two `kinds` of the nets `a` and `b` keep, by a rule where one binds them, else `c`"""
        on = layers or (None, *sorted(self.rules.layered_layers))
        return max(self.rules.pair(a, b, kinds[:1], kinds[1:], c, layer=L) for L in on)

    def past(self, a, b):
        """what a rule asks of two tracks of the two nets, of a via and a track, and of two vias; 0.0 where it is no more than
        they keep, or for two tracks their layer's own clearance (_plan_regions)"""
        c, cfg = max(self.keep(a), self.keep(b)), self.asks.cfg
        ruled = getattr(cfg, 'layer_clearances', None) or {}
        got = [max((v for L in cfg.layers for v in (self.asks(a, b, L, base=cfg.clearance, kind='track'),)
                    if v > ruled.get(L, 0.0) + 1e-9), default=c)]
        got += [self.ask(a, b, kinds, c) if self.rules is not None else c for kinds in (('via', 'track'), ('via', 'via'))]
        return tuple(v if v > c + 1e-9 else 0.0 for v in got)

    def pad(self, p, layer, clearance, via_mover):
        """the clearance another planned net's track, or its via, keeps from the pad `p` on `layer`: `clearance` at least"""
        kind = ('pad', pad_kind(p))
        key = (self.asks.group_key(p.net_id), kind, layer, clearance, via_mover)
        if key not in self.memo:
            self.memo[key] = max([clearance] + [self.ask(p.net_id, n, (kind, 'via' if via_mover else 'track'), clearance, (layer,))
                                                for n in self.reps if n != p.net_id and self.rules is not None])
        return self.memo[key]


def _kinds(config, pcb, nids, net_clearances=None):
    """_Kinds of the nets `nids`, or None on a board with no clearance rule between nets or kinds"""
    from kicad_dru import PairRuleVerdicts
    asks = PairRuleVerdicts(config, pcb)
    return _Kinds(asks, nids, lambda nid: own_clearance(config, nid, net_clearances)) if asks.live else None


def _paint(pcb, nets, layers, track, clearance, h, I0, J0, W, H, pads_only=False, axis_steps=False, rg=None,
           via_mover=False, art=False, openings=True, holes=None, kinds=None, drill=0.0):
    """The copper of the nets `nets` on a grid (cell (i, j) of the window at ((I0 + i) h, (J0 + j) h)), each piece at
    the reach a track's centre keeps from it, per layer of `layers`: 0 free, a net's id (its own copper's reach
    alone), -1 two nets' reaches. A cell at EXACTLY the reach is free (the module's text: one reading): every reach
    is compared a nanometre short, as the base map's capsules are (routing_utils.GRID_TIE_EPS), so the cell is free
    wherever on the board it stands, not by how its centre's coordinate happens to round.
    `axis_steps` (a table a track's steps are taken on): a piece's reach also takes both ends of an axis step that
    passes inside it between two centres it leaves free -- round a via, a track's end or a pad's corner off the grid
    (routing_utils.axis_gap_cells), as the base map's are (plan_base).
    `rg` (_Regions: the board's rule regions): a piece that stands in a region, and a cell that does, keep the
    region's clearance from one another, the cell's track at the width it is drawn at there (`via_mover`: the reach
    is a via's centre's, which is drawn at one size everywhere) -- each piece painted at the plain reach, then at the
    wider one over the cells of each class that asks more of it.
    `via_mover`: a via stands in every layer, so copper on a layer the run does not route is painted too, on the first.
    A DRAWN AREA IS COPPER INSIDE (check_drc.filled_graphic_shapes): its outline's strokes keep their reach as tracks do,
    and every cell within it is the net's, as the base map holds it for a net not planned. Painted by its outline alone, a
    supply's drawn area was open ground to every other planned net, and one laid a via in it. `art`, with `pads_only`:
    the drawn copper too, which no route moves.
    A PAD'S MASK OPENING on an outer layer is kept off as its clearance is, the larger of the two (mask_openings);
    not with `openings` False: a question of what TOUCHES a pad, no distance between two nets. A HOLE keeps other nets'
    copper as far off as a hole_clearance rule of the board says (`holes`: config.hole_rules), where its ring and the
    clearance stand nearer -- a pad's or a via's hole, and the mover's own (`drill`: a via's) from the copper here; and a pad, a
    via or a track as far as a rule between kinds of copper does (`kinds`: _Kinds)."""
    from kicad_parser import pad_drill_capsule
    from mask_openings import keep as mask_keep
    from routing_utils import GRID_TIE_EPS, axis_gap_cells
    nL = len(layers)
    G = lambda v: int(round(v / h))  # noqa: E731
    own = np.zeros((nL, H, W), dtype=np.int16 if max(nets, default=0) < 32768 else np.int32)
    r_t = clearance + track / 2.0
    # (from a track and from a via: a track's own clearance, or what a rule asks where a via is one of the two)
    c_t, c_v = (clearance, clearance) if kinds is None else (max(clearance, kinds.vt), max(clearance, kinds.vv)) if via_mover \
        else (clearance, max(clearance, kinds.vt))

    def rims(held, far):
        """[(how far from a piece's edge a mover's centre stays, the clearance that holds)]: by the clearance `held`, and where
        its own hole has to stay farther, by the rule's `far`"""
        out = [(held + track / 2.0, held)]
        if far is not None and drill / 2.0 + far > out[0][0] + 1e-9:
            out.append((drill / 2.0 + far, math.inf))
        return out
    mover = holes if holes is not None and drill and via_mover and openings else None
    by_track = mover.new_via_value('track') if mover is not None else None

    def mark(li, a0, b0, a1, b1, fn, nid, only=None):
        a0, b0, a1, b1 = max(a0, 0), max(b0, 0), min(a1, W - 1), min(b1, H - 1)
        if a0 > a1 or b0 > b1:
            return
        X = (np.arange(a0, a1 + 1) + I0) * h
        Y = (np.arange(b0, b1 + 1) + J0) * h
        m = fn(X[None, :], Y[:, None])
        if only is not None:
            m = m & (rg.cls[li, b0:b1 + 1, a0:a1 + 1] == only)
        sub = own[li, b0:b1 + 1, a0:a1 + 1]
        sub[m] = np.where(sub == 0, nid, np.where(sub == nid, nid, -1))[m]

    def win(x0, y0, x1, y1, r):
        return G(x0 - r) - I0 - 1, G(y0 - r) - J0 - 1, G(x1 + r) - I0 + 1, G(y1 + r) - J0 + 1

    def gaps(li, points, r, fn, nid, only=None):
        # both ends of an axis step the reach `fn` (its round parts' centres `points`) leaves free at its ends and
        # takes between them, marked as the reach is
        if not axis_steps:
            return
        cells = axis_gap_cells(points, r, h, lambda gx, gy: ~fn(gx * h, gy * h))
        if not len(cells):
            return
        i, j = cells[:, 0] - I0, cells[:, 1] - J0
        ok = (i >= 0) & (i < W) & (j >= 0) & (j < H)
        i, j = i[ok], j[ok]
        if only is not None:
            ok = rg.cls[li, j, i] == only
            i, j = i[ok], j[ok]
        cur = own[li, j, i]
        own[li, j, i] = np.where(cur == 0, nid, np.where(cur == nid, nid, -1))

    def reaches(li, pts, r, held):
        """[(the reach, the cells' class it is painted over -- None: every cell)] of a piece whose plain reach is
        `r`, the clearance it holds `held` and its copper's points `pts`"""
        if rg is None:
            return ((r, None),)
        a = rg.of_points(li, pts, h, I0, J0)
        out, base = [], r
        if a:
            # (a piece in a region: every track's centre keeps the region's clearance from it)
            base = r + max(rg.c[a] - held, 0.0)
        out.append((base, None))
        for b in range(1, rg.K):
            rb = r + max(rg.c[a] - held, rg.c[b] - held, 0.0) + (0.0 if via_mover else (rg.w[b] - track) / 2.0)
            if rb > base + 1e-12:
                out.append((rb, b))
        return out

    def disc(li, x, y, r, nid, held=None):
        for r_, only in reaches(li, [(x, y)], r, clearance if held is None else held):
            r2 = (r_ - GRID_TIE_EPS) ** 2
            fn = lambda X, Y, r2=r2: (X - x) ** 2 + (Y - y) ** 2 < r2  # noqa: E731
            mark(li, *win(x, y, x, y, r_), fn, nid, only)
            gaps(li, [(x, y)], r_, fn, nid, only)

    def capsule(li, x1, y1, x2, y2, r, nid, held=None):
        vx, vy = x2 - x1, y2 - y1
        L2 = vx * vx + vy * vy
        n_ = max(1, int(math.sqrt(L2) / h * 2)) if rg is not None else 1
        pts = [(x1 + vx * t / n_, y1 + vy * t / n_) for t in range(n_ + 1)]
        for r_, only in reaches(li, pts, r, clearance if held is None else held):
            r2 = (r_ - GRID_TIE_EPS) ** 2

            def fn(X, Y, r2=r2):
                u = np.clip(((X - x1) * vx + (Y - y1) * vy) / L2, 0.0, 1.0) if L2 > 0 else 0.0
                return (X - x1 - u * vx) ** 2 + (Y - y1 - u * vy) ** 2 < r2
            mark(li, *win(min(x1, x2), min(y1, y2), max(x1, x2), max(y1, y2), r_), fn, nid, only)
            gaps(li, [(x1, y1), (x2, y2)], r_, fn, nid, only)

    def rect(li, x, y, sx, sy, rot, r, nid, held=None):
        c, s = math.cos(math.radians(rot)), math.sin(math.radians(rot))
        R = math.hypot(sx, sy) / 2
        corners = [(x + a * c - b * s, y + a * s + b * c) for a in (-sx / 2, sx / 2) for b in (-sy / 2, sy / 2)]
        for r_, only in reaches(li, [(x, y)] + corners, r, clearance if held is None else held):
            r2 = (r_ - GRID_TIE_EPS) ** 2

            def fn(X, Y, r2=r2):
                u, v = (X - x) * c + (Y - y) * s, -(X - x) * s + (Y - y) * c
                return np.maximum(np.abs(u) - sx / 2, 0.0) ** 2 + np.maximum(np.abs(v) - sy / 2, 0.0) ** 2 < r2
            mark(li, *win(x - R, y - R, x + R, y + R, r_), fn, nid, only)
            gaps(li, corners, r_, fn, nid, only)

    def outline(li, ring, r, nid, held=None):
        """A PAD DRAWN AS A SHAPE OF ITS OWN: its copper and its reach round it, as the base map holds it for a net not planned
        (obstacle_map). As the box round it, a ground pad drawn as a frame round the whole board closed the face to every net."""
        from obstacle_map import _rasterize_polygon_box, polygon_pad_track_mask
        from routing_config import GridCoord
        for r_, only in reaches(li, ring, r, clearance if held is None else held):
            if axis_steps:
                got = polygon_pad_track_mask(ring, GridCoord(h), r_, h / 2.0)
            else:
                gx, gy, nx, _ny, inside, off = _rasterize_polygon_box(ring, GridCoord(h), r_)
                got = None if inside is None else (gx, gy, nx, inside | (off <= r_ - GRID_TIE_EPS))
            if got is None:
                continue
            gx, gy, nx, m = got
            m = m.reshape(-1, nx)
            a0, b0, a1, b1 = max(gx - I0, 0), max(gy - J0, 0), min(gx - I0 + nx, W), min(gy - J0 + len(m), H)
            if a0 >= a1 or b0 >= b1:
                continue
            m = m[b0 + J0 - gy:b1 + J0 - gy, a0 + I0 - gx:a1 + I0 - gx]
            if only is not None:
                m = m & (rg.cls[li, b0:b1, a0:a1] == only)
            sub = own[li, b0:b1, a0:a1]
            sub[m] = np.where((sub == 0) | (sub == nid), nid, -1)[m]

    # (a layer's index in the tables; for a via, a copper layer the run does not route is the first's)
    rest = [L for L in getattr(getattr(pcb, 'board_info', None), 'copper_layers', None) or () if L not in layers] if via_mover else []
    index = {**{L: 0 for L in rest}, **{L: li for li, L in enumerate(layers)}}
    wx0, wy0, wx1, wy1 = I0 * h, J0 * h, (I0 + W) * h, (J0 + H) * h
    near = lambda x, y, r: wx0 - r <= x <= wx1 + r and wy0 - r <= y <= wy1 + r  # noqa: E731
    for nid in nets:
        net = pcb.nets.get(nid)
        for p in (net.pads if net is not None else ()):
            if p.pad_type == 'np_thru_hole' or not near(p.global_x, p.global_y, max(p.size_x, p.size_y) + 1.0):
                continue
            own_, asks = max(clearance, getattr(p, 'local_clearance', 0.0) or 0.0), {}
            for L, li in index.items():
                if _on(p.layers, L):
                    asks[li] = max(asks.get(li, own_), mask_keep(p, L) if openings else 0.0)
                    if kinds is not None and openings and not getattr(p, 'local_clearance', 0.0):
                        asks[li] = max(asks[li], kinds.pad(p, L, clearance, via_mover))
            far = mover.pad_copper_value(p) if mover is not None else None
            for li, (r, held) in [(li, it) for li in sorted(asks) for it in rims(asks[li], far)]:
                if getattr(p, 'polygons', None):
                    for ring in p.polygons:
                        outline(li, ring, r, nid, held)
                elif p.shape == 'circle':
                    disc(li, p.global_x, p.global_y, p.size_x / 2 + r, nid, held)
                elif p.shape == 'oval':
                    # (its long axis turned by the pad's own tilt, as `rect` turns a rect's: an oval laid flat
                    # whatever its tilt left the ends of a tilted one open, and a route of the plan ran inside its
                    # clearance)
                    rot = math.radians(getattr(p, 'rect_rotation', 0.0) or 0.0)
                    c_, s_ = math.cos(rot), math.sin(rot)
                    d = (p.size_x - p.size_y) / 2
                    ax, ay = (d * c_, d * s_) if d >= 0 else (d * s_, -d * c_)
                    capsule(li, p.global_x - ax, p.global_y - ay, p.global_x + ax, p.global_y + ay,
                            min(p.size_x, p.size_y) / 2 + r, nid, held)
                else:
                    rect(li, p.global_x, p.global_y, p.size_x, p.size_y, getattr(p, 'rect_rotation', 0.0) or 0.0, r,
                         nid, held)
            for L, li in index.items() if holes is not None and openings and p.drill else ():
                far = holes.pad_value(p, L, 'via' if via_mover else 'track')
                if far is not None:
                    a_, b_, r_h = pad_drill_capsule(p)
                    capsule(li, *a_, *b_, r_h + far + track / 2.0, nid, math.inf)
    if pads_only and not art:
        return own
    drawn = [s for s in pcb.segments if s.net_id in nets and s.layer in index and getattr(s, 'graphic', False)]
    for s in drawn if pads_only else [s for s in pcb.segments if s.net_id in nets and s.layer in index]:
        if near(s.start_x, s.start_y, 1.0) or near(s.end_x, s.end_y, 1.0):
            for r, held in rims(clearance if getattr(s, 'graphic', False) else c_t, by_track):
                capsule(index[s.layer], s.start_x, s.start_y, s.end_x, s.end_y, s.width / 2 + r, s.net_id, held)
    if drawn:
        from check_drc import filled_graphic_shapes
        from obstacle_map import filled_graphic_interior_runs
        from routing_config import GridCoord
        for sh in filled_graphic_shapes(pcb, drawn):
            for i, j0, j1 in filled_graphic_interior_runs(pcb, GridCoord(h), sh).tolist():
                j0, j1 = max(j0 - J0, 0), min(j1 - J0, H - 1)
                if 0 <= i - I0 < W and j0 <= j1:
                    sub = own[index[sh.layer], j0:j1 + 1, i - I0]
                    sub[:] = np.where((sub == 0) | (sub == sh.net_id), sh.net_id, -1)
    if pads_only:
        return own
    for v in pcb.vias:
        if v.net_id in nets and near(v.x, v.y, 1.0):
            for li in range(nL):
                far = holes.via_value(v, layers[li], 'via' if via_mover else 'track') if holes is not None else None
                for r, held in rims(c_v, mover.via_copper_value(v) if mover is not None else None):
                    disc(li, v.x, v.y, v.size / 2 + r, v.net_id, held)
                if far is not None:
                    disc(li, v.x, v.y, (v.drill or 0.0) / 2 + far + track / 2.0, v.net_id, math.inf)
    return own


def _base_blocked(base, layers_on, nL, I0, J0, W, H):
    """the run's base obstacle map read into arrays over a window: (track cells blocked per layer [nL, H, W] -- a
    layer not routed on all blocked --, via cells blocked [H, W])"""
    blk = np.ones((nL, H, W), dtype=bool)
    for li in layers_on:
        blk[li] = base.blocked_window(I0, J0, W, H, li)
    return blk, base.blocked_window(I0, J0, W, H)


def _tie_ground(base, pcb, own, blk, routable, h, I0, J0, parts=None):
    """THE GROUND ROUND THE NET TIES (the module's text): {a cell (layer, row, column) of the table `own`: the net it is open to} of the
    cells the map `base` closes (`blk`) for a tie's bridge alone -- open once the router's own lift takes that off for a net the tie
    joins --, in reach of no other net's copper, each to the net of the tie's nearest pad. Looked for within TAP_REACH of the pads.
    `parts`: the footprints asked (None: every one)"""
    from check_drc import point_to_pad_distance
    from routing_context import ensure_own_pad_lift, release_own_pad_lift
    out, (_nL, H, W) = {}, own.shape
    for fp in pcb.footprints.values() if parts is None else parts:
        pads = [q for q in fp.pads if any(q.pad_number in group for group in fp.net_tie_groups)]
        for q in pads:
            lifted = ensure_own_pad_lift(base, pcb, q.net_id)
            r = max(q.size_x, q.size_y) / 2 + TAP_REACH
            for gx, gy in itertools.product(*(range(int((c - r) / h), int((c + r) / h) + 2) for c in (q.global_x, q.global_y))):
                for u in ((li, gy - J0, gx - I0) for li in routable if 0 <= gx - I0 < W and 0 <= gy - J0 < H):
                    if blk[u] and own[u] in (0, q.net_id) and not base.is_blocked(gx, gy, u[0]) \
                            and min(pads, key=lambda p: point_to_pad_distance(gx * h, gy * h, p)) is q:
                        out[u] = q.net_id
            release_own_pad_lift(base, q.net_id, lifted)
    return out


def net_pieces(pcb, nid, layers, tracks, vias):
    """THE PIECES OF THE NET `nid`, AS THE GRADE COUNTS THEM (check_connected, no pour read): [(its pads, the points of
    its copper {((x, y), index in `layers`)}), ...] in the order of the pads; copper with no pad on it is none. `tracks`
    (its drawn copper too) and `vias`: the net's.

    What the grade calls joined, the plan has nothing to join: pads whose copper meets -- the barrels in an exposed
    pad, the ring of them in a mounting pad --, a track that ends on another's body, a hair from its end or beside a
    via's centre. Read by the ends that coincide alone, each barrel of a ring was a piece, and the plan joined them
    round the hole with a track on the pad; a net its pair had joined got a second track beside the first.

    A held line by which a chip senses the net (sense_branch), and the chip's pin on it, are none of its pieces: that
    pin is joined, at the line's first pad alone, and nothing may begin or end on the line."""
    from check_connected import check_net_connectivity
    from connectivity import UnionFind, routable
    from geometry_utils import via_copper_layers
    pads, tracks, vias = (routable(its) for its in ([q for q in pcb.nets[nid].pads if q.pad_type != 'np_thru_hole'], tracks, vias))
    graph = check_net_connectivity(nid, tracks, vias, pads, return_graph=True, pcb_data=pcb)['graph']
    joined = UnionFind()
    for a, b in graph['edges']:
        joined.union(a, b)
    at = lambda x, y, on: {((round(x, 3), round(y, 3)), li) for li, name in enumerate(layers) if on(name)}  # noqa: E731
    out = {}
    for i, q in enumerate(pads):
        node = graph['pad_index_repr'].get(i)
        pads_, seen = out.setdefault(('alone', i) if node is None else joined.find(node), ([], set()))
        pads_.append(q)
        seen |= at(q.global_x, q.global_y, lambda name: _on(q.layers, name))
    for i, s in enumerate(tracks):
        piece = out.get(joined.find(2 * i))       # (a track's two ends are the graph's points 2i and 2i + 1)
        if piece:
            for x, y in ((s.start_x, s.start_y), (s.end_x, s.end_y)):
                piece[1].update(at(x, y, lambda name: name == s.layer))
    for i, v in enumerate(vias):
        piece = out.get(joined.find(graph['via_index_repr'].get(i, -1)))
        if piece:
            on = via_copper_layers(v, layers)
            piece[1].update(at(v.x, v.y, lambda name: name in on))
    # (a part of a board, crop_board: what the net's copper outside of it joins is one piece here)
    for tied in (getattr(pcb, '_joined_beyond', None) or {}).get(nid, ()):
        met = [k for k, (_pads, seen) in out.items() if not tied.isdisjoint(seen)]
        for k in met[1:]:
            pads_, seen = out.pop(k)
            out[met[0]][0].extend(pads_)
            out[met[0]][1].update(seen)
    return list(out.values())


def _hole_reach(config, drill, kind='track'):
    """how far from its centre a hole_clearance rule of the board holds another net's `kind` of copper ('track', 'via') off a
    via the run lays with the hole `drill`; 0.0 with no such rule"""
    rules = getattr(config, 'hole_rules', None)
    far = rules.new_via_value(kind) if rules is not None and drill else None
    return 0.0 if far is None else drill / 2.0 + far


def plan_routes(pcb, config, net_ids, base, rounds=ROUNDS, log=None, search=None, dbg=None, soft=None,
                start_reach=None, whole=None, exits=0.0, taps=None, cut=None, tap_pads=(),
                joins=(), verdict=False, small=None, progress=None, net_clearances=None, firsts=(), patience=STALL, on=0):
    """Whole routes for the nets `net_ids` of `pcb`, found together (the module's text), on the base obstacle map
    `base` (built without those nets), at the run's sizes, layers, layer costs and via cost (`config`). `net_clearances`
    {net id: its class's clearance}: `base` and `small`'s map are the run's clearance's (plan_base), those of a larger one are
    made here.

    `small`: (a via's size, the base map made with it) for what has no way with the run's own, or None. `progress`: the
    run's progress_callback, told which route is found; a cancelled run ends there. `patience`: so many rounds may bring
    nothing before who is left is placed; `on`: so many, where the placing leaves a net in others' way and they go on.

    -> (routes {net id: [(way [(gx, gy, layer index), ...], the points of the net's copper the way begins at and
    arrives at), ...]} -- a net's legs, on the router's grid, a change of layer two points at one place --, report: nets,
    planned, boxed (names: no way), shared (names: on another route's ground after the rounds), close (names: as
    drawn, closer to a route kept than the spacing, or two of its own vias closer than the drill floor), partial
    (names: not every piece reached), part (those of `partial` whose route is kept as far as it reaches: in
    `routes`, their legs the pieces reached; `planned` counts the whole routes alone), rounds, vias,
    seconds, small ({net id: the places, on the grid, of vias that only `small`'s size fits}). `search`: 'py' for this module's own search (the crate's
    plan_search is the same search, and is used where the crate has it)."""
    from routing_config import REFERENCE_GRID_STEP
    from check_drc import copper_keepout_gate, point_depth_in_pad, point_to_pad_distance
    t0 = time.time()
    paint = functools.partial(_paint, holes=getattr(config, 'hole_rules', None))
    log = log or (lambda *_a: None)
    layers = list(config.layers)
    nL = len(layers)
    h = config.grid_step
    track, via = config.track_width, config.via_size
    h2h, drill = (getattr(config, k_, 0.0) or 0.0 for k_ in ('hole_to_hole_clearance', 'via_drill'))
    LC = [c / 1000.0 if c > 0 else -1.0 for c in config.get_layer_costs()]
    routable = [i for i in range(nL) if LC[i] > 0]
    rep = dict(nets=0, planned=0, boxed=[], parted=[], shared=[], close=[], partial=[], part=[], keepout=[], rounds=0, vias=0,
               seconds=0.0, asks={}, ask_legs={}, taps=dict(named=[], joins=[]), small={})
    soft = set(soft or ()) & set(net_ids)
    bounds = pcb.board_info.board_bounds
    if not routable or not bounds:
        return {}, rep
    cmin = min(LC[i] for i in routable)
    via_mm = config.via_cost * REFERENCE_GRID_STEP    # (what the router charges a via, as millimetres of path)
    want = set(net_ids)
    # THE SUPPLY PADS' VIAS (`taps` {a poured net's id: [(a layer it pours on, where: has .contains_xy or None)]}):
    # each piece of such a net's copper that no via and no plated hole joins to its pours is a route of the plan too
    # -- from the piece to a layer the net pours on, within TAP_REACH of its pad, or to a via the net has there.
    # Laid after the signals, a pad's via stood where a signal ran and one of the two was given up; here each gives
    # way to the other before either is laid.
    # ...AND THE PADS THE ROUTES CUT OFF THEIR POUR (`cut`: a judge of the routes as they stand -> the islands of the
    # poured nets [(net id, the pads of one island)] -- pads joined to one another and
    # not to their net with the routes laid --, and where each pour is its net's main body then, before the plan too). A pad on a layer
    # its net pours on is left to that pour, and the routes laid across the pour part its ground from the rest: the
    # plane step found the pad on an island afterwards and took a route up to give it a via. Here, after the rounds,
    # an island of such pads with no via and no way of its own left to one (a way that keeps the spacing from every
    # route) is given a via as a pad on no pour is -- to another layer its net pours on, an inner one where it has
    # one, on that pour's main body as the routes leave it -- and the rounds run again from those vias: the routes
    # they stand among give way, or the via does. A pass at a time while a pass names an island, since the routes
    # found again may cut off another. An island with a way of its own is the router's search's to join, as it is
    # without the plan. Three more are asked of a pass:
    # - a via the plan gave a pad, standing on ground the routes have cut off its pour (a track either side of it
    #   on the pour's own layer fences its patch of the plane), is found again, to the pour as the routes leave it;
    # - an island of a net with ONE pour, on that pour's layer, is given copper of its own layer: a track to the
    #   pour's main body beyond the cut, or to a via of its net that stands on it -- the route that cut it off
    #   gives way, or the track goes round by another layer;
    # - so is an island with a via of the board's or a plated pad.
    # ...AND THE PADS NAMED (`tap_pads` {(part, pad number)}: those an earlier pass of the step found on an island
    # after ALL its routes, the search's too, which this plan cannot foresee): each is given a via from the first
    # round, as a pad on no pour is -- to another layer its net pours on.
    taps = {n: v for n, v in (taps or {}).items() if n not in want}
    tapn = set(taps)
    segs, vias = collections.defaultdict(list), collections.defaultdict(list)
    for s in pcb.segments:
        if s.net_id in want | tapn:            # (its drawn copper too: a stroke conducts from end to end, and a way may use it)
            segs[s.net_id].append(s)
    for v in pcb.vias:
        if v.net_id in want | tapn:
            vias[v.net_id].append(v)
    K = lambda x, y: (round(x, 3), round(y, 3))  # noqa: E731
    lidx = {name: i for i, name in enumerate(layers)}
    # ---- the grid: the router's own, over the board and a margin
    G = lambda v: int(round(v / h))  # noqa: E731
    M = 12
    I0, J0 = G(bounds[0]) - M, G(bounds[1]) - M
    W, H = G(bounds[2]) + M - I0 + 1, G(bounds[3]) + M - J0 + 1
    # (A PART MAY STAND OFF THE BOARD, not placed yet: its pads are on no cell of the tables, and no way leads to them. Their net is
    # planned among its other pads, and counts as laid in part. A pad at x read past a row's end was a cell of the next row: a
    # supply's track was drawn from there across the whole board to the pad, over 29 others)
    here = lambda pt: 0 <= G(pt[0]) - I0 < W and 0 <= G(pt[1]) - J0 < H                                          # noqa: E731
    # A PLANE CLOSED TO THE ROUTES (`shut`: a layer of a cost below 0 that a net of `taps` pours on) takes that net's vias
    # all the same: the ground of its pour is that net's alone (OWN), and a step along it is dearer than any way about
    shut = sorted({lidx[L] for v in taps.values() for L, _w in v if L in lidx and LC[lidx[L]] <= 0})
    LC_TAP = [SHUT * cmin if li in shut else c for li, c in enumerate(LC)]

    # (where each finger of a card's edge has room for a via: its column from its inner end to the end of its via place)
    columns = collections.defaultdict(list)
    for ko in getattr(pcb, '_net_keepouts', None) or ():
        if ko.get('finger_band') in ('exit', 'place') and not ko['vias_allowed']:
            columns[ko['ref'], ko['pad']] += ko['polygon']

    def tap_start(nid, pads_, seen, zl, more=()):
        """a supply pad's via as a route to find: from the piece `pads_` (its copper's points `seen`) to a layer of
        `zl` [(layer index, where its pour is the net's own)], or to a point of `more` [((x, y), layer index)].
        `finger`: of a FINGER OF A CARD'S EDGE the box (x0, y0, x1, y1) its via stands in. The fingers are longer than
        TAP_REACH and no via stands among them: looked for round the finger's middle, its via had no place, and the pad took
        whatever via of its net stood in reach, up to four fingers at one"""
        at_pad = {K(q.global_x, q.global_y) for q in pads_} | {K(v.x, v.y) for v in vias[nid]}
        way = columns.get((pads_[0].component_ref, pads_[0].pad_number)) if len(pads_) == 1 and not more else None
        return dict(
            finger=way and tuple(f(c) for f in (min, max) for c in zip(*way)),
            nid=nid, name=f'{pcb.nets[nid].name} at {pads_[0].component_ref}.{pads_[0].pad_number}', parts=[],
            own=([(sg.start_x, sg.start_y, sg.end_x, sg.end_y, lidx[sg.layer]) for sg in segs[nid]
                  if sg.layer in lidx and (K(sg.start_x, sg.start_y), lidx[sg.layer]) in seen],
                 [(pt, li) for pt, li in seen if pt in at_pad and li in routable]),
            tap=(zl, [(q.global_x, q.global_y) for q in pads_], [(v.x, v.y) for v in vias[nid]], list(more)))

    def large_pads(nid, pads_, joined=False):
        """THE LARGE PADS OF THEIR OWN PART AND NET that the pins `pads_` stand beside -- LARGE times a pin's area or
        more, on a layer of both, within TAP_REACH of it --: [(the pad, layer index, the pin)]. `joined`: those alone
        that a plated hole or a via joins to the pour already"""
        ours, via_at = {id(q) for q in pads_}, {K(v.x, v.y) for v in vias[nid]}
        out = []
        for q in pads_:
            for p in pcb.nets[nid].pads:
                if (id(p) in ours or p.component_ref != q.component_ref or p.pad_type == 'np_thru_hole'
                        or p.size_x * p.size_y < LARGE * q.size_x * q.size_y
                        or point_to_pad_distance(q.global_x, q.global_y, p) > TAP_REACH + max(q.size_x, q.size_y) / 2.0):
                    continue
                if joined and not any(r.drill for pc in tap_pieces[nid][1] if any(r is p for r in pc[0]) for r in pc[0]) \
                        and not any(pt in via_at for pc in tap_pieces[nid][1] if any(r is p for r in pc[0]) for pt, _li in pc[1]):
                    continue
                out += [(p, li, q) for li in routable if _on(q.layers, layers[li]) and _on(p.layers, layers[li])]
        return out

    def piece_joins(nid, zl, pieces):
        """THE JOINS OF A POUR'S PIECES THAT ARE NOT ITS MAIN BODY (the module's text), each a start: the copper of
        the net that stands in such a piece of a pour of `zl` that the plan reads as the pour's own ground (two or
        more of the net's pads stand over it: tap_nets' `pieces`) -- a via or a plated pad of one of `pieces`, read
        by the fill model; or, where none does, a pad over the piece, whose via will -- and that no copper joins to
        a main body. Copper in one piece, on any layer, is one start: a route
        from it to a main body of the net's pours (within TAP_REACH and the piece's own gap to it) or to copper of
        the net that stands in one."""
        size = {K(v.x, v.y): v.size for v in vias[nid]}

        def held(pads_, seen):
            # (where the piece's copper joins every layer: its vias, its plated pads)
            return sorted({(pt, size[pt]) for pt, _li in seen if pt in size}
                          | {(K(q.global_x, q.global_y), min(q.size_x, q.size_y)) for q in pads_ if q.drill})
        zl = [(li, w) for li, w in zl if w is not None and w.pieces and w.main]
        cut, joined, linked = [], [], set()       # (cut: [(a copper piece, {(layer, fill piece): its ground})])
        for pc in pieces:
            hp = held(*pc)
            labs = [(li, w, w.piece_at(x, y, sz)) for (x, y), sz in hp for li, w in zl]
            if any(c == w.main for _li, w, c in labs):
                # (joined to a main body: so is every other piece of a pour its copper stands in)
                joined.append(pc)
                linked |= {(li, c) for li, _w, c in labs if c}
                continue
            # (...A PIECE THE PLAN READS AS THE POUR'S OWN GROUND -- two or more of the net's pads stand over it --
            # and no other: a sliver of a plane round one ball's via was never such ground, its ball is joined by
            # its net's own search or the plane step as before, and a join asked for each -- eleven on one board,
            # one of them thirty-five millimetres for a gap of four -- took the corridor of a net the plan does not
            # see, which then shipped open)
            at = {(li, c): w for li, w, c in labs if w.owns(c)}
            if not hp:
                for q in pc[0]:
                    for li, w in zl:
                        c = w.piece_at(q.global_x, q.global_y)
                        if c != w.main and w.owns(c):
                            at[li, c] = w
            if at:
                cut.append((pc, at))
        # (the copper pieces that share a piece of a pour, on any layer, are one group)
        group = list(range(len(cut)))

        def find(a):
            while group[a] != a:
                group[a] = group[group[a]]
                a = group[a]
            return a
        first = {}
        for k, (_pc, at) in enumerate(cut):
            for key in at:
                group[find(k)] = find(first.setdefault(key, k))
        # THE JOINS FOLLOW ONE ANOTHER, the nearest first: a piece is joined to the main body or to one joined before it,
        # its ground or its copper. (Each to the main body alone, four pieces one behind the other had their ways to it
        # side by side: 104 mm where 15 join them.)
        todo = []
        for root in sorted({find(k) for k in range(len(cut))}):
            mem = [cut[k] for k in range(len(cut)) if find(k) == root]
            keys = {key: w for _pc, at in mem for key, w in at.items()}
            if not any(key in linked for key in keys):
                todo.append((keys, [pc for pc, _at in mem]))
        out, on, more = [], collections.defaultdict(set), {(pt, l_) for pc in joined for pt, l_ in pc[1] if l_ in routable}
        while todo:
            gaps = [min(w.gap(c, on[li]) for (li, c), w in keys.items()) for keys, _pcs in todo]
            k = min(range(len(todo)), key=lambda k: (gaps[k], k))
            keys, pcs = todo.pop(k)
            src = [pc for pc in pcs if held(*pc)] or pcs      # (the copper that stands in the piece, where any does)
            pads_ = sorted((q for pc in src for q in pc[0]), key=lambda q: (str(q.component_ref), str(q.pad_number)))
            seen = set().union(*(pc[1] for pc in src))
            st = tap_start(nid, pads_, seen, [(li, w.main_only(on[li])) for li, w in zl], sorted(more))
            st['name'] += ' piece'
            zl_, pts, own_v, more_ = st['tap']
            st['tap'] = (zl_, pts + [pt for pc in src for pt, _sz in held(*pc)], own_v, more_)
            st['reach'] = TAP_REACH + gaps[k]
            st['join'] = [pc[0][0] for pc in pcs]
            out.append(st)
            for li, c in keys:
                on[li].add(c)
            more |= {(pt, l_) for pc in pcs for pt, l_ in pc[1] if l_ in routable}
        return out

    def rest_of(nid, pads_, off=()):
        """the points of the net's other copper: its other pieces' pads, track ends and vias, on the layers routed
        -- but for the pieces holding a pad of `off`"""
        mine_, off_ = {id(q) for q in pads_}, {id(q) for q in off}
        return sorted({(pt, li) for pc in tap_pieces[nid][1] if not any(id(q) in mine_ | off_ for q in pc[0])
                       for pt, li in pc[1] if li in routable})

    # ---- the nets: each net's pieces (pads the copper it has already joins); its route begins on the largest
    starts = []
    tap_pieces = {}                               # (a tap net's id -> (its pour layers, its pieces, its vias' points))
    tap_of = {}                                   # ((net id, id of a piece's first pad) -> the piece's via's start)
    cu_ = list(pcb.board_info.copper_layers)
    outer_ = {cu_[0], cu_[-1]} if len(cu_) > 2 else set()
    tap_pads = set(tap_pads or ())
    pieces_of = {}                                # {a net of `firsts`: its pieces, (the pads, the copper)}

    def other_pours(pads_, zl):
        """of the pours `zl`: (those on a layer of the pads, the others -- the inner ones where there is one: an
        outer pour is cut by every track laid across it)"""
        mine = [lw for lw in zl if any(_on(q.layers, layers[lw[0]]) for q in pads_)]
        rest = [lw for lw in zl if not any(lw is m for m in mine)]
        return mine, [lw for lw in rest if layers[lw[0]] not in outer_] or rest
    for nid in sorted(want | tapn):
        net = pcb.nets.get(nid)
        if net is None:
            continue
        every = net_pieces(pcb, nid, layers, segs[nid], vias[nid])
        pieces = [pc for pc in every if any(here(pt) for pt, _li in pc[1])]
        via_at = {K(v.x, v.y) for v in vias[nid]}
        if nid in tapn:
            zl = [(lidx[L], where) for L, where in taps[nid] if L in lidx]
            at_via = lambda seen: any(pt in via_at for pt, _li in seen)                    # noqa: E731
            tap_pieces[nid] = (zl, pieces, via_at)
            for pads_, seen in pieces:
                if not zl or at_via(seen) or any(q.drill for q in pads_):
                    continue                # (joined to every layer)
                z_, more = zl, ()
                if any(_on(q.layers, layers[li]) for q in pads_ for li, _w in zl):
                    # (on a layer its net pours on: left to that pour, unless named)
                    if not any((q.component_ref, q.pad_number) in tap_pads for q in pads_):
                        continue
                    z_ = other_pours(pads_, zl)[1]
                    if not z_:
                        # (a net with one pour, which did not hold: copper to the other copper of its net)
                        more = rest_of(nid, pads_)
                    if not z_ and not more:
                        continue
                    rep['taps']['named'].append(f'{net.name} at {pads_[0].component_ref}.{pads_[0].pad_number}')
                starts.append(tap_start(nid, pads_, seen, z_, more))
                starts[-1]['large'] = large_pads(nid, pads_, joined=z_ is not zl)
                tap_of[nid, id(pads_[0])] = starts[-1]
            # ...AND THE POUR'S PIECES THAT ARE NOT ITS MAIN BODY (piece_joins): each one's join a start of the plan
            for st in piece_joins(nid, zl, pieces):
                starts.append(st)
                rep['taps']['joins'].append(st['name'])
                for q in st['join']:
                    tap_of.setdefault((nid, id(q)), st)
            continue
        if len(pieces) < 2:
            continue
        k0 = max(range(len(pieces)), key=lambda k: (len(pieces[k][1]), -k))
        def copper(pads_, seen):
            """a piece's copper: (its tracks [(x1, y1, x2, y2, layer index)], its pads' and vias' points on the
            layers routed [((x, y), layer index)])"""
            at_pad = {K(q.global_x, q.global_y) for q in pads_}
            return ([(sg.start_x, sg.start_y, sg.end_x, sg.end_y, lidx[sg.layer]) for sg in segs[nid]
                     if sg.layer in lidx and (K(sg.start_x, sg.start_y), lidx[sg.layer]) in seen],
                    [(pt, li) for pt, li in seen if (pt in via_at or pt in at_pad) and li in routable])
        if any(leg.net_id == nid for leg in firsts):
            pieces_of[nid] = [(pc[0], copper(*pc)) for pc in pieces]
        starts.append(
            dict(nid=nid, name=net.name, own=copper(*pieces[k0]), off=len(every) > len(pieces),
                 parts=[copper(*pc) for k, pc in enumerate(pieces) if k != k0]))
    rep['nets'] = sum(1 for s in starts if not s.get('tap'))
    rep['taps'].update(asked=sum(1 for s in starts if s.get('tap')), kept=0, left=[], cut=[], boxed=[])
    rep['tap_routes'] = []
    if not starts:
        return {}, rep

    N = W * H
    inz = np.zeros((H, W), dtype=np.uint8)
    inz[M:H - M, M:W - M] = 1
    # WHAT A RULE BETWEEN KINDS OF COPPER ASKS of a via and a track, and of two vias, past the clearance two tracks keep
    KD = _kinds(config, pcb, want | tapn, net_clearances)
    k_vt, k_vv = (KD.vt, KD.vv) if KD is not None else (0.0, 0.0)
    paint = functools.partial(paint, kinds=KD)
    # THE CLEARANCES THE NETS KEEP (the module's text): `C`, the least first, and which of them each net does, `LV`
    # (...a net that a rule holds to a wider track so much more: rule_width. Its pads and the copper it has stand as they are,
    # and ask the clearance alone, `asks`)
    asks = {nid: max(own_clearance(config, nid, net_clearances), KD.tt if KD is not None else 0.0) for nid in want | tapn}
    keeps = {**asks, **{nid: round(asks[nid] + rule_width(config, nid) - track, 6) for nid in want if rule_width(config, nid) > track + 1e-9}}
    C = sorted({keeps[nid] for nid in tapn.union(s['nid'] for s in starts)})
    if soft:
        C = C[-1:]                                # (beside lanes one for all, the largest)
    LV = {nid: next((k for k, c in enumerate(C) if c >= keeps[nid]), 0) for nid in want | tapn}
    # THE RULE REGIONS (the module's text): a cell's class, read by every table below; None where the board has none
    RG = _plan_regions(config, layers, track, C[0], via, h, I0, J0, W, H, start=start_reach is not None, kinds=KD)
    # The search is the crate's where it has one (plan_search: search_leg below, ported exactly); it reads the same
    # tables as arrays, kept in step with these.
    import rust_alloc  # noqa: F401  # issue #419: before grid_router loads
    import grid_router
    from grid_router import CellMask, CellTable
    fast = None if search == 'py' else grid_router.plan_search

    def table(a):
        """the numbers `a` of the cells (of every layer, or of the places) as the crate's searches read them"""
        a = a.reshape(-1, H, W)
        out = CellTable(len(a), H, W)
        for li, its in enumerate(a):
            out.lay(li, its.astype(np.int32, copy=False))
        return out
    wide = {nid: round(w_, 6) for nid in sorted(want | tapn) for w_ in (own_width(config, nid),)
            if w_ > max(track, rule_width(config, nid)) + 1e-9 and nid in pcb.nets}
    pad_vias = collections.defaultdict(list)      # (a net -> the places in its own SMD pads, opened to it when boxed)

    # (no via on a pad of the planned nets, the net's own included: a pad's reach for a via's rim, and a cell more --
    # but A NET'S OWN SMD PAD IS OPEN TO ITS VIA ONCE THE NET HAS NO OTHER WAY (search), as the router's search
    # drops one in a boxed pad: those places kept, each net's. Closed to it for good, a pin walled on its own layer
    # read "no way" and was left to the search after the plan's routes had taken the ground beneath it, and shipped
    # open. Only then: a via in a pad is one the fab must fill and cap. A drilled pad stays closed: a barrel shares
    # no hole)
    in_pad = (paint(pcb, want, layers, via, h, h, I0, J0, W, H, pads_only=True, openings=False) != 0).any(axis=0)
    drilled_ = types.SimpleNamespace(nets={n_: types.SimpleNamespace(pads=[q for q in pcb.nets[n_].pads
                                                                           if (q.drill or 0) > 0])
                                           for n_ in want if n_ in pcb.nets})
    undrilled = in_pad & ~(paint(drilled_, want, layers, via, h, h, I0, J0, W, H, pads_only=True, openings=False) != 0).any(axis=0)

    def painted(nets, c, size, of=pcb, win=(0, 0, W, H), **kw):
        """_paint of the nets `nets` (of `of`) for a track or a via of `size` whose net keeps the clearance `c`: each net's copper
        at the larger of that and its own. `win`: the first column and row, and how many, of the tables' cells asked"""
        by = collections.defaultdict(set, {c: set()})
        for nid in nets:
            by[max(asks.get(nid, c), c)].add(nid)
        i0, j0, w, h_ = win
        return functools.reduce(_both, [paint(of, by[c_], layers, size, c_, h, I0 + i0, J0 + j0, w, h_, rg=RG and RG.at(c_, win), **kw)
                                        for c_ in sorted(by)])

    def over_pads(nid, own, walls, base_):
        """THE CELLS OF THE TABLE `own` THAT A PAD OF ANOTHER PART, WHICH A PAD OF THE NET LIES ON, ALONE CLOSES TO IT (the module's
        text), where that pad of the net has no open cell of its own: a shunt's pad with a small one on it is left beside the small
        one, not across it. `walls`: the planned nets' own copper, as `own` was painted; `base_`: the map of the other nets'"""
        def shut(q):
            r = math.hypot(q.size_x, q.size_y) / 2.0
            on = {(G(q.global_y) - J0, G(q.global_x) - I0)} | {
                (j - J0, i - I0) for i, j in itertools.product(*(range(G(v - r), G(v + r) + 1) for v in (q.global_x, q.global_y)))
                if point_to_pad_distance(i * h, j * h, q) <= 0.0}
            return all(own[li, j, i] not in (0, nid) for li in routable if _on(q.layers, layers[li]) for j, i in on
                       if 0 <= j < H and 0 <= i < W)
        out = [NOTHING]
        for ours, p in pcb.overlaid_pads(nid).values():
            r = math.hypot(p.size_x, p.size_y) / 2.0 + 2.0 * (config.clearance + track) + 1.0
            i0, j0 = max(G(p.global_x - r) - I0, 0), max(G(p.global_y - r) - J0, 0)
            win = i0, j0, min(G(p.global_x + r) - I0 + 1, W) - i0, min(G(p.global_y + r) - J0 + 1, H) - j0
            if min(win[2:]) <= 0 or not any(shut(q) for q in ours):
                continue
            of = pcb
            if p.net_id in want | tapn:
                of = copy.copy(pcb)
                of.nets = {**pcb.nets, p.net_id: types.SimpleNamespace(pads=[q for q in pcb.nets[p.net_id].pads if q is not p])}
            its, now = walls(of=of, win=win), own[:, j0:j0 + win[3], i0:i0 + win[2]]
            # (the rows the map holds for that pad, off it while it is read; and the bridge of a tie the net's pad belongs to is no wall)
            rows = [a for a in (getattr(pcb, '_net_tie_lift', None) or {}).get(('overlaid', id(p)), ()) if len(a)]
            for a in rows:
                base_.remove_blocked_cells_batch(a)
            blk = _base_blocked(base_, routable, nL, I0 + i0, J0 + j0, *win[2:])[0]
            for u, n_ in _tie_ground(base_, pcb, its, blk, routable, h, I0 + i0, J0 + j0,
                                     [fp for fp in pcb.footprints.values() if any(q is o for q in fp.pads for o in ours)]).items():
                blk[u] &= n_ != nid
            for a in rows:
                base_.add_blocked_cells_batch(a)
            li, j, i = np.nonzero(~blk & np.isin(its, (0, nid)) & ~np.isin(now, (0, nid)))
            out.append(li * N + (j + j0) * W + i + i0)
        return np.unique(np.concatenate(out)).astype(np.int64)

    def ground(c):
        """THE GROUND A NET THAT KEEPS THE CLEARANCE `c` MAY TAKE: the board, and the planned nets' own copper, each open to its net
        alone -- the tables its search reads, those of the routes on it (stamp) empty yet"""
        t = types.SimpleNamespace(c=c, tight={}, rings={}, VOWN_S=None)
        run = c <= config.clearance + 1e-9
        base_ = base if run else plan_base(pcb, config, sorted(want | tapn), net_clearances, clearance=c)
        # the board: the base map's cells, and the planned nets' own copper open to its net alone
        blk, vblk = _base_blocked(base_, routable, nL, I0, J0, W, H)
        def walls(**kw):
            # (a LANE net's tracks and vias are no wall: ground a route may take at a price, `soft`; its pads are walls)
            its = painted((want | tapn) - soft, c, track, axis_steps=True, **kw)
            return _both(its, painted(soft, c, track, pads_only=True, axis_steps=True, art=True, **kw)) if soft else its
        own = walls()
        # where a via may stand: its barrel clear of the planned nets' copper on every layer (drawn as the walls are: a
        # place is closed where a via's centre there is nearer the copper than the spacing)
        vown = functools.reduce(_both, painted((want | tapn) - soft, c, via, via_mover=True, drill=drill))
        if soft:
            vown = functools.reduce(_both, painted(soft, c, via, pads_only=True, via_mover=True, art=True, drill=drill), vown)
        vown[vblk] = -1
        own_pad = undrilled & (vown > 0)
        pad_net = np.where(own_pad, vown, 0)            # (the net whose own pad it is: no other's reach on the place)
        vown[in_pad] = -1
        tie_ground = _tie_ground(base_, pcb, own, blk, routable, h, I0, J0)
        own[blk] = -1
        for u, nid in tie_ground.items():
            own[u] = nid
        for nid in sorted(n_ for n_ in want | tapn if C[LV[n_]] == c and pcb.overlaid_pads(n_)):
            over[nid] = over_pads(nid, own, walls, base_)
        for nid, li, where in sorted(((nid, lidx[L], where) for nid, v in taps.items() for L, where in v if lidx.get(L) in shut),
                                     key=lambda t: t[:2]):
            # (on the board alone: a row of cells at a time, a large board's cells being millions)
            for j in range(M, H - M):
                ok = True if where is None else where.contains_xy((np.arange(M, W - M) + I0) * h, np.full(W - 2 * M, (j + J0) * h))
                own[li, j, M:W - M][ok] = nid
        if exits > 0:
            # THE WAY OUT OF EVERY OTHER ESCAPE kept: ahead of a track's loose end (no pad, via or track of its net at
            # it) of a net not planned here, `exits` mm on along the track, is closed to these routes on its layer and
            # to their vias -- a start stands in no other escape's mouth
            ends_ = collections.Counter()
            for sg in pcb.segments:
                if sg.net_id not in want and not getattr(sg, 'graphic', False):
                    ends_[sg.net_id, K(sg.start_x, sg.start_y), sg.layer] += 1
                    ends_[sg.net_id, K(sg.end_x, sg.end_y), sg.layer] += 1
            held = {(v.net_id, K(v.x, v.y)) for v in pcb.vias} | {
                (q.net_id, K(q.global_x, q.global_y)) for n_ in pcb.nets.values() for q in n_.pads}
            ghosts = []
            for sg in pcb.segments:
                if sg.net_id in want or sg.layer not in lidx or getattr(sg, 'graphic', False):
                    continue
                for (ax, ay), (bx, by) in (((sg.start_x, sg.start_y), (sg.end_x, sg.end_y)),
                                           ((sg.end_x, sg.end_y), (sg.start_x, sg.start_y))):
                    L_ = math.hypot(bx - ax, by - ay)
                    if L_ < 1e-6 or ends_[sg.net_id, K(bx, by), sg.layer] != 1 or (sg.net_id, K(bx, by)) in held:
                        continue
                    ghosts.append(types.SimpleNamespace(
                        start_x=bx, start_y=by, end_x=bx + (bx - ax) / L_ * exits, end_y=by + (by - ay) / L_ * exits,
                        width=sg.width, layer=sg.layer, net_id=-7))
            if ghosts:
                fake = types.SimpleNamespace(nets={}, segments=ghosts, vias=[])
                own[painted({-7}, c, track, of=fake, axis_steps=True) != 0] = -1
                g_v = (painted({-7}, c, via, of=fake, via_mover=True, drill=drill) != 0).any(axis=0)
                vown[g_v] = -1
                own_pad &= ~g_v
            rep['exits'] = len(ghosts)
        at_ = np.flatnonzero(own_pad.reshape(-1))
        for u, n_ in zip(at_.tolist(), pad_net.reshape(-1)[at_].tolist()):
            if C[LV[int(n_)]] == c:
                pad_vias[int(n_)].append(u)
        t.OWN, t.VOWN = table(own), table(vown)
        own = vown = None
        # A NET OF A WIDTH OF ITS OWN is found at the run's track, so that it has a way wherever a track has one, and is drawn
        # at its width where that fits (plan_run). Where it does not -- nearer the board's walls, another planned net's
        # copper or another route than its width keeps -- a step of its search is dearer (NECK): `tight` {a width: (the cells
        # that its walls and its nets' copper make so, a table of numbers; whose copper each number stands for: 0 no one's, -1 of
        # more than one or of a wall, and so dear to all; how far a route's ground reaches past its own: a mask)}
        # (how many cells more its reach has than the run's track's: rows of cells along an axis, and along a diagonal.
        # The difference of the two in millimetres is less than a cell at many a track and grid, and so was none)
        rows = lambda w_, u: (math.ceil(((w_ + track) / 2.0 + c) / u - 1e-9) - math.ceil((track + c) / u - 1e-9)) * u / h     # noqa: E731
        past = {w_: max(rows(w_, h), rows(w_, h / SQ2)) for w_ in sorted({w_ for nid, w_ in wide.items() if C[LV[nid]] == c})}
        whose = {w_: np.asarray([0, -1, *sorted(nid for nid, w in wide.items() if w == w_ and C[LV[nid]] == c)], dtype=np.int32) for w_ in past}
        at_walls = {}
        for w_ in past:
            its = painted(want | tapn, c, w_)
            for k_, nid in enumerate(whose[w_][2:].tolist(), 2):
                its[its == nid] = -k_
            its[its > 0] = -1
            at_walls[w_] = table(np.negative(its, out=its))
            del its
        # (how far a wall is from each cell is asked once for all the widths, and of some hundred rows at a time with as many beside them as a width reaches: of a large
        # board's layer at once it took half a gigabyte)
        most = int(max(past.values(), default=0)) + 1
        for li, j0 in itertools.product(range(nL if past else 0), range(0, H, 512)):
            from scipy import ndimage
            top = max(0, j0 - most)
            open_ = ~blk[li, top:j0 + 512 + most]
            if open_.all():
                continue
            wall = ndimage.distance_transform_edt(open_)[j0 - top:j0 - top + 512]
            for w_, r_ in past.items():
                at_walls[w_].put(li * N + j0 * W + np.flatnonzero(wall <= r_ + 1e-9), 1)
        for w_, r_ in past.items():
            k_ = int(math.ceil(r_))
            d_ = np.arange(-k_, k_ + 1)
            t.tight[w_] = (at_walls[w_], whose[w_], (d_[:, None] ** 2 + d_[None, :] ** 2 <= r_ * r_ + 1e-9)[None], r_)
            # ...AND ITS ROOM IS GROUND TOO (`room`): where such a route lies, the cells nearer it than its width keeps, and the
            # places of vias, are dearer to every other net by as much, so that what is laid beside it stands off by its width where
            # that costs little
            t.rings[w_] = ring_of((w_ + track) / 2.0 + c), ring_of(w_ / 2.0 + off_track(via, drill, max(c, k_vt)))
        # THE FAB FLOOR'S VIA (`small`: its diameter, and the base map made with it): its places, for the nets and the supply
        # pads that have no way with the run's (search); a net's own SMD pads are open to it
        if small is not None:
            via_s, base_s, drill_s = small
            if not run:
                base_s = plan_base(pcb, config, sorted(want | tapn), net_clearances, clearance=c, via=(via_s, drill_s))
            own_s = functools.reduce(_both, painted((want | tapn) - soft, c, via_s, via_mover=True, drill=drill_s))
            own_s[_base_blocked(base_s, routable, nL, I0, J0, W, H)[1]] = -1
            holed = types.SimpleNamespace(nets={n_: types.SimpleNamespace(pads=[q for q in pcb.nets[n_].pads if (q.drill or 0) > 0])
                                                for n_ in want | tapn if n_ in pcb.nets})
            own_s[(paint(holed, want | tapn, layers, via_s, h, h, I0, J0, W, H, pads_only=True, openings=False) != 0).any(axis=0)] = -1
            t.VOWN_S = table(own_s)
        # (what a search is charged for the routes on it, and how many of them reach a cell: stamp)
        t.USE, t.VUSE, t.VUSE_S = (CellTable(k_, H, W) for k_ in (nL, 1, 1))
        return t
    # A VIA'S REACH, its size and drill given: from its centre to another net's track, and to another's via -- by the clearance, the
    # drill floor, and a hole_clearance rule where that holds its hole farther off than its ring stands
    off_track = lambda size, d_, c_: max(size / 2.0 + c_, _hole_reach(config, d_))                               # noqa: E731
    off_via = lambda a_, b_, c_: max((a_[0] + b_[0]) / 2.0 + c_, (a_[1] + b_[1]) / 2.0 + h2h,                    # noqa: E731
                                     *(_hole_reach(config, p_[1], 'via') + q_[0] / 2.0 for p_, q_ in ((a_, b_), (b_, a_))))
    ring_of = lambda r_: np.asarray([(di, dj) for k_ in (int(r_ / h) + 1,) for di in range(-k_, k_ + 1)           # noqa: E731
                                     for dj in range(-k_, k_ + 1) if math.hypot(di, dj) * h < r_ - 1e-9], dtype=np.int64)
    over = {}                                     # {a net's id: the cells that a pad its own lies on closes to it: over_pads}
    AT = [ground(c) for c in C]
    INZ_A = np.ascontiguousarray(inz.reshape(-1), dtype=np.uint8)
    INZ = memoryview(INZ_A)
    # THE HISTORY OF A CELL AND OF A PLACE, what a search pays for what was fought over there, is the number of its price: four times how often it was,
    # OWN_TAP more where the net's own other tap stands (KIN of a step, whatever was fought there), OVERLAID more on a pad the net's own lies on
    HIST, VHIST = CellTable(nL, H, W), CellTable(1, H, W)
    OVERLAID, OWN_TAP = 1, 2

    def prices(most):
        """the price of each number of the history, up to `most` times fought over"""
        k_ = np.arange(4 * most + 4)
        return np.where(k_ & OWN_TAP, KIN - 1.0, k_ >> 2) + np.where(k_ & OVERLAID, OVERLAID_PAD_COST, 0.0)
    PRICE = prices(64)
    ROOM, VROOM = (CellTable(k_, H, W) if wide and fast is not None else None for k_ in (nL, 1))
    held = collections.defaultdict(list)          # {a net's id: the ground of each leg of it that stands first} (hold_firsts)
    ways = collections.defaultdict(list)          # ...and {its id: [(the way of such a leg, which of its vias are the floor's)]}
    NO_VIA = CellTable(1, H, W, -1) if firsts else None
    VIA_NECK = max((NECK * (w_ + via + 2.0 * t.c) / via_mm for t in AT for w_ in t.tight), default=0.0)
    small_at = {}                                 # {a net's id: the places of its vias where only the small one fits}

    def turn(s):
        """THE TABLES OF THE CLEARANCE THE NET OF `s` KEEPS are those the search reads from here on (`VOWN_RUN`: the places of the
        run's own via, whichever table a search reads)"""
        nonlocal OWN, VOWN, VOWN_S, VOWN_RUN, USE, VUSE, VUSE_S, tight
        t = AT[LV[s['nid']]]
        OWN, VOWN, VOWN_S, VOWN_RUN, USE, VUSE, VUSE_S, tight = t.OWN, t.VOWN, t.VOWN_S, t.VOWN, t.USE, t.VUSE, t.VUSE_S, t.tight
    OWN = VOWN = VOWN_S = VOWN_RUN = USE = VUSE = VUSE_S = tight = None
    turn(starts[0])

    def room_of(s, path):
        """the room the way `path` of the wide net of `s` takes at its width: {a leg of it: (its cells, the places of vias in it)} -- none
        round its own vias, which have theirs. A leg that stood in it before has the room it had"""
        had, out = s.get('room') or {}, {}
        at_its_width, vias = AT[LV[s['nid']]].rings[wide[s['nid']]]
        for leg in map(tuple, _legs(path)):
            if leg not in had:
                P = np.asarray([u for k, u in enumerate(leg)
                                if not any(0 <= m < len(leg) and leg[m] != u and (leg[m] - u) % N == 0 for m in (k - 1, k + 1))], dtype=np.int64)
                had[leg] = under_disc(P // W, P % W, at_its_width, W, H), under_disc(P % N // W, P % W, vias, W, H)
            out[leg] = had[leg]
        return out

    def hold_room(room, sign):
        for cells, places in room.values():
            ROOM.add(cells, sign)
            VROOM.add(places, sign)

    # THE KEEP-OUTS THAT BIND SOME NETS AND NOT OTHERS (the module's text) are closed to a net for the time its route
    # is searched, by the call the router's own search makes (net_keepouts.stamp). The cells of all that stand for it are put
    # together once and handed to each of its searches: closed in the one table of all the nets before a search and opened
    # again after it, a cell at a time, they took a fifth of the searches' time.
    class _Tables:
        """the plan's tables as the map net_keepouts.block stamps and clears (its four calls). `held`: the keep-outs that stand, of cells
        and of places"""

        def __init__(self):
            self.memo, self.joined, self.held = {}, {}, ([], [])

        def _close(self, arr, via):
            if (id(arr), via) not in self.memo:
                its = CellMask(1 if via else nL, H, W)
                its.add_columns(arr, I0, J0)
                self.memo[id(arr), via] = arr, its              # (the array with it: its number is its own for as long as it is there)
            self.held[via].append(id(arr))

        def _open(self, arr, via):
            self.held[via].remove(id(arr))

        def shut(self):
            """what the keep-outs that stand close: (of the cells, of the places)"""
            out = []
            for via, its in enumerate(self.held):
                key = via, frozenset(its)
                if key not in self.joined:
                    self.joined[key] = CellMask(1 if via else nL, H, W)
                    for k in key[1]:
                        self.joined[key].join(self.memo[k, bool(via)][1])
                out.append(self.joined[key])
            return tuple(out)

        def add_blocked_cell_spans_batch(self, columns):
            self._close(columns, False)

        def add_blocked_via_spans_batch(self, columns):
            self._close(columns, True)

        def remove_blocked_cell_spans_batch(self, columns):
            self._open(columns, False)

        def remove_blocked_via_spans_batch(self, columns):
            self._open(columns, True)

        def unshut(self, cells):
            """the track cells `cells` (a sorted array) but for those a keep-out closes now"""
            return cells[~self.shut()[0].take(cells)] if len(cells) else cells

    tables = _Tables()
    bound_here = bool(getattr(pcb, '_net_keepouts', None))
    drawn_in = copper_keepout_gate(pcb)
    joints = _idle_joints(pcb, config)

    dear = {}                                     # {the ground that nets pay for: dearer's answer, and what it was read from}
    pays = {}                                     # {a net's id: which of these is its}

    def dearer(nid):
        """how much dearer a step on each cell is to the net NID and a via at each place, for the ground it pays for
        (net_keepouts.priced): (the cells' table, of numbers that stand for a price; the prices of a step by them; the places' table, and
        the prices of a via); None where there is none"""
        if nid not in pays:
            from net_keepouts import priced
            its = priced(pcb, (nid,), config) if bound_here else []
            key = pays[nid] = tuple(id(cells) for cells, _places, _price in its)
            if key and key not in dear:
                steps, vias_ = CellTable(nL, H, W), CellTable(1, H, W)
                for k_, (cells, places, _price) in enumerate(its, 1):        # (the dearer last; a via is a mm of track there)
                    steps.put_columns(cells, I0, J0, k_)
                    vias_.put_columns(places, I0, J0, k_)
                by = np.asarray([0.0] + [price for _cells, _places, price in its])
                dear[key] = (steps, by, vias_, by / via_mm), its
        return dear[pays[nid]][0] if pays[nid] else None

    fights, placing = [0], []                     # (...; the cells and places fought over in the placing, where the rounds may go on after it)

    def fought_over(on):
        """the cells and places ON ('v', the place) dearer by one from now on"""
        nonlocal PRICE
        if on:
            its = [u for u in on if not isinstance(u, tuple)], [u[1] for u in on if isinstance(u, tuple)]
            HIST.add(its[0], 4)
            VHIST.add(its[1], 4)
            if in_turn[0] and ended:
                placing.append(its)
            fights[0] += 1
            if 4 * fights[0] + 4 > len(PRICE):
                PRICE = prices(2 * fights[0])

    off_own = {}                                  # {a net's id: the places of its vias --same-net-pad-clearance closes}

    @contextlib.contextmanager
    def keep_off(nid):
        """the keep-outs that bind the net, closed to it for the block, and to its vias the ground round its own SMD pads and
        their paste where the run keeps a distance from them (config.same_net_pad_clearance)"""
        from net_keepouts import stamp as nk_stamp
        from obstacle_map import same_net_pad_via_keepout_cells
        from routing_utils import columns_of
        if nid not in off_own:
            off_own[nid] = columns_of(same_net_pad_via_keepout_cells(pcb, nid, config))
        if len(off_own[nid]):
            tables.add_blocked_via_spans_batch(off_own[nid])
        try:
            with nk_stamp(tables, pcb, (nid,), config, classes=False) if bound_here else contextlib.nullcontext():
                yield
        finally:
            if len(off_own[nid]):
                tables.remove_blocked_via_spans_batch(off_own[nid])

    @contextlib.contextmanager
    def across(nid):
        """the ground across the pads that the net's own lie on (over_pads), open to it for the block at the router's price"""
        u = over.get(nid, NOTHING)
        if not len(u):
            yield
            return
        was = OWN.take(u), HIST.take(u)
        OWN.put(u, nid)
        HIST.put(u, was[1] | OVERLAID)
        try:
            yield
        finally:
            OWN.put(u, was[0])
            HIST.put(u, was[1])

    # Two routes are compared cell to cell at the track pitch (what is kept is checked as drawn, at the end), that of the larger of
    # the clearances the two keep: `t` of AT holds the reaches of two nets that keep `t.c` from one another. A via
    # keeps its own reach from a track, and from another route's via the larger of the copper's and the holes' spacing.
    # (the reaches as arrays: a route's cells are stamped a leg at a time, every cell's reach in one step -- the same
    # cells, and the same sets, as one cell at a time, which spent seconds of a plan in Python's set updates)
    def ring(r, steps=False):
        return np.asarray([dj * W + di for di, dj in sorted(_reach(r, h, steps))], dtype=np.int64)

    # (...and of a straight run's the first cell's whole reach and what each step adds to it: a disc drawn along is its
    # first place and a rim a step. The cells are the same, each asked a few times in place of a hundred)
    STEPS = (1, -1, W, -W, W + 1, W - 1, 1 - W, -W - 1)

    def rims(off):
        have = set(off.tolist())
        return off.astype(np.int32), [np.asarray([o for o in off.tolist() if o + d not in have], dtype=np.int32) for d in STEPS]
    for t in AT:
        t.sep = track + t.c
        t.c_vt, t.c_vv = max(t.c, k_vt), max(t.c, k_vv)
        t.r_vs = off_track(via, drill, t.c_vt) + track / 2.0
        t.r_vv = off_via((via, drill), (via, drill), t.c_vv)
        if start_reach is not None:
            t.r_vv = max(t.r_vv, 2 * t.r_vs)   # (two starts' vias a track's room apart, on every layer)
        vs_a, vv_a = ring(t.r_vs, steps=True), ring(t.r_vv)
        # EACH VIA KEEPS ITS OWN SIZE'S ROOM: the run's, or the fab floor's (`small`) where a route has that (`tiny`, its
        # places) -- from a track, from the run's via and from the floor's. (In a rule region the floor's keeps the run's room)
        vs_sa, vv_ma, vv_sa = vs_a, vv_a, vv_a
        if small is not None and RG is None:
            tiny_ = small[0], small[2]
            vs_sa = ring(off_track(*tiny_, t.c_vt) + track / 2.0, steps=True)
            vv_ma, vv_sa = (ring(off_via(o_, tiny_, t.c_vv)) for o_ in ((via, drill), tiny_))
        t.vv = tuple(a_.astype(np.int32) for a_ in (vv_a, vv_ma, vv_sa))
        t.vs_all, t.vs_all_s = ((np.arange(nL, dtype=np.int64)[:, None] * N + a_[None, :]).reshape(-1).astype(np.int32)      # (a via: on every layer)
                                for a_ in (vs_a, vs_sa))
        t.tr_r, t.vs_r = rims(ring(t.sep, steps=True)), rims(vs_a)
        t.vs_sr = t.vs_r if vs_sa is vs_a else rims(vs_sa)
        # (how many routes reach a cell for a net that keeps t.c: a track's or a via's too near it for a track; for a via
        # there, a via's too near, a track's on any layer; the two for the floor's via)
        t.REACH = CellTable(nL, H, W)
        t.VNEAR, t.TNEAR, t.VNEAR_S, t.TNEAR_S = (CellTable(1, H, W) for _k in range(4))
    # ...and from a via of its own route the drill hole-to-hole floor alone (two of a net's barrels may touch)
    from routing_config import own_net_hole_spacing
    h2h_own = own_net_hole_spacing(config)
    r_own = drill + h2h_own
    ko = int(r_own / h) + 1
    own_off = [dj * W + di for di in range(-ko, ko + 1) for dj in range(-ko, ko + 1)
               if (di or dj) and math.hypot(di, dj) * h < r_own - 1e-9]
    # IN A RULE REGION two pieces keep the region's clearance, a track at the width it is drawn at there (RG): the
    # offsets past the plain reaches that a pair of classes takes, and the places near enough a region to ask them
    if RG is not None:
        for t in AT:
            rg_ = RG.at(t.c)
            t.X_TT, t.X_VT, t.X_VV = rg_.rings(rg_.tt, t.sep, h, W), rg_.rings(rg_.vt, t.r_vs, h, W), rg_.rings(rg_.vv, t.r_vv, h, W, steps=False)
            t.X_TV = rg_.rings(lambda a_, b_: rg_.vt(b_, a_), t.r_vs, h, W)     # noqa: B023 (a track's cell, class first, to a via place)
        kn = int(rg_.widest() / h) + 2
        any_ = RG.vcls > 0
        near_rg = any_.copy()
        for d_ in range(1, kn + 1):          # (a square of the widest reach round every classed cell)
            near_rg[d_:, :] |= any_[:-d_, :]
            near_rg[:-d_, :] |= any_[d_:, :]
        any_ = near_rg.copy()
        for d_ in range(1, kn + 1):
            near_rg[:, d_:] |= any_[:, :-d_]
            near_rg[:, :-d_] |= any_[:, d_:]
        NEAR_RG = near_rg.reshape(-1)
        CF, VF = RG.flat, RG.vflat

        def past(rings, at, cls, plane):
            """the places past the plain reach of the places `at` (an array, `cls` their classes) that their pairs take, [arrays]:
            `rings` a class's (the other's class, offsets), `plane` the classes of the places taken"""
            got = []
            for a_, rows in rings.items():
                src = at[cls == a_]
                for b_, offs in rows if len(src) else ():
                    to = (src[:, None] + offs[None, :]).reshape(-1)
                    to = to[(to >= 0) & (to < N)]
                    got.append(to[plane[to] == b_])
            return got
    MOVES = [(1, h, 0, 0), (-1, h, 0, 0), (W, h, 0, 0), (-W, h, 0, 0),
             (W + 1, h * SQ2, 1, W), (W - 1, h * SQ2, -1, W), (-W + 1, h * SQ2, 1, -W), (-W - 1, h * SQ2, -1, -W)]
    LREACH, LTN, LVN = (CellTable(k_, H, W) for k_ in (nL, 1, 1)) if soft else (None, None, None)   # (routes' reaches, of lanes)

    def cell(x, y):
        return (G(y) - J0) * W + (G(x) - I0)

    def cells_of(cop, dots, nid):
        """a piece's cells: {cell: the point of the piece's copper it stands for} -- every cell along its tracks, and
        its pads' and vias' own (a route leaves a piece, or arrives on it, at any of them).
        A CELL ANOTHER NET'S REACH CLOSES IS NO PLACE TO LEAVE OR REACH THE PIECE, as the router's own search holds it
        (single_ended_routing._clear_launch_rows): the cell is the point's NEAREST grid point, which for copper off the
        grid -- a lane's track between two rows of pads -- can lie toward the other net's copper, and the leg's track
        then begins there, nearer that copper than the clearance though the piece itself stood clear of it. The other
        corners of the point's grid square are as near a weld (_shape draws the point to the cell): the nearest one
        open to the net is taken. A point on the net's own pad keeps its cell (a leg may end on its own pad where a
        neighbour's reach lies over it -- route's held cells); so does one with no open corner."""
        at = {}
        for x1, y1, x2, y2, li in cop:
            if LC[li] > 0:
                k = max(1, int(math.hypot(x2 - x1, y2 - y1) / h * 2))
                for t in range(k + 1):
                    pt = (x1 + (x2 - x1) * t / k, y1 + (y2 - y1) * t / k)
                    if here(pt):
                        at.setdefault(li * N + cell(*pt), pt)
        for pt, li in dots:
            if here(pt):
                at[li * N + cell(*pt)] = pt
        out, own_pads = {}, None
        for u, pt in at.items():
            if OWN[u] in (0, nid):
                out.setdefault(u, pt)
                continue
            if own_pads is None:
                own_pads = [q for q in (pcb.nets[nid].pads if nid in pcb.nets else ())
                            if getattr(q, 'pad_type', '') != 'np_thru_hole']
            if any(point_to_pad_distance(pt[0], pt[1], q) <= 1e-6 for q in own_pads):
                out.setdefault(u, pt)
                continue
            li = u // N
            x0, y0 = math.floor(pt[0] / h), math.floor(pt[1] / h)
            corners = sorted(((cx, cy) for cx in (x0, x0 + 1) for cy in (y0, y0 + 1)),
                             key=lambda c: (math.hypot(c[0] * h - pt[0], c[1] * h - pt[1]), c))
            for cx, cy in corners:
                i_, j_ = cx - I0, cy - J0
                if not (0 <= i_ < W and 0 <= j_ < H):
                    continue
                v = li * N + j_ * W + i_
                if v != u and INZ[j_ * W + i_] and OWN[v] in (0, nid):
                    out.setdefault(v, pt)
                    break
            else:
                out.setdefault(u, pt)
        return out

    def ready(s):
        """the start `s` made ready for the search: its copper's cells, the cells its legs end on"""
        turn(s)
        srcpt = cells_of(*s['own'], s['nid'])     # (a cell of the net's copper -> the point it stands for)
        s['src'] = sorted(srcpt)
        s['tparts'] = []
        for cop, dots in s['parts']:
            at = cells_of(cop, dots, s['nid'])
            srcpt.update((u, pt) for u, pt in at.items() if u not in srcpt)
            # (the estimate to go: to the piece's pads, vias and track ends -- near enough to its nearest copper)
            ends = {pt for pt, _li in dots} | {(x, y) for x1, y1, x2, y2, _li in cop for x, y in ((x1, y1), (x2, y2))}
            s['tparts'].append((_sorted_cells(at), sorted({(G(x) - I0, G(y) - J0) for x, y in ends})))
        s['srcpt'] = srcpt
        if s.get('tap') and not any(t is s for t in kin[s['nid']]):
            kin[s['nid']].append(s)
        s.pop('at', None)
        s['mine'] = set(srcpt)                    # (the cells of the copper the net has: no route's to dispute)
        s['path'], s['on'], s['room'], s['full'] = None, BARE, None, False
        if s.get('tap'):
            # A SUPPLY PAD'S VIA: from the piece to any place within TAP_REACH of a pad of it on a layer its net
            # pours on (where the pour is the net's), or to a via the net has within the reach
            zl, pts, own_v, more = s['tap']
            reach_ = s.get('reach', TAP_REACH)    # (a piece's join: its gap to the main body more -- piece_joins)
            kr = max(1, int(round(reach_ / h)))
            tgt, wide_open = {li * N + cell(*pt) for pt, li in more if here(pt)}, []
            # (the cells asked, a box for each of `pts`: the reach round a pad, or a finger's own)
            boxes = [(G(x) - I0 - kr, G(y) - J0 - kr, G(x) - I0 + kr, G(y) - J0 + kr) for x, y in pts]
            if s.get('finger'):
                x0, y0, x1, y1 = s['finger']
                up, down = (lambda v: int(math.ceil(v / h - 1e-6))), (lambda v: int(math.floor(v / h + 1e-6)))
                pts, boxes, own_v = [((x0 + x1) / 2.0, (y0 + y1) / 2.0)], [(up(x0) - I0, up(y0) - J0, down(x1) - I0, down(y1) - J0)], ()
            for (x, y), (i0, j0, i1, j1) in zip(pts, boxes):
                jj, ii = np.meshgrid(np.arange(max(j0, 0), min(j1, H - 1) + 1), np.arange(max(i0, 0), min(i1, W - 1) + 1), indexing='ij')
                jj, ii = jj.reshape(-1), ii.reshape(-1)
                for li, where in zl:
                    ok = np.ones(len(jj), dtype=bool) if where is None else \
                        where.contains_xy((ii + I0) * h, (jj + J0) * h)
                    # (a place on the pour that is not in another net's reach: a leg may END on a cell closed to it
                    # -- its own pad's --, and a track's end there would stand nearer that copper than the spacing)
                    at_ = li * N + jj[ok] * W + ii[ok]
                    its = OWN.take(at_)
                    wide_open.append(at_[(its == 0) | (its == s['nid'])].astype(np.int32))
                for vx, vy in own_v:
                    if math.hypot(vx - x, vy - y) <= reach_ and here((vx, vy)) and any(
                            where is None or bool(where.contains_xy(np.array([vx]), np.array([vy]))[0])
                            for _li, where in zl):
                        tgt.update(L * N + cell(vx, vy) for L in routable)
            s['tie'] = set()
            for p, li, q in s.get('large') or ():
                # (to the large pad of its own part: its cells a track's end stands in with all its width, near the pin)
                r_, half = reach_ + max(q.size_x, q.size_y) / 2.0, math.hypot(p.size_x, p.size_y) / 2.0
                (i0, i1), (j0, j1) = ((max(int(math.ceil(max(a - r_, b - half) / h)) - o, 0), min(int(math.floor(min(a + r_, b + half) / h)) - o, n - 1))
                                      for a, b, o, n in ((q.global_x, p.global_x, I0, W), (q.global_y, p.global_y, J0, H)))
                s['tie'] |= {u for j in range(j0, j1 + 1) for i in range(i0, i1 + 1) for u in (li * N + j * W + i,)
                             if OWN[u] in (0, s['nid']) and point_depth_in_pad((i + I0) * h, (j + J0) * h, p) >= track / 2.0 - 1e-6}
            tgt = _joined_cells([_sorted_cells(tgt | s['tie']), *wide_open])
            tgt = tgt[~among(tgt, _sorted_cells(srcpt))]
            s['tparts'] = [(tgt, sorted({(G(x) - I0, G(y) - J0) for x, y in pts}
                                        | {(G(x) - I0, G(y) - J0) for (x, y), _li in more}))] if len(tgt) else []
            if not len(tgt):
                s['src'] = []
        if start_reach is not None and s['nid'] not in (whole or ()):
            # A START alone: from the net's piece on ONE layer (an escape with no via) to another layer, within
            # `start_reach` of that piece -- the via that opens every layer to it, and no more of its route
            one = [(cop, dots) for cop, dots in [s['own']] + list(s['parts'])
                   if len({li for *_p, li in cop} | {li for _pt, li in dots}) == 1]
            if not one:
                s['src'], s['tparts'] = [], []
                return
            at = cells_of(*one[0], s['nid'])
            li0 = next(iter(at)) // N
            kr = max(1, int(round(start_reach / h)))
            tgt = set()
            for u in at:
                j_, i_ = divmod(u % N, W)
                for L in routable:
                    if L != li0:
                        tgt.update(L * N + jj * W + ii for jj in range(max(j_ - kr, 0), min(j_ + kr, H - 1) + 1)
                                   for ii in range(max(i_ - kr, 0), min(i_ + kr, W - 1) + 1))
            s['src'] = sorted(at)
            s['tparts'] = [(_sorted_cells(tgt), sorted({(u % N % W, u % N // W) for u in at}))]

    kin = collections.defaultdict(list)           # (the taps of each poured net)
    BARE = [dict.fromkeys(('stamp', 'vstamp', 'tn', 'vstamp_s', 'tn_s'), NOTHING)] * len(C)     # (the ground of no route: stamp)
    for s in starts:
        ready(s)

    def lane(s, sign):
        """a lane's copper (`s`, of `lanes`) on the tables (made once): its tracks' and vias' reach, as a route's, at
        LANE times a route's price -- taken off while its own net's route is found"""
        if 'l_st' not in s:
            # (as the walls are drawn: a cell is in the lane's reach where a track's centre -- a via's -- there is
            # nearer the lane's copper than the spacing)
            one = {s['nid']}
            p_t = painted(one, C[0], track, axis_steps=True)
            p_v = (painted(one, C[0], via, via_mover=True) != 0).any(axis=0)
            p_t[[li for li in range(nL) if LC[li] <= 0]] = 0
            core, vst = set(), set()
            for x1, y1, x2, y2, li in s['tracks']:
                if LC[li] <= 0:
                    continue
                k = max(1, int(math.hypot(x2 - x1, y2 - y1) / h * 2))
                for t in range(k + 1):
                    u = li * N + cell(x1 + (x2 - x1) * t / k, y1 + (y2 - y1) * t / k)
                    core.update((u, u + 1, u - 1, u + W, u - W))
            for x, y in s['vias']:
                idx = cell(x, y)
                vst.update((idx + AT[0].vv[0]).tolist())
                if RG is not None and 0 <= idx < N and NEAR_RG[idx]:
                    for to in past(AT[0].X_VV, np.array([idx]), VF[[idx]], VF):
                        vst.update(to.tolist())
            s['l_st'], s['l_tn'] = (np.flatnonzero(a).astype(np.int32) for a in (p_t, p_v))
            s['l_core'], s['l_vst'] = _sorted_cells([u for u in core if 0 <= u < nL * N]), _sorted_cells([i for i in vst if 0 <= i < N])
        for key, tab in (('l_st', LREACH), ('l_tn', LTN), ('l_vst', LVN)):
            tab.add(s[key], sign)
        for key, k_ in (('l_st', SQUEEZE * LANE), ('l_core', SQUEEZE * CROSS * LANE)):
            USE.add(s[key], sign * k_)
        for key, k_ in (('l_vst', 2 * LANE), ('l_tn', LANE)):
            for tab in (VUSE, VUSE_S):
                tab.add(s[key], sign * k_)

    # (every lane net's copper, the nets with nothing left to route among them)
    lane_of = {nid: dict(nid=nid, name=pcb.nets[nid].name,
                         tracks=[(sg.start_x, sg.start_y, sg.end_x, sg.end_y, lidx[sg.layer]) for sg in segs[nid]
                                 if sg.layer in lidx], vias=[(v.x, v.y) for v in vias[nid]])
               for nid in sorted(soft) if nid in pcb.nets}
    lanes = list(lane_of.values())
    for s in lanes:
        lane(s, +1)
    # THE SHORT JOINS OF THE NETS LEFT TO THE SEARCH (`joins` [(x1, y1, x2, y2, layer, width)], short_joins): two pads
    # of a net the plan does not route -- a width held, a rule's -- on one layer and a short way apart, which the
    # router joins after every route and via of the plan is laid. Their straight way is priced as a lane's copper is
    # (its reach, its line, a via in its reach), for the routes and the supply pads' vias alike: laid across it, a
    # supply pad's via fenced a pad off the pad of its net beside it, and the router found no other way to it
    def price_joins(joins_, sign):
        """the short joins `joins_` priced (`sign` +1) or their price taken off again (-1) -> how many"""
        segs_j = [types.SimpleNamespace(start_x=x1, start_y=y1, end_x=x2, end_y=y2, width=w, layer=L, net_id=-8)
                  for x1, y1, x2, y2, L, w in joins_ or () if L in lidx and LC[lidx[L]] > 0]
        if not segs_j:
            return 0
        fake_j = types.SimpleNamespace(nets={}, segments=segs_j, vias=[])
        core_j = set()
        for sg in segs_j:
            li = lidx[sg.layer]
            k = max(1, int(math.hypot(sg.end_x - sg.start_x, sg.end_y - sg.start_y) / h * 2))
            for t in range(k + 1):
                u = li * N + cell(sg.start_x + (sg.end_x - sg.start_x) * t / k, sg.start_y + (sg.end_y - sg.start_y) * t / k)
                core_j.update(u_ for u_ in (u, u + 1, u - 1, u + W, u - W) if 0 <= u_ < nL * N)
        for t in AT:
            p_t = painted({-8}, t.c, track, of=fake_j)
            p_t[[li for li in range(nL) if LC[li] <= 0]] = 0
            tn_j = np.flatnonzero((painted({-8}, t.c, via, of=fake_j, via_mover=True) != 0).any(axis=0))
            for idx_, k_, at_via in ((np.flatnonzero(p_t.reshape(-1)), SQUEEZE * LANE, False),
                                     (np.fromiter(sorted(core_j), dtype=np.int64, count=len(core_j)), SQUEEZE * CROSS * LANE,
                                      False),
                                     (tn_j, LANE, True)):
                for tab in (t.VUSE, t.VUSE_S) if at_via else (t.USE,):
                    tab.add(idx_, sign * k_)
        return len(segs_j)

    n_j = price_joins(joins, +1)
    if n_j:
        rep['joins'] = n_j

    def own_vias(path):
        """the places a way changes layer: its vias"""
        return {u % N for a, u in zip(path, path[1:]) if a is not None and u is not None and a % N == u % N and a != u}

    def shut_own(at):
        """the via sites within the drill hole-to-hole floor of the vias `at`, closed: -> what they were"""
        u = [i for i in sorted({i + o for i in at for o in own_off} - set(at)) if 0 <= i < N]
        old = VOWN.take(u)
        VOWN.put(u, -1)
        return u, old

    def open_own(shut):
        for u, old in reversed(shut):
            VOWN.put(u, old)

    # (the nets that do without the small via: their own rules ask a larger one, or a larger hole, than the least their ladder has)
    from fab_tiers import escalation_rungs
    no_small = {nid for nid in want | tapn if small is not None and not any(
        r['via_diameter'] <= small[0] + 1e-9 and r['via_drill'] <= small[2] + 1e-9
        for r in escalation_rungs(len(pcb.board_info.copper_layers) or 2, extra_floors=config.rule_floors(nid)))}
    boxed_in = set()      # (nets a leg of which found no way while their own SMD pads were closed to their vias)

    def siblings(s):
        """THE OTHER TAPS OF A SUPPLY PAD'S NET with a way that comes near it. Copper of one net may touch: they are no foes.
        Taken for foes, two pins of a rail side by side each ran a track of its own a pitch from the other's, in the corner
        where a signal had its one way out"""
        if not s.get('tap'):
            return []
        its = s['srcpt']
        if 'at' not in s:
            ii, jj = [u % N % W for u in its], [u % N // W for u in its]
            r_ = int(math.ceil((s.get('reach', TAP_REACH) + 2 * AT[-1].sep) / h))
            s['at'] = (min(ii) - r_, min(jj) - r_, max(ii) + r_, max(jj) + r_) if ii else (0, 0, -1, -1)
        a = s['at']
        b = s.get('box') if s.get('path') else None
        a = a if b is None else (min(a[0], b[0]), min(a[1], b[1]), max(a[2], b[2]), max(a[3], b[3]))
        return [t for t in kin[s['nid']] if t is not s and t['path'] and t['box'][0] <= a[2] and a[0] <= t['box'][2]
                and t['box'][1] <= a[3] and a[1] <= t['box'][3]]

    def lift(t, sign):
        """the price of the way of `t`'s ground taken off the search's tables (-1) or put back (+1)"""
        charge(AT[LV[t['nid']]], t['on'][LV[t['nid']]], t['weight'], sign)

    def search(s, pf, first=False, hold=()):
        """search_own, with the other taps of its net near it lifted: a step on their copper costs KIN of a step, a via at one
        of theirs nothing more, and none stands within the drill floor of theirs"""
        turn(s)
        if ways and not hold and not first:
            hold = begins_with(s)
        its = siblings(s) if fast is not None else []
        s['kin_vias'] = set()
        picked.clear()
        held_ = {i for leg in hold for i in own_vias(leg)}
        tiny = {i for i in s.get('tiny') or () if i in held_}
        try:
            with own_free(s['nid']):
                out = search_kin(s, pf, first, hold, its)
            if out and out[-1] in s.get('tie', ()) and h * sum(1.0 if abs(a - b) in (1, W) else SQ2 for a, b in zip(out, out[1:])) > TIE_MM:
                every, tie = s['tparts'], _sorted_cells(s['tie'])
                s['tparts'] = [(t, xy) for t, xy in ((t[~among(t, tie)], xy) for t, xy in every) if len(t)]
                out = s['tparts'] and search_kin(s, pf, first, hold, its) or None
                s['tparts'] = every
            return out
        finally:
            for t in its:
                tiny |= {i for i in t.get('tiny') or () if i in t['vat']}
            s['tiny'] = tiny | {i for i in picked if i not in held_ and not any(i in t['vat'] for t in its)}

    cheapest = [0.0]                    # (no history on the search's tables is below it)

    def search_kin(s, pf, first, hold, its):
        if not its:
            return search_own(s, pf, first, hold)
        cells = np.unique(np.asarray([u for t in its for u in t['path'] if u is not None], dtype=np.int64))
        at = sorted({i for t in its for i in own_vias(t['path'])})
        for t in its:
            lift(t, -1)
        was, vwas = HIST.take(cells), VHIST.take(at)
        HIST.put(cells, OWN_TAP)
        VHIST.put(at, OWN_TAP)
        cheapest[0] = KIN - 1.0
        s['kin_vias'] = set(at)
        try:
            return search_own(s, pf, first, hold)
        finally:
            cheapest[0] = 0.0
            HIST.put(cells, was)
            VHIST.put(at, vwas)
            for t in its:
                lift(t, +1)

    def search_own(s, pf, first=False, hold=()):
        """the net's route (search_net) -- and where a leg of it found no way, its own SMD pads opened to its via for
        good and the net searched again: opened here, with no keep-out or own via's floor holding a place closed, so
        that each stays closed while it binds and nothing closes a pad again when it lets go. `first`: its first leg
        alone (search_net). `hold`: the legs of the route it has that stand"""
        nonlocal VOWN
        nid = s['nid']
        if s.get('flat'):                     # (a leg that stays on its pads' layer: no place for a via)
            run_v, VOWN = VOWN, NO_VIA
            try:
                return search_net(s, pf, first, hold)
            finally:
                VOWN = run_v
        if in_turn[0] and VOWN_S is not None and nid not in no_small:
            s['small'] = True                 # (in the placing every route may have the floor's via where it is cheaper)
        if s.get('small'):
            run_v, VOWN = VOWN, VOWN_S
            try:
                return search_net(s, pf, first, hold)
            finally:
                VOWN = run_v
        out = search_net(s, pf, first, hold)
        if nid in boxed_in:
            boxed_in.discard(nid)
            VOWN.put(pad_vias.pop(nid, []), nid)
            no_way.difference_update([k for k in no_way if k[0] == nid])
            out = search_net(s, pf, first, hold)
        if VOWN_S is not None and not first and not s['full'] and nid not in no_small:
            # (no way with the run's via, or none to every piece: from what it reaches on, asked with the small one)
            s['small'] = True
            no_way.difference_update([k for k in no_way if k[0] == nid])
            legs = _legs(out)
            out = search_own(s, pf, first, legs)
            s['small'] = bool(out) and out != [u for k, leg in enumerate(legs) for u in ([None] if k else []) + leg]
        return out

    def standing(hold, parts):
        """THE LEGS OF A NET'S TREE THAT STAND ONCE SOME ARE TAKEN UP: of the legs `hold`, those whose two ends are on one
        of the net's pieces `parts` ([the cells of each]) or on another of them -- a leg that began on one taken up ends in
        nothing, and goes with it -- and what they join: (the legs, [(the pieces' numbers, the legs) a group])"""
        hold = list(hold)
        while True:
            cells, cols = [set(leg) for leg in hold], [own_vias(leg) for leg in hold]
            on = [[[('p', i) for i, p in enumerate(parts) if _holds(p, u)]
                   + [('l', j) for j in range(len(hold)) if j != k and (u in cells[j] or u % N in cols[j])]
                   for u in (leg[0], leg[-1])] for k, leg in enumerate(hold)]
            keep_ = [k for k in range(len(hold)) if all(on[k])]
            if len(keep_) == len(hold):
                break
            hold = [hold[k] for k in keep_]
        root = {}

        def find(n):
            while root.setdefault(n, n) != n:
                n = root[n]
            return n
        for i in range(len(parts)):
            find(('p', i))
        for k, ends in enumerate(on if hold else ()):
            for n in ends[0] + ends[1]:
                root[find(n)] = find(('l', k))
        groups = collections.defaultdict(lambda: ([], []))
        for kind, i in sorted(root):
            groups[find((kind, i))][kind == 'l'].append(i)
        return hold, list(groups.values())

    def near_first(src, left):
        """the pieces `left` [(cells, points)] by how far their points are from the cells `src`, the nearest first"""
        if len(left) < MAX_PADS:
            return left
        S = np.fromiter(src, dtype=np.int64, count=len(src)) % N
        si, sj = (S % W)[None, :], (S // W)[None, :]

        def far(x):
            P = np.asarray(x, dtype=np.int64)
            return int(np.maximum(np.abs(P[:, :1] - si), np.abs(P[:, 1:] - sj)).min())
        return [left[k] for k in sorted(range(len(left)), key=lambda k: (far(left[k][1]), k))]

    def search_net(s, pf, first=False, hold=()):
        """the net's route: its legs' cells one leg after another, None between two -- found with the keep-outs that
        bind the net closed to it (keep_off), as the router's own search of the net is. A leg after the first rides
        the vias of the legs before it (a barrel joins every layer: its cells are the net's copper) and lays none
        within the drill hole-to-hole floor of one: two vias of a net may touch, their drills may not (the base map
        holds the floor from every via and hole already on the board, the net's own too). `hold`: legs of the route the
        net had, which stand: its pieces are joined by them, and only the rest is searched."""
        out, src, left = [], list(s['src']), list(s['tparts'])
        if not src:
            return None
        held_v = set(s.get('kin_vias') or ())
        if hold:
            legs, groups = standing(hold, [set(src)] + [t for t, _x in left])
            col = lambda at: [k * N + i for i in sorted(at) for k in routable]                # noqa: E731
            tparts, left = left, []
            for its, ks in groups:
                on = [u for k in ks for u in legs[k]] + col({i for k in ks for i in own_vias(legs[k])})
                if 0 in its:
                    src = src + [u for i in its if i for u in tparts[i - 1][0].tolist()] + on
                else:
                    left.append((_joined_cells([_sorted_cells(set(on)), *(tparts[i - 1][0] for i in its)]), [xy for i in its for xy in tparts[i - 1][1]]
                                 + [(u % N % W, u % N // W) for k in ks for u in legs[k][::8] + legs[k][-1:]]))
            for leg in legs:
                out += ([None] if out else []) + leg
                held_v |= own_vias(leg)
        with across(s['nid']), keep_off(s['nid']):
            if tables.held[0]:
                # (a leg may end on a cell closed otherwise -- its own pad's, where a neighbour's reach lies over
                # it --, never on one a keep-out closes to it: such a cell is no target)
                left = [(tables.unshut(t), x) for t, x in left]
            reach = [(t, x) for t, x in left if len(t)]
            lost = len(reach) < len(left)
            left = reach
            shut = [shut_own(held_v)] if held_v and left else []       # (no via too near theirs but at theirs)
            walled = []                       # (pieces with no way of their own to any other)
            try:
                while left:
                    # (A LEG IS ASKED FOR THE PIECES NEAREST THE TREE, MAX_PADS less one at a time: asked for all sixty of
                    # a supply's at once, every leg's window was the whole net's box and every cell's estimate the least
                    # of sixty -- a third of a plan's time went to that one net)
                    path = None
                    todo = near_first(src, left)
                    while path is None and todo:
                        some, todo = todo[:MAX_PADS - 1], todo[MAX_PADS - 1:]
                        path = search_leg(s['nid'], pf / SQUEEZE, src, _joined_cells([t for t, _x in some]),
                                          [xy for _t, x in some for xy in x], s.get('contested', 0))
                    if path is None and not out and len(left) > 1:
                        # (the piece the tree begins on is walled in: it begins on the next, and this one is left)
                        walled.append(src)
                        src, left = left[0][0].tolist(), left[1:]
                        continue
                    if path is None or len(path) < 2:
                        break
                    out += ([None] if out else []) + path
                    if first:
                        # (the first leg alone: whether the net has a way at all -- plan_routes' `verdict`)
                        break
                    done = [_holds(t, path[-1]) for t, _x in left]
                    src = src + path + [u for (t, _x), d in zip(left, done) if d for u in t.tolist()]
                    left = [its for its, d in zip(left, done) if not d]
                    at = own_vias(path)
                    if left and at:
                        src += [k * N + i for i in sorted(at) for k in routable]
                        shut.append(shut_own(at))
            finally:
                open_own(shut)
        s['full'] = bool(out) and not left and not lost and not walled
        return out or None

    def window(src, tgt, grow=0, near=True):
        """A SEARCH'S WINDOW: the box of a leg's targets and of its sources NEAR them -- those within WIN_MM of the
        nearest --, WIN_MM wider each side (or WIN_SPAN of its longer side): (i0, j0, i1, j1). The plan's way for a leg
        lies within it, or the leg is the router's -- as a route the rounds cannot settle is. Unbounded, a leg with no
        way, or one whose least way crossed what it might not, searched the whole board first: twelve such
        searches were 43 s of a 342-route round's 66 s, and the same ten or so, each a whole board's worth, 45 s of
        every round after.
        (...and of the sources NEAR the targets, not all of them: a leg's sources are all of its net's copper -- a
        lane laid by an earlier step, the legs a rail's route has laid before -- and a stub from a 22 mm lane's end to
        its pack 2 mm off searched a box the lane's length, grown to four times its margin when contested: the board,
        ~10 s a search. Five such stubs that the rounds never settled were 1900 s of a pass; with the near window the
        same rounds, the same counts each, 230 s. `near` False: the box of every source, as the widest window a leg
        with no way is asked again in -- a leg boxed in reads so as before)"""
        S, T = np.fromiter(src, dtype=np.int64, count=len(src)) % N, tgt % N
        si, sj, ti, tj = S % W, S // W, T % W, T // W
        if near and len(S) and len(T):
            a0, b0, a1, b1 = ti.min(), tj.min(), ti.max(), tj.max()
            d = np.maximum(np.maximum(np.maximum(a0 - si, si - a1), 0), np.maximum(np.maximum(b0 - sj, sj - b1), 0))
            keep = d <= int(d.min()) + int(math.ceil(WIN_MM / h))
            si, sj = si[keep], sj[keep]
        (i0, i1), (j0, j1) = ((min(int(a.min()) for a in its if len(a)), max(int(a.max()) for a in its if len(a))) for its in ((si, ti), (sj, tj)))
        m = max(int(math.ceil(WIN_MM / h)), int(WIN_SPAN * max(i1 - i0, j1 - j0)))
        m *= min(WIN_MAX, 1 + grow // WIN_GROW)
        return max(0, i0 - m), max(0, j0 - m), min(W - 1, i1 + m), min(H - 1, j1 + m)

    no_way = set()      # (a net and its leg's targets the whole board has no way to: searched again, the same answer)

    def search_leg(nid, pf, src, tgt, txy, grow=0):
        # (NO WAY IN ITS WINDOW: asked again in its widest, once -- the window a route the rounds cannot settle grows
        # to (WIN_MAX). A route its first window boxed in was never on shared ground, so its window never grew, and it
        # read "no way" where a way round stood a little wider: five of thirteen such nets of a board had one. Asked of
        # the whole board instead, each such search was a whole board's worth, a pass after pass: the plan three times
        # as long. No way there is that net's for those targets from then on: the cells a route may take do not change
        # in the rounds, only their prices -- but for the drill floor round its own vias of the legs before, which a
        # leg's order can move; a leg boxed in once is not asked again)
        key = (nid, hash(tgt.tobytes()))
        if key in no_way:
            return None
        win_ = window(src, tgt, grow)
        way = search_leg_in(nid, pf, src, tgt, txy, win_)
        wide_ = window(src, tgt, WIN_GROW * (WIN_MAX - 1), near=False)
        if way is None and wide_ != win_:
            way = search_leg_in(nid, pf, src, tgt, txy, wide_)
        if way is None and wide_ != win_:
            no_way.add(key)
        if way is None and pad_vias.get(nid):
            boxed_in.add(nid)               # (its own pads opened once its search is over: search)
        return way

    picked = set()                      # (the places of the vias of the ways found that have the floor's size)

    def search_leg_in(nid, pf, src, tgt, txy, win):
        """the leg within its window; `picked`: which of its vias are the floor's, where the net may have that (search_own)"""
        way, more = search_leg_at(nid, pf, src, tgt, txy, win), dearer(nid)
        for i_ in own_vias(way) if way else ():
            if fast is None:
                its = VOWN_RUN[i_] not in (0, nid)
            elif VOWN is VOWN_S:
                v = PRICE[VHIST[i_]] + (VIA_NECK if VROOM is not None and VROOM[i_] > 0 else 0.0) + (more[3][more[2][i_]] if more else 0.0)
                its = VOWN_RUN[i_] not in (0, nid) or (1.0 + v + SMALL) * (1.0 + pf * VUSE_S[i_]) < (1.0 + v) * (1.0 + pf * VUSE[i_])
            else:
                continue
            (picked.add if its else picked.discard)(i_)
        return way

    def search_leg_at(nid, pf, src, tgt, txy, win):
        """the leg found, by the crate's search where it is there. That one reads what makes ground dear to the net besides:
        a step costs NECK more in the room another net's wide route has, and where a net of a width of its own has none for it
        (`tight`), a via as much more in such a room; and where the net may have the floor's via, each place stands at the
        cheaper of the two, the run's where it fits, the floor's at SMALL vias more, each at the price of the routes in ITS
        reach"""
        wi0, wj0, wi1, wj1 = win
        tick()
        more = dearer(nid)
        if fast is not None:
            theirs, who, _disc, r_ = tight[wide[nid]] if nid in wide else (None,) * 4
            return fast(OWN, VOWN, USE, VUSE, (HIST, VHIST, PRICE), INZ_A, LC_TAP if nid in tapn else LC, W, nid, h, cmin, via_mm * cmin,
                        pf, list(src), tgt, list(txy), [], win, shut=tables.shut(), besides=more,
                        room=None if ROOM is None else (ROOM, NECK, VROOM, VIA_NECK),
                        tight=None if theirs is None else (theirs, who, r_),
                        small=(VOWN_RUN, VUSE_S, SMALL) if VOWN is VOWN_S else None, least=cheapest[0])

        def hf(idx):
            j, i = divmod(idx, W)
            d = 10 ** 9
            for ti, tj in txy:
                di, dj = abs(ti - i), abs(tj - j)
                d = min(d, max(di, dj) + (SQ2 - 1) * min(di, dj))
            return d * h * cmin
        shut_ = tables.shut()

        def own_at(u, tab=OWN, its=shut_[0]):
            return -1 if its[u] else tab[u]
        g, par, heap, tgt = {}, {}, [], set(tgt.tolist())
        for u in src:
            g[u] = 0.0
            heapq.heappush(heap, (hf(u % N), 0.0, u))
        best, best_end = INF, None
        while heap:
            f, gu, u = heapq.heappop(heap)
            if f >= best:
                break
            if gu > g.get(u, INF):
                continue
            if u in tgt:
                best, best_end = gu, u
                continue
            li, idx = divmod(u, N)
            lc = (LC_TAP if nid in tapn else LC)[li]
            for d, sl, o1, o2 in MOVES:
                v = u + d
                o = own_at(v)
                if o != 0 and o != nid and v not in tgt:
                    continue
                if o1:
                    a, b = own_at(u + o1), own_at(u + o2)
                    if (a != 0 and a != nid) or (b != 0 and b != nid):
                        continue
                gv = gu + sl * lc * (1.0 + PRICE[HIST[v]] + (more[1][more[0][v]] if more else 0.0)) * (1.0 + pf * USE[v])
                vi = idx + d
                if not INZ[vi] or not (wi0 <= vi % W <= wi1 and wj0 <= vi // W <= wj1):
                    continue
                if gv < g.get(v, INF):
                    g[v] = gv
                    par[v] = u
                    heapq.heappush(heap, (gv + hf(vi), gv, v))
            vo = own_at(idx, VOWN, shut_[1])
            if vo == 0 or vo == nid:
                gv = gu + via_mm * cmin * (1.0 + PRICE[VHIST[idx]] + (more[3][more[2][idx]] if more else 0.0)) * (1.0 + pf * VUSE[idx])
                hv = hf(idx)
                for k in routable + shut if nid in tapn else routable:
                    v = k * N + idx
                    if k != li and gv < g.get(v, INF) and own_at(v) in (0, nid):
                        g[v] = gv
                        par[v] = u
                        heapq.heappush(heap, (gv + hv, gv, v))
        if best_end is None:
            return None
        path = [best_end]
        u = par.get(best_end)
        while u is not None:
            path.append(u)
            u = par.get(u)
        return path[::-1]

    def along(cells, rim):
        """the cells within a reach (`rims`) of the cells of a leg, one after the other: some of them more than once"""
        step = np.diff(cells)
        on = [step == d for d in STEPS]
        first = np.concatenate(([True], ~np.logical_or.reduce(on))) if len(cells) else np.zeros(0, dtype=bool)
        return [(cells[first][:, None] + rim[0][None, :]).reshape(-1)] + [
            (cells[1:][at][:, None] + r[None, :]).reshape(-1) for at, r in zip(on, rim[1]) if at.any()]

    def _within(parts, hi):
        a_ = np.concatenate([p_.astype(np.int32, copy=False) for p_ in parts]) if parts else NOTHING
        return _each_once(a_[(a_ >= 0) & (a_ < hi)])

    def yields(s):
        """A NET THAT CAN BE KEPT IN PART GIVES WAY FIRST: a tree of many pieces, or a supply's. It is placed last, its ground is
        cheap to the others, theirs dear to it, and its legs on another's ground go. On equal terms one leg of a supply of
        sixty pads cost a memory's lane"""
        return not s.get('tap') and (len(s['tparts']) >= MAX_PADS or s['nid'] in wide and len(s['tparts']) > 1)

    in_turn = [False]                             # (the rounds are over: who waits is placed)

    asked_ = getattr(config, 'net_priorities', None) or {}
    least = min((asked_.get(s['nid'], 0) for s in starts), default=0)

    def rank_of(s):
        """how far the net's --net-priority stands above the least of the plan's: 0 for every net where none is given"""
        return asked_.get(s['nid'], 0) - least

    def weight(s):
        """what a route's ground costs another: (a cell within its pitch, a place too near one of its vias, one among its
        tracks), as many times that as its net's priority stands above the least. In the placing it is lifted, and each time
        it has been placed its ground is dearer"""
        q_, p_ = 1 if yields(s) else SQUEEZE, 1 + rank_of(s)
        if in_turn[0]:
            p_ *= s.get('placed', 0) + 1
        return q_ * p_, 2 * p_, p_, 2 * p_, p_

    def charge(t, on, weights, sign):
        """what the search of a net that keeps t.c pays for the ground `on` of a route, put on its tables (+1) or taken off (-1): a
        cell SQUEEZE for each route in reach; a via 1 for each route whose track it would stand among, 2 for each via too near"""
        for (key, tab), k_ in zip((('stamp', t.USE), ('vstamp', t.VUSE), ('tn', t.VUSE), ('vstamp_s', t.VUSE_S), ('tn_s', t.VUSE_S)),
                                  weights if fast is not None else (SQUEEZE, 2, 1, 2, 1)):
            if k_:
                tab.add(on[key], sign * k_)

    def taken(t, ways, vat, tiny):
        """THE GROUND A ROUTE TAKES FROM A NET, the two keeping t.c from one another, {the kind (BARE): the sorted cells}: `ways` its
        tracks' cells a leg, `vat` its vias' places, `tiny` those of the floor's"""
        st, vst, tn, vst_s, tn_s = [], [], [], [], []
        vst_x, tn_x = [], []
        if RG is not None and vat:
            # (...and what a rule region's pairs take past those: the module's text)
            V = np.fromiter(vat, dtype=np.int32, count=len(vat))
            V = V[NEAR_RG[V]]
            for q in range(nL):
                st += [q * N + to for to in past(t.X_VT, V, VF[V], CF[q * N:q * N + N])]
            vst_x = past(t.X_VV, V, VF[V], VF)
        for T, TI in ways:
            st += along(T, t.tr_r)
            tn += along(TI, t.vs_r)
            if t.vs_sr is not t.vs_r:
                tn_s += along(TI, t.vs_sr)
            if RG is not None:
                U, I = (c_[NEAR_RG[TI]] for c_ in (T, TI))
                for q in np.unique(U // N).tolist():
                    on_ = U // N == q
                    st += [q * N + to for to in past(t.X_TT, I[on_], CF[U[on_]], CF[q * N:q * N + N])]
                tn_x += past(t.X_TV, I, CF[U], VF)
        vv_a, vv_ma, vv_sa = t.vv
        for at_, on_, run_, small__ in ((vat.difference(tiny), t.vs_all, vv_a, vv_ma), (vat.intersection(tiny), t.vs_all_s, vv_ma, vv_sa)) \
                if vat else ():
            V = np.fromiter(at_, dtype=np.int32, count=len(at_))
            st.append((V[:, None] + on_[None, :]).reshape(-1))
            vst.append((V[:, None] + run_[None, :]).reshape(-1))
            vst_s.append((V[:, None] + small__[None, :]).reshape(-1))
        among_ = _within(tn + tn_x, N)
        return dict(stamp=_within(st, nL * N), vstamp=_within(vst + vst_x, N), tn=among_, vstamp_s=_within(vst_s + vst_x, N),
                    tn_s=_within(tn_s + tn_x, N) if t.vs_sr is not t.vs_r else among_)

    def ground_of(nid, path, tiny):
        """THE GROUND THE WAY `path` OF THE NET TAKES from a net of each clearance of `C` -- from those of none larger than its own the
        same --, and its vias' places"""
        ways, vat, k = [], set(), LV[nid]
        for p in _legs(path):
            P = np.asarray(p, dtype=np.int32)
            I = P % N
            # (a cell of a via: its place that of the cell before it, on another layer, or that of the cell after)
            isv = np.zeros(len(P), dtype=bool)
            isv[1:] = (I[:-1] == I[1:]) & (P[:-1] != P[1:])
            isv[:-1] |= I[1:] == I[:-1]
            vat.update(I[isv].tolist())
            ways.append((P[~isv], I[~isv]))
        on = [taken(t, ways, vat, tiny) for t in AT[k:]]
        return on[:1] * k + on, vat

    def stamp(s, sign):
        """the route of `s` put on the tables (+1) or taken off (-1). `on`: the ground it takes from a net of each clearance of `C`"""
        if sign > 0:
            s['on'], s['vat'] = ground_of(s['nid'], s['path'], s.get('tiny') or ())
            s['weight'] = weight(s)
            s['room'] = room_of(s, s['path']) if ROOM is not None and s['nid'] in wide else None
            c_ = np.asarray([u for u in s['path'] if u is not None], dtype=np.int64) % N
            s['box'] = (int((c_ % W).min()), int((c_ // W).min()), int((c_ % W).max()), int((c_ // W).max()))
        if s.get('room') is not None:
            hold_room(s['room'], sign)
        for t, on in zip(AT, s['on']):
            for key, tab in (('stamp', t.REACH), ('vstamp', t.VNEAR), ('tn', t.TNEAR), ('vstamp_s', t.VNEAR_S), ('tn_s', t.TNEAR_S)):
                tab.add(on[key], sign)
            charge(t, on, s.get('weight') or (), sign)
        if sign < 0:
            s['on'], s['vat'] = BARE, set()

    def hold_firsts():
        """THE SHORT LEGS THAT STAND FIRST (`firsts`, held_first): each found on its pads' layer, before any route and clear of the ones
        before it, and its ground held (HOLD) for as long as the plan runs; its net's route begins with it (begins_with). `rep`: the names
        of those held, and of those with no way"""
        import held_first
        of_net = {s['nid']: s for s in starts if not s.get('tap')}
        for leg in firsts:
            s, name = of_net.get(leg.net_id), leg.why or 'a leg'
            if s is None or fast is None:
                continue
            if leg.others:
                ends = [[k for k, (pads_, _cu) in enumerate(pieces_of[leg.net_id]) if any(q is p for q in pads_ for p in side)] for side in (leg.ones, leg.others)]
                if not all(ends) or set(ends[0]) & set(ends[1]):
                    continue                      # (off the ground routed, or joined already)
                s = dict(nid=leg.net_id, name=name, flat=held_first.one_side(leg.ones[0], leg.others[0]), own=pieces_of[leg.net_id][ends[0][0]][1], parts=[pieces_of[leg.net_id][ends[1][0]][1]])
                ready(s)
            path = search(s, WALL)
            # (what the search noted of the net by the way holds for this question alone)
            boxed_in.discard(leg.net_id)
            no_way.difference_update([k for k in no_way if k[0] == leg.net_id])
            mm = h * sum(1.0 if abs(a - b) in (1, W) else SQ2 for way in _legs(path or ()) for a, b in zip(way, way[1:]) if (a - b) % N)
            on = path and s['full'] and (not leg.longest or mm <= leg.longest) and ground_of(leg.net_id, path, s.get('tiny') or ())[0]
            if not on:
                rep.setdefault('firsts_left', []).append(name)
                continue
            tiny = set(s.get('tiny') or ())
            ways[leg.net_id] += [(way, tiny & own_vias(way)) for way in _legs(path)]
            held[leg.net_id].append([wider(t, g, path, leg.width) if leg.width > track + 1e-9 else g for t, g in zip(AT, on)])
            hold_one(held[leg.net_id][-1], +1)
            rep.setdefault('firsts', []).append(name)
        for s in of_net.values():
            s['path'], s['full'] = None, False

    def begins_with(s):
        """A NET'S SEARCH BEGINS WITH ITS LEGS THAT STAND FIRST, those no other route stands on: they are its route's from then on, and the
        rest of the net is found to them"""
        t, out = AT[LV[s['nid']]], []
        for way, tiny in ways.get(s['nid'], ()) if not s.get('tap') and 'flat' not in s else ():
            at = own_vias(way)
            on = np.asarray([u for u in way if u % N not in at and u not in s['mine']], dtype=np.int64)
            if not t.REACH.any(on) and not any(
                    t.VNEAR_S[i] or t.TNEAR_S[i] if i in tiny else t.VNEAR[i] or t.TNEAR[i] for i in at):
                out.append(way)
                s['tiny'] = set(s.get('tiny') or ()) | tiny
        return out

    def wider(t, on, path, w_):
        """the ground `on` of the way `path`, from a net of the clearance t.c, where it is to be `w_` wide"""
        P = np.asarray([u for way in _legs(path) for u in way], dtype=np.int64)
        out = dict(on)
        for keys, r_, layered in ((('stamp',), (w_ + track) / 2.0 + t.c, True), (('tn', 'tn_s'), w_ / 2.0 + off_track(via, drill, max(t.c, k_vt)), False)):
            at = under_disc((P if layered else P % N) // W, P % W, ring_of(r_), W, H)
            for key in keys:
                out[key] = np.union1d(on[key], at).astype(np.int32)
        return out

    def hold_one(on, sign):
        for t, g in zip(AT, on):
            charge(t, g, (HOLD * SQUEEZE, HOLD * 2, HOLD, HOLD * 2, HOLD), sign)

    @contextlib.contextmanager
    def own_free(nid):
        """a net pays nothing for the legs of its own that are held"""
        legs_ = held.pop(nid, ())                 # (one search within another lifts them once)
        for on in legs_:
            hold_one(on, -1)
        try:
            yield
        finally:
            for on in legs_:
                hold_one(on, +1)
            if legs_:
                held[nid] = legs_

    def shared(s, lanes_too=True):
        """where the net's route stands on another's ground: its cells within a pitch of another route (the copper
        the net has, apart), and its vias within a via's spacing of another's or with another route's track in reach
        -- and, `lanes_too`, the same of a lane's copper (not its own net's)"""
        mine, tiny, k = s['mine'], s.get('tiny') or (), LV[s['nid']]
        t, its = AT[k], siblings(s) if s['path'] else ()
        if (s.get('line') or (None,))[0] is not s['path']:
            s['line'] = s['path'], np.asarray([u for u in (s['path'] or ())[1:] if u is not None], dtype=np.int64)
        U = s['line'][1]
        U = U[t.REACH.take(U) >= 2]
        if len(U) and len(its):
            U = U[t.REACH.take(U) - sum(among(U, o['on'][k]['stamp']) for o in its) >= 2]
        out = [u for u in U.tolist() if u not in mine]
        for i in s.get('vat', ()):
            near_v, near_t, kv_, kt_ = (t.VNEAR_S, t.TNEAR_S, 'vstamp_s', 'tn_s') if i in tiny else (t.VNEAR, t.TNEAR, 'vstamp', 'tn')
            of = lambda key: sum(bool(among(np.array([i]), o['on'][k][key])[0]) for o in its)          # noqa: B023,E731
            t_ = near_t[i] - bool(among(np.array([i]), s['on'][k][kt_])[0])
            if near_v[i] >= 2 and near_v[i] - of(kv_) >= 2 or t_ >= 1 and t_ - of(kt_) >= 1:
                out.append(('v', i))
        if soft and lanes_too and s['path']:
            mine_l = lane_of.get(s['nid']) or {}
            l_st, l_tn, l_vst = (mine_l.get(key, NOTHING) for key in ('l_st', 'l_tn', 'l_vst'))
            got = set(out)
            out += [u for u in s['path'][1:] if u is not None and u not in mine and u not in got and LREACH[u] - _holds(l_st, u) >= 1]
            out += [('v', i) for i in s.get('vat', ()) if ('v', i) not in got
                    and (LTN[i] - _holds(l_tn, i) >= 1 or LVN[i] - _holds(l_vst, i) >= 1)]
        return out

    def moment(what, on=(), **said):
        """what the movie of the run is told (route_trace.plan_watch), where the run is recorded: `what` was just done,
        the ways as they stand and the routes `on` another's ground"""
        if watch is not None:
            watch(what, starts, lambda ways: _ways_found(dict(N=N, W=W, I0=I0, J0=J0, h=h, layers=layers, nets=[
                dict(name=k, path=path) for k, path in ways.items()])), on, **said)
    watch = getattr(pcb, '_plan_watch', None)

    # The present price grows a round at a time and a shared cell's history a step a round: two routes that each
    # need the other's ground give way through the history, not through a price too high to cross.
    # A LATER PASS GOES ON AT THE PRICE THE ROUTES SETTLED AT: that price is what holds them apart. Begun again at the
    # first price, a route asked again for a supply via beside it leant on its neighbours, those on theirs, and the
    # settled plan came undone: 2 routes on shared ground, then 45, 146, 190 in three rounds of the pass after, which
    # had eight to rebuild what forty had made.
    price = [CROSSING * 2.0 * via_mm / (SQUEEZE * (2 * int((track + C[0] - 1e-9) / h) + 1) * h)]     # (over the cells across a track)

    def farther(s):
        """A SUPPLY PAD WITH NO PLACE FOR A VIA within TAP_REACH (a finger: in its column), `s`, asked once more: to its net's
        pours within WIN_MM, or to any copper of the net that a via or a plated hole joins to them, wherever it is. False where
        that was asked"""
        if not s.get('tap') or s.get('join') or s.get('reach'):
            return False
        s['finger'] = None
        zl, pts, own_v, more = s['tap']
        joined = {(pt, li) for pads_, seen in tap_pieces[s['nid']][1]
                  if any(q.drill for q in pads_) or any(pt in tap_pieces[s['nid']][2] for pt, _l in seen)
                  for pt, li in seen if li in routable}
        s['reach'] = WIN_MM
        s['tap'] = (zl, pts, own_v, sorted(set(more) | joined))
        ready(s)
        return True

    def clear_legs(s):
        """the legs of the net's route that stand on no other route's ground"""
        on = shared(s)
        cells, at = {u for u in on if not isinstance(u, tuple)}, {u[1] for u in on if isinstance(u, tuple)}
        return [leg for leg in _legs(s['path']) if not cells & set(leg) and not at & own_vias(leg)]

    # (the rounds and the placings are so many counted loops, one after the other: the bar rises through them all)
    progress = loops(progress)
    tell = progress or (lambda i, n, _what: tick(i, n))

    ended = {}                      # where the rounds ended for want of a gain: 'at' (the round, the price, the fewest routes on shared ground and when, the best round), 'lie' lying()

    def lying():
        """how every route lies and what is noted of it, for go_back"""
        return [dict(s) for s in starts]

    def go_back(lie, turns):
        """the routes as they lay (lying), the placing begun (TURNS) or not"""
        for s in starts:
            if s['path']:
                stamp(s, -1)
        in_turn[0] = turns
        no_way.clear()
        for s, was in zip(starts, lie):
            s.clear()
            s.update(was)
            if s.get('first'):
                hold_room(s['room'], +1)
            elif s['path']:
                stamp(s, +1)

    def negotiate(first, floor=None, patience=patience, at=None, idle=None):
        """the rounds: the routes `first` found, then each route on shared ground found again, a round at a time.
        `floor`: the routes the pass before left on shared ground -- a later pass is held to STALL_LATE rounds with no
        fewer than that. Measured on a board whose routes could not all be settled: each of three later passes ran
        its 25 rounds or more about the same 31-38 routes the first pass had left, 130 s a pass, while the few new
        supply vias it was for gave way in the first rounds. A LEG IS WHAT GIVES WAY, not the net: of a net's tree the legs
        on shared ground are taken up and searched again from the rest, which stands. Taken up whole for one leg, a
        tree of thirty pads laid all its ground anew each round, and the routes that had settled round it with it.
        `at`: they go on from there (`ended`'s, the routes as they lay then). `idle`: so many routes may be found again without
        fewer on shared ground than ever before"""
        pool = starts
        pf = price[0]
        best = None                 # (A PASS HANDS ON ITS BEST ROUND, not its last -- the routes on shared ground, the
                                    # price and the routes then, the latest of equals: two routes no price could part
                                    # pushed eighteen others onto shared ground in the twelve rounds after it)
        low, low_at = floor, 0      # (the fewest routes on shared ground a round has left, and when)
        begin = found = since = 0
        if at:
            begin, pf, low, low_at, best = at
        for it in range(begin, rounds):
            todo = list(first) if it == 0 else [s for s in pool if s['path'] and shared(s)]
            if not todo:
                break
            if it - low_at >= (patience if floor is None else STALL_LATE):
                if floor is None and not at:
                    ended.update(at=(it, pf, low, low_at, best), lie=lying(), found=found)
                # (A PASS THAT HAS STALLED: `patience` rounds with no fewer routes on shared ground than the fewest before.
                # A pass that settles its last two routes took 18 rounds from its low to 0; on a board whose routes
                # cannot all be settled the count stood within a few of 14 from round 44 to 60, and 45 rounds in a row
                # in the pass after -- the routes still sharing then are left to the router, as at the last round)
                break
            if idle is not None and since >= idle:
                break
            found += len(todo)
            since += len(todo)
            rep['rounds'] += 1
            for k, s in enumerate(todo):
                tell(k + 1, len(todo), f"Planning the nets together, round {rep['rounds']}")
                hold = clear_legs(s) if it and s['path'] and len(s['tparts']) > 1 else ()
                stamp(s, -1)
                if s['nid'] in lane_of:
                    lane(lane_of[s['nid']], -1)
                s['path'] = search(s, pf, hold=hold)
                if not s['path'] and farther(s):
                    s['path'] = search(s, pf)
                if s['nid'] in lane_of:
                    lane(lane_of[s['nid']], +1)
                if s['path']:
                    stamp(s, +1)
            if rep['rounds'] == 1:
                # (a leg that has none now has no way at all: no other net's route is laid yet but at a price)
                rep['parted'] = [s['name'] for s in pool if s['path'] and not s['full'] and not s.get('tap')]
            n_sh = n_on = 0
            for s in pool:
                on = shared(s) if s['path'] else ()
                if on:
                    n_on += 1
                    s['contested'] = s.get('contested', 0) + 1      # (its window the wider: window)
                fought_over(on)
                n_sh += len(on)
            if low is None or n_on < low:
                low, low_at, since = n_on, it, 0
            if best is None or n_on <= best[0]:
                best = (n_on, pf, [(s, s['path'], s['full'], s.get('tiny')) for s in pool])
            log(f"  plan round {rep['rounds']}: {len(todo)} route(s) found, {n_sh} shared cell(s), "
                f'{n_on} route(s) on shared ground, {time.time() - t0:.1f} s')
            moment('round', on=[s for s in pool if s['path'] and shared(s)] if watch is not None else (), n=rep['rounds'], found=len(todo))
            pf *= RISE
        if best is not None:
            price[0] = best[1]
            for s, path, full, tiny in best[2]:
                if s['path'] is not path:
                    stamp(s, -1)
                    s['path'], s['full'], s['tiny'] = path, full, tiny
                    if path:
                        stamp(s, +1)

    def beside(a, b):
        """whether routes that lie in the boxes `a` and `b` may stand on one another's ground"""
        m = int(AT[-1].r_vv / h) + int(AT[-1].r_vs / h) + 2
        return a[0] <= b[2] + m and b[0] <= a[2] + m and a[1] <= b[3] + m and b[1] <= a[3] + m

    def foes_of(s, told=None):
        """the routes standing whose ground the route of `s`, just laid, stands on, or that stand on its. `told`: {a route's id: its `shared`}, where that is known"""
        asked = shared if told is None else lambda o: told[id(o)]
        on = asked(s)
        tiny, k = s.get('tiny') or (), LV[s['nid']]
        cells = np.asarray([u for u in on if not isinstance(u, tuple)], dtype=np.int64)
        at, at_s = (np.asarray([u[1] for u in on if isinstance(u, tuple) and (u[1] in tiny) == k_], dtype=np.int64) for k_ in (False, True))
        out = []
        for o in starts:
            if o is s or o['nid'] == s['nid'] or not o['path'] or not beside(o['box'], s['box']):
                continue
            its = o['on'][k]                       # (its ground for a net of the clearance s keeps)
            if among(cells, its['stamp']).any() or any(among(at, its[k_]).any() for k_ in ('vstamp', 'tn')) \
                    or any(among(at_s, its[k_]).any() for k_ in ('vstamp_s', 'tn_s')) or asked(o):
                out.append(o)
        return out

    def take_up(o):
        """the route `o` taken up where it stands on another's ground: of a net's tree the legs that stand clear stay, and what
        they join"""
        legs = standing(clear_legs(o), [set(o['src'])] + [t for t, _x in o['tparts']])[0] if len(o['tparts']) > 1 else []
        stamp(o, -1)
        path = []
        for leg in legs:
            path += ([None] if path else []) + leg
        o['path'], o['full'] = path or None, False
        if path:
            stamp(o, +1)

    def place(asked):
        """WHO IS LEFT IS PLACED, one at a time: the route in turn is found on the ground as it stands, may stand on
        another's at that one's price (weight), and lifts it; the lifted one waits for its turn. Each placing makes that
        route's ground dearer for good, and each cell fought over dearer still, so two that lift one another part. In the
        rounds they all move at once, at one price for all, and a dozen went round and round for sixty of them.
        `asked`: these wait and the others stand, but for those on shared ground, of which the ones with the fewest foes stand and
        the others wait too. A tree (yields) waits until no other does. A route with no way at all does not wait: it stays as far
        as it reaches. ONE THAT HAS HAD ITS TURNS and has no way yet but over another's ground is left, a supply's sooner
        than a signal's -- two pads of a part, neither with a way beside the other's at this grid, lifted one another five
        hundred times --, and asked once more for free ground when the others are settled."""
        if not in_turn[0]:
            for s in starts:
                if s['path']:
                    stamp(s, -1)
            in_turn[0] = True
            no_way.clear()                         # (asked with the run's via alone)
            for s in starts:
                if s['path']:
                    stamp(s, +1)
        q = list(asked)
        for s in q:
            if s['path']:
                stamp(s, -1)
                s['path'], s['full'] = None, False
        # (what a route shares changes only beside the one just taken up, `up`: those there are asked anew, and those beside whoever's
        # answer is another now for how many foes they have)
        told, many, up, gone = {}, {}, None, None
        while True:
            news = [gone] if up else []
            for s in starts:
                if s['path'] and (up is None or beside(s['box'], gone)):
                    on = shared(s)
                    if told.get(id(s)) != on:
                        told[id(s)] = on
                        news.append(s['box'])
            for s in starts:
                if s['path'] and told[id(s)] and any(beside(s['box'], b) for b in news):
                    many[id(s)] = len(foes_of(s, told))
            on = [(yields(s), many[id(s)], s) for s in starts if s['path'] and told[id(s)]]
            if not on:
                break
            _y, _n, up = max(on, key=lambda t: (t[0], t[1], len(t[2]['path'])))
            gone = up['box']
            take_up(up)
            q.append(up)
        qs = [collections.deque(s for s in q if yields(s) == r) for r in (False, True)]
        out = {id(s) for s in q}                 # (who waits, or is left: a tree that does may still stand in part)
        left = [s for s in starts if s.get('waits') and id(s) not in out]
        out.update(map(id, left))
        turns, n, first = collections.Counter(), 0, len(q)

        def ask(s, pf):
            """the route found from the legs it has, at `pf`, and laid -> True where it has one"""
            hold = _legs(s['path']) if s['path'] else ()
            if s['path']:
                stamp(s, -1)
            s['path'] = search(s, pf, hold=hold)
            if not s['path'] and farther(s):
                s['path'] = search(s, pf)
            if not s['path'] and s.get('old'):
                # (a via found again has no way to the pour as the routes leave it: it stays where it stood)
                path, s['tap'] = s.pop('old')
                ready(s)
                s['path'], s['full'] = path, True
            if s['path']:
                stamp(s, +1)
            return bool(s['path'])
        while any(qs):
            tell(len(starts) - len(qs[0]) - len(qs[1]) + 1, len(starts), 'Planning the nets together, placing the last')
            s = (qs[0] or qs[1]).popleft()
            out.discard(id(s))
            n, turns[id(s)] = n + 1, turns[id(s)] + 1
            s['placed'], s['contested'] = s.get('placed', 0) + 1, s.get('contested', 0) + 1
            if s.get('first'):
                hold_room(s['room'], -1)
                s['path'] = s.pop('first')
                stamp(s, +1)
                take_up(s)
            if not ask(s, PLACE):
                continue
            on = shared(s)
            fought_over(on)
            foes = foes_of(s)
            if foes and turns[id(s)] >= TURNS * (1 if s.get('tap') else 2):
                take_up(s)
                left.append(s)
                out.add(id(s))
                for o in foes:                 # (its turns were spent on this one)
                    turns[id(o)] = 0
                moment('left', name=s['name'], wait=len(qs[0]) + len(qs[1]))
                continue
            for o in sorted(foes, key=lambda o: (-turns[id(o)], o['nid'], o['name'])):
                take_up(o)
                if id(o) not in out:
                    out.add(id(o))
                    qs[yields(o)].append(o)
            moment('placed', name=s['name'], off=len(foes), wait=len(qs[0]) + len(qs[1]))
            if n % 50 == 0:
                log(f'  plan placing {n}: {len(qs[0])} + {len(qs[1])} wait, {len(left)} left, {time.time() - t0:.1f} s')
        for s in left:
            had = s['path']
            s['waits'] = not ask(s, WALL) or bool(foes_of(s)) or not s['full']
            if s['path'] and foes_of(s):
                take_up(s)
            if had and not s['path']:
                s['path'] = had
                stamp(s, +1)
        log(f'  plan placed: {first} waited, {n} placings, {sum(bool(s.get("waits")) for s in left)} left '
            f'{[s["name"] for s in left if s.get("waits")][:12]}, {time.time() - t0:.1f} s')
        rep['placed'] = tuple(a + b for a, b in zip(rep.get('placed', (0, 0)), (first, n)))

    def dear_at(nid, P):
        """of the cells `P`, where a step of the net costs NECK more (search_leg_at), its own route lifted"""
        out = ROOM.take(P) > 0
        if nid in wide:
            theirs, who, disc, _r = tight[wide[nid]]
            li, j, i = P // N, P % N // W, P % W
            own_, k_ = who[theirs.take(P)], disc.shape[1] // 2
            dj, di = np.nonzero(disc[0])
            at = (li[:, None] * N + np.clip(j[:, None] + dj - k_, 0, H - 1) * W + np.clip(i[:, None] + di - k_, 0, W - 1))
            out |= ((own_ != 0) & (own_ != nid)) | ((USE.take(at.reshape(-1)) > 0) | (ROOM.take(at.reshape(-1)) > 0)).reshape(at.shape).any(axis=1)
        return out

    def price_of(nid, path):
        """what the way costs its net on ground no other route holds, NECK in it"""
        c = 0.0
        for leg in _legs(path):
            P = np.asarray(leg, dtype=np.int64)
            d, to = np.abs(np.diff(P)), P[1:]
            at_via = d % N == 0
            c += (via_mm * cmin * (1.0 + VIA_NECK * (VROOM.take(to[at_via] % N) > 0))).sum()
            to, d = to[~at_via], d[~at_via]
            c += (np.where((d == 1) | (d == W), h, h * SQ2) * np.asarray(LC)[to // N] * (1.0 + NECK * dear_at(nid, to))).sum()
        return float(c)

    def make_room():
        """WHO STANDS IN A WIDE NET'S ROOM IS ASKED ONCE MORE, then each wide net something stands beside: a route is found
        before the wide one next to it is, or beside where that one was first. The legs with no dear step stand, the rest is
        found again on ground no other route holds, and taken where the whole costs less"""
        moved = []
        for of_width in (False, True):
            for s in ticking(starts):
                if not s['path'] or not s['full'] or (s['nid'] in wide) != of_width or shared(s):
                    continue
                turn(s)
                stamp(s, -1)
                was = s['path'], s['full'], s.get('tiny')
                with own_free(s['nid']):
                    hold = [leg for leg in _legs(s['path']) if not dear_at(s['nid'], np.asarray(leg, dtype=np.int64)).any()
                            and not any(VROOM[i] > 0 for i in own_vias(leg))]
                    if len(hold) < len(_legs(s['path'])):
                        s['path'] = search(s, WALL, hold=hold)
                        better = s['path'] and s['full'] and price_of(s['nid'], s['path']) < price_of(s['nid'], was[0]) - 1e-6
                    else:
                        better = None
                if better is not None:
                    if better:
                        stamp(s, +1)
                        if not shared(s):
                            moved.append(s['name'])
                            continue
                        stamp(s, -1)
                    s['path'], s['full'], s['tiny'] = was
                stamp(s, +1)
        log(f'  plan: {len(moved)} route(s) moved for a supply\'s room, {time.time() - t0:.1f} s')
        if moved:
            moment('room', moved=len(moved))

    def legs_of(s, path):
        """a route's legs as ways on the router's grid, each with the points of the net's copper it begins at and
        arrives at"""
        return [([(u % N % W + I0, u % N // W + J0, u // N) for u in leg], s['srcpt'].get(leg[0]),
                 s['srcpt'].get(leg[-1])) for leg in _legs(path)]

    def keep(rep, log):
        """WHAT IS KEPT of the routes as they stand, judged into the report `rep` -> (routes {net id: legs}, the ids of
        the starts that stand: a net's route kept whole or in part, a supply pad's via kept). A net with no way is the
        router's; a net's route that does not reach every piece is kept as far as it reaches (the module's text),
        judged as any other. Of the routes still on one another's ground as many as can stand together are kept: the
        one in conflict with the fewest others first, the ones it conflicts with then out of the count (tried last:
        they fall where a route kept stands). A route on nobody's ground comes before them all, the shortest first.
        The routes not kept are left off the tables (standing asks without that)."""
        for s in starts:
            if not s['path']:
                (rep['taps']['left'] if s.get('tap') else rep['shared'] if s.get('waits') else rep['boxed']).append(s['name'])
                # (a supply pad with NO PLACE FOR A VIA AT ALL is named apart from the pads left for another reason
                # -- its via on a route's ground, too close as drawn: it is to the pads what `boxed` is to the nets)
                if s.get('tap') and not s.get('waits') and s['name'] not in rep['taps']['boxed']:
                    rep['taps']['boxed'].append(s['name'])
            elif not s['full']:
                rep['partial'].append(s['name'])
                if s.get('tap'):
                    stamp(s, -1)
                    s['path'] = None
        held = [(s, list(s['path'])) for s in starts if s['path']]
        rank = {}
        tied = [s for s, _p in held if not yields(s) and shared(s, False)]
        if len(tied) > 1:
            foes = {id(s): set() for s in tied}
            for a in tied:
                mine_, a_s = np.asarray([u for u in a['path'] if u is not None], dtype=np.int64), a.get('vat', set()).intersection(a.get('tiny') or ())
                a_r, a_s = (np.asarray(sorted(v_), dtype=np.int64) for v_ in (a.get('vat', set()) - a_s, a_s))
                for b in tied:
                    if a is not b and a['nid'] != b['nid'] and any(among(c_, b['on'][LV[a['nid']]][k_]).any() for c_, k_ in (
                            (mine_, 'stamp'), (a_r, 'vstamp'), (a_r, 'tn'), (a_s, 'vstamp_s'), (a_s, 'tn_s'))):
                        foes[id(a)].add(id(b))
                        foes[id(b)].add(id(a))
            left = {id(s): s for s in tied}
            while left:
                k = min(left, key=lambda i: (len(foes[i] & set(left)), len(left[i]['path']), left[i]['nid']))
                rank[k] = len(rank)
                # (the foes in TIED's order: a set of id()s iterates by address, which ranked them differently
                # from run to run)
                for i in [j for j in left if j in foes[k]]:
                    rank.setdefault(i, 10 ** 6 + len(rank))
                    left.pop(i)
                left.pop(k, None)
        for s, _p in held:
            stamp(s, -1)
        routes = {}
        via_s, drill_s = (small[0], small[2]) if small is not None and RG is None else (via, drill)
        for t in AT:
            sizes_ = (via, drill), (via_s, drill_s)                                  # (by a via's size: the run's, the floor's)
            t.v_t = [off_track(*z_, t.c_vt) + track / 2.0 for z_ in sizes_]
            t.v_v = [[off_via(a_, b_, t.c_vv) for b_ in sizes_] for a_ in sizes_]
            t.v_v[0][0] = t.r_vv
            t.rg = RG and RG.at(t.c)
        kept = []                                     # (runs, vias, their box, their classes ..) of the routes kept, as drawn
        # (A ROUTE KEPT IS ASKED ONLY WHERE ITS BOX COMES WITHIN THE WIDEST REACH OF THE NEW ROUTE'S: copper further
        # apart than that on either axis is further apart than every reach the judge reads, so the routes it skips are
        # the ones it would find clear. Every pair of runs of every pair of routes was asked)
        reach_ = max(t.sep, t.r_vv, *t.v_t, *t.v_v[0], *t.v_v[1], *(() if RG is None else (t.rg.widest(),))) + 1e-3

        def boxes(runs, vs):
            """the boxes (least x, y, greatest x, y) of a route's runs, and those of its vias, a row each"""
            return (np.asarray([(min(a[0], b[0]), min(a[1], b[1]), max(a[0], b[0]), max(a[1], b[1])) for a, b, _l in runs],
                               dtype=float).reshape(-1, 4),
                    np.asarray([(x, y, x, y) for x, y in vs], dtype=float).reshape(-1, 4))

        def beside(p, q, ps, qs):
            """the pairs of `ps` and `qs` whose boxes, the rows `p` and `q`, come within `reach_` of one another"""
            if not len(p) or not len(q):
                return ()
            i, j = np.nonzero((q[None, :, 0] - p[:, None, 2] < reach_) & (p[:, None, 0] - q[None, :, 2] < reach_)
                              & (q[None, :, 1] - p[:, None, 3] < reach_) & (p[:, None, 1] - q[None, :, 3] < reach_))
            return [(ps[a_], qs[b_]) for a_, b_ in zip(i.tolist(), j.tolist())]

        def classes(runs, vs):
            """(the runs, each cut where its class changes; each piece's class; each via's): the rule region a
            run's cells stand in along it, a via's place's (RG) -- a track is a piece of copper of its own on either
            side of a region's edge, as the run splits it there. `runs` and None where the route stands in no
            region, and is judged at the run's own pitch and reaches"""
            if RG is None:
                return runs, None
            cut, rc = [], []
            for a_, b_, l_ in runs:
                # (cut at the cells it passes. Between two of different classes it is of the LESSER one: the tables hold
                # each cell to its own class and nothing between two, and a region's cells reach a whole one past where
                # its rule asks it, so what the greater class asks ends at its last cell)
                ax = 0 if abs(b_[0] - a_[0]) >= abs(b_[1] - a_[1]) else 1
                u_, v_ = a_[ax] / h, b_[ax] / h
                on = range(int(math.floor(min(u_, v_) + 1e-6)) + 1, int(math.ceil(max(u_, v_) - 1e-6)))
                ts = [0.0, *sorted((c_ - u_) / (v_ - u_) for c_ in on), 1.0]
                pts = [(a_[0] + (b_[0] - a_[0]) * t, a_[1] + (b_[1] - a_[1]) * t) for t in ts]
                at = [RG.of_points(l_, [p_], h, I0, J0) for p_ in pts]
                ks, t0 = [min(p_, q_) for p_, q_ in zip(at, at[1:])], 0
                for t in range(1, len(pts)):
                    if t == len(ks) or ks[t] != ks[t0]:
                        cut.append((pts[t0], pts[t], l_))
                        rc.append(ks[t0])
                        t0 = t
            vc = []
            for v_ in vs:
                i_, j_ = G(v_[0]) - I0, G(v_[1]) - J0
                vc.append(int(RG.vcls[j_, i_]) if 0 <= i_ < W and 0 <= j_ < H else 0)
            return (cut, (rc, vc)) if any(rc) or any(vc) else (runs, None)

        def close_(t, runs, vs, cl, zs, bx, oruns, ovs, ocl, ozs, obx):
            """True where the route (its runs, its vias, their classes, their boxes) stands nearer a route kept than the two
            keep as drawn (`t`, of AT): the pitch, a via's reach from a run, two vias' spacing -- a rule region's where either
            piece stands in one"""
            pitch, v_t, v_v, rg = t.sep, t.v_t, t.v_v, t.rg
            # (a pair whose boxes stand the distance apart along either axis stands it apart: measured no further. Every
            # pair measured was most of the plan's time on a board of 88 nets, every pair's boxes asked one by one a
            # sixth of it on one of 121 with a hundred runs a net)
            if cl is None and ocl is None:
                z_, oz_ = list(zip(vs, zs)), list(zip(ovs, ozs))
                return (any(l1 == l2 and not _box_apart(a, b, c, d, pitch - 1e-6)
                            and _seg_dist(a, b, c, d) < pitch - 1e-6 for (a, b, l1), (c, d, l2) in beside(bx[0], obx[0], runs, oruns))
                        or any(not _box_apart(v, v, c, d, v_t[z] - 1e-6) and _seg_dist(v, v, c, d) < v_t[z] - 1e-6
                               for (v, z), (c, d, _l) in beside(bx[1], obx[0], z_, oruns))
                        or any(not _box_apart(v, v, a, b, v_t[z] - 1e-6) and _seg_dist(v, v, a, b) < v_t[z] - 1e-6
                               for (v, z), (a, b, _l) in beside(obx[1], bx[0], oz_, runs))
                        or any(math.dist(v, w) < v_v[z][y] - 1e-6 for (v, z), (w, y) in beside(bx[1], obx[1], z_, oz_)))
            rc, vc = cl if cl is not None else ([0] * len(runs), [0] * len(vs))
            orc, ovc = ocl if ocl is not None else ([0] * len(oruns), [0] * len(ovs))
            r_, v_, or_, ov_ = (list(zip(p_, k_)) for p_, k_ in ((runs, rc), (vs, vc), (oruns, orc), (ovs, ovc)))
            return (any(l1 == l2 and not _box_apart(a, b, c, d, rg.tt(k1, k2) - 1e-6)
                        and _seg_dist(a, b, c, d) < rg.tt(k1, k2) - 1e-6
                        for ((a, b, l1), k1), ((c, d, l2), k2) in beside(bx[0], obx[0], r_, or_))
                    or any(not _box_apart(v, v, c, d, rg.vt(kv_, k2) - 1e-6)
                           and _seg_dist(v, v, c, d) < rg.vt(kv_, k2) - 1e-6
                           for (v, kv_), ((c, d, _l), k2) in beside(bx[1], obx[0], v_, or_))
                    or any(not _box_apart(v, v, a, b, rg.vt(kv_, k1) - 1e-6)
                           and _seg_dist(v, v, a, b) < rg.vt(kv_, k1) - 1e-6
                           for (v, kv_), ((a, b, _l), k1) in beside(obx[1], bx[0], ov_, r_))
                    or any(math.dist(v, w) < rg.vv(k1, k2) - 1e-6 for (v, k1), (w, k2) in beside(bx[1], obx[1], v_, ov_)))

        def near_(b1, b2):
            return b1 is not None and b2 is not None and b2[0] - b1[2] < reach_ and b1[0] - b2[2] < reach_ \
                and b2[1] - b1[3] < reach_ and b1[1] - b2[3] < reach_
        for s, path in ticking(sorted(held, key=lambda t: (-rank_of(t[0]), yields(t[0]), id(t[0]) in rank, rank.get(id(t[0]), 0),
                                                           len(t[1]), t[0]['nid']))):
            s['path'] = path
            stamp(s, +1)
            if len(s['tparts']) > 1 and shared(s, False):
                # (of a net's tree the legs that stand clear are kept, and what they join)
                legs, _g = standing(clear_legs(s), [set(s['src'])] + [t for t, _x in s['tparts']])
                stamp(s, -1)
                path = []
                for leg in legs:
                    path += ([None] if path else []) + leg
                s['path'], s['full'] = path or None, False
                if not path:
                    rep['shared'].append(s['name'])
                    continue
                rep['partial'].append(s['name'])
                stamp(s, +1)
            if shared(s, False):
                u0 = next((u for u in shared(s, False) if not isinstance(u, tuple)), None)
                if u0 is not None:
                    log(f"  plan: {s['name']} left out, on another route's ground at ({(u0 % N % W + I0) * h:.2f}, "
                        f"{(u0 % N // W + J0) * h:.2f}) {layers[u0 // N]}")
                stamp(s, -1)
                (rep['taps']['left'] if s.get('tap') else rep['shared']).append(s['name'])
                continue
            legs = legs_of(s, path)
            # AS DRAWN the route keeps the pitch from every route kept before it (its cells do; a run between two cells
            # may pass a little closer), a via its reach from a run, and two vias their spacing; and two of its own vias
            # keep the drill hole-to-hole floor (the legs after the first are found clear of the vias before them; one
            # leg's own two are not)
            runs, vs = [], []
            for w_, e_, f_ in legs:
                r_, v_ = _shape(w_, e_, h, f_)
                runs += r_
                vs += v_
            tiny = s.get('tiny') or ()
            size_ = lambda v: int((G(v[1]) - J0) * W + G(v[0]) - I0 in tiny)                    # noqa: E731
            d_own = lambda v, w: ((drill, drill_s)[size_(v)] + (drill, drill_s)[size_(w)]) / 2.0 + h2h_own - 1e-6     # noqa: E731
            mine_v = sorted(set(vs))
            if any(math.dist(v, w) < d_own(v, w) for k, v in enumerate(mine_v) for w in mine_v[k + 1:]):
                stamp(s, -1)
                (rep['taps']['left'] if s.get('tap') else rep['close']).append(s['name'])
                continue
            pts_ = [p for a, b, _l in runs for p in (a, b)] + list(vs)
            box = (min(p[0] for p in pts_), min(p[1] for p in pts_), max(p[0] for p in pts_),
                   max(p[1] for p in pts_)) if pts_ else None
            runs, cl_ = classes(runs, vs)
            zs, bx_, k = [size_(v) for v in vs], boxes(runs, vs), LV[s['nid']]
            if any(close_(AT[max(k, LV[n_])], runs, vs, cl_, zs, bx_, oruns, ovs, ocl, ozs, obx) if n_ != s['nid'] else
                   any(1e-6 < math.dist(v, w) < ((drill, drill_s)[z] + (drill, drill_s)[y]) / 2.0 + h2h_own - 1e-6
                       for v, z in zip(vs, zs) for w, y in zip(ovs, ozs))
                   for oruns, ovs, obox, ocl, n_, ozs, obx in kept if near_(box, obox)):
                stamp(s, -1)
                (rep['taps']['left'] if s.get('tap') else rep['close']).append(s['name'])
                continue
            if drawn_in is not None:
                # ...and keeps out of every area closed to it, and off every layer closed to its tracks: judged of the
                # copper the run would lay for it, as the run's own last audit judges the board it ships
                res = tap_results(config, [(s['nid'], s['name'], legs)], joints=joints)[0] if s.get('tap') \
                    else route_results(config, {s['nid']: legs}, joints=joints)[s['nid']]
                if drawn_in(res['new_segments'], res['new_vias']):
                    stamp(s, -1)
                    (rep['taps']['left'] if s.get('tap') else rep['keepout']).append(s['name'])
                    continue
            kept.append((runs, vs, box, cl_, s['nid'], zs, bx_))
            if tiny:
                small_at.setdefault(s['nid'], set()).update((i % W + I0, i // W + J0) for i in own_vias(path) if i in tiny)
            if s.get('tap'):
                rep['tap_routes'].append((s['nid'], s['name'], legs))
                rep['taps']['kept'] += 1
                continue
            if soft and shared(s):
                # (clear of every route kept, and on a lane's ground: the route stands if the lane is laid again round it)
                cells_, vat_ = {u for u in path if u is not None}, s.get('vat', set())
                rep['asks'][s['name']] = sorted(o['name'] for o in lanes if o['nid'] != s['nid'] and (
                    cells_ & o['l_st'] or vat_ & o['l_tn'] or vat_ & o['l_vst']))
                rep['ask_legs'][s['nid']] = legs
                continue
            routes[s['nid']] = legs
            rep['vias'] += len(vs)
            if not s['full'] or s.get('off'):
                rep['part'].append(s['name'])
        return routes

    if verdict:
        # THE NETS WITH NO WAY ALONE (`verdict`): a net has no way where its first leg -- from its own copper to the
        # nearest of its other pieces, the leg every route begins with -- has none, its own pads opened to its via as
        # the rounds open them. A leg's cells are open or closed by the board and the keep-outs that bind its net
        # alone: another route on a cell prices it and closes nothing, so no other net's route, and no order, decides
        # whether a leg has a way. Asked so, each leg once, unpriced and none kept: a check that asked which nets have
        # no way and nothing else planned the whole board for it, two such asks 164 s of a 188 s router round of the
        # bus step. A supply pad's via is not asked (the passes over the pads the routes cut off need the routes)
        for s in starts:
            if s.get('tap'):
                continue
            s['path'] = search(s, 0.0, first=True)
            if not s['path']:
                rep['boxed'].append(s['name'])
            elif env_knobs.PLAN_PARTED and len(s['tparts']) > 1:
                # (...and a net in several pieces with a way to the nearest may have none to another: its whole tree, as free of price)
                s['path'] = search(s, 0.0)
                if not s['full']:
                    rep['parted'].append(s['name'])
        rep['rounds'] = 1
        rep['seconds'] = round(time.time() - t0, 1)
        return {}, rep
    upto(progress, 0.7, within=True)
    if firsts and start_reach is None:
        hold_firsts()
    if fast is not None and not soft and rounds > 1:
        # (a tree gives way to every other route: it is not in the rounds, and waits for its turn from the start)
        trees = [s for s in starts if yields(s)]
        # (...BUT A SUPPLY'S IS FOUND BEFORE ANY OTHER, as if alone, and holds its room from then on: at its turn the legs
        # that still have it stand, and the rest is found again)
        for s in trees if ROOM is not None else ():
            if s['nid'] in wide:
                s['first'] = search(s, 0.0)
                if s['first']:
                    s['room'] = room_of(s, s['first'])
                    hold_room(s['room'], +1)
        moment('supplies', found=sum(bool(s.get('first')) for s in trees))

        def last_ones():
            """who is left placed, and the wide nets given their room -> how many have no whole way"""
            place(trees)
            if ROOM is not None:
                tell(0, 0, 'Planning the nets together: room for the supplies...')
                make_room()
            return sum(not (s['path'] and s['full']) for s in starts)
        negotiate(sorted((s for s in starts if not yields(s)), key=lambda s: (-rank_of(s), s['nid'] not in wide)))
        upto(progress, 0.85, within=True)
        lack = last_ones()
        shut = sum(bool(s.get('waits')) and not s.get('tap') and not s['path'] for s in starts)
        if shut and ended and patience >= on:
            rep['would_go_on'] = shut
        elif shut and ended:
            # (THE PLACING LEFT NETS IN OTHERS' WAY, so the rounds go on from where three of them had brought nothing, with patience: undone what the placing did. On a board of 90 nets
            # six had no route of their own then, and one or two of them shipped open after four passes of the route step; with the rounds gone on, all but a supply have one, and
            # nothing is open after the first pass. What more rounds bring is taken where fewer have no way of their own; and no other board pays for them)
            was, begun = lying(), rep['rounds']
            go_back(ended['lie'], False)
            for cells, places in placing:
                HIST.add(cells, -4)
                VHIST.add(places, -4)
            placing.clear()
            at, found = ended.pop('at'), ended.pop('found')
            ended.clear()
            # (...and no more than IDLE_ON of the work before for nothing: of 16 plans they brought something to, the next better state was no farther off than 0.57 of it in 14. On a board whose
            # nets have not the room they need, fifty-seven rounds of 160 routes took nine times what the plan had taken till then, and brought nothing)
            negotiate((), patience=on, at=at, idle=IDLE_ON * found)
            now = last_ones()
            rep['on'] = shut, begun, rep['rounds'] - begun, lack, now
            if now >= lack:
                go_back(was, True)
        ended.clear()
        placing.clear()
    else:
        negotiate(sorted(starts, key=lambda s: -rank_of(s)))
    # THE PADS THE ROUTES CUT OFF THEIR POUR (`cut`, the text at the taps): the routes as they stand judged, a pass
    # at a time.
    upto(progress, 0.92, within=True)
    tell(0, 0, 'Planning the nets together: which pads the routes cut off...')
    own_way = []
    rep['taps'].update(passes=[], late=[])
    for lap in range(CUT_PASSES + 1 if cut is not None and tap_pieces else 0):
        # (the routes judged are those that will be laid: a net's route, whole or as far as it reaches)
        full = [s for s in starts if s['path'] and (s['full'] or not s.get('tap'))]
        found, where, sure0 = cut({s['nid']: legs_of(s, s['path']) for s in full if not s.get('tap')},
                                  [(s['nid'], s['name'], legs_of(s, s['path'])) for s in full if s.get('tap')])
        new, own_way, n_isl, again, laid = [], [], 0, [], []
        for s in full:
            # (a via of the plan's on ground the plan's copper cut off: where its way ends was on the main body
            # of the pour it was found to before the plan, and is not with the routes laid)
            if not s.get('tap') or s.get('again', 0) >= 2:
                continue
            u = s['path'][-1]
            if u in s['tie']:
                continue                          # (it ends on the large pad of its part, on no pour)
            x, y, li = np.array([(u % N % W + I0) * h]), np.array([(u % N // W + J0) * h]), u // N
            lay = {l_ for l_, _w in s['tap'][0]}

            def on(ws):
                return any(bool(w_.contains_xy(x, y)[0]) for L, w_ in ws.get(s['nid']) or ()
                           if lidx.get(L) in lay and (lidx[L] == li or li not in lay))
            if lay and on(sure0) and not on(where):
                again.append((s, [(lidx[L], w_) for L, w_ in where.get(s['nid']) or () if lidx.get(L) in lay]))
        for nid, cpads in found:
            zl, pieces, via_at = tap_pieces.get(nid) or ((), (), ())
            pcs = [pc for pc in pieces if any(q is c for q in pc[0] for c in cpads)]
            if not pcs:
                continue
            n_isl += 1
            if any((nid, id(pc[0][0])) in tap_of for pc in pcs):
                continue                # (a via of the plan's already, or one asked for and not found)
            pads_ = [q for pc in pcs for q in pc[0]]
            seen = set().union(*(pc[1] for pc in pcs))
            # (the net's pours as the routes leave them: the island's own layers', and the others')
            zl = [(lidx[L], w_) for L, w_ in where.get(nid) or () if any(lidx.get(L) == li for li, _w in zl)]
            thru = any(q.drill for q in pads_) or any(pt in via_at for pt, _li in seen)
            if thru:
                # (its via stands in every pour of the net and joins it to none: a route closed the last way of the pour
                # to it. Its copper, on any layer, to the pour beyond the cut)
                own = True
            else:
                mine, zl = other_pours(pads_, zl)
                own = not zl
                if own:
                    zl = mine           # (a net with one pour: copper of its own layer, to the pour beyond the cut)
                if not mine:
                    continue            # (no pad of a pour's layer)
            if not zl:
                continue                # (no pour to reach)
            # (a net with one pour: to the pour beyond the cut, or to the copper of its net that is joined)
            s = tap_start(nid, pads_, seen, zl, rest_of(nid, pads_, [q for n_, cp in found if n_ == nid
                                                                      for q in cp]) if own else ())
            ready(s)
            # (a way of its own: one found with every route's ground at the price of a wall, that shares none)
            s['path'] = search(s, WALL)
            free = False
            if s['path']:
                stamp(s, +1)
                free = s['full'] and not shared(s)
                stamp(s, -1)
            if free and own:
                # (a net with one pour has no search that gives the island a via: its way, clear of every route, is
                # laid as it is)
                stamp(s, +1)
                tap_of[nid, id(pads_[0])] = s
                laid.append(s)
                continue
            s['path'], s['full'] = None, False
            if free:
                own_way.append(s['name'])
                continue
            new.append(s)
            tap_of[nid, id(pads_[0])] = s
        if lap == CUT_PASSES:
            # (the routes after the last pass's vias, judged and said: an island named now is the plane step's)
            for s in laid:
                stamp(s, -1)
            rep['taps']['late'] = [s['name'] for s in new + laid] + [s['name'] for s, _zl in again]
            break
        starts.extend(laid)
        rep['taps']['asked'] += len(laid)
        rep['taps']['cut'] += [s['name'] for s in laid]
        rep['taps']['passes'].append((n_isl, [s['name'] for s in new + laid], [s['name'] for s, _zl in again]))
        if new or laid or again:
            moment('cut', pads=len(new) + len(laid), again=len(again))
        if not new and not again:
            if laid:
                continue                # (judged again with the ways just laid)
            break
        old = []
        for s, zl in again:
            old.append((s, s['path'], s['tap']))
            stamp(s, -1)
            # (a piece's join ends on the pour's main body as the routes leave it, never on a piece again)
            s['tap'] = ([(li_, w_.main_only()) for li_, w_ in zl] if s.get('join') else zl,) + tuple(s['tap'][1:])
            ready(s)
            s['again'] = s.get('again', 0) + 1
            rep['taps']['again'] = rep['taps'].get('again', 0) + 1
        starts.extend(new)
        rep['taps']['asked'] += len(new)
        rep['taps']['cut'] += [s['name'] for s in new]
        if in_turn[0]:
            for s, path, tap in old:
                s['old'] = path, tap
            place(new + [s for s, _zl in again])
            continue
        negotiate(new + [s for s, _zl in again], floor=sum(1 for s in starts if s['path'] and shared(s)))
        for s, path, tap in old:
            if not (s['path'] and s['full']):
                # (no way to the pour as the routes leave it: the via stays where it stood)
                stamp(s, -1)
                s['tap'] = tap
                ready(s)
                s['path'], s['full'] = path, True
                stamp(s, +1)
    rep['taps']['own_way'] = own_way

    # ---- what is kept (keep)
    if dbg is not None:
        dbg.update(N=N, W=W, H=H, I0=I0, J0=J0, h=h, layers=layers, OWN=AT[0].OWN.take(np.arange(nL * N)), VOWN=AT[0].VOWN.take(np.arange(N)),
                   nets=[dict(nid=s['nid'], name=s['name'], path=list(s['path'] or ()), full=s['full'],
                              shared=shared(s) if s['path'] else [], src=list(s['src']),
                              tparts=[t.tolist() for t, _x in s['tparts']]) for s in starts])
    tell(0, 0, 'Planning the nets together: which routes are kept...')
    routes = keep(rep, log)
    rep['small'].update(small_at)
    rep.update(planned=len(routes) - len(rep['part']), seconds=round(time.time() - t0, 1))
    tapped = {name for _nid, name, _legs_ in rep['tap_routes']}
    rep['taps']['tied'] = sum(1 for s in starts if s.get('tap') and s['name'] in tapped and s['path'] and s['path'][-1] in s['tie'])
    moment('kept', kept=[k for k, s in enumerate(starts) if (s['name'] in tapped if s.get('tap') else s['nid'] in routes)], nets=rep['nets'],
           planned=rep['planned'], part=len(rep['part']), rounds=rep['rounds'], pads=rep['taps']['asked'], pads_kept=rep['taps']['kept'])
    if fast is not None:
        grid_router.plan_search_over()
        # (its tables go now: the functions here know one another, so they went only when Python's collector next came round, and the maps built after the plan stood beside them)
        OWN = VOWN = VOWN_S = VOWN_RUN = USE = VUSE = VUSE_S = tight = HIST = VHIST = ROOM = VROOM = NO_VIA = INZ = INZ_A = LREACH = LTN = LVN = None
        for held_ in (dear, held, *(vars(t) for t in AT)):
            held_.clear()
        give_back()
    return routes, rep


def _legs(path):
    """a route's cells as its legs (None stands between two)"""
    out, cur = [], []
    for u in path or ():
        if u is None:
            out.append(cur)
            cur = []
        else:
            cur.append(u)
    if cur:
        out.append(cur)
    return out


def _shape(way, e, g, f=None, idle=None):
    """a way as drawn: (straight runs [((x1, y1), (x2, y2), layer index)], vias [(x, y)]), mm; `e`, `f`: the points
    of the net's own copper it begins at and arrives at (None: the cell's own). `idle` (_idle_joints): is the piece from such
    a point to the way's end left out"""
    pts = [(x * g, y * g) for x, y, _li in way]
    runs, vias, joints = [], [], []
    for at, end, li in ((e, pts[0], way[0][2]), (f, pts[-1], way[-1][2])):
        joints.append([((at[0], at[1]), end, li)] if at is not None and math.hypot(at[0] - end[0], at[1] - end[1]) > 1e-6 else [])
    i = 0
    while i < len(way) - 1:
        (x1, y1, l1), (x2, y2, l2) = way[i], way[i + 1]
        if l1 != l2:
            vias.append(pts[i])
            i += 1
            continue
        d, j = (x2 - x1, y2 - y1), i + 1
        while j + 1 < len(way) and way[j + 1][2] == l1 and (way[j + 1][0] - way[j][0], way[j + 1][1] - way[j][1]) == d:
            j += 1
        runs.append((pts[i], pts[j], l1))
        i = j
    first, last = ([r for r in one if idle is None or not idle(r[2], r[1], r[0], vias)] for one in joints)
    return first + runs + [(b, a, li) for a, b, li in last], vias


def _idle_joints(pcb, config, small=None):
    """THE PIECE FROM A PAD'S OWN POINT TO THE WAY'S END IN AN AREA THE BOARD CLOSES TO TRACKS: -> a function (net id) -> what
    _shape's `idle` asks. The way keeps out of such an area, by the base map, and a pad's middle a hair from it may stand in
    one: where the way's end lies on the pad already the piece joins nothing, and is not drawn. The router's own question of
    its own such pieces (single_ended_routing). None on a board with no such area"""
    from check_drc import copper_keepout_gate
    gate = copper_keepout_gate(pcb)
    if gate is None:
        return lambda nid: None
    from kicad_parser import Via
    from single_ended_routing import _bridge_adds_nothing_in_keepout
    from via_span import via_layer_pair

    def of(nid):
        def idle(li, end, at, vias):
            return _bridge_adds_nothing_in_keepout(
                pcb, nid, config, config.layers[li], end, at, gate=gate, path_vias=[
                    Via(x=x, y=y, size=v_, drill=d_, layers=via_layer_pair(config), net_id=nid)
                    for x, y in vias for v_, d_ in (_via_at(config, small, nid, x, y),)])
        return idle
    return of


def _box_apart(a, b, c, d, r):
    """True where the boxes of the segments a-b and c-d stand `r` or more apart along an axis: so then do the
    segments (_seg_dist is at least that; a nanometre of margin, so no rounding of the two measures differs)"""
    r += 1e-9
    return (min(c[0], d[0]) - max(a[0], b[0]) >= r or min(a[0], b[0]) - max(c[0], d[0]) >= r
            or min(c[1], d[1]) - max(a[1], b[1]) >= r or min(a[1], b[1]) - max(c[1], d[1]) >= r)


def _seg_dist(a, b, c, d):
    """the distance between the segments a-b and c-d"""
    def pt(p, q, r):
        vx, vy = r[0] - q[0], r[1] - q[1]
        L2 = vx * vx + vy * vy
        u = 0.0 if L2 == 0 else max(0.0, min(1.0, ((p[0] - q[0]) * vx + (p[1] - q[1]) * vy) / L2))
        return math.hypot(p[0] - q[0] - u * vx, p[1] - q[1] - u * vy)
    o = lambda p, q, r: (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0])  # noqa: E731
    if (o(a, b, c) > 0) != (o(a, b, d) > 0) and (o(c, d, a) > 0) != (o(c, d, b) > 0):
        return 0.0
    return min(pt(a, c, d), pt(b, c, d), pt(c, a, b), pt(d, a, b))


def _via_at(config, small, nid, x, y):
    """(size, drill) of a planned net's via: the run's, or the fab floor's (`small`: its size and drill, and plan_routes'
    report of the places only it fits, {net id: {(gx, gy)}})"""
    g = config.grid_step
    if small and (int(round(x / g)), int(round(y / g))) in small[2].get(nid, ()):
        return small[0], small[1]
    return config.via_size, config.via_drill


def small_via(pcb_data, config):
    """(size, drill) of the least via the run may step down to (fab_tiers.escalation_rungs, as the rescue's own via), or None
    where that is the run's own"""
    from fab_tiers import escalation_rungs
    rungs = escalation_rungs(len(pcb_data.board_info.copper_layers) or 2) or []
    got = min(((r['via_diameter'], r['via_drill']) for r in rungs), default=None)
    return got if got and got[0] < config.via_size - 1e-9 else None


def route_results(config, routes, small=None, joints=lambda nid: None):
    """The planned routes as route results: {net id: a result as the router's own -- new_segments, new_vias, path,
    iterations 0, planned True}: a track a straight run of a leg on one layer, a via where a leg changes layer. `joints`:
    _idle_joints"""
    from kicad_parser import Segment, Via
    from via_span import via_layer_pair, via_kind
    out = {}
    g = config.grid_step
    for nid, legs in routes.items():
        runs, vs = [], []
        for way, e, f in legs:
            r_, v_ = _shape(way, e, g, f, joints(nid))
            runs += r_
            vs += v_
        segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1],
                        # (never wider than it was found: draw_wide widens where there is room)
                        width=config.rule_width_bounds(nid, config.layers[li], min(config.track_width, config.get_net_track_width(
                            nid, config.layers[li]))), layer=config.layers[li], net_id=nid)
                for a, b, li in runs if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-9]
        vias = [Via(x=x, y=y, size=v_, drill=d_, layers=via_layer_pair(config), via_type=via_kind(config), net_id=nid)
                for x, y in vs for v_, d_ in (_via_at(config, small, nid, x, y),)]
        out[nid] = {'new_segments': segs, 'new_vias': vias, 'iterations': 0, 'path': [tuple(c) for c in legs[0][0]],
                    'planned': True}
    return out


def neck_ends(pcb_data, config, results):
    """THE ENDS OF THE PLANNED ROUTES THAT STAND TOO NEAR THE BOARD'S COPPER, made narrower as the search does with its own routes'
    (single_ended_routing's _neck_terminal_grazes): `results` [(net id, its legs, its route result)]. A way begins and ends on a cell; the bit from the
    point of the net's own copper that the cell stands for is on no table, and that copper stands where the run's track may not -- a line of a pair
    beside its partner, an escape between two vias. A whole route was refused at its turn (single_ended_loop) for a bit of 0.09 mm that was 3 um
    too near, and the searches for the refused took the ground of the next: 77 routes of 109 on one board. As wide as there is room, and no
    narrower than the fab's least track or the copper it leaves; a route that clears the board stays as it is"""
    from net_queries import KICAD_DRC_EPSILON_MM
    from rip_restore import _copper_conflicts
    from single_ended_routing import _fab_track_floor, _neck_terminal_grazes
    own = None                                    # ({(net id, layer): the board's tracks}, made for the first route that needs it)
    for nid, legs, r in results:
        if not _copper_conflicts(pcb_data, config, {nid}, r['new_segments'], r['new_vias'], tol=KICAD_DRC_EPSILON_MM, holes=False):
            continue
        if own is None:
            own = collections.defaultdict(list)
            for s in pcb_data.segments:
                own[s.net_id, s.layer].append(s)
        ends, floor = [], _fab_track_floor(pcb_data)
        for way, e, f in legs:
            for p, (gx, gy, li) in ((e, way[0]), (f, way[-1])):
                ends.append((gx * config.grid_step, gy * config.grid_step))
                if p is not None:
                    ends.append(p[:2])
                    floor = min([floor, *(s.width for s in own[nid, config.layers[li]]
                                          if _seg_dist(p, p, (s.start_x, s.start_y), (s.end_x, s.end_y)) < 1e-3)])
        _neck_terminal_grazes(r['new_segments'], ends, pcb_data, nid, config, floor=floor, area_neck=False)


def _with_the_plan(pcb_data, results, taps=()):
    """the board with the copper of the route results `results` and `taps` on it: a view, its copper and its fills its own and
    the rest the board's"""
    import copy
    from plane_fill_model import _CACHE_ATTR
    laid = list(results.values()) + list(taps or ())
    view = copy.copy(pcb_data)
    view.segments = list(pcb_data.segments) + [s for r in laid for s in r['new_segments']]
    view.vias = list(pcb_data.vias) + [v for r in laid for v in r['new_vias']]
    view._foreign_seg_arr_cache = None
    setattr(view, _CACHE_ATTR, {})
    return view


def draw_own_vias(pcb_data, config, results, taps=(), net_clearances=None):
    """THE PLANNED VIAS OF THE NETS THAT HAVE A VIA OF THEIR OWN (config.net_via_sizes: their class's), of the route results
    `results` and `taps`, drawn at that size where it clears the board and all the plan lays. Found at the run's they stand
    clear at that already, and one with no room for more keeps it and is said as any narrowing is -- what the search does
    with the vias of a net of three pads and more (single_ended_routing._draw_at_own_via)"""
    sizes = getattr(config, 'net_via_sizes', None) or {}
    vias = [v for r in [*results.values(), *(taps or ())] for v in r['new_vias'] if v.net_id in sizes and v.size >= config.via_size - 1e-9]
    if not vias:
        return
    from dataclasses import replace
    from fab_tiers import note_narrowing
    from net_rescue import _via_site_clear
    view, laid, maps, kept = _with_the_plan(pcb_data, results, taps), sorted({*results, *(t['net_id'] for t in taps or ())}), {}, collections.Counter()
    for v in sorted(vias, key=lambda v: (v.net_id, v.x, v.y)):
        size, drill = sizes[v.net_id]
        if size > v.size + 1e-9 or drill > v.drill + 1e-9:
            own = replace(config, via_size=size, via_drill=drill, net_via_sizes={})
            key = size, drill, own_clearance(config, v.net_id, net_clearances)
            if key not in maps:
                maps[key] = plan_base(pcb_data, own, laid, net_clearances, clearance=key[2])
            view.vias = [w for w in view.vias if w is not v]
            clear = not maps[key].is_via_blocked(*(int(round(c / config.grid_step)) for c in (v.x, v.y))) \
                and _via_site_clear(view, v.x, v.y, own, v.net_id)
            view.vias.append(v)
            if not clear:
                kept[v.net_id] += 1
                continue
        v.size, v.drill = size, drill
    for nid, n in sorted(kept.items()):
        note_narrowing(nid, 'via_diameter', sizes[nid][0], config.via_size, 'via of the plan kept at the run size', count=n)


def draw_wide(pcb_data, config, results, taps=()):
    """THE PLANNED ROUTES OF THE NETS OF A WIDTH OF THEIR OWN, `results` {net id: a route result}, drawn at that width where
    it fits beside the board's copper and all the plan lays, `taps` too, narrower down to the run's track where not
    (rail_widths.widen_rails: every rule, hole, edge and keep-out a wider track has to clear, and no pour parted). Found and
    drawn at the run's track they stand clear already; they alone change, the board's own tracks of the net never. (What stays
    narrower than a supply or a class asks the run measures on the board it writes, and says)"""
    wide = [n for n in results if own_width(config, n) > config.track_width + 1e-9]
    if not wide:
        return
    from rail_widths import widen_rails
    mine = {id(s) for n in wide for s in results[n]['new_segments']}
    new = {id(t): ps for t, ps in widen_rails(_with_the_plan(pcb_data, results, taps), config, wide, skip=lambda s: id(s) not in mine)}
    for n in wide:
        results[n]['new_segments'] = [p for s in results[n]['new_segments'] for p in new.get(id(s), (s,))]


def tap_nets(pcb, tap_ids, model_of=None, pieces=False):
    """THE NETS WHOSE PADS' VIAS THE PLAN LAYS {net id: [(a layer it pours on, where its pour is its own: an object
    with contains_xy(xs, ys), or None for anywhere)]} of the poured nets among `tap_ids`: a zone's outline less the
    zones of other nets drawn over it on its layer at a higher priority. `model_of` (board, zone)
    -> the zone's fill model, in place of the board's own. `pieces`: a pour's own ground is its main body AND every
    other piece of its fill that two or more of the net's pads stand over -- a pour in two large pieces joins the
    pads over the second to one another, and a via there is a via; a sliver one pad or none stands over is none."""
    zones = [z for z in (getattr(pcb, 'zones', None) or ()) if z.net_id and len(z.polygon or ()) >= 3]
    if not zones:
        return {}
    import shapely
    from shapely.geometry import Polygon
    from shapely.ops import unary_union

    class Where:
        # (inside the outline, and on the main body of the fill: the zone's outline holds islands too -- round an
        # array the lanes cut a pour into slivers no via joins to the plane, and a tap there is no tap)
        def __init__(self, geom, fill=None, also=()):
            self.geom = geom
            shapely.prepare(self.geom)
            self.fill = fill
            self.main = fill.largest_component() if fill is not None else 0
            self.good = np.array(sorted({self.main} | set(also)), dtype=np.int64)
            self.pieces = bool(pieces)

        def piece_at(self, x, y, size=0.0):
            """the piece of the fill a point -- a via or a hole of `size` there -- stands in, as the fill model
            answers it (query_component: its label; 0 where there is no fill, or no model)"""
            c = self.fill.query_component(x, y, size) if self.fill is not None else 0
            return int(c or 0)

        def owns(self, c):
            """whether the piece `c` is ground the plan reads as the pour's own"""
            return bool(c) and bool(np.isin(c, self.good))

        def main_only(self, more=()):
            """this ground with the pour's MAIN BODY alone its own, and its pieces `more`: where the join of another ends"""
            import copy as _copy
            w = _copy.copy(self)
            w.good = np.array(sorted({self.main, *more}), dtype=np.int64)
            return w

        def gap(self, c, more=()):
            """the least distance (mm) from the fill's piece `c` to its main body, or to one of its pieces `more`"""
            if self.fill is None or not self.main:
                return 0.0
            from plane_fill_model import piece_distance
            return piece_distance(self.fill, c, sorted({self.main, *more}))

        def contains_xy(self, xs, ys):
            xs, ys = np.asarray(xs, dtype=float), np.asarray(ys, dtype=float)
            if self.fill is None:       # (no model of its fill: where it lies nobody knows, so no via is taken for joined)
                return np.zeros(len(xs), dtype=bool)
            ok = shapely.contains_xy(self.geom, xs, ys)
            if self.fill is not None and self.main:
                f = self.fill
                i = ((xs - f.x0) / f.cell).astype(int)
                j = ((ys - f.y0) / f.cell).astype(int)
                inb = (i >= 0) & (i < f.nx) & (j >= 0) & (j < f.ny)
                lab = np.zeros(len(xs), dtype=np.int64)
                lab[inb] = f.labels[i[inb], j[inb]]
                ok = ok & np.isin(lab, self.good)
            return ok

    def stood_over(f, nid):
        """the pieces of the fill `f` two or more of the net's pads stand over (a pad's own via beside it is no
        second: a patch of the pour fenced off round one pad and its via joins that pad to nothing)"""
        net = pcb.nets.get(nid)
        pts = [(q.global_x, q.global_y) for q in (net.pads if net is not None else ()) if q.pad_type != 'np_thru_hole']
        if f is None or not pts:
            return ()
        xs, ys = np.array([x for x, _y in pts]), np.array([y for _x, y in pts])
        i, j = ((xs - f.x0) / f.cell).astype(int), ((ys - f.y0) / f.cell).astype(int)
        inb = (i >= 0) & (i < f.nx) & (j >= 0) & (j < f.ny)
        n = np.bincount(f.labels[i[inb], j[inb]].astype(np.int64).reshape(-1))
        return [int(c) for c in np.flatnonzero(n >= 2) if c]
    from plane_fill_model import get_zone_model
    from geometry_utils import areal_parts

    def outline(ring, holes=()):
        """a zone's outline as one valid area. A self-crossing outline (a ring through itself, or two lobes meeting
        at a point) is invalid to shapely: the difference below raised a topology error on it and ended the route
        step, and buffer(0) keeps only one of its lobes. make_valid keeps every lobe, as KiCad fills them"""
        g_ = Polygon(ring, [h_ for h_ in holes if len(h_) >= 3])
        if g_.is_valid:
            return g_
        return unary_union(areal_parts(shapely.make_valid(g_)))
    out = collections.defaultdict(list)
    for z in zones:
        if z.net_id not in set(tap_ids):
            continue
        g = outline(z.polygon, z.holes or ())
        over = [outline(o.polygon) for o in zones if o is not z and o.layer == z.layer and o.net_id != z.net_id
                and (o.priority or 0) > (z.priority or 0)]
        if over:
            g = g.difference(unary_union(over))
        if not g.is_empty:
            f = (model_of or get_zone_model)(pcb, z)
            out[z.net_id].append((z.layer, Where(g.buffer(0), f, stood_over(f, z.net_id) if pieces else ())))
    return dict(out)


def tap_results(config, tap_routes, small=None, joints=lambda nid: None):
    """the supply pads' vias the plan kept as route results, as route_results makes a net's: [a result -- its
    tracks at the run's own track width, the plan's pitch --, 'tap': what it joins]"""
    from kicad_parser import Segment, Via
    from via_span import via_layer_pair, via_kind
    out, g = [], config.grid_step
    for nid, name, legs in tap_routes:
        runs, vs = [], []
        for way, e, f in legs:
            r_, v_ = _shape(way, e, g, f, joints(nid))
            runs += r_
            vs += v_
        segs = [Segment(start_x=a[0], start_y=a[1], end_x=b[0], end_y=b[1], width=config.track_width,
                        layer=config.layers[li], net_id=nid)
                for a, b, li in runs if math.hypot(b[0] - a[0], b[1] - a[1]) > 1e-9]
        vias = [Via(x=x, y=y, size=v_, drill=d_, layers=via_layer_pair(config), via_type=via_kind(config), net_id=nid)
                for x, y in vs for v_, d_ in (_via_at(config, small, nid, x, y),)]
        out.append({'new_segments': segs, 'new_vias': vias, 'iterations': 0, 'path': [tuple(c) for c in legs[0][0]],
                    'planned': True, 'tap': name, 'net_id': nid})
    return out


def cut_judge(pcb_data, config, taps):
    """THE JUDGE OF THE PADS A PLAN'S ROUTES CUT OFF THEIR POUR (plan_routes' `cut`), for the poured nets `taps`: -> a
    function (the routes, the supply pads' vias, as plan_routes holds them) -> ([(net id, the pads of one island)] -- the
    pads of those nets not joined to their net with the plan's copper laid, by
    island: the pads joined to one another --, {net id: [(a layer it pours on, where its pour is its own ground
    then)]} as tap_nets gives it, of the fill that is SURE to be made, the model that
    credits no channel thinner than the fill's least width, which KiCad's own fill may leave out, and the same of the board
    before the plan). The islands' reading is
    the one the plane step makes of the finished board (check_net_connectivity, over the fill each pour has round
    the copper), made here of a view of the board with the plan's copper added, before any of it is laid."""
    from plane_fill_model import CopperView, ZoneFillModel, fill_hole_clearance, get_zone_model
    from check_connected import check_net_connectivity
    zones = collections.defaultdict(list)
    for z in (getattr(pcb_data, 'zones', None) or ()):
        if z.net_id in taps and z.net_id in pcb_data.nets:
            zones[z.net_id].append(z)

    def loose(board):
        out = {}
        for nid in sorted(zones):
            pads = list(pcb_data.nets[nid].pads)
            res = check_net_connectivity(nid, [s for s in board.segments if s.net_id == nid],
                                         [v for v in board.vias if v.net_id == nid], pads, zones[nid],
                                         tolerance=0.02, pcb_data=board)
            isle = res.get('pad_components') or {}
            for loc in res.get('disconnected_pads') or ():
                x, y, layer, ref = loc
                for p in pads:
                    if p.component_ref == ref and layer in p.layers and abs(p.global_x - x) < 1e-3 \
                            and abs(p.global_y - y) < 1e-3:
                        out.setdefault((nid, isle.get(loc, loc)), []).append(p)
        return out
    sure0 = {}                                    # (the sure fill before the plan, made at the first judging)

    def sure(board, zone):
        m = ZoneFillModel(board, zone, conservative=True, hole_clearance=fill_hole_clearance(board))
        return m if m.ok else get_zone_model(board, zone)

    def cut(routes, tap_routes):
        add = list(route_results(config, routes).values()) + tap_results(config, tap_routes)
        view = CopperView(pcb_data, list(pcb_data.segments) + [s for r in add for s in r['new_segments']],
                          list(pcb_data.vias) + [v for r in add for v in r['new_vias']])
        if not sure0:
            sure0.update(tap_nets(pcb_data, list(taps), model_of=sure, pieces=True))
        return ([(nid, ps) for (nid, _i), ps in loose(view).items()],
                tap_nets(view, list(taps), model_of=sure, pieces=True), sure0)
    return cut


def _named_pads():
    """the pads named to the plan (KICAD_PLAN_TAPS_PADS: PART.PAD, PART.PAD ...) {(part, pad number)}"""
    out = set()
    for word in (env_knobs.PLAN_TAPS_PADS or '').replace(',', ' ').split():
        ref, _dot, num = word.rpartition('.')
        if ref and num:
            out.add((ref, num))
    return out


def short_joins(pcb, config, nids):
    """[(x1, y1, x2, y2, layer, width)]: of each net of `nids` (the run's, left to the router's search), the pairs of
    its BARE pads (no track or via of the net on them yet) the tree of its shortest ways joins (centre to centre) that
    stand on one copper layer of the run within JOIN_MM of each other -- at the width the router lays the net at
    there. Two plated holes join on any layer: no pair of them is one. A pad with copper of its net on it is joined
    from that copper, not along the line between the pads: a ball array's supply balls, each on its own via, read as
    joins between balls priced the array's own escapes"""
    layers = list(config.layers)
    held = collections.defaultdict(list)
    for sg in pcb.segments:
        if sg.net_id in nids:
            held[sg.net_id] += [(sg.start_x, sg.start_y), (sg.end_x, sg.end_y)]
    for v in pcb.vias:
        if v.net_id in nids:
            held[v.net_id].append((v.x, v.y))
    out = []
    for nid in sorted(nids):
        net = pcb.nets.get(nid)
        pads = [q for q in (net.pads if net else ()) if q.pad_type != 'np_thru_hole'
                and not any(abs(x - q.global_x) <= q.size_x / 2 + 1e-6 and abs(y - q.global_y) <= q.size_y / 2 + 1e-6
                            for x, y in held.get(nid, ()))]
        if len(pads) < 2:
            continue
        cu = [set(layers) if '*.Cu' in q.layers else {L for L in q.layers if L in layers} for q in pads]
        xy = [(q.global_x, q.global_y) for q in pads]
        # (the tree: Prim's, a pad at a time joined by its shortest way to the pads joined before it)
        best = {i: (math.hypot(xy[i][0] - xy[0][0], xy[i][1] - xy[0][1]), 0) for i in range(1, len(pads))}
        while best:
            i = min(best, key=lambda k: best[k][0])
            d, j = best.pop(i)
            if d <= JOIN_MM and not (pads[i].drill and pads[j].drill):
                both = sorted(cu[i] & cu[j], key=layers.index)
                if both:
                    L = both[0]
                    out.append((xy[j][0], xy[j][1], xy[i][0], xy[i][1], L, config.get_net_track_width(nid, L)))
            for k in best:
                dk = math.hypot(xy[k][0] - xy[i][0], xy[k][1] - xy[i][1])
                if dk < best[k][0]:
                    best[k] = (dk, i)
    return out


def _ways_found(found):
    """plan_routes' `dbg` as {net name: [leg, ...]}, a leg the corners [x, y, layer name] of the way the search
    found for it -- where its direction or its layer changes, and its two ends; a net with no way has none"""
    if not found or not found.get('nets'):
        return {}
    N, W, I0, J0, h, layers = (found[k] for k in ('N', 'W', 'I0', 'J0', 'h', 'layers'))
    pt = lambda u: (round((u % N % W + I0) * h, 6), round((u % N // W + J0) * h, 6), layers[u // N])  # noqa: E731
    out = {}
    for s in found['nets']:
        legs, leg = [], []
        for u in list(s.get('path') or ()) + [None]:
            if u is None:
                if len(leg) > 1:
                    pts = [pt(v) for v in leg]
                    keep = [pts[0]] + [b for a, b, c in zip(pts, pts[1:], pts[2:])
                                       if b[2] != a[2] or b[2] != c[2]
                                       or abs((b[0] - a[0]) * (c[1] - b[1]) - (b[1] - a[1]) * (c[0] - b[0])) > 1e-12] + [pts[-1]]
                    legs.append([list(q) for q in keep])
                leg = []
            else:
                leg.append(u)
        if legs:
            out[s['name']] = legs
    return out


def plan_small(pcb_data, config, planned, net_clearances=None):
    """plan_routes' `small` for a plan of the nets `planned` with (size, drill): (the size, the base map made with that via),
    and the two; (None, None) where the run may lay none smaller than its own"""
    got = small_via(pcb_data, config)
    if got is None:
        return None, None
    return (got[0], plan_base(pcb_data, config, planned, net_clearances, via=got), got[1]), got


def own_clearance(config, nid, net_clearances):
    """the clearance a net keeps from every net of no larger one: its class's (`net_clearances`), the run's where that is more"""
    c = round((net_clearances or {}).get(nid, 0.0), 6)
    return c if c > config.clearance + 1e-9 else config.clearance


def plan_base(pcb_data, config, planned, net_clearances=None, clearance=None, via=None):
    """THE PLAN'S OWN BASE OBSTACLE MAP: the run's, built as the run's is and holding every net but `planned` (ids)
    -- with each via stamped at its exact reach, a cell at exactly the reach open (build_base_obstacle_map's
    `via_exact`; the module's text: one reading). For the nets that keep `clearance` (None: the run's), each other net's
    copper at the larger of that and its own class's, and made with the via `via` (size, drill; None: the run's).
    plan_routes' `base`, and `small`'s, are made here."""
    from dataclasses import replace
    from obstacle_map import build_base_obstacle_map
    from via_span import obstacle_board
    if via is not None:
        config = replace(config, via_size=via[0], via_drill=via[1], net_via_sizes={})
    # (the board the run's own map is built of: under a via span, the copper the span has. Stamped in bits as that is: it is read
    # alone, and at two bytes a cell stood beside the plan's tables all the while)
    return build_base_obstacle_map(obstacle_board(pcb_data, config), config, list(planned), net_clearances=net_clearances,
                                   static_base=True, via_exact=True, _clearance_floor=config.clearance if clearance is None else clearance)


def _kept_apart(pcb_data, config, nids, net_clearances=None):
    """THE NETS A PAIRWISE RULE OF THE BOARD SETS APART: of `nids`, those to leave out so that no two of the rest have to
    stand farther from one another than the clearances they keep, or their layer's -- a `.kicad_dru` clearance rule of a class.
    The plan holds its routes one pitch apart, and a via of theirs from a track and from a via, each as far as the rules ask of
    the most of them (_Kinds). Whole groups that the rules read alike, the smallest first: a high voltage net goes and a hundred
    signals stay"""
    from kicad_dru import PairRuleVerdicts
    asks = PairRuleVerdicts(config, pcb_data)
    if not asks.live:
        return set()
    alike = collections.defaultdict(list)
    for nid in nids:
        alike[asks.group_key(nid)].append(nid)
    usual = _Kinds(asks, max(alike.values(), key=len, default=[])[:2], lambda nid: own_clearance(config, nid, net_clearances))

    def far(a, b):
        return any(v > u + 1e-9 for v, u in zip(usual.past(a, b), (usual.tt, usual.vt, usual.vv)))
    left = sorted(alike.values(), key=lambda g: (len(g), g[0]))
    out = [g for g in left if len(g) > 1 and far(*g[:2])]
    left = [g for g in left if g not in out]
    foes = {g[0]: {o[0] for o in left if o is not g and far(g[0], o[0])} for g in left}
    for g in left:
        if foes[g[0]]:
            out.append(g)
            for o in foes.pop(g[0]):
                foes[o].discard(g[0])
    return {nid for g in out for nid in g}


def own_width(config, nid):
    """the widest a net's track is drawn on any of the run's layers (config.get_net_track_width): its class's width, what is
    asked for a supply, an impedance's; the run's track where none is more"""
    return round(max((config.get_net_track_width(nid, L) for L in config.layers), default=config.track_width), 6)


def at_rule_width(config, nids):
    """THE SETTINGS THE NETS `nids` ARE PLANNED WITH: the run's, their track at the least width a custom rule lets the most of
    them have on some layer routed, where that is above the run's -- 0.127 mm on the outer layers of a board whose inner ones
    take 0.09, and a run at 0.1. Planned at the run's, every net was one of a width of its own (_held_wide), and none was
    planned: the run gives each net its track layer by layer, as a rule asks there. That is none of the net's own"""
    if not hasattr(config, 'custom_track_min'):
        return config
    ruled = {nid: round(config.custom_track_min(nid)[0] or 0.0, 6) for nid in {*nids, *(config.net_layer_widths or ())}}
    least = collections.Counter(ruled[nid] for nid in nids)
    w = max(max(least, key=lambda v: (least[v], -v), default=0.0), config.track_width)
    from dataclasses import replace
    asked = lambda nid, L, v: abs(v - config.rule_width_bounds(nid, L, config.track_width)) <= 1e-6                # noqa: E731
    own = {nid: by for nid, by in (config.net_layer_widths or {}).items() if not (ruled[nid] and all(asked(nid, L, v) for L, v in by.items()))}
    if w <= config.track_width + 1e-9 and own == (config.net_layer_widths or {}):
        return config
    return replace(config, track_width=w, net_layer_widths=own)


def rule_width(config, nid):
    """the width a custom rule of the board holds the net's track to along its whole route, on the layer it asks the most on, where
    that is above the run's track; else the run's track. Such a net is planned at the run's track with so much more
    clearance (plan_routes' `keeps`), which holds two of them apart as wide as they are, and drawn at what the rule
    asks on each layer (route_results)"""
    w = (config.custom_track_min(nid)[0] or 0.0) if hasattr(config, 'custom_track_min') else 0.0
    return max(round(w, 6), config.track_width)


def _as_ruled(config, nid, by):
    """whether BY, a net's width by layer, is what the board's own rules draw it at (DesignRules.track_draw_widths: a rule's
    optimum, its class's width held in the rule's window), as every step does that was told no width. A wish, as a class's
    width is: the rule's window alone is held (rule_width). Not a tuning profile's, which is an impedance"""
    rules = getattr(config, 'rules', None)
    if rules is None or rules.profile_widths(nid, by):
        return False
    drawn = rules.track_draw_widths(nid, by)[1]
    return all(abs(drawn.get(L, 0.0) - v) <= 1e-6 for L, v in by.items())


def _held_wide(config, nid):
    """whether the net is wider than the run's track AND keeps its width along its whole route, so that no way found at the
    run's track is one for it: an impedance's, the run's own or a stored one; a supply's where the run may neck none
    (--no-power-tap-neckdown); any under --escalation off, which draws nothing narrower than asked"""
    from fab_tiers import may_narrow
    by = (getattr(config, 'net_layer_widths', None) or {}).get(nid)
    if by and not _as_ruled(config, nid, by):
        return True
    if own_width(config, nid) <= config.track_width + 1e-9:
        return False
    if own_width(config, nid) <= rule_width(config, nid) + 1e-9:
        return False
    return (not may_narrow()
            or (not getattr(config, 'power_tap_neckdown', True) if nid in config.power_net_widths else nid not in (config.net_track_widths or ())))


def plannable_ids(pcb_data, config, nids, net_clearances):
    """THE NETS OF `nids` THE PLAN CAN ROUTE, in their order. A net with a plane is planned pad by pad (`taps`); a net with
    a width held along its whole route -- an impedance's, a power net's where
    the run may neck none -- is the router's, as is a net with a rule of its own
    the plan's search does not hold: a layer the board's rules close to its tracks (the router forbids the layer in the
    net's own layer costs), a keep-away rule that prices ground near another net's copper for it (on the router's own cost
    map), a distance from some of the others alone (_kept_apart), a via above the run's. A run that follows a line drawn
    for its nets (--guide-corridor) plans none. plan_run plans these and no other
    net; a re-plan (net_rescue.plan_gives_way) takes up these and no other. The width of a supply or of a wider net class is
    no bar: its route is found at the run's track and drawn as wide as it fits (draw_wide); nor is a class's clearance, which
    the plan keeps for each net (plan_routes' `net_clearances`)."""
    from kicad_parser import plane_net_ids
    poured = plane_net_ids(pcb_data)
    if getattr(config, 'corridor_waypoints', None):
        return []

    def ruled_via(nid):
        got = config.rule_floors(nid) or {}
        return any(got.get('rule_' + k, 0.0) > v + 1e-9 for k, v in (('via_diameter', config.via_size), ('via_drill', config.via_drill)))
    ids = [nid for nid in nids
           if nid in pcb_data.nets and nid not in poured and not _held_wide(config, nid)
           and len(pcb_data.nets[nid].pads) >= 2 and not ruled_via(nid)]
    apart = _kept_apart(pcb_data, config, ids, net_clearances)
    ids = [nid for nid in ids if nid not in apart]
    if getattr(pcb_data, '_net_keepouts', None):
        from net_keepouts import banned_layers
        ids = [nid for nid in ids if not banned_layers(pcb_data, (nid,))]
    if getattr(config, 'keep_away', None):
        from keep_away import keep_away_rows
        ids = [nid for nid in ids if keep_away_rows(config, pcb_data, nid) is None]
    return ids


def _only_asked(pcb_data, ids, rep=None):
    """A RUN ASKED ONLY WHAT ITS PLAN LEAVES OUT ends here (KICAD_PLAN_FEWER below 0): the line JSON_PLAN names the nets IDS the plan was
    made for and those it leaves without a whole route, a poured net with a pad that gets no via among them"""
    import json
    rep = rep or {}
    left = {n for k in ('boxed', 'shared', 'close', 'keepout', 'part') for n in rep.get(k) or ()}
    left |= {n.rsplit(' at ', 1)[0] for n in (rep.get('taps') or {}).get('left') or ()}
    print('JSON_PLAN: ' + json.dumps(dict(nets=sorted(pcb_data.nets[n].name for n in ids), left=sorted(left))), flush=True)
    raise SystemExit(PLAN_ENDED)


def plan_run(pcb_data, config, net_ids, net_clearances=None, tap_ids=(), progress=None, cancel_check=None):
    """A route run's plan (`_plan_of`). THE SIDES OF AN ISOLATION BARRIER ARE PLANNED ONE AFTER THE OTHER, the largest ground's first, each with the routes of those before it laid,
    from which it keeps off (net_keepouts.derive_other_sides): planned together, the mains and the low voltage ran side by side where both had to leave their own
    ground. A run asked for its plan's verdict alone plans all at once"""
    from domains import domains
    from net_keepouts import attach, derive_other_sides
    asked, by = dict(net_clearances=net_clearances, progress=progress, cancel_check=cancel_check), {}
    board = domains(pcb_data) if any(ko.get('dearer') for ko in getattr(pcb_data, '_net_keepouts', None) or ()) and not env_knobs.PLAN_ONLY and env_knobs.PLAN_FEWER >= 0 else None
    for nid in [nid for _name, nid in net_ids] + list(tap_ids) if board else ():
        by.setdefault(board.at.get(nid), set()).add(nid)
    if len(by) < 2:
        return _plan_of(pcb_data, config, net_ids, tap_ids=tap_ids, **asked)
    routes, taps, parts, boxed, view = {}, [], {}, [], pcb_data
    turns = sorted(by.items(), key=lambda t: (t[0] is None, t[0]))
    # (what the others keep from a side is asked for the one whose turn comes, and of all after the last)
    for (_side, its), then in zip(turns, [{side} for side, _its in turns[1:]] + [None]):
        config._planned_routes, config._planned_taps, config._planned_parts, config._plan_boxed = {}, [], {}, []
        _plan_of(view, config, [(name, nid) for name, nid in net_ids if nid in its], tap_ids=[nid for nid in tap_ids if nid in its], **asked)
        routes.update(config._planned_routes)
        taps += config._planned_taps
        parts.update(config._planned_parts)
        boxed += config._plan_boxed
        view = _with_the_plan(pcb_data, {**routes, **parts}, taps)
        attach(view, [ko for ko in pcb_data._net_keepouts if not ko.get('dearer')] + derive_other_sides(view, board, only=then))
    config._planned_routes, config._planned_taps, config._planned_parts, config._plan_boxed = routes, taps, parts, boxed
    # (and what the search lays after it keeps off all of them)
    attach(pcb_data, view._net_keepouts)


#: which of its plans a process makes: a run makes one for each side of an isolation barrier (plan_run)
_NTH = itertools.count()


def _asked_for(pcb_data, ids, taps):
    """WHAT A RUN'S PLAN HANGS ON (kicad_parser.kept): its board with the files beside it, what the run was asked and set to, but for where it
    writes and whether it is asked for the plan's word alone, the nets, and which of its plans this is"""
    import sys
    from kicad_parser import PARSE_STORE, board_key
    said = [a for i, a in enumerate(sys.argv[1:]) if i > 1 or not a.endswith('.kicad_pcb')]
    its = sorted((k, v) for k, v in os.environ.items() if k.startswith(('KICAD_', 'KRT_')) and k not in ('KICAD_PLAN_FEWER', 'KICAD_PLAN_ANEW', PARSE_STORE))
    return 'plan', board_key(pcb_data.source_path), said, its, list(ids), sorted(taps), next(_NTH)


def _plan_of(pcb_data, config, net_ids, net_clearances=None, tap_ids=(), progress=None, cancel_check=None):
    """A ROUTE RUN'S PLAN: whole routes for its nets `net_ids` [(name, id)], left on
    `config._planned_routes` for the run's loop to take (the module's text). Made on a base obstacle map of its own,
    built as the run's is and holding every net but those planned: call it once the run's rules stand (its
    clearances, its guarded pours). A run cancelled meanwhile (`cancel_check`) ends there."""
    if not env_knobs.PLAN_TOGETHER or not net_ids:
        return
    t0 = time.time()
    progress = loops(progress, cancel_check)
    if progress:
        progress(0, 0, 'Planning the nets together: the free room...')
    ncl = net_clearances if net_clearances is not None else (config.net_clearances or {})
    from kicad_parser import kept, plane_net_ids
    poured = plane_net_ids(pcb_data)
    of_plan = at_rule_width(config, [nid for _name, nid in net_ids if nid not in poured])
    ids = plannable_ids(pcb_data, of_plan, [nid for _name, nid in net_ids], ncl)
    verdict = env_knobs.PLAN_ONLY and not env_knobs.PLAN_COPPER          # (asked for copper, the plan is the run's own)
    if verdict:
        # (asked for the plan's verdict alone, a caller asks of the run's signals which have no way at ITS sizes)
        ids = [nid for nid in ids if nid not in config.power_net_widths]
    cap = env_knobs.PLAN_MAX_PADS or (MAX_PADS if verdict and not env_knobs.PLAN_PARTED else 0)        # (a net of many pads is the one whose pads are parted)
    if cap:
        ids = [nid for nid in ids if len(pcb_data.nets[nid].pads) <= cap]
    # (a supply pad's tap is laid at the run's track: a net a custom rule holds above it is the router's, which
    # taps it at its own width)
    held = {n for n in tap_ids if hasattr(config, 'custom_track_min')
            and (config.custom_track_min(n)[0] or 0.0) > of_plan.track_width + 1e-9}
    taps = tap_nets(pcb_data, [n for n in tap_ids if n not in ids and n not in held], pieces=True) if env_knobs.PLAN_TAPS else {}
    for nid in _kept_apart(pcb_data, of_plan, ids + sorted(taps), ncl) & set(taps):
        del taps[nid]
    # (a net alone has no other route to stand beside, and the search finds its way as well -- but for a net of a width of its
    # own: the search asks for the whole width or the run's track's, on one layer or another, and the plan for a way with as
    # little of it narrow as there is, and draws it as wide as it fits. 12 V for a row of plugs at 3 mm: 49 mm of it at 0.25
    # and 12 vias by the search, none under 0.9 and no via by the plan)
    if len(ids) < 2 and not taps and not (ids if env_knobs.PLAN_ONLY else any(own_width(of_plan, n) > of_plan.track_width + 1e-9 for n in ids)):
        if env_knobs.PLAN_FEWER < 0:
            _only_asked(pcb_data, [])
        if env_knobs.PLAN_ONLY:
            # (asked for the verdict alone, with no net to plan: none is without a way -- said, where saying nothing
            # read as "the check did not run")
            import json
            with open(env_knobs.PLAN_ONLY, 'w', encoding='utf-8') as f:
                json.dump(dict(nets=0, planned=0, boxed=[], shared=[], close=[], partial=[], rounds=0), f)
            raise SystemExit(0)
        return
    import route_trace
    route_trace.plan_watch(pcb_data)
    base = plan_base(pcb_data, of_plan, ids + sorted(taps), ncl)
    small, small_ = plan_small(pcb_data, of_plan, ids + sorted(taps), ncl) if not verdict else (None, None)
    found = {} if env_knobs.PLAN_ONLY else None
    import held_first
    firsts = held_first.legs(pcb_data, of_plan, ids)
    made = []

    def plan(on):
        made.append(1)
        return plan_routes(pcb_data, of_plan, ids, base, rounds=env_knobs.PLAN_ROUNDS or ROUNDS, dbg=found,
                           log=print if config.verbose else None, taps=taps,
                           cut=cut_judge(pcb_data, of_plan, taps) if taps else None,
                           tap_pads=_named_pads() if taps else (),
                           joins=short_joins(pcb_data, of_plan, {nid for _n, nid in net_ids} - set(ids) - poured), firsts=firsts,
                           small=small, progress=progress, net_clearances=ncl,
                           verdict=bool(env_knobs.PLAN_ONLY and env_knobs.PLAN_BOXED_ONLY), on=on)
    # (A PASS WHOSE PLAN WAS ASKED FOR BEFORE IT, to see what it leaves out (autoroute's plan_leaves), lays that plan: on a dense board one takes minutes.
    # Not where its way is wanted as well as its answer, by a caller or by the movies' trace. Asked for the shorter one (KICAD_PLAN_FEWER -2), whose rounds do not go
    # on, it is the pass's own too where they would not have)
    # (THE ROUNDS DO NOT GO ON IN A PASS THAT ONE AT FINER SIZES FOLLOWS, KICAD_PLAN_LEAVES: who is left has its room there. Of 53 such plans that went on, with 2 to 91 nets
    # left, 25 came to fewer, by one to three, and the rounds that went on were more than half of their time)
    on = 0 if verdict or env_knobs.PLAN_LEAVES else STALL_ON
    if found is not None or route_trace.enabled() or not getattr(pcb_data, 'source_path', None):
        routes, rep = plan(on)
    else:
        key = _asked_for(pcb_data, ids, taps)

        def whole():
            short = kept(lambda: (key, 'short'), lambda: None, good=bool)
            return short if short and not (on and short[1].get('would_go_on')) else plan(on)
        routes, rep = kept(lambda: (key, 'short'), lambda: plan(0)) if env_knobs.PLAN_FEWER < -1 else kept(lambda: key, whole)
    if env_knobs.PLAN_WHOLE and rep['boxed'] and not env_knobs.PLAN_ONLY:
        # (a run that counts only with every net joined: one with no way at any size of the run ends it here)
        import json
        with open(env_knobs.PLAN_WHOLE, 'w', encoding='utf-8') as f:
            json.dump(dict(boxed=rep['boxed']), f)
        print(f"Plan: no way for {', '.join(rep['boxed'])}, and the run counts only whole: it ends here", flush=True)
        raise SystemExit(0)
    if env_knobs.PLAN_FEWER < 0:
        _only_asked(pcb_data, ids + sorted(taps), rep)
    if env_knobs.PLAN_FEWER and len(rep['shared']) > env_knobs.PLAN_FEWER and not env_knobs.PLAN_ONLY:
        # (a run that counts only with fewer nets open than there were. A net with no way in the plan, one laid as far as its
        # route reaches and a supply pad with no via are often joined after it, by the search's finer grid or the plane step;
        # where the ground is too little for so many, nothing after the plan makes it more)
        print(f"Plan: {rep['planned']} of {rep['nets']} net(s) with a route, and {len(rep['shared'])} with a way only over ground "
              f"another route keeps ({', '.join(n.split('/')[-1] for n in rep['shared'][:6])}{', ...' if len(rep['shared']) > 6 else ''}): "
              f"{env_knobs.PLAN_FEWER} were open before and the run counts only with fewer, so it ends here "
              f"({time.time() - t0:.1f} s)", flush=True)
        raise SystemExit(PLAN_ENDED)
    out = rep['nets'] - rep['planned']
    if env_knobs.PLAN_ANEW and env_knobs.PLAN_FEWER > 0 and out > env_knobs.PLAN_FEWER + PLAN_OVER and not env_knobs.PLAN_ONLY:
        # (...and one that lays every net anew, whatever it leaves them out for: what the search joins after the plan it cuts elsewhere. Of 10 that left out more than three above what was
        # open one came to fewer, by one net, and each took many minutes more; of 9 that left out fewer all did)
        print(f"Plan: {rep['planned']} of {rep['nets']} net(s) with a route, {out} without one of their own: {env_knobs.PLAN_FEWER} were open before, and a run that lays every net "
              f"anew counts only with fewer, so it ends here ({time.time() - t0:.1f} s)", flush=True)
        raise SystemExit(PLAN_ENDED)
    small = (*small_, rep['small']) if small_ else None
    joints = _idle_joints(pcb_data, of_plan, small)
    route_trace.plan_told(pcb_data)
    tap_ways = rep.pop('tap_routes', [])
    config._planned_taps = tap_results(of_plan, tap_ways, small, joints)
    seen_ = set()
    for t in config._planned_taps:
        # (two taps of a net that take one way: their copper drawn once)
        for key, at in (('new_vias', lambda v: (v.net_id, round(v.x, 4), round(v.y, 4))),
                        ('new_segments', lambda g: (g.net_id, g.layer, *sorted(((round(g.start_x, 4), round(g.start_y, 4)),
                                                                                (round(g.end_x, 4), round(g.end_y, 4))))))):
            t[key] = [o for o in t[key] if at(o) not in seen_ and not seen_.add(at(o))]
    if env_knobs.PLAN_ONLY:
        # (the plan's verdict alone, for a caller that asks which nets have no way on this board: written, and the
        # run ends before it routes anything)
        import json
        out = {k: rep[k] for k in ('nets', 'planned', 'boxed', 'parted', 'shared', 'close', 'partial', 'part', 'keepout',
                                   'rounds')}
        # (...and THE WAY EACH NET WAS FOUND, kept or not: {name: its legs, each the corners [x, y, layer] of its
        # track, a change of layer two corners at one place}. A caller that asks which nets a step's copper left no
        # way reads here the way each had without it, and so which of that copper stands on it)
        out['ways'] = _ways_found(found)
        # (...and THE SUPPLY PADS IT FOUND NO PLACE FOR A VIA, 'NET at REF.PAD' (KICAD_PLAN_TAPS): to that caller
        # a pad's via is a way as a net's is, and `ways` holds the one each pad had)
        out['taps_boxed'] = list(rep['taps'].get('boxed') or ())
        if env_knobs.PLAN_COPPER:
            # (...and THE COPPER OF THE NETS NAMED, as the run would lay it: those with a whole route of their own)
            its = set(json.loads(env_knobs.PLAN_COPPER)) - set(rep['part'])
            its = {nid: legs for nid, legs in routes.items() if pcb_data.nets[nid].name in its}
            laid = route_results(of_plan, its, small, joints)
            neck_ends(pcb_data, config, [(nid, its[nid], r) for nid, r in laid.items()])
            out['copper'] = {pcb_data.nets[nid].name: dict(
                tracks=[dict(start=[s.start_x, s.start_y], end=[s.end_x, s.end_y], width=s.width, layer=s.layer) for s in r['new_segments']],
                vias=[dict(x=v.x, y=v.y, size=v.size, drill=v.drill, layers=list(v.layers)) for v in r['new_vias']]) for nid, r in laid.items()}
        with open(env_knobs.PLAN_ONLY, 'w', encoding='utf-8') as f:
            json.dump(out, f)
        raise SystemExit(0)
    if progress:
        progress(0, 0, 'Planning the nets together: drawing the routes...')
    config._planned_routes = route_results(of_plan, routes, small, joints)
    neck_ends(pcb_data, config, [(nid, routes[nid], r) for nid, r in config._planned_routes.items()]
              + [(nid, legs, t) for (nid, _name, legs), t in zip(tap_ways, config._planned_taps)])
    if small and any(small[2].values()):
        from dataclasses import replace
        from net_rescue import _note_rungs
        _note_rungs(pcb_data, config, [(n, replace(config, via_size=small[0], via_drill=small[1], net_via_sizes={}))
                                       for n in sorted(small[2]) if small[2][n]], 'plan of the run\'s nets together')
    draw_own_vias(pcb_data, of_plan, config._planned_routes, config._planned_taps, ncl)
    if getattr(config, 'quick', 0) < 2:         # (a run made to judge a placement keeps them at the run's track)
        draw_wide(pcb_data, of_plan, config._planned_routes, config._planned_taps)
    if getattr(config, 'area_clearance', None) is not None:
        # (a rule region's own track width, where the map has room for no wider one: as the router draws its own routes)
        from area_clearance import narrow_tracks
        view = _with_the_plan(pcb_data, config._planned_routes, config._planned_taps)
        for nid, r in [*config._planned_routes.items(), *((t['net_id'], t) for t in config._planned_taps)]:
            narrow_tracks(r['new_segments'], of_plan, nid, view)
    # (a route kept as far as it reaches is not the net's route: it is laid as the net's copper before the run
    # routes anything, and the run's search finishes the net from it -- route.py, single_ended_loop)
    _part = {nid for nid in routes if pcb_data.nets[nid].name in set(rep['part'])}
    config._planned_parts = {nid: config._planned_routes.pop(nid) for nid in sorted(_part)}
    # (THE NETS THE PLAN LEAVES WITH NO ROUTE OF THEIR OWN -- no way at all, a way only over ground a kept route takes,
    # or a way it found and did not keep as drawn -- for the run to ask at its finer grid before it lays a route:
    # net_rescue's route_boxed_first, which leaves to the search every one of them the search has a way for itself.
    # A way the plan found may be one the search cannot take: the plan reads a via at its exact reach and the search
    # a quarter cell wider (the module's text: one reading), so a net whose one way out of a pocket of vias is an
    # exact fit has a plan and no search. Its route dropped as drawn -- a new via of it a micrometre inside the
    # reach of another kept route's diagonal run -- and the net not asked here, it was searched late on the router's
    # own map, found no way at any size, and shipped open.)
    _by_name = {pcb_data.nets[nid].name: nid for nid in ids}
    config._plan_boxed = [_by_name[n] for n in rep['boxed'] + rep['shared'] + rep['close'] + rep['keepout']
                          if n in _by_name]
    left = [f"{len(v)} {what} ({', '.join(n.split('/')[-1] for n in v[:6])}{', ...' if len(v) > 6 else ''})"
            for what, v in (('with no way', rep['boxed']), ('on ground another route keeps', rep['shared']),
                            ('too close as drawn, to a route kept or its own vias to one another', rep['close']),
                            ('inside a keep-out that binds the net, as drawn', rep['keepout'])) if v]
    part = rep['part']
    if rep.get('on'):
        shut, begun, more, lack, now = rep['on']
        print(f"Plan: {shut} net(s) in others' way after {begun} round(s), so the rounds went on for {more} more: {now} net(s) and pad(s) with no whole way for {lack}{'' if now < lack else ', not taken'}")
    print(f"Plan: {rep['planned']} of {rep['nets']} net(s) routed by a plan made of them together "
          f"({rep['rounds']} round(s), {rep['vias']} via(s), {time.time() - t0:.1f} s{'' if made else ': the one asked for before the pass'})"
          + (f"; {len(part)} laid as far as its route reaches, the search's to finish "
             f"({', '.join(n.split('/')[-1] for n in part[:6])}{', ...' if len(part) > 6 else ''})" if part else '')
          + (f"; left to the search: {', '.join(left)}" if left else ''), flush=True)
    if rep.get('firsts') or rep.get('firsts_left'):
        its, no = rep.get('firsts') or [], rep.get('firsts_left') or []
        print(f"Plan: {len(its)} short leg(s) held for their nets before any route ({', '.join(its[:6])}{', ...' if len(its) > 6 else ''})"
              + (f"; {len(no)} with no short way: {', '.join(no[:6])}{', ...' if len(no) > 6 else ''}" if no else ''), flush=True)
    if rep.get('taps', {}).get('asked'):
        tl = rep['taps']['left']
        tc = (rep['taps'].get('named') or []) + (rep['taps'].get('cut') or [])
        print(f"Plan: {rep['taps']['kept']} of {rep['taps']['asked']} supply pad(s) with no via given one by the same "
              f"plan" + (f", {rep['taps']['tied']} of them a track to the large pad of its part" if rep['taps'].get('tied') else '')
              + (f"; {len(tc)} of them on an island of their own layer's pour "
                         f"({', '.join(n.split('/')[-1] for n in tc[:8])}{', ...' if len(tc) > 8 else ''})"
                         if tc else '')
              + (f"; left to the plane step: {', '.join(n.split('/')[-1] for n in tl[:8])}"
                 f"{', ...' if len(tl) > 8 else ''}" if tl else ''), flush=True)
        jn = rep['taps'].get('joins') or []
        if jn:
            jk = [n for n in jn if n not in tl]
            print(f"Plan: {len(jk)} of {len(jn)} piece(s) of a pour off its main body joined to it by the same plan "
                  f"({', '.join(n.split('/')[-1] for n in jn[:8])}{', ...' if len(jn) > 8 else ''})", flush=True)
        for k, (n_isl, names, again) in enumerate(rep['taps'].get('passes') or ()):
            print(f"Plan: pass {k + 1} over the pads not joined with the plan's routes laid: {n_isl} island(s), "
                  f"{len(names)} with no via and no way of its own to one"
                  + (f" ({', '.join(n.split('/')[-1] for n in names)})" if names else '')
                  + (f"; {len(again)} via(s) of the plan on ground the routes cut off found again "
                     f"({', '.join(n.split('/')[-1] for n in again)})" if again else ''), flush=True)
        if rep['taps'].get('late'):
            print(f"Plan: {len(rep['taps']['late'])} more island(s) cut off by the routes found after the last pass, "
                  f"left to the plane step: {', '.join(n.split('/')[-1] for n in rep['taps']['late'])}", flush=True)
        ow = rep['taps'].get('own_way') or []
        if ow:
            print(f"Plan: {len(ow)} island(s) with a way of their own to a via, left to the search: "
                  f"{', '.join(n.split('/')[-1] for n in ow)}", flush=True)
