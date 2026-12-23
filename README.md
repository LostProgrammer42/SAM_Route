<h1 align="center">SAM_Route</h1>

<p align="center">
  <b>A detailed router for VLSI standard cells, built on the corner-stitch data structure.</b><br>
  <sub>Version 3 &nbsp;·&nbsp; C++17 &nbsp;·&nbsp; sky130 cells &nbsp;·&nbsp; PDK rules read from <code>layout.conf</code> &nbsp;·&nbsp; header-only core</sub>
</p>

<p align="center">
  <img alt="C++17" src="https://img.shields.io/badge/C%2B%2B-17-00599C?logo=c%2B%2B&logoColor=white">
  <img alt="Technology" src="https://img.shields.io/badge/tech-sky130-4c8bf5">
  <img alt="Layers" src="https://img.shields.io/badge/layers-poly%20%7C%20LI%20%7C%20M1-8a63d2">
  <img alt="Status" src="https://img.shields.io/badge/status-V3-brightgreen">
</p>

---

## What is this?

SAM_Route takes an unrouted standard cell (a `.rect` file with diffusion, transistors, poly and pre-placed pins),
works out which pieces of each net are not yet connected, and writes a routed `.rect` with the missing wires on
**polysilicon**, **local interconnect (LI)** and **metal 1**, joined by contact cuts where the layers meet.

It is aimed at the cell-routing step of the [ACT](https://github.com/asyncvlsi/act) flow: unrouted `.rect` cells in, routed `.rect` cells out.
Design rules (widths, spacings, contact sizes, layer names) come from the technology's `layout.conf` and `prs2net.conf`, not from the code.

Everything lives in three **corner-stitch planes**, so the "is this spot free?" and "who is my neighbour?"
questions that routing asks all the time are cheap tile walks instead of scans of a grid.

| Plane | Holds |
|:-----:|-------|
| 0 | diffusion, transistors, polysilicon (and the poly and diffusion contacts) |
| 1 | local interconnect (LI) (and the LI contacts) |
| 2 | metal 1 (and the M1 contacts) |

---

## What's new in V3

V2 was about how vias are placed. V3 is about **what the router does with the layers, how it searches, and how it recovers when it fails**.
The tool now routes from a command line, reads its rules from the PDK files, and finishes every cell in the test set with no unrouted net and no DRC error.

### At a glance

| | V2 | V3 |
|---|----|----|
| Main routing layer | Metal 1 first, LI as a hop | **LI first**; metal 1 only as an escape layer (about 77 % less M1 wire) |
| Search | Greedy tile walk | **A\*** (default), **look-ahead** (`SAM_DEPTH=n`) and **interval** (`SAM_INTERVAL=1`) searches |
| When a net is stuck | Left unrouted | **Rip-up and re-route**: the net that blocks most is removed, the stuck net goes first |
| Wires | Raw search paths | **Smoothed** (straightened, head cut, landing and sliding), then checked against the real layout for spacing |
| Rules | Constants in the code | Read from **`layout.conf` / `prs2net.conf`** (`Rules.hpp`, `Conf.hpp`), no layer names or DRC values hard-coded |
| Gate access | Through the lead-in only | **Gate stubs** (the poly end cap) are ports too |
| Contacts | Poly and metal | Poly, **diffusion** (`ndc` / `pdc`) and metal cuts are all written; poly contacts are planned before routing |
| Clean-up | None | A **cleanup pass** fills notches and short edges, only where magic's DRC needs it |
| Command line | `Route cell.rect layers` | `Route -i -o -c -T -l -p`, whole folders, output in its own folder |
| Checking | Compare stats by eye | **magic DRC**, **connectivity / short check**, mirrored and shifted **variant tests**, one-line **sweep** |

### 1. LI first

li (file layer `m1`) is the priority routing layer and met1 (file `m2`) is kept free for the routers above the cell.
Diffusion contacts and gate contacts are planned first, then the nets are routed on li; met1 is used only as an escape when li has no way through
(`SAM_HOP_ADD` sets how much longer a li route may be before the escape is taken). `SAM_MET1_FIRST=1` restores the older met1-first behaviour; it is not maintained
and still shows opens. See `Changes/Batch_21.md`.

### 2. Three searches

All three search a bloated plane (every shape grown by its spacing), so a free tile is a legal tile.

| Search | Switch | What it does |
|---|---|---|
| **A\*** | default | Cheapest path: length plus a price per bend (`SAM_BEND`, default 4) |
| **Look-ahead** | `SAM_DEPTH=n` | Bidirectional: both ends move `n` steps ahead, commit the best, back out of dead tiles (backtracking). `n` of 1, 2, 3, 5 ... |
| **Interval** | `SAM_INTERVAL=1` | Searches over intervals of free space instead of single tiles |

When the look-ahead search finds no route, the complete A\* search decides whether one exists (`SAM_NO_FALLBACK=1` turns this off), because the "dead tile" marking of look-ahead
depends on the path it was on.

### 3. Rip-up and re-route

If a layer still has unconnected nets after its iterations, the router finds the net whose wires are most in the way, removes **its wires only** (pins, pads and vias stay),
routes the stuck net first, and lets the removed net route again. Every wire the router commits is logged so it can be taken out cleanly. `SAM_RIPUP=n` sets the total number of attempts (default 12, `0` = off).
See `Header_Files/RipUp.hpp`.

A second, optional pass (`SAM_QUALITY=n`) uses the same machinery for quality: a route much longer than the distance between its ports is retried first, with the net in its way taken out and routed again, and the result is kept only if the layer score (length, bends, vias) improves. See `Changes/Batch_24.md`.

### 4. Wires are tidied and checked

After a route is found it is straightened, a **head cut** restarts it from a nearer port of the start shape when the wire would otherwise leave sideways and come back
(`SAM_NO_HEAD_CUT=1` turns it off), and its ends are landed and slid onto their pads (`SAM_NO_LAND`, `SAM_NO_SLIDE`, `SAM_NO_SMOOTH`).
Then `wireKeepsSpacing` checks the finished wire against the **real** plane (not the bloated one, which keeps only one net's keep-out where two overlap) and rejects it if it comes too close
to another net (`SAM_NO_SPACING_CHECK=1` turns it off).

### 5. Gate stubs and diffusion contacts

A gate in the input is `stub (unlabelled) / transistor / lead-in (carries the net)`, and the lead-in is often walled in by its neighbours.
Before the planes are filled the transistor and its stub are given the gate net, so all of them are one piece and the stub is a legal port (`SAM_NO_GATE_STUBS=1` turns it off; `Gate_Stubs.hpp`).
Diffusion nodes get an li pad and their `ndc` / `pdc` cut; the cuts are written at export time, so they appear in the `.rect` but not in the tile pictures.

### 6. Cleanup

`Cleanup.hpp` fills the small notches and short edges that magic flags (a width, spacing or area error) after wires have been merged,
and only those. `SAM_NO_CLEANUP=1` skips it. Rules are per layer; for example the "gap exactly as wide as the spacing, closed on one side" rule is li only,
and poly has an extra rule for a thin seam. Everything it adds is much smaller than the routing itself (about 460 cells over the whole test set).

### 7. Test via pads

Trying a via site puts a temporary pad down and takes it out again. The default now removes **exactly** what was added, so the output holds no stray metal.
`SAM_KEEP_TEST_PADS=1` leaves them in place; later routes reuse them by accident and come out about 1.5 % shorter. That reuse is meant to become deliberate one day.

### 8. Rules come from the PDK

`Conf.hpp` reads ACT `.conf` files into a flat table; `Rules.hpp` turns them into widths, spacings, contact and pad sizes, layer names and planes.
`Tools/dump_rules.cpp` prints what was understood, so a new technology's conf can be checked before routing:

```bash
g++ -std=c++17 Tools/dump_rules.cpp -I Header_Files -o dump_rules
./dump_rules layout.conf prs2net.conf
```

`layout.conf` in the current folder wins; otherwise `$ACT_HOME/conf/<tech>/` is used (`-c` picks another folder, `-T` another technology).

### 9. Debug output (unchanged from V2)

Everything goes through `DBG(category)`; choose categories at run time with `SAM_DEBUG` (`summary`, `pairs`, `ports`, `search`, `via`, `switch`, `conn`, `planes`, `all`, `none`; a leading `-` removes one).
`-DSAM_NO_DEBUG` compiles every line out. The `summary` category prints one `STATS` line per cell:

```text
STATS cell=<name> len(poly/li/m1)=... bends=... vias(poly-li/li-m1/stack)=... deadFronts=... ripups=... unrouted=...
```

`unrouted` counts nets a layer gave up on, so `0` means every net was connected.

### 10. Structure

| File | Role |
|------|------|
| `SAM_Route.cpp` | `main`: options, load, plan contacts, route poly and li, rip-up, finalize, cleanup, export |
| `Header_Files/Options.hpp` | Command line, folder mode, picture output |
| `Header_Files/Conf.hpp`, `Rules.hpp` | `.conf` reader and the design rules built from it |
| `Header_Files/Corner_Stitch.hpp` | The tile structure, insertion, exact deletion, neighbour walks, bloating |
| `Header_Files/Layers.hpp` | Layer IDs, via stacks and sizes, net-name registry |
| `Header_Files/Layout_Files.hpp`, `Layout_Connectivity.hpp` | Reading and writing `.rect`, electrical adjacency, via registry |
| `Header_Files/Gate_Stubs.hpp` | Gate end caps as ports |
| `Header_Files/Ports_Paths.hpp` | Port selection, path shaping |
| `Header_Files/Search.hpp` | A\*, look-ahead and interval searches |
| `Header_Files/Router.hpp` | Route pairs, `attemptRoutePair`, smoothing, spacing check, `routeLayer` |
| `Header_Files/RipUp.hpp` | Wire log, rip-up and re-route |
| `Header_Files/Switch_Routing.hpp` | The via engine, switch routing, interlayer vias |
| `Header_Files/Cleanup.hpp` | Notch / short-edge fill, tile merge |
| `Header_Files/Debug.hpp` | `DBG` categories, `STATS` |

> `Router.hpp` and `Switch_Routing.hpp` call into each other, so include them together.

---

## How a run works

```mermaid
flowchart TD
    L[load .rect into 3 planes<br/>rules from layout.conf] --> D[diffusion li pads + planned poly contacts]
    D --> P[route polysilicon]
    P --> M[route li<br/>met1 only as an escape]
    M -->|a net is stuck| R[rip up the blocker's wires,<br/>route the stuck net first, re-route]
    R --> M
    M --> F[finalizeVias: cut contacts]
    F --> C[cleanup: fill notches and short edges]
    C --> X[export routed .rect<br/>+ optional picture]
```

Each layer is routed for up to 8 iterations. Iteration 1 pairs tiles that line up in X, iteration 2 in Y, and later ones take nearest-neighbour pairs,
so a stuck pair is retried differently. For each pair the search is run from the best ports; a finished path is smoothed and spacing-checked before it is committed.

---

## Quick start

```bash
# build
g++ -std=c++17 -O2 SAM_Route.cpp -o Route

# route one cell (poly + li; the main metal is always routed)
./Route -i Test_Cells/_0_0syn_0_0MUX2X1.rect -l polysilicon,m2

# route every cell in a folder, into its own folder, with a PDF picture of each
./Route -i Test_Cells -o Output_Rects -p -l polysilicon,m2

# look-ahead search, 3 moves ahead; quiet run with the one-line summary
SAM_DEPTH=3 SAM_DEBUG=summary ./Route -i Test_Cells/_0_0syn_0_0MUX2X1.rect -l polysilicon,m2 2>&1 | grep STATS
```

| Option | Meaning |
|:------:|---------|
| `-i` | unrouted cell: a file, a cell name looked up in `rect_outinitdir` of `prs2net.conf`, or a **folder** (every `.rect` in it) |
| `-o` | output folder (default `Output_Rects/`, file is `<cell>.rect`) or a file name ending in `.rect` |
| `-c` | folder with `layout.conf` and `prs2net.conf` (default: current folder, then `$ACT_HOME/conf/<tech>/`) |
| `-T` | technology name (default `sky130l`) |
| `-l` | layers to route, as named in `layout.conf` (default `polysilicon`; the main metal is always added) |
| `-p` | also write `<cell>.pdf`, a picture of the routed cell (needs python3 with matplotlib) |
| `-h` | usage |

The old form `Route cell.rect polysilicon,m2` still works.

Outputs: `Output_Rects/<cell>.rect` (routed layout, contacts included), `SAM_Files/plane{0,1,2}_routed.sam` (the tile planes) and, with `-p`, `<cell>.pdf`.

### Environment switches

| Variable | Effect |
|----------|--------|
| `SAM_DEPTH=n` | look-ahead search, `n` steps ahead |
| `SAM_INTERVAL=1` | interval search |
| `SAM_RIPUP=n` | rip-up attempts per run (default 12, `0` = off) |
| `SAM_BEND=n` | price of a bend in the search (default 4) |
| `SAM_QUALITY=n` | after routing, try up to `n` re-routes of nets that took a long detour (on by default with 12 trials, `0` turns it off; calibrated with `SAM_QUALITY_WORTH=8`, about 1.7 % shorter with look-ahead) |
| `SAM_QUALITY_WORTH=d` | smallest detour (route length minus distance between its ports) worth a try, default 8 |
| `SAM_ORDER=n` | order pass: after the main metal layer is routed, redo the layer up to `n` times with a long-detour net (also one that hopped layers) routed first; kept only if length + bends + vias improve (off by default; `6` gave about 0.6 % shorter at depth 3, A* 0.7 %, for about 40 % more run time) |
| `SAM_ORDER_WORTH=d` | smallest detour worth an order trial, default 16 |
| `SAM_LIST_ROUTES=1` | print every route in order: net name, plane, length, distance between its ports |
| `SAM_HOP_ALWAYS=1` | keep every layer hop that works, even when its wire is no shorter than the direct route (the pre-Batch-26 behaviour) |
| `SAM_NO_ARM=1` | do not slide a bent arm onto the pad it ends at (turns 3-bend endings into 2 bends; Batch 26) |
| `SAM_QUALITY_VIA=v` | price of a via in the quality score, default 20 |
| `SAM_BOUNDARY=1` | experiment: treat the cell outline (`bbox`) as a wall for the router (off by default, it made routing worse, see Changes/Batch_25.md); `SAM_BOUNDARY_INSET`, `SAM_BOUNDARY_GROW` tune it |
| `SAM_OLD_VIA_LINK=1` | go back to the pre-Batch-25 via bridge target (for comparison only) |
| `SAM_VIA_RIPUP=n` | last-resort rip-up that may also take a neighbour's poly via out (n attempts per run, default 6, 0 = off) |
| `SAM_OLD_WIRE_REMOVAL=1` | rip-up removes everything of the net inside a wire's box, including the pin parts under it (the old behaviour, for comparison only) |
| `SAM_NO_POWER=1` | skip the supply step and the pin step (no mcon + 8 x 8 met1 pad on Vdd / GND, no contact + li pin for gate-only `inrect`/`outrect` nets) |
| `SAM_NO_TRIM_END=1` | keep the 1-unit overhang where a wire ends beside a stub (normally pulled back to the stub's edge) |
| `SAM_NO_REPAIR=1` | do not try the rip-up repair for a supply pad / pin that found no room (clear li + met1 wires, place the pad first, route again) |
| `SAM_NO_JOG=1` | keep the 1-step jog a poly wire makes inside its own stub when it starts |
| `SAM_NO_TOWARDS=1` | the wire starts at the middle of a wide stub even if it then turns back along the stub |
| `SAM_NO_FLATTEN=1` | keeps the climb to the middle of a tall tile (out, across, back) instead of the plain L |
| `SAM_NO_RETRY=1` / `SAM_ONE_TRY=1` / `SAM_EARLY_PINS=1` | a cell whose pin needed a long poly bridge is routed a second time with the pins planned before the routing and the better kept; these switch that off (no retry / one try) or force the early pins |
| `SAM_PAD=n` | size of the supply met1 pad (default 8) |
| `SAM_NO_SHIFT=1` | do not move the finished cell into the first quadrant when something sticks out to the left or below |
| `SAM_HOP_ADD=n` | how much longer a li route may be before met1 is used as an escape |
| `SAM_NO_CLEANUP=1` | skip the cleanup pass |
| `SAM_NO_GATE_STUBS=1` | do not use gate stubs as ports |
| `SAM_NO_HEAD_CUT=1`, `SAM_NO_FALLBACK=1`, `SAM_NO_SPACING_CHECK=1` | turn off one safety net (for comparison) |
| `SAM_NO_SMOOTH=1`, `SAM_NO_LAND=1`, `SAM_NO_SLIDE=1` | turn off path smoothing steps |
| `SAM_KEEP_TEST_PADS=1` | leave the temporary via test pads in the layout |
| `SAM_MET1_FIRST=1` | the older met1-first behaviour (not maintained) |
| `SAM_DEBUG=...` | output categories |

---

## Scripts and tools

Run scripts from the folder that contains `SAM_Route.cpp`.

| Script | Does |
|--------|------|
| `Scripts/Run_Flow.sh [cell]` | build, route one cell, write its `.rect` and a PDF picture |
| `Scripts/Sweep.sh [--check] [--drc] [--pdf DIR] [VAR=val ...]` | build, route all cells with the given switches and print **one summary line**; use it as the regression check (length, vias, rip-ups, unrouted); `--check` adds connectivity, `--drc` adds magic DRC, `--pdf DIR` keeps routed cells and pictures |
| `Tools/drc_magic.sh` | magic's own DRC on routed `.rect` files (needs ACT and magic, `$ACT_HOME` set) |
| `Tools/check_connectivity.py` | opens, shorts and missing nets of a routed cell |
| `Tools/make_variants.py` | mirrored and shifted variants of every cell, to expose hidden direction assumptions |
| `Tools/dump_rules.cpp` | prints the rules read from a `layout.conf` |
| `Visualize_Tiles.py` | draws the three planes of the last run |

Example, the full check of all 38 cells:

```bash
export ACT_HOME=/path/to/act PATH=$ACT_HOME/bin:$PATH
./Scripts/Sweep.sh --check --drc                 # A*
./Scripts/Sweep.sh --check --drc SAM_DEPTH=3     # look-ahead
```

---

## Results

38 cells in `Test_Cells/`, li first, cleanup on, magic DRC and connectivity checked. Lengths are routed centreline totals over all cells.

| Search | Wire length | Vias | Rip-ups | Unrouted nets | DRC errors |
|---|:---:|:---:|:---:|:---:|:---:|
| A\* (default) | 6729 | 113 | 8 | **0** | **0** |
| Look-ahead, depth 3 | **6674** | 107 | 1 | **0** | **0** |
| Interval | 6709 | - | 6 | **0** | **0** |

Connectivity (opens, shorts) is clean in every mode. With `SAM_KEEP_TEST_PADS=1` the totals are 6644, 6584 and 6569.
The longer-term worry about a search mode making the rest of the tool pointless is not borne out so far: depth 3 gives the shortest wire *and* the fewest rip-ups.

**Mirrored and shifted cells.** `Tools/make_variants.py` makes 76 variants of the test cells. Every mode gives 0 DRC errors on them, but a few cells still leave a net unrouted:
`MUX2X1__mx` and `XNOR2X1__mx` (A\*, depth 3), `ggc3n12x0__mx` (depth 3), `XNOR2X1__mx` (interval). Mirroring changes how odd wire widths round and which of two equal choices is taken first;
which of the two matters has not been measured yet.

Per-change numbers and the experiments that were rejected are in `Changes/Batch_*.md`; `CHANGES.md` is the index.

---

## Known limitations

- A handful of mirrored variants leave one net unrouted (above).
- Look-ahead tile marking is path dependent, which is why it needs the A\* fallback.
- Test pads: the clean default costs about 1 to 2 % more wire than reusing the stray pads.
- `SAM_MET1_FIRST=1` places poly contacts late and still shows opens.
- UBSan reports signed overflow of a maximum-value sentinel in `Corner_Stitch.hpp` (harmless so far, to be fixed).
- `Switch_Routing.hpp` is long and should be split.
- Only `sky130l` has been run so far; a second PDK is the real test of the "rules from conf" claim.

## Roadmap

- [ ] Route supply nets and pins as part of the ACT flow
- [ ] Make reuse of temporary pads deliberate
- [ ] Find out why some mirrored cells fail (rounding or tie-breaks)
- [ ] Run a second technology through `layout.conf`
- [ ] Split `Switch_Routing.hpp`; remove the remaining global flags
- [ ] Pack the options for `act` (`-i -o -c -T` with defaults from the ACT config)

---

## Changelog

### V3
- LI first, met1 as an escape layer; A\*, look-ahead and interval searches; rip-up and re-route
- Path smoothing, head cut, spacing check on the real plane, A\* fallback for look-ahead
- Rules read from `layout.conf` / `prs2net.conf`; command-line options and folder mode; output in its own folder
- Gate stubs as ports; diffusion and poly contact cuts written; cleanup pass
- Exact removal of test via pads (`SAM_KEEP_TEST_PADS=1` for the old way)
- magic DRC, connectivity check, variant generator and sweep script

### V2
- Unified via placement (`placeVia`) and switch routing (`attemptSwitchRouting`); via lookup table; ranked via sites
- Deferred contact carving (`finalizeVias`), via registry, clean undo of failed vias
- Switchable debug output (`SAM_DEBUG`) and `STATS` line; port-direction cost; corner contact no longer a connection

### V1
- Initial modular version: corner-stitch planes, bidirectional tile router, poly/M1 switch routing through LI, interlayer via stacks

---

## Authors

Stavan Mehta, Affaan Fakih
