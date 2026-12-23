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
**polysilicon**, **local interconnect (li)** and **metal 1**, joined by contact cuts where the layers meet.

It is aimed at the cell-routing step of the [ACT](https://github.com/asyncvlsi/act) flow: unrouted `.rect` cells in, routed `.rect` cells out.
Design rules (widths, spacings, contact sizes, layer names) come from the technology's `layout.conf` and `prs2net.conf`, not from the code.

Everything lives in three **corner-stitch planes**, so "is this spot free?" and "who is my neighbour?" are cheap tile walks instead of grid scans.

| Plane | Holds |
|:-----:|-------|
| 0 | diffusion, transistors, polysilicon (and the poly and diffusion contacts) |
| 1 | local interconnect (li) (and the li contacts) |
| 2 | metal 1 (and the met1 contacts) |

---

## What is better than before

The first versions routed a cell with a greedy tile walk, metal 1 first, and left a net unrouted when it got stuck.
The router now finishes every cell of the test set with no unrouted net, no DRC error and no open or short, and its output goes straight into the ACT power-routing step.

| | Before | Now |
|---|---|---|
| **Main layer** | met1 first, li only as a hop | **li first**, with met1 only as an escape. That is about 77 % less met1 wire, so the layer above the cell stays free |
| **Search** | greedy tile walk | **look-ahead search** (default, 3 steps ahead) or plain **A\*** |
| **A stuck net** | left unrouted | **rip-up and re-route**: the net in the way is taken out, the stuck net goes first, then the other is routed again. An optional **quality pass** does the same for long detours |
| **Wire shape** | raw search path | straightened, **flattened** (no "up and over" U shapes), **aligned** with narrow poly stubs (no off-centre jog), landed on its pad, then **checked for spacing** against the real layout |
| **Rules** | constants in the code | read from the **PDK files**, with no layer name or DRC value hard-coded |
| **Gates** | reached through the lead-in only | the **gate stub** (poly end cap) is a port too, so walled-in gates get connected |
| **Contacts** | poly and metal | poly, **diffusion** (`ndc` / `pdc`) and metal cuts are all written |
| **Supplies and pins** | none | every Vdd / GND net gets an **mcon and an 8 x 8 met1 pad** (PWRoute landing rule respected); gate-only ports get a contact and an li pin. The ACT power routing completes on the routed cells |
| **Well taps** | cell came out empty | `welltap_svt`-style cells get a widened tap diffusion, `psc` / `nsc` contact, li, mcon and a met1 pad per tap |
| **Clean-up** | none | a **cleanup pass** fills notches and short edges, only where magic's DRC asks for it |
| **Hard pins** | one try | a cell whose pin needs a long poly bridge is routed a **second time with the pins planned first**, and the better result is kept |
| **Usage** | `Route cell.rect layers` | `Route -i -o -c -T -l -p`, whole folders, output in its own folder |
| **Checking** | compare numbers by eye | **magic DRC**, connectivity / short check, mirrored and shifted **variant tests**, a one-line **sweep** |
| **Pictures** | tile picture only | `Visualize_Rect.py` draws any `.rect`. Both scripts show contacts and taps and have `--open` / `--show` |

---

## Our recommendations

- **Use the defaults.** Look-ahead depth 3, rip-up 12, quality pass 12, cleanup on. The other switches exist only for debugging.
- **Search depth: 3 or more.** Depth 3 gives the most li, the least met1 and the fewest vias; depth 5 gives the shortest wire in about the same time. `SAM_DEPTH=0` (plain A\*) is the fastest and is a fine fallback. Depth 1 only looks one step ahead, so we do not recommend it.
- **li (file layer `m1`) is the priority layer.** Ask the router for `-l polysilicon,m2`; the main metal is always added.
- **Check a new PDK with the dump first:** `g++ -std=c++17 Tools/dump_rules.cpp -I Header_Files -o dump_rules && ./dump_rules layout.conf prs2net.conf` prints what was read, so wrong rules show up before routing.
- **Check every change with `Scripts/Sweep.sh --check --drc`** and read one line: length, bends, vias, rip-ups, unrouted nets, DRC errors.

### The search

Both searches work on a bloated plane (every shape grown by its spacing), so a free tile is a legal tile.

| Search | Switch | What it does |
|---|---|---|
| **Look-ahead** (default) | `SAM_DEPTH=n`, default `3` | Both ends move `n` steps ahead, the best is committed, dead tiles are backed out of. **We recommend depth 3 or more.** |
| **Gridless A\*** | `SAM_DEPTH=0` | Cheapest path: length plus a price per bend (`SAM_BEND`, default 4). It is the fastest and uses a little more met1 than look-ahead |

When the look-ahead search finds no route, the complete A\* search decides whether one exists, because the "dead tile" marking of look-ahead depends on the path it was on.

## Results

The 43 test cells in each search mode (li first, cleanup on, magic DRC and the connectivity / short check run on every cell). Lengths are routed centreline totals over all cells.

| Mode | Time | Total wire | li / met1 | Bends | Vias | Rip-ups | Unrouted | DRC errors |
|---|:---:|:---:|:---:|:---:|:---:|:---:|:---:|:---:|
| A\* (`SAM_DEPTH=0`) | 61 s | 10340 | 5799 / 3009 | 428 | 398 | 4 | 0 | 0 |
| depth 1 | 77 s | 10348 | 5569 / 3270 | 430 | 403 | 2 | 0 | 0 |
| depth 2 | 69 s | 10302 | 5775 / 2999 | 428 | 395 | 3 | 0 | 0 |
| **depth 3 (default)** | 75 s | 10424 | **6041 / 2839** | 438 | **384** | 5 | 0 | 0 |
| depth 5 | 64 s | **10296** | 5842 / 2956 | 434 | 392 | 3 | 0 | 0 |

- Depth 3 uses the most li, the least met1 and the fewest vias, which is what we want from an li-first router. Depth 5 has the shortest wire and A\* is the fastest.
- Every mode is DRC clean. Depth 1 looks ahead one step only, so it is the least reliable setting and we do not recommend it.
- Connectivity (opens, shorts, missing nets) is clean in every mode.

**Mirrored and shifted cells.** `Tools/make_variants.py` makes mirrored and shifted copies of the cells (76 variants of the curated set). They expose direction and rounding assumptions. At the default depth every variant routes with 0 DRC errors and no unrouted net.

**Supplies and pins.** At the default depth every Vdd / GND net of the 43 cells gets its pad (86 of 86), every port has a pin, and the ACT power routing completes on routed cells and on a well-tap cell.

Per-change numbers and the experiments that were rejected are in `Changes/Batch_*.md`; `CHANGES.md` is the index.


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
    C --> S[supply pads + pins]
    S --> X[export routed .rect<br/>+ optional picture]
```

Each layer is routed for up to 8 iterations. Iteration 1 pairs tiles that line up in X, iteration 2 in Y, and later ones take nearest-neighbour pairs.
For each pair the search runs from the best ports. A finished path is smoothed and spacing-checked before it is committed.
More detail on each step (rip-up, wire tidying, gate stubs, cleanup, rules from the PDK) is in `Changes/Batch_*.md`; `CHANGES.md` is the index.

---

## Quick start

```bash
# build
g++ -std=c++17 -O2 SAM_Route.cpp -o Route

# route one cell (poly + li; the main metal is always routed)
./Route -i Test_Cells/_0_0syn_0_0MUX2X1.rect -l polysilicon,m2

# route every cell in a folder, into its own folder, with a PDF picture of each
./Route -i Test_Cells -o Output_Rects -p -l polysilicon,m2

# quiet run with the one-line summary
SAM_DEBUG=summary ./Route -i Test_Cells/_0_0syn_0_0MUX2X1.rect -l polysilicon,m2 2>&1 | grep STATS
```

| Option | Meaning |
|:------:|---------|
| `-i` | unrouted cell: a file, a cell name looked up in `rect_outinitdir` of `prs2net.conf`, or a **folder** (every `.rect` in it) |
| `-o` | output folder (default `Output_Rects/`, file is `<cell>.rect`) or a file name ending in `.rect` |
| `-c` | folder with `layout.conf` and `prs2net.conf` (default: current folder, then `$ACT_HOME/conf/<tech>/`) |
| `-T` | technology name (default `sky130l`) |
| `-l` | layers to route, as named in `layout.conf` (default `polysilicon`, and the main metal is always added) |
| `-p` | also write `<cell>.pdf`, a picture of the routed cell (needs python3 with matplotlib) |
| `-h` | usage |

The old form `Route cell.rect polysilicon,m2` still works.
Outputs: `Output_Rects/<cell>.rect` (routed layout, contacts included), `SAM_Files/plane{0,1,2}_routed.sam` (the tile planes) and, with `-p`, `<cell>.pdf`.

### Switches you may want

Environment variables. The defaults are what we recommend; most people never set one.

| Variable | Effect | Default |
|----------|--------|:-------:|
| `SAM_DEPTH=n` | look-ahead search, `n` steps ahead; `0` = plain A\* | 3 |
| `SAM_RIPUP=n` | rip-up attempts per run (`0` = off) | 12 |
| `SAM_QUALITY=n` | after routing, up to `n` re-routes of nets that took a long detour (`0` = off) | 12 |
| `SAM_BEND=n` | price of a bend in the search | 4 |
| `SAM_PAD=n` | size of the supply met1 pad | 8 |
| `SAM_NO_POWER=1` | skip the supply step and the pin step | off |
| `SAM_NO_CLEANUP=1` | skip the cleanup pass (shows the raw router output) | off |
| `SAM_NO_RETRY=1` | do not route a hard-pin cell a second time with early pins | off |
| `SAM_ONE_TRY=1`, `SAM_EARLY_PINS=1` | run one try only / force the early pins (the router sets these itself in its child runs) | off |
| `SAM_DEBUG=...` | output categories: `summary`, `pairs`, `ports`, `search`, `via`, `switch`, `conn`, `planes`, `all`, `none` (a leading `-` removes one) | `summary` |

`SAM_DEBUG=summary` prints one `STATS` line per cell; `unrouted=0` means every net was connected:

```text
STATS cell=<name> len(poly/li/m1)=... bends=... vias(poly-li/li-m1/stack)=... deadFronts=... ripups=... unrouted=...
```

<details>
<summary><b>Tuning and debugging switches (you do not need these)</b></summary>

Kept for future work, for example bringing up a new PDK. Each one switches a step off, or changes a price, so two runs can be compared.

**Tuning knobs**

| Variable | Effect |
|----------|--------|
| `SAM_HOP_ADD=n` | how much longer a li route may be before met1 is used as an escape (default 20) |
| `SAM_QUALITY_WORTH=d`, `SAM_QUALITY_VIA=v` | smallest detour worth a quality try (default 8), and the price of a via in the quality score (default 20) |
| `SAM_VIA_RIPUP=n` | last-resort rip-up that may also take a neighbour's poly via out (default 6, `0` = off) |
| `SAM_TARGET`, `SAM_COMMIT`, `SAM_RESERVE` | look-ahead tuning: aim at the fixed port tip, moves committed per look, extra room round unrouted nets |
| `SAM_ORDER=n`, `SAM_ORDER_WORTH=d` | order pass: redo the main layer up to `n` times with a long-detour net routed first (off by default, about 0.6 % shorter for about 40 % more run time) |
| `SAM_NO_SHIFT=1` | do not move the finished cell into the first quadrant |

**Diagnostics and safety nets**

| Variable | Effect |
|----------|--------|
| `SAM_LIST_ROUTES=1` | print every route in order |
| `SAM_PIN_TRACE=1` | print the pin attempts |
| `SAM_NO_SPACING_CHECK=1` | turn off the spacing check of a finished path (tells you if the check rejects good paths under new rules) |
| `SAM_NO_FALLBACK=1` | no A\* second opinion when look-ahead finds no route |
| `SAM_NO_REPAIR=1` | no rip-up repair of a missing pad or pin |
| `SAM_NO_GATE_STUBS=1` | do not use gate stubs as ports |

**Path tidying (turn one step off to see what it does)**

`SAM_NO_SMOOTH`, `SAM_NO_HEAD_CUT`, `SAM_NO_SLIDE`, `SAM_NO_TOWARDS`, `SAM_NO_FLATTEN`, `SAM_NO_ALIGN`, `SAM_NO_ARM`, `SAM_NO_LAND`, `SAM_NO_JOG`, `SAM_NO_TRIM_END` (set to `1`).

</details>

---

## Scripts and tools

Run scripts from the folder that contains `SAM_Route.cpp`.

| Script | Does |
|--------|------|
| `Scripts/Run_Flow.sh [cell]` | build, route one cell, write its `.rect` and a PDF picture |
| `Scripts/Sweep.sh [--check] [--drc] [--pdf DIR] [VAR=val ...]` | build, route all cells with the given switches and print **one summary line**; use it as the regression check (length, vias, rip-ups, unrouted). `--check` adds connectivity, `--drc` adds magic DRC and `--pdf DIR` keeps routed cells and pictures |
| `Tools/drc_magic.sh` | magic's own DRC on routed `.rect` files (needs ACT and magic, `$ACT_HOME` set) |
| `Tools/check_connectivity.py` | opens, shorts and missing nets of a routed cell |
| `Tools/make_variants.py` | mirrored and shifted variants of every cell, to expose hidden direction assumptions |
| `Tools/dump_rules.cpp` | prints the rules read from a `layout.conf` |
| `Visualize_Tiles.py` | draws the three planes of the last run (and the diffusion contacts, taken from the routed .rect) |
| `Visualize_Rect.py` | draws any `.rect` file (routed or not) with the same colours, plus contacts and well taps |
| `Visualize_Common.py` | colours and drawing code shared by the two scripts (keep it next to them) |

Example, the full check of all cells:

```bash
export ACT_HOME=/path/to/act PATH=$ACT_HOME/bin:$PATH
./Scripts/Sweep.sh --check --drc                 # default (look-ahead, depth 3)
./Scripts/Sweep.sh --check --drc SAM_DEPTH=0     # A*
```

### Pictures

```bash
python3 Visualize_Rect.py out/cell.rect --legend --open      # from a .rect, needs nothing else
python3 Visualize_Tiles.py out/cell.pdf --legend --open      # from the last run's SAM_Files/ tile planes
```

Options of both: `--show` (window), `--open` (system PDF viewer), `--no-pdf`, `--legend`, `--no-nets`, `--no-outlines`, `--boundaries`.
`Visualize_Rect.py` also has `--net NAME` (fade the other nets). The router's `-p` calls `Visualize_Tiles.py`, so keep `Visualize_Common.py` next to it.

---

## Structure

| File | Role |
|------|------|
| `SAM_Route.cpp` | `main`: options, load, plan contacts, route poly and li, rip-up, finalize, cleanup, export |
| `Header_Files/Options.hpp` | Command line, folder mode, picture output |
| `Header_Files/Conf.hpp`, `Rules.hpp` | `.conf` reader and the design rules built from it |
| `Header_Files/Corner_Stitch.hpp` | The tile structure, insertion, exact deletion, neighbour walks, bloating |
| `Header_Files/Layers.hpp` | Layer IDs, via stacks and sizes, net-name registry |
| `Header_Files/Tap_Cell.hpp` | Well-tap cells (`welltap_svt`): contact, li pad, mcon and 8 x 8 met1 pad on each tap diffusion (sample in `Tools/tap_cell/`) |
| `Header_Files/Layout_Files.hpp`, `Layout_Connectivity.hpp` | Reading and writing `.rect`, electrical adjacency, via registry |
| `Header_Files/Gate_Stubs.hpp` | Gate end caps as ports |
| `Header_Files/Ports_Paths.hpp` | Port selection, path shaping |
| `Header_Files/Search.hpp` | A\*, look-ahead searches, path flattening and alignment |
| `Header_Files/Router.hpp` | Route pairs, `attemptRoutePair`, smoothing, spacing check, `routeLayer` |
| `Header_Files/RipUp.hpp` | Wire log, rip-up and re-route |
| `Header_Files/Switch_Routing.hpp` | The via engine, switch routing, interlayer vias |
| `Header_Files/Power.hpp` | Supply pads and pins |
| `Header_Files/Cleanup.hpp` | Notch / short-edge fill, tile merge |
| `Header_Files/Boundary.hpp` | The `bbox` line of the input cell |
| `Header_Files/Debug.hpp` | `DBG` categories, `STATS` |

> `Router.hpp` and `Switch_Routing.hpp` call into each other, so include them together.

---

## Changelog

### V3
- li first with met1 as an escape layer, look-ahead and A\* searches, rip-up and re-route, quality pass
- Path smoothing, head cut, flattening, stub alignment, spacing check on the real plane, A\* fallback for look-ahead
- Rules read from `layout.conf` / `prs2net.conf`, command-line options and folder mode, output in its own folder
- Gate stubs as ports, diffusion and poly contact cuts written, cleanup pass
- Supply pads, port pins and well-tap cells for the ACT power-routing step
- magic DRC, connectivity check, variant generator, sweep script, picture tools
- Old switches (met1-first, interval search, old search, boundary wall and others) removed in Batches 35 and 39

### V2
- Unified via placement (`placeVia`) and switch routing (`attemptSwitchRouting`), via lookup table, ranked via sites
- Deferred contact carving (`finalizeVias`), via registry, clean undo of failed vias
- Switchable debug output (`SAM_DEBUG`) and `STATS` line, port-direction cost, corner contact no longer a connection

### V1
- Initial modular version: corner-stitch planes, bidirectional tile router, poly/M1 switch routing through LI, interlayer via stacks

---

## Authors

Affaan Fakih, Stavan Mehta
