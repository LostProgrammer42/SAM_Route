# Batch 2 — Step 1b: the router reads its numbers from Rules (output identical)

### Small edits to batch 1 files
- Conf.hpp, Rules.hpp: `using namespace std;` added (same as the other headers).
- Rules.hpp: `ViaRule` renamed `CutRule` — the router already has its own `ViaRule` (pad sizes) in Layers.hpp and the two clashed.
- Conf.hpp: new `findConf(name, tech)` — looks in the folder you run from, then `$ACT_HOME/conf/<tech>/`.

### Layers.hpp
- `techRules` (global `Rules`) and `initTech(tech)`: finds + loads layout.conf / prs2net.conf, then fills small caches. Explain it as "load the technology once, at the start". Fails with a clear message if layout.conf is missing.
- `roleLiLef`, `roleM1Lef`: which LEF metal the router calls "li" and "m1" ("li", "met1"). The only place a PDK without li needs to change (later moves to the extra-rules file).
- `routeWidth(attr)`: was constants 3/2, now li width / poly width / met1 width from layout.conf (3, 2, 2). Everything else still gets the met1 width, like the old "2".
- `viaRule(stack)`: was a hand-typed table {5,7,3} {5,5,3} {5,7,3}; now `deriveViaRule` = contact width + 2 x the largest surround any layer of the stack needs. Gives 5x5 with contact 3.
- `LEGACY_POLY_PAD_EXTRA_H = 2`: the poly stacks used a pad 7 tall; the rules only explain 5. Kept so results stay identical. **Question for you: why 7?** (maybe room for the poly stub or the poly contact-to-diff spacing?)
- NOT touched: `layerBloat` (3/5/3 etc.) — step 2.

### SAM_Route.cpp
- First line after `initDebug()`: `if (!initTech()) return 1;`

### Checks run
- All 38 cells: STATS line and md5 of Routed.rect identical to the baseline (batch 1 numbers: length 7218, bends 512, dead fronts 367).
- Run from a folder without layout.conf: prints the error and exits 1.
- Needs layout.conf (and prs2net.conf) in the folder you run from, i.e. next to SAM_Route.cpp.
- Compiler warnings seen are old ones (unused variables in Switch_Routing.hpp), not from these changes.

