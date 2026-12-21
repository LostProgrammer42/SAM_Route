# Batch 1 — Step 1a: read the rules from layout.conf (NEW FILES ONLY, router untouched)

### Header_Files/Conf.hpp  — `ConfFile`
Explain it as: "reads ACT's .conf format into a table keyed by dotted path".
- `load(file)`: reads lines, drops `#` comments (not inside quotes), joins `\` continuation lines,
  tracks `begin/end` nesting, stores every `type key values...` under e.g. `materials.metal.LI.width`.
- `getInt/getReal/getStr/getList(path, default)`: look a setting up.
- `unreadPaths()`: settings nobody asked for = rules we have not modelled yet.

### Header_Files/Rules.hpp — `Rules`
Explain it as: "the numbers of one technology, in plain named fields; the only code that knows the conf layout".
- `Rules::load(layout.conf, prs2net.conf)`: fills poly / diffusion / metals / vias, plus tracks, direction
  (from `horiz_metal`) and the ACT cell folders from prs2net.conf.
- `metalByIndex / metalByLef / viaAbove / viaByName`: look up by ACT number, LEF name, or "via above layer X".
- `print()`: readable table.

### Tools/dump_rules.cpp
Tiny program to check a conf file: `dump_rules layout.conf [prs2net.conf]`.

### Checks run
- Parser unit test (comments, quoted #, continuation, nesting, missing file): passed.
- sky130l dump matches the numbers in the KB rules doc (li 3/3/8 vertical, met1 2/2/4 horizontal, ...).
- Router rebuilt: Routed.rect identical to baseline on 3 cells (nothing wired in yet).

### Findings
- layout.conf `ct` block has `up_asym` / `dn_asym` (other vias use `asym_up` / `asym_dn`). Both are 0, so no effect today, but a reader that expects `asym_up` ignores it. Rules only reads `asym_*`.
- 69 conf keys are not used yet: wells/taps, notch, endofline, minjog, transistor width/spacing, etc.

