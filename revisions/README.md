# Earlier boards

| Folder | Board | Size, mm | Git tag | Contents |
|---|---|---|---|---|
| [`01_tht_v1`](01_tht_v1/) | THT v1, 2026-10-20 | 250 × 100 | `pid-tht-v1` | board file, Gerbers, BOM, STEP |
| [`02_smt_digipot`](02_smt_digipot/) | SMT digipot, 2026-10-21 | 100 × 100 | | KiCad project, Gerbers, BOM, placement, STEP |
| [`03_tht_rev_a`](03_tht_rev_a/) | THT rev A, 2026-10-25 | 250 × 100 | `pid-tht-rev-a` | board file, Gerbers, BOM, placement, STEP |
| [`04_tht_rev_b`](04_tht_rev_b/) | THT rev B, 2026-10-25 | 90 × 210 | `pid-tht-rev-b` | KiCad project, Gerbers, BOM, placement, STEP |

v1 and rev A hold only the board file. To get the matching schematic, check out the tag, for example `git checkout pid-tht-rev-a`.
Older commits and the tags use the previous folder names: `PID_Board/` for the THT boards and `PID_Board_SMT/`.
