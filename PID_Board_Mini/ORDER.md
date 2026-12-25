# Ordering: Mini plus rev B as a backup

Two boards, one JLCPCB cart. Both are first articles, so order the minimum quantity.

| | Mini | Rev B |
|---|---|---|
| Arrives as | Assembled, except ten trimpots | Bare board |
| Hand soldering | 10 trimpots | Everything, mostly through-hole |
| Programmer | None, flashes over USB | UPDI programmer |
| Firmware | [Prebuilt](firmware/README.md) | None in this repository |
| Role | Main board | Backup, easier to probe and change by hand |

## 1. Mini, assembled
1. Upload `PID_Board_Mini/fab/PID_Board_Mini_gerbers_JLCPCB.zip`.
2. Set 4 layers, 1.6 mm, 1 oz, quantity 5.
3. Turn on PCB Assembly: Economic, top side, quantity 2.
4. Upload `PID_Board_Mini_BOM_JLCPCB.csv` and `PID_Board_Mini_CPL_JLCPCB.csv` from the same folder.
5. In the parts list, every line should be matched and in stock.
6. In the placement preview, compare pin 1 on every IC, and the bars on D1 to D4, with [`mini_top.png`](../docs/img/mini_top.png). Fix any that differ.

Trimpots per board, bought separately from LCSC: 8 x **C118925** (100k) and 2 x **C124984** (50k). The 3296W trimpots used on rev B are too big for the Mini.

## 2. Rev B, bare
1. Upload `revisions/04_tht_rev_b/fab/JLC_PCBWay_THT/PID_Board_gerbers_drill.zip`.
2. Set 4 layers, 1.6 mm, 1 oz, quantity 5. No assembly.
3. Read [`KNOWN_ISSUES.md`](../revisions/04_tht_rev_b/KNOWN_ISSUES.md) and "Check before ordering" in [`MOUNTING.md`](../revisions/04_tht_rev_b/MOUNTING.md). The film capacitor widths, GY-521 position and frame holes were never measured.

## Before the bench is available
The Mini can be tested from a laptop with only a USB cable, before the trimpots are fitted: flashing, the LED, the motion sensor and the DACs' replies. Steps: [`firmware/README.md`](firmware/README.md).
Tuning, the ESC and motors need the trimpots, a meter and the battery.
