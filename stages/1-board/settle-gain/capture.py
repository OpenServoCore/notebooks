"""Stage 1, settle-gain: how far the crest shunt sample in a short drive
window reads from the same load's current in a wide one, the step response
a settle gain table inverts. A duty ladder on a known load, rungs every 12
ticks of drive from 36 to 300 and the 100 % rung, both directions, five
times over on a 2S rail, then a duty grid with the trough shunt sample in
the row. The op-amp runs in normal mode, the mode the board drives. Needs
the board, a known load, the `osc-bus` and `osc-lab` tools and a supply,
either the DPS or a 2S pack on the board's supply input. No meter.

  uv run python stages/1-board/settle-gain/capture.py [N] [bare|series] [ladder|trough] [--battery]
      writes telemetry/<board>/settle-gain/capture-N

The load is the bare 5 ohm resistor unless `series` names the series
15 ohm one. With no part named, both run. Without `--battery` the DPS
supplies the board at a 7.4 V rail, trimmed on the board's own rail tap.
With it the script touches no DPS: the pack is on the supply input, the
rail is read at rest before and after, and a pack under 6.6 V, the rail
plus the feed diode, is refused.

- `ladder-K/` for K in 0..4: `osc-lab sweep` of the ladder, 150 ms a rung
  with a torque-off rest between and a 1 s torque-off baseline first.
- `trough/`: a duty grid from 10 to 90 %, both directions, 150 ms a rung,
  the row carrying the trough shunt sample beside the crest. On a resistor
  the current stops with the pulse, so what the trough reads over the
  torque-off rest is the amplifier's tail after the pulse alone, the reach
  a zero fed from the trough has to clear.
- `supply.json`: the supply, the load, the rail at rest before and after,
  and the supply check. After the ladder the rail on the 100 % rungs is
  read against the rest. A plug not pushed fully home sags the rail by
  more than the load does, so a mean sag over SAG_LIMIT_PCT prints a note
  to reseat it and marks the file.
"""
import json
import sys
import time

import pandas as pd

import settlegain as sg
from oscnb import bench, boards, capture, laps, osc

VOLTS = 7.4                # V, the DPS path's rail
PACK_MIN_V = 6.6           # V at the pack, two cells at 3.3 V
LADDER = [3, 4] + list(range(5, 26)) + [100]   # 1 % = 12 ticks: 36 .. 300
REPEATS = 5
TROUGH = list(range(10, 100, 10))
# vbus_raw, then current_raw and current_trough
TROUGH_ROW = ("vbus_raw", ("current_raw", "current_trough"))
PARTS = ("ladder", "trough")
LOADS = {"bare": "the bare 5 ohm load", "series": "the series 15 ohm load"}
SAG_LIMIT_PCT = 5.0        # %, the 100 % rungs' rail under the rest
RESEAT = "push the supply plug fully home"


def full_sag_pct(out):
    """The rail on the 100 % rungs under its torque-off rest, in %, the
    mean over every ladder."""
    sags = []
    for k in range(REPEATS):
        r = sg.rungs(pd.read_csv(out / f"ladder-{k}" / "sweep.csv"), columns=("vbus_raw",))
        full = r[r["ticks"] == sg.HALF]
        sags += list((1 - full["vbus_raw"] / full["vbus_raw_rest"]) * 100)
    return sum(sags) / len(sags)


def write_supply(out, record):
    (out / "supply.json").write_text(json.dumps(record, indent=2) + "\n")


args = sys.argv[1:]
battery = "--battery" in args
parts = [a for a in args if a in PARTS] or PARTS
load = next((a for a in args if a in LOADS), "bare")
out = capture.dataset(boards.DEFAULT, "settle-gain", ["", *[a for a in args if a.isdigit()]])
capture.prompt(f"{LOADS[load].capitalize()} on the motor terminals, nothing else on them.")
if battery:
    capture.prompt("2S pack on the board's supply input, its plug pushed fully home, the DPS "
                   "disconnected, the adapter on the bus.")
    print(f"bus at {osc.bus_baud()} baud")
    osc.require_3m()
    rail = bench.read_vsys()
    pack = rail + bench.DIODE_V
    print(f"rail at rest {rail:.3f} V, pack about {pack:.2f} V")
    if pack < PACK_MIN_V:
        sys.exit(f"the pack reads about {pack:.2f} V, under {PACK_MIN_V} V: charge it first")
    supply = "2S pack at the board's supply input, DPS disconnected"
else:
    bench.power_up(VOLTS + bench.DIODE_V)
    dps_read, rail = bench.set_vsys(VOLTS)
    print(f"VSYS {VOLTS} V: rail reads {rail:.3f} V, DPS {dps_read:.3f} V")
    supply = "DPS through its leads and the feed diode"
record = {"supply": supply, "load": load, "rail_at_rest_before_v": round(rail, 4),
          "t_host": time.time()}
write_supply(out, record)
with osc.Limit(laps.LIMIT_COUNTS):
    if "ladder" in parts:
        for k in range(REPEATS):
            osc.sweep(out / f"ladder-{k}", LADDER, window_ms=150, baseline_ms=1000, rest_ms=500,
                      dirs="both")
        sag = full_sag_pct(out)
        record["full_rung_sag_pct"] = round(sag, 3)
        record["supply_check"] = "ok" if sag <= SAG_LIMIT_PCT else RESEAT
        write_supply(out, record)
        print(f"rail on the 100 % rungs {sag:.2f} % under the rest, limit {SAG_LIMIT_PCT} %")
        if sag > SAG_LIMIT_PCT:
            print(RESEAT)
    if "trough" in parts:
        osc.sweep(out / "trough", TROUGH, window_ms=150, baseline_ms=1000, rest_ms=500, dirs="both",
                  tel_chunks=osc.row(TROUGH_ROW))
record["rail_at_rest_after_v"] = round(bench.read_vsys(), 4)
write_supply(out, record)
if not battery:
    bench.power_down()
print("wrote", out)
