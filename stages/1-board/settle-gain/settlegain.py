"""The settle-gain notebook's method steps, kept beside it so the notebook
cells stay short and the same functions can be run on any board's ladders.

The ladder is read as the earlier low-duty current study reads it: each
rung's current over the torque-off zero, against the mean of its own sign's
216 to 264-tick rungs. The unity check grades a unity table on that ladder.
The study's own table, a burst fold under the lowest rung and the inverse
at each band's center, is the fallback when the check fails. The brake
minimum is read off the trough sample of a duty grid.
"""
import numpy as np
import pandas as pd

PERIOD = 2400             # ticks, one PWM period (up to the crest and down)
HALF = PERIOD // 2        # the crest, and the drive window's full scale
STEP = 52                 # ticks from one burst sample to the next
BAND = 8                  # ticks, one table band
START = 40                # ticks, the first band's start
STOP = 208                # ticks, unity from here
BANDS = (STOP - START) // BAND   # 21 bands
UNITY = 1 << 15           # the Q15 gain of one
PLATEAU = (216, 264)      # ticks, the rungs the ladder's eps is against
LADDER_TOP = 300          # ticks, the ladder's widest partial rung
FOLD_JOIN = 60            # ticks, under this the fold stands in for the ladder
FOLD_OFFSET = 3           # ticks, a crest sample at h + 31 sits at burst tau h + 3
LINE_FROM = 160           # ticks after the ON compare, a period's settled line
LINE_GUARD = 60           # ticks before the window's end, the line stops
SETTLE_ROWS = 40          # rows, 2 ms after a rung opens
MIN_ROWS = 20             # rows a rung needs to count


def drive_ticks(q15):
    """The window's half-width the motor write programs from a Q15 duty."""
    return (abs(int(q15)) * HALF + (1 << 14)) >> 15


def rungs(df, duty="duty_counts", ticks=None, columns=("current_raw",)):
    """One row per rung: sign, ticks, and the mean of each of `columns`
    over the rung's held rows, with the torque-off rest's value of each.

    The rest is the median of the torque-off segment's second half. A rung
    counts from the first row at its held duty, never before SETTLE_ROWS,
    and needs MIN_ROWS rows. `duty` is the column the held value is read
    from and `ticks` turns its median into the window's half-width."""
    ticks = ticks or (lambda d: int(round(abs(d))))
    base = df[df["seg"] == 0]
    rest = base[list(columns)].iloc[len(base) // 2:].median()
    rows = []
    for _, g in df[df["seg"] > 0].groupby("seg"):
        held = g[duty].iloc[len(g) // 2:].median()
        at = np.flatnonzero(g[duty].to_numpy() == held)
        g = g.iloc[max(SETTLE_ROWS, at[0] if len(at) else len(g)):]
        if len(g) < MIN_ROWS:
            continue
        d = g[duty].median()
        row = {"sign": "+" if d > 0 else "-", "ticks": ticks(d)}
        for col in columns:
            row[col] = g[col].mean()
            row[f"{col}_rest"] = rest[col]
        rows.append(row)
    return pd.DataFrame(rows)


def rung_currents(df, duty="duty_counts", ticks=None):
    """One row per rung: sign, ticks and the current over the rest zero."""
    r = rungs(df, duty, ticks)
    r["c"] = (r["current_raw"] - r["current_raw_rest"]).abs()
    return r[["sign", "ticks", "c"]]


def pooled(rungs):
    """The rungs pooled by sign and width over every recording."""
    return rungs.groupby(["sign", "ticks"]).agg(c=("c", "mean"), n=("c", "size")).reset_index()


def ladder_eps(pool, col="c"):
    """eps per sign, each rung over the mean of its sign's PLATEAU rungs
    less one, and their mean, indexed by ticks."""
    eps = {}
    for sgn, g in pool.groupby("sign"):
        g = g.set_index("ticks")[col]
        eps[sgn] = g / g.loc[PLATEAU[0]:PLATEAU[1]].mean() - 1
    e = pd.DataFrame(eps)
    e["mean"] = e.mean(axis=1)
    return e


def unity_holds(e, floor, tol, top=LADDER_TOP):
    """True when every rung from the one at or under `floor` up to `top`
    sits within `tol` of its plateau in both signs. The floor's own width
    may fall between two rungs, so the rung under it is the one that
    bounds it."""
    under = e.index[e.index <= floor].max()
    part = e.loc[under:top, ["+", "-"]]
    return bool((part.abs() <= tol).all().all())


def unity_from(e, tol, top=LADDER_TOP):
    """The narrowest rung from which every rung up to `top` sits within
    `tol` of its plateau in both signs, None when the widest does not."""
    part = e.loc[:top, ["+", "-"]]
    inside = (part.abs() <= tol).all(axis=1).to_numpy()
    if not inside[-1]:
        return None
    k = len(inside) - 1
    while k > 0 and inside[k - 1]:
        k -= 1
    return int(part.index[k])


def unity_table():
    return [UNITY] * BANDS


# The fallback, the earlier low-duty current study's table.


def burst_clock(raw):
    """(code, tick from the crest, period, slot, half, step index, zero) of a
    burst, on the clock of the burst's own counter stamp."""
    m = raw.iloc[0]
    code = raw.iloc[:, 1].to_numpy(float)
    cnt = int(m["start_cnt"])
    phase = cnt - HALF if int(m["start_dir"]) == 0 else HALF - cnt
    idx = np.arange(len(code))
    t = phase + STEP * idx
    tc = ((t + PERIOD // 2) % PERIOD) - PERIOD // 2
    per = np.floor((t + PERIOD // 2) / PERIOD).astype(int)
    return {"code": code, "tc": tc, "per": per, "slot": idx % int(m["frame_len"]),
            "h": drive_ticks(m["step_q15"]), "si": int(m["step_index"]),
            "bias": float(m["bias"])}


def burst_residuals(raw):
    """Every ON shunt sample's residual over a line through its own period's
    settled samples, LINE_FROM to the window's end less LINE_GUARD, against
    the ticks since the ON compare."""
    d = burst_clock(raw)
    c = d["code"] - d["bias"]
    h = d["h"]
    cur = (d["slot"] == 0) & (np.arange(len(c)) >= d["si"])
    tau = d["tc"] + h
    out = []
    for p in np.unique(d["per"][cur]):
        m = cur & (d["per"] == p)
        on = m & (tau >= -40) & (tau <= 2 * h + 80)
        st = m & (tau >= LINE_FROM) & (tau <= 2 * h - LINE_GUARD)
        if st.sum() < 2:
            continue
        b, a = np.polyfit(tau[st], c[st], 1)
        for k in np.flatnonzero(on):
            out.append((tau[k], c[k] - (a + b * tau[k]), a + b * tau[k]))
    return pd.DataFrame(out, columns=["tau", "res", "line"])


def fold_fraction(raws):
    """The bursts' residual as a fraction of the line, every burst pooled in
    4-tick bins of tau, a rolling mean of three bins."""
    g = pd.concat([burst_residuals(r) for r in raws], ignore_index=True)
    g["frac"] = g["res"] / g["line"]
    g = g[(g["tau"] > -40) & (g["tau"] < 400)]
    return g.groupby((g["tau"] / 4).round() * 4)["frac"].mean().rolling(
        3, center=True, min_periods=1).mean()


def settle_curve(e, frac):
    """(eps(h), k60): the ladder's mean eps from FOLD_JOIN to LADDER_TOP, the
    fold read at h + FOLD_OFFSET and scaled by k60 to meet the ladder at
    FOLD_JOIN under it, zero past LADDER_TOP."""
    def fold(h):
        return np.interp(np.asarray(h, float) + FOLD_OFFSET, frac.index, frac.values)
    k60 = e["mean"].loc[FOLD_JOIN] / fold(FOLD_JOIN)

    def eps(h):
        h = np.asarray(h, float)
        lad = np.interp(h, e.index, e["mean"].values)
        return np.where(h < FOLD_JOIN, fold(h) * k60, np.where(h > LADDER_TOP, 0, lad))
    return eps, float(k60)


def bands():
    return np.arange(START, STOP, BAND)


def table(eps):
    """Q15 per band, the inverse of eps at the band's center."""
    return np.round(UNITY / (1 + eps(bands() + BAND / 2))).astype(int)


# The brake minimum.


def rung_troughs(df):
    """One row per rung of a duty grid: sign, drive ticks, brake ticks (the
    rest of the half period), the crest current and the trough sample, each
    over its own torque-off rest."""
    r = rungs(df, columns=("current_raw", "current_trough"))
    r["brake"] = HALF - r["ticks"]
    r["crest"] = (r["current_raw"] - r["current_raw_rest"]).abs()
    r["over_rest"] = r["current_trough"] - r["current_trough_rest"]
    return r[["sign", "ticks", "brake", "crest", "over_rest"]]


def brake_min(troughs, flat_from, tol):
    """The shortest brake whose trough, and every longer brake's trough, sits
    within `tol` counts of the flat level, the median of the `flat_from`
    shortest-drive troughs. `troughs` holds brake ticks and the trough over
    the rest, one row per rung."""
    t = troughs.sort_values("brake", ascending=False)
    flat = float(np.median(t[t["brake"] >= sorted(t["brake"].unique())[-flat_from]]["over_rest"]))
    keep = None
    for brake, g in t.groupby("brake", sort=False):
        if (np.abs(g["over_rest"] - flat) > tol).any():
            break
        keep = brake
    return keep, flat
