#!/usr/bin/env python3
"""Parse raw Processing TSV recordings (host_ms \\t raw TCP line) into typed tables.
Read-only on the source TSVs. Writes ../data/parsed/<run>/{telemetry,debug,status,events}.csv
and ../data/parsed/run_index.csv. Field layouts: Controller.cpp publishTelemetry / publishDebug."""
import sys
from pathlib import Path
import pandas as pd

HERE = Path(__file__).resolve().parent
EXP = HERE.parent
SRC = EXP.parents[0] / "real_vehicle_validation"
OUT = EXP / "data/parsed"
TEL = ["t_ms", "x_mm", "y_mm", "theta_rad", "pwm_left", "pwm_right", "enc_left", "enc_right",
       "s0", "s1", "s2", "s3", "s4", "signal"]
DBG = ["t_ms", "action", "branch", "target_heading_ccw_deg", "heading_error_cw_deg", "leaf_id", "leaf_value",
       "interpolated", "envelope", "tree2_difference", "speed_scale", "cos_scale", "distance_scale", "base",
       "pre_left", "pre_right", "feasibility", "min_left", "min_right", "boost_left", "boost_right",
       "moving_left", "moving_right", "base_min", "final_left", "final_right", "enc_delta_left",
       "enc_delta_right", "reason", "heading_rate_cw_deg_s", "rate_valid", "predicted_error_cw_deg",
       "tree1_speed_scale", "lookahead_mm", "supervisor"]


def parse(path):
    tel, dbg, st, ev = [], [], [], []
    for n, line in enumerate(path.read_text(encoding="utf-8-sig").splitlines()):
        if "\t" not in line:
            continue
        host, raw = line.split("\t", 1)
        if host == "host_ms":
            continue
        host = int(host)
        f = raw.split(",")
        if f[0] == "DBG":
            if len(f) - 1 == len(DBG):
                dbg.append([host, n] + f[1:])
            else:
                ev.append([host, n, "DBG_MALFORMED", raw, len(raw)])
        elif raw.startswith("STATUS"):
            kv = dict(p.split("=", 1) for p in raw.split()[1:] if "=" in p)
            st.append([host, n, kv.get("mode"), kv.get("route_ready"), kv.get("action"), kv.get("progress"),
                       kv.get("points"), raw.split("error=", 1)[1] if "error=" in raw else ""])
        elif len(f) == 14:
            try:
                tel.append([host, n] + [float(x) for x in f])
            except ValueError:
                ev.append([host, n, "MALFORMED", raw, len(raw)])
        else:
            kind = raw.split()[0] if raw.split() else ""
            ev.append([host, n, kind, raw, len(raw)])
    t = pd.DataFrame(tel, columns=["host_ms", "line"] + TEL)
    d = pd.DataFrame(dbg, columns=["host_ms", "line"] + DBG)
    for c in DBG:
        if c not in ("action", "branch", "feasibility", "reason"):
            d[c] = pd.to_numeric(d[c], errors="coerce")
    s = pd.DataFrame(st, columns=["host_ms", "line", "mode", "route_ready", "action", "progress", "points", "error"])
    e = pd.DataFrame(ev, columns=["host_ms", "line", "kind", "raw", "length"])
    return t, d, s, e


def main():
    rows = []
    for p in sorted(SRC.glob("*.tsv")):
        t, d, s, e = parse(p)
        o = OUT / p.stem; o.mkdir(parents=True, exist_ok=True)
        t.to_csv(o / "telemetry.csv", index=False); d.to_csv(o / "debug.csv", index=False)
        s.to_csv(o / "status.csv", index=False); e.to_csv(o / "events.csv", index=False)
        modes = "/".join(dict.fromkeys(s["mode"].dropna()))
        errs = "; ".join(dict.fromkeys(x for x in s["error"] if x and x != "none"))
        rows.append(dict(run=p.stem, lines=len(p.read_text(encoding="utf-8-sig").splitlines()) - 1, telemetry=len(t),
                         dbg=len(d), status=len(s), events=len(e), host_span_s=(t.host_ms.max() - t.host_ms.min()) / 1000 if len(t) else 0,
                         modes=modes, points=";".join(dict.fromkeys(s["points"].dropna())), errors=errs,
                         acks=" ".join(e[e.kind == "ACK"].raw.str.replace("ACK ", "", regex=False).unique()),
                         max_dbg_len=int(e[e.kind.str.startswith("DBG")].length.max()) if (e.kind.str.startswith("DBG")).any() else 0))
    idx = pd.DataFrame(rows); idx.to_csv(OUT / "run_index.csv", index=False)
    pd.set_option("display.width", 250); pd.set_option("display.max_colwidth", 80)
    print(idx.to_string(index=False))


if __name__ == "__main__":
    main()
