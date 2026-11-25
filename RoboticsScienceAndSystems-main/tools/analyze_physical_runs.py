"""Evidence chain for the physical Tree2 turn stalls (offline, read-only on logs).

For each physical-*.csv: kinematic facts (encoder deltas, stalls, yaw), then a
replay of the logged odometry through the real Tree1PathController and the
measured Tree2 chain (tests/offline_sim/physical_replay_probe.cpp) to find the
firmware parameters, route and decision/telemetry offset that reproduce the
logged motor commands, and to tag every logged command with its control branch.
"""
import argparse, json, subprocess
from pathlib import Path
import numpy as np
import pandas as pd

ROUTE = [0, 0, 200, 0, 200, 180]


def facts(d, mm_per_count=0.2805776302396689):
    d = d.copy()
    d["dl"] = d.encoder_left.diff().fillna(0); d["dr"] = d.encoder_right.diff().fillna(0)
    d["dt"] = d.t_ms.diff().fillna(50)
    d["yaw_deg"] = np.degrees(d.yaw_rad)
    d["yaw_rate_deg_s"] = np.degrees(d.yaw_rad.diff().fillna(0)) / (d.dt / 1000)
    run = d[d.signal.eq(1)]
    cmds = run.groupby(["left_pwm", "right_pwm"]).size().sort_values(ascending=False)
    rot = run[(run.left_pwm == -run.right_pwm) & (run.right_pwm.abs() >= 30)]
    first_rot = rot.index.min(); last_rot = rot.index.max()
    after = run.loc[last_rot + 1:]
    still = (after.dl == 0) & (after.dr == 0) & ((after.left_pwm != 0) | (after.right_pwm != 0))
    # first row from which both encoders never change again while signal=1
    moving_rows = after.index[(after.dl != 0) | (after.dr != 0)]
    stall_start = moving_rows.max() + 1 if len(moving_rows) else after.index.min()
    stall = run.loc[stall_start:]
    straight = run.loc[:first_rot - 1]
    straight = straight[straight.left_pwm.gt(50) & straight.right_pwm.gt(50)]
    return d, dict(
        rows=int(len(d)), run_rows=int(len(run)), run_start_ms=int(run.t_ms.iloc[0]), run_end_ms=int(run.t_ms.iloc[-1]),
        straight_cmd_mean=[float(straight.left_pwm.mean()), float(straight.right_pwm.mean())],
        straight_base_mean=float(((straight.left_pwm + straight.right_pwm) / 2).mean()),
        straight_speed_mm_s=float(((straight.dl + straight.dr) / 2 * mm_per_count / (straight.dt / 1000)).median()),
        rotate_command=[int(rot.left_pwm.iloc[0]), int(rot.right_pwm.iloc[0])], rotate_rows=int(len(rot)),
        rotate_start_ms=int(run.t_ms[first_rot]), rotate_end_ms=int(run.t_ms[last_rot]),
        yaw_at_rotate_start_deg=float(d.yaw_deg[first_rot - 1]), yaw_at_rotate_exit_deg=float(d.yaw_deg[last_rot + 1]),
        rotate_mean_yaw_rate_deg_s=float(d.yaw_rate_deg_s.loc[first_rot:last_rot + 1].mean()),
        commands_after_rotate=[dict(left=int(k[0]), right=int(k[1]), rows=int(v)) for k, v in
                               after.groupby(["left_pwm", "right_pwm"]).size().sort_values(ascending=False).items()],
        dominant_low_command=[int(c) for c in cmds.index[0]], dominant_low_command_rows=int(cmds.iloc[0]),
        stall_start_ms=int(run.t_ms[stall_start]), stall_end_ms=int(run.t_ms.iloc[-1]),
        stall_duration_s=float((run.t_ms.iloc[-1] - run.t_ms[stall_start]) / 1000),
        stall_rows=int(len(stall)), stall_yaw_deg=float(d.yaw_deg[stall_start]),
        final_yaw_deg=float(d.yaw_deg[run.index[-1]]), final_xy_mm=[float(run.x_mm.iloc[-1]), float(run.y_mm.iloc[-1])],
        rows_both_encoders_static_with_nonzero_cmd=int(still.sum()),
        coast_after_rotate_counts=[int(after.dl.loc[:stall_start].sum()), int(after.dr.loc[:stall_start].sum())])


def replay(binary, d, P, Q, delay_ms, route=ROUTE):
    run = d[d.signal.eq(1)].reset_index(drop=True)
    prev = d[d.signal.eq(1)].index[0] - 1
    base = pd.concat([d.loc[[prev]], d[d.signal.eq(1)]]).reset_index(drop=True)
    t = base.t_ms.to_numpy(float); te = run.t_ms.to_numpy(float) - delay_ms
    pose = {c: np.interp(te, t, base[c].to_numpy(float)) for c in ("x_mm", "y_mm", "yaw_rad")}
    prevL = np.r_[base.left_pwm.iloc[0], run.left_pwm.to_numpy()[:-1]]; prevR = np.r_[base.right_pwm.iloc[0], run.right_pwm.to_numpy()[:-1]]
    lines = [f"{int(a)} {b:.6f} {c:.6f} {e:.8f} {int(f)} {int(g)} 1" for a, b, c, e, f, g in
             zip(run.t_ms, pose["x_mm"], pose["y_mm"], pose["yaw_rad"], prevL, prevR)]
    out = subprocess.run([str(binary), str(P), str(Q), *map(str, route)], input="\n".join(lines) + "\n",
                         text=True, capture_output=True, check=True)
    from io import StringIO
    p = pd.read_csv(StringIO(out.stdout))
    p["logged_left"] = run.left_pwm.to_numpy(); p["logged_right"] = run.right_pwm.to_numpy()
    p["exact"] = (p.left_pred == p.logged_left) & (p.right_pred == p.logged_right)
    p["within1"] = ((p.left_pred - p.logged_left).abs() <= 1) & ((p.right_pred - p.logged_right).abs() <= 1)
    return p


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--probe", type=Path, required=True)
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("runs", type=Path, nargs="+")
    a = ap.parse_args(); a.output.mkdir(parents=True, exist_ok=True)
    report = {}
    for path in a.runs:
        raw = pd.read_csv(path)
        d, f = facts(raw)
        grid = []
        for P in (45, 60, 80):
            for Q in (35, 45, 60):
                for delay in (0, 10, 20, 30, 40):
                    p = replay(a.probe, d, P, Q, delay)
                    grid.append(dict(forward_pwm=P, rotate_limit=Q, decision_lead_ms=delay,
                                     exact=float(p.exact.mean()), within1=float(p.within1.mean())))
        g = pd.DataFrame(grid).sort_values(["exact", "within1"], ascending=False)
        best = g.iloc[0]
        p = replay(a.probe, d, int(best.forward_pwm), int(best.rotate_limit), int(best.decision_lead_ms))
        run = d[d.signal.eq(1)].reset_index(drop=True)
        trace = pd.concat([run[["t_ms", "x_mm", "y_mm", "yaw_rad", "yaw_deg", "yaw_rate_deg_s", "encoder_left", "encoder_right", "dl", "dr"]],
                           p.drop(columns=["t_ms"])], axis=1)
        trace.to_csv(a.output / (path.stem + "_branch_trace.csv"), index=False)
        g.to_csv(a.output / (path.stem + "_parameter_fit.csv"), index=False)
        stuck = trace[trace.t_ms >= f["stall_start_ms"]]
        f["fit"] = dict(best=best.to_dict(), note="Firmware source of this run was not provided; parameters are inferred by replay.")
        f["stall_branch"] = dict(actions=stuck.action.value_counts().to_dict(),
                                 delta_theta_deg=float(stuck.delta_theta_deg.median()),
                                 leaf_id=int(stuck.leaf_id.mode().iloc[0]), leaf_value=float(stuck.leaf_value.median()),
                                 interpolated=float(stuck.interpolated.median()), envelope=float(stuck.envelope.median()),
                                 difference=float(stuck.difference.median()), speed_scale=float(stuck.speed_scale.median()),
                                 cos_scale=float(stuck.cos_scale.median()), distance_scale=float(stuck.distance_scale.median()),
                                 base=float(stuck.base.median()), target_heading_ccw_deg=float(stuck.target_heading_ccw_deg.median()),
                                 predicted=[int(stuck.left_pred.mode().iloc[0]), int(stuck.right_pred.mode().iloc[0])],
                                 exact_match_rate=float(stuck.exact.mean()))
        trans = trace[(trace.action.shift() == "ROTATE") & (trace.action == "FORWARD")]
        f["rotate_to_forward"] = trans[["t_ms", "yaw_deg", "delta_theta_deg", "base", "left_pred", "right_pred", "logged_left", "logged_right"]].to_dict("records")
        f["match_all_rows"] = dict(exact=float(p.exact.mean()), within1=float(p.within1.mean()))
        report[path.name] = f
    (a.output / "physical_runs.json").write_text(json.dumps(report, indent=2, default=float) + "\n", encoding="utf-8")
    print(json.dumps(report, indent=1, default=float))


if __name__ == "__main__":
    main()
