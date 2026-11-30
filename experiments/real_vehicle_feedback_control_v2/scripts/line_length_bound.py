#!/usr/bin/env python3
"""Worst-case length of the DBG / DBX / CFG lines (C printf semantics) against the firmware
RobotWifiAP printf buffer (256 bytes before this round, 384 after). Value ranges: Controller.cpp."""
dbg = ("DBG,%lu,%s,%s,%.2f,%.2f,%d,%.3f,%.3f,%.3f,%.3f,%.4f,%.4f,%.4f,%.3f,%d,%d,%s,%d,%d,%d,%d,%d,%d,%.2f,%d,%d,%ld,%ld,%s,%.2f,%d,%.2f,%.3f,%.1f,%u\n"
       % (4294967295, "FORWARD", "FORWARD_MEASURED_CART", -180.0, -180.0, -32768, -100.0, -100.0, -100.0, -200.0,
          1.0, 1.0, 1.0, -100.0, -100, -100, "PIVOT_INFEASIBLE_CURVATURE", -100, -100, -100, -100, 1, 1, -100.0, -100, -100,
          -99999, -99999, "FEASIBILITY_STATUS_CHANGE", -572.96, 1, -180.0, 1.0, 40.0, 7))
dbx = ("DBX,%lu,%s,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%d,%u,%u,%u,%u,%u,%u,%.1f,%u,%d,%u,%s\n"
       % (4294967295, "PIVOT_INFEASIBLE_CURVATURE", -100, -100, -100, -100, 10, 10, 12, 12, -100, -100, 45, 255, 255, 9999,
          255, 255, 65535, 9999.9, 7, 1, 65535, "FEASIBILITY_STATUS_CHANGE"))
cfg = ("CFG,fw=%s,fwd=%.0f,rev=%.0f,rot=%.0f,floors=%d/%d/%d/%d,dz=%d,move=%u,pivot_fb=%u/%u,ceil=%d,wheel_abort=%u,abort=%u,gate=%.0f,feas=%u/%.3f/%u/%u/%u\n"
       % ("real_vehicle_feedback_v2", 100, 100, 100, 26, 22, 27, 25, 1, 255, 255, 255, 32767, 255, 65535, 180, 65535, 1.0, 65535, 65535, 65535))
for n, s in (("DBG", dbg), ("DBX", dbx), ("CFG", cfg)):
    print(f"{n}: worst case {len(s)} bytes incl. newline; fits 256: {len(s) < 256}; fits 384: {len(s) < 384}")
