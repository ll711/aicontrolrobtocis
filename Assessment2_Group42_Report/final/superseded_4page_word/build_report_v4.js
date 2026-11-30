// SEMTM0043 Group 42 — whole-project scientific report (3-page body + evidence page)
// usage: node build_report_v4.js <fig_dir> <out.docx>
const fs = require("fs");
const path = require("path");
const {
  Document, Packer, Paragraph, TextRun, ImageRun, Table, TableRow, TableCell, WidthType, BorderStyle,
  ShadingType, AlignmentType, Footer, PageNumber, SectionType, ExternalHyperlink, TabStopType, PageBreak,
} = require("docx");

const FIG = process.argv[2] || "figs";
const OUT = process.argv[3] || "report.docx";
const GH = "https://github.com/ll711/aicontrolrobtocis/";
const SNAP = "baf0d50f17332a4200a2575bff2cf8f562a54368";
const ROOT = GH + "tree/" + SNAP + "/";
const RB = GH + "blob/" + SNAP + "/RoboticsScienceAndSystems-main/";
const RT = GH + "tree/" + SNAP + "/RoboticsScienceAndSystems-main/";

const FONT = "Calibri";
const BODY = 20;   // 10 pt, the template's body size
const SMALL = 17;  // 8.5 pt captions and tables
const INK = "1A1A1A", LINK = "1F5F8B";
const PAGE_W = 11906, MARGIN = 964, GAP = 340;
const TEXT_W = PAGE_W - 2 * MARGIN, COL_W = Math.floor((TEXT_W - GAP) / 2);
const cm = (x) => Math.round((x / 2.54) * 96);
const J = AlignmentType.JUSTIFIED;

function runs(text, o = {}) {
  const size = o.size || BODY, out = [];
  const re = /\*\*(.+?)\*\*|~(.+?)~|\[([^\]]+)\]\((https?:[^)]+)\)/g;
  let last = 0, m;
  const plain = (s, x = {}) => s && out.push(new TextRun({ text: s, font: FONT, size, color: o.color || INK, bold: o.bold, ...x }));
  while ((m = re.exec(text))) {
    plain(text.slice(last, m.index));
    if (m[1]) plain(m[1], { bold: true });
    else if (m[2]) plain(m[2], { italics: true });
    else out.push(new ExternalHyperlink({ link: m[4], children: [new TextRun({ text: m[3], font: FONT, size, color: LINK, underline: {} })] }));
    last = re.lastIndex;
  }
  plain(text.slice(last));
  return out;
}
const P = (t, o = {}) => new Paragraph({ children: runs(t, o), alignment: o.align || J,
  spacing: { before: o.before || 0, after: o.after === undefined ? 60 : o.after, line: 240 }, keepNext: o.keepNext });
const H1 = (t) => new Paragraph({ children: [new TextRun({ text: t, font: FONT, size: 24, bold: true, color: INK })],
  spacing: { before: 100, after: 40 }, keepNext: true });
const H2 = (t) => new Paragraph({ children: [new TextRun({ text: t, font: FONT, size: 20, bold: true, color: INK })],
  spacing: { before: 50, after: 20 }, keepNext: true });
const CAP = (label, t, o = {}) => new Paragraph({ alignment: J, keepNext: o.keepNext,
  children: [new TextRun({ text: label + " ", font: FONT, size: SMALL, bold: true, color: INK }), ...runs(t, { size: SMALL })],
  spacing: { before: o.before === undefined ? 30 : o.before, after: o.after === undefined ? 80 : o.after } });
function FIGP(file, wcm) {
  const buf = fs.readFileSync(path.join(FIG, file));
  const w = buf.readUInt32BE(16), h = buf.readUInt32BE(20);
  return new Paragraph({ alignment: AlignmentType.CENTER, keepNext: true, spacing: { before: 40, after: 0 },
    children: [new ImageRun({ type: "png", data: buf, transformation: { width: cm(wcm), height: cm((wcm * h) / w) } })] });
}
const rule = { style: BorderStyle.SINGLE, size: 4, color: "7F7F7F" };
const none = { style: BorderStyle.NONE, size: 0, color: "FFFFFF" };
function TABLE(widths, rows, o = {}) {
  return new Table({
    width: { size: widths.reduce((a, b) => a + b, 0), type: WidthType.DXA }, columnWidths: widths,
    borders: { top: rule, bottom: rule, left: none, right: none, insideHorizontal: { style: BorderStyle.SINGLE, size: 2, color: "D9D9D9" }, insideVertical: none },
    rows: rows.map((r, i) => new TableRow({ cantSplit: true, tableHeader: i === 0,
      children: r.map((c, j) => new TableCell({ width: { size: widths[j], type: WidthType.DXA },
        shading: i === 0 ? { type: ShadingType.CLEAR, fill: "EDEDED", color: "auto" } : undefined,
        margins: { top: 15, bottom: 15, left: 55, right: 55 },
        children: [new Paragraph({ alignment: (o.right && j > 0) ? AlignmentType.RIGHT : AlignmentType.LEFT,
          children: runs(c, { size: SMALL, bold: i === 0 }), spacing: { after: 0 } })] })) })) });
}

// ------------------------------------------------------------------ title
const title = [
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 40 }, children: [new TextRun({
    text: "How well does our digital twin predict a decision-tree path follower? Evidence from seven routes and a post-turn stall",
    font: FONT, size: 30, bold: true, color: INK })] }),
  new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 100 }, children: [new TextRun({
    text: "Group 42   ·   2967577     2867575     2837150", font: FONT, size: 20, color: "404040" })] }),
];

// ------------------------------------------------------------------ body
const body = [
  H1("1. Introduction"),
  P("Our task is path reproduction: an operator draws a route and a Pololu 3pi+ follows it using wheel odometry. The digital twin (DT) runs the same controller in the course’s Processing simulator, so that routes and controller changes can be tried before driving the robot. The task is a demanding test of a twin because the controller makes discrete choices – drive forward, rotate in place, reverse or stop – from the estimated pose every 50 ms. A small difference in speed or heading at a corner can therefore change the action sequence, not just the tracking error."),
  P("Figure 1 shows the seven routes the group ran on both platforms on 26 November. Both platforms reached the goal on every route, yet their paths and final headings differ. Because each platform steers by its own pose estimate, odometry geometry is an obvious suspect. We ask: **which aspects of the robot’s behaviour does the DT predict, which does it not, and which modelling assumption – wheel-speed response, low-speed dead band or odometry geometry – accounts for the differences?**"),
  FIGP("fig1_seven_routes.png", 8.5),
  CAP("Figure 1.", "Seven routes, one paired run each (26 Nov). Solid blue: DT pose; dashed black: the robot’s on-board odometry (no external tracking). Arrows give final heading; Δψ = robot − DT final heading. Log coordinates, equal axes; panel scales differ."),
  H1("2. Implementation"),
  P("On the robot (Fig. 2) a StampC3 (ESP32-C3) runs the controller and sends wheel commands to the 32U4 board, which drives the motors and returns encoder counts [2]. Odometry integrates the counts every 10 ms with nominal wheel radius ~r~ = 16 mm and wheel spacing ~b~ = 90 mm. The route is resampled every 1 mm. **Tree1**, a frozen Hoeffding adaptive tree [1] with 11 pose features, chooses an action every 50 ms from a target 20 mm ahead and selects ROTATE when the heading error exceeds about 77°. In FORWARD, **Tree2**, a 12-leaf regression tree [3], sets the wheel difference ΔPWM = R − L from heading error ~δ~; the common command is the forward setting scaled by cos ~δ~ and by a second Tree2-based factor. We retrained Tree2 on 720 robot turning trials (440 training, 120 validation, 160 test), cutting held-out command error from 15.2 to 2.8 PWM [4]. A later minimum-drive layer raises commands that would fall below a start threshold, or pivots on one wheel."),
  FIGP("fig2_implementation.png", 8.5),
  CAP("Figure 2.", "Robot and DT share the decision trees and odometry equations but not the motor plant. Curved arrows: each platform steers from its own pose estimate. Orange: in open-loop replay, logged robot commands drive the DT motor model instead of the DT controller."),
  P("The DT is the supplied Processing simulator with a Java port of both trees (identical weights and thresholds), integrating wheel speed every 10 ms. Our changes are three selectable motor models: the supplied **ideal** model, 1.25 mm/s per PWM unit; a **fitted** static model from the 720 trials, ~v~ = 3.84~p~ − 29.6 (left, 22–41 PWM) and 3.60~p~ − 23.6 (right, 25–41 PWM), extended proportionally outside that range (held-out RMSE 4.3 and 3.5 mm/s); and the fit plus a **dead band** that blocks a wheel below 20 (left) or 23 (right) PWM. No model includes inertia, slip or battery state, and reverse always uses the ideal gain."),
  H1("3. Experimental method"),
  H2("Variables and conditions"),
  CAP("Table 1.", "Variables in the three experiments (E1–E3).", { before: 0, after: 30, keepNext: true }),
  TABLE([1150, COL_W - 1150], [
    ["Type", "Description"],
    ["Independent", "Platform: robot or DT. Route: seven shapes, 186–712 mm (E1). DT motor model: ideal, fitted, fitted + dead band (E2, E3). Controller: original or with the minimum-drive change (E3)."],
    ["Dependent", "Pose ~x~, ~y~ (mm) and heading ψ (°) from each platform’s odometry; left/right commands (PWM); encoder counts; DT Tree1 action. Robot telemetry every 50 ms; DT log every 10 ms."],
    ["Controlled", "Route file and start pose, tree weights, odometry equations and the 5 mm goal rule are identical on both platforms; the same analysis windows are used for both."],
    ["Recorded, not controlled", "Forward command: robot 45 PWM on 26 Nov and 80 PWM on 25 Nov; DT 80 PWM with ideal motors in E1. Firmware commit, battery voltage and floor surface were not logged."],
  ]),
  P("**E1** compares one robot run and one DT run per route, selected in the group’s comparison report before this analysis. **E2** tests the drive model on data not used for fitting: steady per-wheel speeds from the 26 Nov straight (+45 PWM) and reverse (−35 PWM) runs and from the straight approach of two 25 Nov runs (about 80 PWM). The 25 Nov runs are the two in which the robot stopped after a left turn (200 mm, then 180 mm). **E3** replays their logged commands through each DT motor model (open loop), then lets the DT controller drive a reconstruction of that route (closed loop) with and without the minimum-drive change.", { before: 60 }),
  H2("Metrics"),
  P("Completion time runs from the first non-zero command to the first sample with both commands zero. The end gap is the planar distance between the two platforms’ final poses (last sample within 0.75 s of stopping), and Δψ is robot minus DT final heading, wrapped to ±180°. Both positions are odometry estimates and both platforms stop once their own estimate is within 5 mm of the goal, so the end gap mainly tests the stopping rule; time, Δψ and reversing are the informative behavioural metrics. Reversing time sums intervals of ≥ 0.2 s with both commands negative. Speed error is (model − measured)/measured, using the median speed from samples ≥ 0.5 s (0.2 s on the short 25 Nov approach) after a command change. In E3 a run passes if the controller stops in its terminal state within 5 mm of the goal; failures are kept, with a 300 s timeout."),
  H2("Procedure and analysis"),
  P("Each trial loads the route, starts from rest and ends when the controller stops. The robot streams time, pose, commands and counts over Wi-Fi to the DT logger; the DT writes the same fields plus its Tree1 action. Our scripts recompute every number in this report from the raw CSVs (see Evidence)."),

  H1("4. Results"),
  H2("E1: same end point, different behaviour"),
  P("All 14 runs ended at the goal by their own odometry, 0.56–5.62 mm apart (Table 2). Behaviour differed more. The robot finished 28–59% sooner on every route. Final headings agreed within 3° on the straight, reverse and crossing routes, but differed by −51° and +39° on the left-angle and rotate-start routes and by +160° and +170° on the closed square and S-curve, where the platforms reached nearly the same point facing almost opposite ways (Fig. 1). The DT drove both wheels backwards on four routes, the robot on two. On the square the DT log shows FORWARD until 14.10 s, a switch to REVERSE at the third corner, 0.30 s of rotation, then 4.75 s of REVERSE to the goal; the robot showed no sustained double reversal."),
  CAP("Table 2.", "E1, one paired run per route. R = robot, DT = digital twin. Reverse: time with both commands negative for ≥ 0.2 s.", { before: 0, after: 30, keepNext: true }),
  TABLE([1230, 1180, 680, 700, COL_W - 3790], [
    ["Route", "Time R / DT (s)", "End gap (mm)", "Δψ (°)", "Reverse R / DT (s)"],
    ["1 Straight", "2.12 / 3.05", "0.56", "−2.8", "0 / 0"],
    ["2 Reverse", "3.03 / 6.85", "3.33", "−1.3", "3.0 / 6.9"],
    ["3 Left angle", "4.84 / 7.30", "4.11", "−51.0", "0 / 0"],
    ["4 Rotate at start", "3.02 / 7.45", "5.62", "+39.0", "0 / 0"],
    ["5 Closed square", "10.99 / 19.20", "2.38", "+159.7", "0 / 2.8"],
    ["6 S-curve", "10.48 / 14.60", "1.90", "+169.5", "0 / 4.3"],
    ["7 Crossing", "10.60 / 18.45", "4.26", "−2.0", "2.4 / 8.8"],
  ], { right: true }),
  H2("E2: drive model checked on independent runs", ),
  P("Near its data the fitted model predicted the independent runs well (Fig. 3): at +45 PWM both robot wheels ran at 145 mm/s against 140 and 136 mm/s predicted (−3%, −6%). At 78–82 PWM its proportional extension under-predicted by 7–13% (236–256 vs 269–278 mm/s); extending the affine fit instead would have given −5% to +4%. The ideal model was 61–64% slow at every forward command, and in reverse (−35 PWM) both models gave −44 mm/s against −100 mm/s measured. In E1 the DT therefore drove the straight at 100 mm/s (80 PWM, ideal), the robot at 145 mm/s (45 PWM).", { before: 60 }),
  FIGP("fig3_motor_speed.png", 8.5),
  CAP("Figure 3.", "Steady wheel speed against command. Grey: calibration bin medians (720 trials, 17–19 Nov; bins with ≥ 30 samples). Open markers: independent 25–26 Nov runs, one per wheel. Lines: DT motor models; shading: the fitted range."),
  P("Recomputing the robot’s heading from its encoder counts with ~r~ = 16 mm and ~b~ = 90 mm reproduced the on-board value exactly on four routes. Substituting the individually calibrated ~r~ = 16.85 mm and ~b~ = 86.89 mm [5] changed final robot headings by 3.5–23.2°, leaving |Δψ| at 177° (square), 166° (S-curve), 46° (left angle) and 47° (rotate start)."),
  H2("E3: the post-turn stall"),
  P("In both 25 Nov runs the robot rotated for four samples (0.20 s); Tree1 then returned to FORWARD with the target still about 72° to the left, and Tree2 issued (−4, 16) in A and (−3, 18) in B (left, right). The counts stopped changing at 1.15 s and 1.16 s and stayed fixed for 13.81 s and 9.11 s while these commands were held. Driven by the logged commands (Fig. 4), the ideal and fitted models kept turning (final headings 176–446° against 38° and 51°). The dead-band model stopped, but at 23.2° and 29.0°, 15.1° and 22.2° short of the robot; it already lagged by 5.7° and 6.4° before the strong turn command."),
  FIGP("fig4_stall_replay.png", 8.5),
  CAP("Figure 4.", "Open-loop replay of the two 25 Nov runs: robot odometry heading and DT heading under the logged commands for each motor model (first 3 s of 15.0 s and 10.3 s records)."),
  P("In closed loop with the 20/23 dead band the original controller stalled 7 mm before the corner at 2° heading, whereas the robot had turned 38–51° before stopping (Table 3). The minimum-drive change passed at 45/35 under all three dead-band settings but at 80/45 under only one; with ideal motors it raised maximum lateral deviation from 13.7 to 24.2 mm and stopped 5.06 mm from the goal, just outside the rule."),
  CAP("Table 3.", "E3 closed loop on the reconstructed route; one deterministic run per cell. Setting = forward command / rotation limit (PWM). Distances are final goal errors.", { before: 0, after: 30, keepNext: true }),
  TABLE([780, 1120, 1380, COL_W - 3280], [
    ["Setting", "Motor model", "Original", "Minimum-drive change"],
    ["45/35", "Dead band 20/23", "Timeout · 180.5 mm", "Pass · 5.50 s · 4.56 mm"],
    ["80/45", "Dead band 20/23", "Timeout · 180.8 mm", "Timeout · 178.9 mm"],
    ["45/35", "Ideal", "Pass · 12.90 s · 4.71 mm", "Stopped · 12.55 s · 5.06 mm"],
  ]),

  H1("5. Discussion and conclusion"),
  H2("Interpretation"),
  P("The DT reproduces where each controller believes the robot is, not how it got there. End gaps below 6 mm follow from the shared goal rule and odometry, so they say little about fidelity; without an external reference we cannot tell how far either robot was from the true goal. The informative discrepancies are behavioural, and the evidence points to the drive model rather than to odometry geometry. First, the measured speed per PWM unit is 2.6–2.7 times the ideal gain, and E1 compared a robot at 45 PWM with a DT at 80 PWM, so the platforms entered corners at different speeds and commands. Because Tree1 switches action on pose thresholds, such differences can flip a corner decision: on the square, the DT’s own switch to REVERSE at the third corner produced the 160° heading difference. Second, recalibrated geometry moved robot headings by at most 23°, far less than the largest Δψ. Third, the low-speed threshold changes behaviour qualitatively: without a dead band the DT cannot stall; with one it stalls, but too early in closed loop and 15–22° short in open loop."),
  P("E1 confounds the forward setting with the motor model, so we cannot apportion the corner flips between them. E3 also rests on a reconstruction: re-running the trees on the logged poses reproduced 296/300 and 203/206 logged commands, but most matches come from the stationary tail – only 20/24 and 21/24 before the last count change – so the deployed firmware remains uncertain. The dead band is assumed – the calibration data contain no command below 22/25 PWM – and reverse speed was never identified. The remaining stall-heading error could come from reverse-speed error, forward extrapolation, motor lag or slip; encoders alone cannot separate these. The controller change shows the resulting trade-off: tuned in a DT whose low-speed model is unverified, it removed the stall in one setting but not the other and worsened tracking with ideal motors."),
  H2("Limitations and next experiment"),
  P("The limitation that most affects confidence is the lack of an independent pose reference: before calibration, odometry heading error on half-turns was 15.7° RMS in the individual study [5], comparable to the smaller discrepancies here. Each route also has a single run per platform, so systematic differences cannot be separated from trial-to-trial variation, and the two stall runs used different rotation limits. Next, we would run the closed square five times per platform with matched settings (forward 45 PWM), the DT in fitted + dead-band mode and an overhead camera tracking a body marker, logging Tree1’s action on the robot too. If the matched DT still reverses at the third corner while the camera shows the robot turning forward, unmodelled transients or slip are implicated; if the reversal disappears, setting and drive gain suffice. In the same session, a 0–30 PWM ramp in both directions would measure the dead band and reverse gain directly."),
  H2("Conclusion"),
  P("Across seven routes the DT matched the robot’s odometry end point within 5.6 mm but not its behaviour: completion time differed by 28–59%, final heading by up to 170°, and the DT reversed on two routes where the robot did not. The independent checks identify the drive response – gain, reverse speed and low-speed threshold – as what most needs modelling: the fitted model is within 6% near its data where the ideal model is 61–64% slow, and only a dead band reproduces the stall, still 15–22° short. Odometry geometry moved heading by at most 23° and does not explain the large differences. With one run per route and no external reference, camera-referenced, matched-setting repeats are needed before the DT is used to tune corner behaviour."),
];

// ------------------------------------------------------------------ evidence + references (page 4, not counted)
const E = (t) => P(t, { size: SMALL, after: 45, align: AlignmentType.LEFT });
const EH = (t) => new Paragraph({ children: [new TextRun({ text: t, font: FONT, size: 22, bold: true, color: INK })], spacing: { before: 60, after: 30 }, keepNext: true });
const evidence = [
  new Paragraph({ children: [new PageBreak()] }),
  EH("Evidence and sources"),
  E(`All paths refer to the archived snapshot [baf0d50](${ROOT}) of the group repository; firmware commits for the 25–26 Nov hardware runs were not logged. Each number in the body can be regenerated with the three accompanying scripts, which read only the raw files listed here.`),
  E(`**E1 · Fig. 1, Table 2.** 14 raw logs in [路径复现/logs](${ROOT}%E8%B7%AF%E5%BE%84%E5%A4%8D%E7%8E%B0/logs): physical-<route>.csv (robot) and run-<route>.csv (DT). Run pairs and active windows follow the group’s [seven-route comparison report](${GH}blob/${SNAP}/%E8%B7%AF%E5%BE%84%E5%A4%8D%E7%8E%B0/%E8%B7%AF%E5%BE%84%E5%A4%8D%E7%8E%B0%E4%B8%83%E7%BB%84%E5%AE%9E%E9%AA%8C_%E4%BB%BF%E7%9C%9F%E4%B8%8E%E5%AE%9E%E8%BD%A6%E5%AF%B9%E6%AF%94%E6%8A%A5%E5%91%8A.pdf). Script: seven_routes.py → seven_route_metrics.json. Telemetry capture: [TCPTelemetry.pde](${RB}DigitalTwin/TCPTelemetry.pde).`),
  E(`**E2 · Fig. 3.** Calibration data: [controldata](${RT}controldata) (720 trials, 17–19 Nov), fitted by [analyze_motor_dynamics.py](${RB}tools/analyze_motor_dynamics.py); fit, bins and held-out scores in [identification](${RT}simulation-results/dynamics-calibration/identification); model in [MotorCalibration.java](${RB}DigitalTwin/MotorCalibration.java). Evaluation data: physical-straight.csv, physical- reverse.csv and the two 25 Nov logs. Odometry recomputation uses the same files. Script: speed_and_odometry.py → speed_odometry_checks.json.`),
  E(`**E3 · Fig. 4, Table 3.** Robot logs [physical-1795627750891.csv (A), physical-1795627938649.csv (B)](${RT}hardware_tests/tree2_physical_runs); replays from [PhysicalCommandReplay.java](${RB}tests/offline_sim/PhysicalCommandReplay.java) in [open_loop_replay](${RT}simulation-results/tree2-stall-fix/physical/open_loop_replay); dead band in [MotorStiction.java](${RB}DigitalTwin/MotorStiction.java). Closed loop: [all_runs_metrics.csv](${RB}simulation-results/tree2-stall-fix/ablation/all_runs_metrics.csv), scenario right_angle, groups A_original vs B_original_plus_constraint; dead-band variants 20/23, 24/26 and 22/25, 30/32 and 25/27 (left/right start and sustain).`),
  E(`**Implementation.** Robot: [Tree1PathController.cpp](${RB}StampC3_Template/Tree1PathController.cpp), [Tree2MotorController.cpp](${RB}StampC3_Template/Tree2MotorController.cpp), [OdometryModel.cpp](${RB}StampC3_Template/OdometryModel.cpp). DT: [TwoTreeController.java](${RB}DigitalTwin/TwoTreeController.java), [OdometryModel.pde](${RB}DigitalTwin/OdometryModel.pde). Figures: make_figures_v4.py.`),
  EH("References"),
  E("[1] A. Bifet and R. Gavaldà, “Adaptive learning from evolving data streams,” in ~Advances in Intelligent Data Analysis VIII~, LNCS 5772, Springer, 2009, pp. 249–260."),
  E(`[2] Pololu Corporation, ~Pololu 3pi+ 32U4 Robot User’s Guide~. [pololu.com/docs/0J83](https://www.pololu.com/docs/0J83)`),
  E("[3] L. Breiman, J. Friedman, R. Olshen and C. Stone, ~Classification and Regression Trees~. Wadsworth, 1984."),
  E(`[4] Group 42, Tree2 retraining report (train/validation/test split and held-out errors). [docs/TREE2_RETRAINING_REPORT.md](${RB}docs/TREE2_RETRAINING_REPORT.md)`),
  E("[5] Group 42 individual subsystem study (Assessment 1), wheel-odometry calibration: SEMTM0043_42_Individual_Odometry.pdf with held-out trial tables."),
];

const footer = new Footer({ children: [new Paragraph({ tabStops: [{ type: TabStopType.RIGHT, position: TEXT_W }], children: [
  new TextRun({ text: "SEMTM0043/42  |  Assessment 2, Group Basis: Scientific Report", font: FONT, size: 15, color: "707070" }),
  new TextRun({ children: ["\t", PageNumber.CURRENT], font: FONT, size: 15, color: "707070" }) ] })] });
const page = { size: { width: PAGE_W, height: 16838 }, margin: { top: 850, bottom: 850, left: MARGIN, right: MARGIN, header: 400, footer: 400 } };
const doc = new Document({
  creator: "Group 42", title: "SEMTM0043 Group 42 scientific report",
  styles: { default: { document: { run: { font: FONT, size: BODY } } } },
  sections: [
    { properties: { page, column: { count: 1 } }, footers: { default: footer }, children: title },
    { properties: { page, type: SectionType.CONTINUOUS, column: { count: 2, space: GAP, equalWidth: true } }, footers: { default: footer }, children: [...body, ...evidence] },
  ],
});
Packer.toBuffer(doc).then((b) => { fs.writeFileSync(OUT, b); console.log("wrote", OUT); });
