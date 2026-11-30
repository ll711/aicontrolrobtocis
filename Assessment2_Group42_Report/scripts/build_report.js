// Builds SEMTM0043_Group42_ScientificReport.docx (A4). Run from Assessment2_Group42/:
//   node scripts/build_report.js
const fs = require("fs");
const {
  Document, Packer, Paragraph, TextRun, ImageRun, Table, TableRow, TableCell,
  AlignmentType, WidthType, BorderStyle, ShadingType, HeadingLevel, PageBreak,
  Footer, PageNumber, LevelFormat,
} = require("docx");

const FONT = "Calibri";
const BODY = 21;          // 10.5 pt? no: docx size is half-points -> 22 = 11 pt
const SZ = 22;            // 11 pt body
const SMALL = 18;         // 9 pt captions / tables
const W = 11906 - 2 * 1134; // A4 width minus 2 cm margins (DXA)

function runs(text, size = SZ) {
  // **bold** and _italic_ inline markup
  const out = [];
  const re = /(\*\*[^*]+\*\*|~[^~]+~)/g;
  let last = 0, m;
  while ((m = re.exec(text)) !== null) {
    if (m.index > last) out.push(new TextRun({ text: text.slice(last, m.index), size, font: FONT }));
    const t = m[0];
    if (t.startsWith("**")) out.push(new TextRun({ text: t.slice(2, -2), bold: true, size, font: FONT }));
    else out.push(new TextRun({ text: t.slice(1, -1), italics: true, size, font: FONT }));
    last = m.index + t.length;
  }
  if (last < text.length) out.push(new TextRun({ text: text.slice(last), size, font: FONT }));
  return out;
}
const P = (text, opts = {}) => new Paragraph({
  children: runs(text, opts.size || SZ),
  spacing: { after: opts.after ?? 80, line: opts.line ?? 252 },
  alignment: opts.align || AlignmentType.JUSTIFIED,
  keepNext: opts.keepNext || false,
});
const H = (text) => new Paragraph({ heading: HeadingLevel.HEADING_1, children: [new TextRun({ text, font: FONT })] });
const img = (file, widthCm, heightCm) => new Paragraph({
  alignment: AlignmentType.CENTER, spacing: { before: 40, after: 20 }, keepNext: true,
  children: [new ImageRun({ type: "png", data: fs.readFileSync(file),
    transformation: { width: Math.round(widthCm * 37.795), height: Math.round(heightCm * 37.795) } })],
});
const caption = (text) => new Paragraph({
  children: runs(text, SMALL), spacing: { after: 100, line: 230 }, alignment: AlignmentType.JUSTIFIED,
});

const border = { style: BorderStyle.SINGLE, size: 4, color: "999999" };
const noBorder = { style: BorderStyle.NONE, size: 0, color: "FFFFFF" };
function table(rows, widths, opts = {}) {
  const total = widths.reduce((a, b) => a + b, 0);
  return new Table({
    width: { size: total, type: WidthType.DXA }, columnWidths: widths,
    rows: rows.map((r, i) => new TableRow({
      tableHeader: i === 0,
      children: r.map((c, j) => new TableCell({
        width: { size: widths[j], type: WidthType.DXA },
        margins: { top: 30, bottom: 30, left: 70, right: 70 },
        shading: i === 0 ? { fill: "EDEDED", type: ShadingType.CLEAR, color: "auto" } : undefined,
        borders: { top: i === 0 ? border : noBorder, bottom: (i === 0 || i === rows.length - 1) ? border : noBorder,
                   left: noBorder, right: noBorder },
        children: [new Paragraph({ spacing: { after: 0, line: 220 },
          alignment: j === 0 ? AlignmentType.LEFT : (opts.alignLeft ? AlignmentType.LEFT : AlignmentType.CENTER),
          children: runs(c, opts.size || SMALL).map(x => { if (i === 0) x.root?.[1]; return x; }) })],
      })),
    })),
  });
}

// ------------------------------------------------------------------ content
const body = [];
body.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 60 },
  children: [new TextRun({ text: "Does a Digital Twin Reproduce a Post-Turn Stall? Motor Dead Band, Inertia and a Dual-Decision-Tree Path Follower", bold: true, size: 28, font: FONT })] }));
body.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 20 },
  children: runs("SEMTM0043 Robotics Science & Systems — Assessment 2 Group Scientific Report — **Group 42**", 20) }));
body.push(new Paragraph({ alignment: AlignmentType.CENTER, spacing: { after: 140 },
  children: runs("Student numbers (7 digits):  [ID 1]    [ID 2]    [ID 3]    [ID 4]", 20) }));

body.push(H("1  Introduction"));
body.push(P("Our Pololu 3pi+ 32U4 robot [5], controlled by a StampC3 (ESP32-C3) module, follows an operator-drawn polyline using wheel-encoder odometry only. Tree1 chooses the motion action and Tree2 sets the left–right wheel command difference; a Processing Digital Twin (DT) runs the same controller offline. A 90° corner is the hardest routine case: the controller rotates on the spot and hands back to forward driving with a large heading error, exactly where wheel commands become small."));
body.push(P("On 25 Nov 2026 two physical trials of a left 90° turn stopped shortly after the corner and never recovered, whereas the default (ideal-motor) DT completes the turn. We ask: **how well does the Digital Twin reproduce the physical robot’s behaviour after a 90° turn, and to what extent can a motor dead band explain the observed stall?** We separate (E1) behaviour logged on the robot, (E2) open-loop replay of the logged PWM sequence through DT motor models, and (E3) offline closed-loop simulation of a candidate fix."));

body.push(H("2  Implementation"));
body.push(img("figures/fig1_pipeline.png", 17.0, 4.3));
body.push(caption("**Figure 1.** Control and feedback loop. Blue: developed or modified by the group; grey: course-provided template (robot I²C interface, 32U4 middleware, odometry template). F = forward base PWM, k = distance-to-goal scale, s = forward speed scale (Section 2)."));
body.push(P("**Path and progress.** The polyline is resampled every 1 mm of arc length; a forward-only progress index (≤3,000 samples, limited by the observed displacement) picks the nearest sample, and the target is the first sample ≥20 mm ahead. A route ends when the goal is ≤5 mm away both directly and along the path."));
body.push(P("**Action selection (Tree1).** Every 50 ms a frozen Hoeffding Adaptive Tree [1, 2] maps 11 geometric features to FORWARD, ROTATE, REVERSE or STOP. Its learned split selects ROTATE (L = clamp(45δ, ±limit), R = −L) when |⁠δ⁠| > 76.56°, with δ the clockwise heading error to the target, and returns to FORWARD as soon as |⁠δ⁠| ≤ 76.56°, before the turn is finished."));
body.push(P("**Wheel commands (Tree2).** In FORWARD, a one-feature, 12-leaf CART [3] trained on 720 physical turning trials maps δ to the wheel difference Δ = R − L (held-out command-fit MAE 2.845 PWM on 11,610 records, which measures command imitation, not path tracking). The common term is base = F·cos δ·k·s, where s = |⁠Δ⁠| / min(90(|⁠δ⁠| − 0.0063), 140) shrinks the base when Tree2 requests less turning than a nominal gain. L = base − Δ/2 and R = base + Δ/2 (rounded, |⁠PWM⁠| ≤ 100) are written over I²C to the 32U4 middleware, so PWM is a command unit, not a measured duty cycle. Odometry integrates encoder counts every 10 ms with nominal geometry (radius 16 mm, track 90 mm, 358.3 counts/rev)."));
body.push(P("**Digital Twin motor models.** ~Ideal~ (course template): wheel speed = 1.25 mm/s per PWM. ~Calibrated~ (group): static linear fits over the measured forward range (left 22–41, right 25–41 PWM), a line through the origin below it, and an uncalibrated 1.25 mm/s-per-PWM fallback in reverse. ~Dead band~ (group hypothesis): calibrated, but a wheel stops when |⁠PWM⁠| < 20 (left) / 23 (right) and restarts only above the same value [4]. None of the three models has inertia or coast."));

body.push(H("3  Experimental Method"));
body.push(P("**Physical trials (E1).** Two runs were logged on 25 Nov 2026 with the robot started at the route origin facing +x (Run A: physical-1795627750891.csv; Run B: physical-1795627938649.csv). Route and firmware constants were not saved with the logs; they are inferred: replaying the logged poses through the repository Tree1/Tree2 code reproduces 98.7 % (A, 296/300) and 98.5 % (B, 203/206) of logged commands exactly only for route (0,0)→(200,0)→(200,180) mm with forward base F = 80 and rotate limit 45 (A) or 60 (B). The runs are therefore reported separately; each is one trial, and its 50 ms samples are not independent repeats. Battery voltage, floor surface and trial order were not recorded."));
body.push(P("**Variables and timing.** Telemetry (every 50 ms) holds the last PWM command written, cumulative encoder counts and odometry heading, which comes from the same encoders and is not independent ground truth. Time zero is the first sample after START; command–motion alignment is uncertain by ±1 sample. A **stall** means both counters constant while a non-zero command is active; it starts at the last count change and ends at the operator stop."));
body.push(P("**Replay and simulation.** E2 holds each logged command until the next sample and integrates each DT motor model in 10 ms steps from the logged start pose, so only the motor model differs. E3 runs the whole controller in closed loop (10 ms physics, 50 ms control, 300 s timeout, success = Tree1 terminal and goal error ≤5 mm) for the original policy and a candidate ‘feasibility layer’ that lifts both wheels above start thresholds or pivots on the inner wheel. **Calibration versus evaluation data:** the calibrated model came from 17–19 Nov turning trials in which inner-wheel commands never fell below 22/25 PWM; the 20/23 dead band was reported by group members and is not measured in the repository data. Neither model was fitted to the two evaluation runs."));

body.push(H("4  Results"));
body.push(img("figures/fig2_physical_pwm_encoder.png", 17.0, 7.99));
body.push(caption("**Figure 2.** Physical evidence (E1): logged commands (top) and encoder increments per 50 ms (bottom); one trial per configuration; t = 0 at START; dotted: reported dead band (unverified). Source: hardware_tests/tree2_physical_runs/, scripts/recompute_physical.py."));
body.push(P("**Physical behaviour.** Both runs drove straight at ≈80 PWM (median 269 and 272 mm/s), then rotated for four samples (200 ms), raising the heading from 1.4° to 27.3° (A) and from 0.4° to 38.1° (B) (Figure 2). Tree1 returned to FORWARD at δ = −72.3° and −71.2°, and the command settled at (−4, 16) in A and (−3, 18) in B: base = 80 × cos 66.9° × 1 × 0.187 = 5.9 PWM in A, so the inner wheel was driven backwards and the outer wheel well below 20/23. The wheels coasted −27/+34 and −31/+43 counts (a further 10.9° and 13.2°); after the last count change (1.15 s and 1.16 s) both counters stayed constant for 276 and 182 samples (13.8 s and 9.1 s) until the operator stop, heading frozen at 38.2° and 51.3°. With the pose unchanged, both trees repeated the same command every cycle: a fixed point with no recovery."));
body.push(P("**Replay.** Under the stall commands the ideal and calibrated models keep the right wheel moving (20 and 43 mm/s in A), so heading rises to 239.9° and 446.0° (A) and 175.7° and 333.8° (B), errors of 124–408° (Figure 3). Only the dead-band model freezes the heading, at 23.2° and 29.0°: 15.1° and 22.2° short of the robot (Table 1)."));
body.push(P("**Closed loop (E3).** With F = 80, rotate limit 45 and the 20/23 dead band, the simulated original policy also locks into a FORWARD fixed point ((−1, 19), 299 s), but 7 mm before the corner at 2.0° heading, without rotating. With repository constants (45/35) the feasibility layer completed the right-angle route under all three dead-band variants (5.5–12.6 s, goal error ≤4.6 mm) at a larger maximum lateral deviation (24.5 versus 13.7 mm for the original, ideal model); with F = 80 it removed the forward stall but still timed out in two of the three variants. It is untested on the robot.", { after: 60 }));

body.push(img("figures/fig3_heading_open_loop_replay.png", 17.0, 6.59));
body.push(caption("**Figure 3.** Open-loop replay (E2): each run’s logged PWM through three DT motor models versus logged odometry heading (first 3 s; end-of-record values boxed). Source: simulation-results/tree2-stall-fix/physical/open_loop_replay/, scripts/recompute_replay.py."));
body.push(new Paragraph({ spacing: { before: 40, after: 30 }, keepNext: true, children: runs("**Table 1.** Heading error of the dead-band replay (model − physical, degrees) accumulated in each phase; physical wheel speeds are means of the encoder increments ending inside ROTATE.", SMALL) }));
body.push(table([
  ["Run", "Straight 0–0.75 s", "ROTATE 0.75–0.95 s", "Post-ROTATE", "Total at stall", "Reverse wheel speed, physical / model"],
  ["A (80/45)", "−5.7", "−4.6", "−4.8", "−15.1", "−86 / −56 mm/s"],
  ["B (80/60)", "−6.4", "−10.8", "−5.1", "−22.2", "−142 / −75 mm/s"],
], [1150, 1500, 1650, 1300, 1450, 2588]));
body.push(H("5  Discussion and Conclusion"));
body.push(P("**What the dead band explains.** The stall has two ingredients. After the hand-back from ROTATE the controller produced a tiny base (5.9 and 7.5 PWM), because cos δ and s multiply at large δ while Tree2 was trained at bases of ≈31 PWM; the actuator then did not move at 3–4 (reverse) and 16–18 PWM. Only the dead-band model reproduces ‘stops and stays stopped’, and this does not hinge on the exact threshold: the right-wheel commands (16–18) lie below every threshold considered (20–32). The ideal and calibrated models are qualitatively wrong after the turn."));
body.push(P("**What it does not explain.** The dead-band replay still under-predicts the final heading by 15–22°, from dynamics the twin lacks (Table 1): reverse-wheel speed (about half the measured value), coast, and forward speed above the calibrated range. The missing inertia also changes ~where~ the closed-loop twin stalls (before the corner, not after rotating), so it matches the failure mode but not its state. The evidence is thin: two trials in different configurations, inferred constants and route, encoder-derived heading, and an unmeasured dead band (no floor data below 22/25 PWM; a 23 Nov threshold test was inconclusive, apparently because of a weak motor supply)."));
body.push(P("**Most informative next experiment.** On the floor, with battery voltage logged, apply the stall pairs (−4, 16) and (−3, 18) and outer-wheel-only commands of 14–30 PWM, from rest and from motion (≥5 repetitions each), recording encoders and an overhead camera. No motion at 16–18 PWM would confirm the dead band at the operating point; the same session gives per-wheel, per-direction thresholds and coast for the twin, before an A/B test of the fix."));
body.push(P("**Conclusion.** With its default motor models the Digital Twin does not reproduce the post-turn behaviour: it over-rotates by 124–408°. Adding a dead band reproduces the stall and its persistence and, with the controller’s low-base fixed point, explains it qualitatively. The remaining 15–22° heading error and the different closed-loop stall location point to uncalibrated reverse speed and missing inertia."));

// ------------------------------------------------------------------ evidence & refs
const ev = [];
ev.push(new Paragraph({ children: [new PageBreak()] }));
ev.push(H("Evidence and sources (not part of the 3-page body)"));
ev.push(P("All paths are relative to RoboticsScienceAndSystems-main/ unless stated. Raw logs were read only; recomputed values are in the submission folder analysis/.", { size: SMALL, after: 60 }));
ev.push(table([
  ["Item in report", "Evidence class", "Source file(s)", "Configuration and analysis"],
  ["Figure 2; straight speed, ROTATE timing, commands, coast, stall onset/duration, final heading", "E1 physical", "hardware_tests/tree2_physical_runs/physical-1795627750891.csv (SHA-256 490e41b5…16a59d), physical-1795627938649.csv (942935e7…82555c)", "Inferred F=80, rotate limit 45 (A) / 60 (B); scripts/recompute_physical.py → analysis/recomputed_physical_metrics.json. Stall = last count change → last START sample (13.81 s, 9.11 s; 13.76/9.06 s if counted from the first static sample)."],
  ["δ = −72.3°/−71.2°, base 5.87/7.52, leaf 2, replay match 98.7 %/98.5 %, route", "Code replay of E1", "simulation-results/tree2-stall-fix/physical/*_branch_trace.csv, *_parameter_fit.csv; TREE2_PHYSICAL_FAILURE_ANALYSIS.md §2, §4", "Archived analysis (tests/offline_sim/physical_replay_probe.cpp); not re-run here."],
  ["Figure 3; Table 1; replay final headings and wheel speeds", "E2 open loop", "simulation-results/tree2-stall-fix/physical/open_loop_replay/physical-<id>_{ideal,calibrated,deadzone}.csv", "tests/offline_sim/PhysicalCommandReplay.java (10 ms ZOH); dead band 20/23 = MotorStiction defaults; scripts/recompute_replay.py → analysis/recomputed_replay_metrics.json, recomputed_replay_phases.json."],
  ["Closed-loop stall at (−1,19), 2.0°; fix results 5.5–12.6 s, 24.5 vs 13.7 mm", "E3 closed-loop simulation", "simulation-results/tree2-stall-fix/ablation/all_runs_metrics.csv, run_config.json; rollouts/physical_80_45/deadzone_reported_20_23/A_original/right_angle.csv", "Scenario right_angle; groups A_original and B_original_plus_constraint; configs physical_80_45 and repo_45_35."],
  ["Calibrated model ranges; training base ≈31 PWM; no data below 22/25", "Calibration data", "DigitalTwin/MotorCalibration.java; TREE2_PHYSICAL_FAILURE_ANALYSIS.md §6; controldata/", "Not used for evaluation."],
  ["Tree2 MAE 2.845 PWM (11,610 records)", "Model fit (background)", "docs/TREE2_RETRAINING_REPORT.md; docs/tree2_evaluation.json", "Command imitation only."],
  ["23 Nov threshold measurement inconclusive (apparently weak supply)", "Hardware log", "hardware_tests/straight_test/analysis/hardware_runs_summary.csv; runs/", "Self-test displacement fell from −981/+893 to −346/+386 counts within 7 min."],
  ["Not used", "—", "physical-1795627526363.csv (cited in notes, not provided); 26 Nov seven-route logs (firmware commit not recorded)", "Excluded: configuration not traceable."],
], [2300, 1250, 3100, 2988], { alignLeft: true, size: 16 }));
ev.push(new Paragraph({ spacing: { before: 160, after: 60 }, children: [new TextRun({ text: "References", bold: true, size: 24, font: FONT })] }));
const refs = [
  "[1] A. Bifet and R. Gavaldà, “Adaptive learning from evolving data streams,” in Advances in Intelligent Data Analysis VIII (IDA 2009), LNCS 5772, Springer, 2009, pp. 249–260.",
  "[2] J. Montiel et al., “River: machine learning for streaming data in Python,” Journal of Machine Learning Research, vol. 22, no. 110, pp. 1–8, 2021.",
  "[3] L. Breiman, J. Friedman, R. Olshen and C. Stone, Classification and Regression Trees. Wadsworth, 1984.",
  "[4] B. Armstrong-Hélouvry, P. Dupont and C. Canudas de Wit, “A survey of models, analysis tools and compensation methods for the control of machines with friction,” Automatica, vol. 30, no. 7, pp. 1083–1138, 1994.",
  "[5] Pololu Corporation, “Pololu 3pi+ 32U4 User’s Guide,” online documentation, https://www.pololu.com/docs/0J83.",
];
refs.forEach(r => ev.push(P(r, { size: SMALL, after: 40, align: AlignmentType.LEFT })));

const doc = new Document({
  creator: "Group 42", title: "SEMTM0043 Group 42 Scientific Report",
  styles: {
    default: { document: { run: { font: FONT, size: SZ } } },
    paragraphStyles: [
      { id: "Heading1", name: "Heading 1", basedOn: "Normal", next: "Normal", quickFormat: true,
        run: { font: FONT, size: 24, bold: true, color: "1F3864" },
        paragraph: { spacing: { before: 120, after: 50 }, keepNext: true, outlineLevel: 0 } },
    ],
  },
  sections: [{
    properties: { page: { size: { width: 11906, height: 16838 },
      margin: { top: 1134, bottom: 1134, left: 1134, right: 1134 } } },
    footers: { default: new Footer({ children: [new Paragraph({ alignment: AlignmentType.CENTER,
      children: [new TextRun({ children: ["Group 42 — page ", PageNumber.CURRENT], size: 16, font: FONT, color: "666666" })] })] }) },
    children: [...body, ...ev],
  }],
});
Packer.toBuffer(doc).then(b => { fs.writeFileSync("SEMTM0043_Group42_ScientificReport.docx", b); console.log("written"); });
