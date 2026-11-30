// Builds SEMTM0043 Group 42 report (3-page version incl. evidence + references).
// Usage: node build_report_v3.js <img_dir> <out.docx>
const fs = require("fs");
const path = require("path");
const {
  Document, Packer, Paragraph, TextRun, ImageRun, Table, TableRow, TableCell,
  WidthType, BorderStyle, ShadingType, AlignmentType, Footer, PageNumber,
  SectionType, ExternalHyperlink, TabStopType,
} = require("docx");

const IMG = process.argv[2] || "img";
const OUT = process.argv[3] || "SEMTM0043_Group42_ScientificReport_v3.docx";
const GH = "https://github.com/ll711/aicontrolrobtocis/";
const SNAP = "baf0d50f17332a4200a2575bff2cf8f562a54368";
const R = GH + "blob/" + SNAP + "/RoboticsScienceAndSystems-main/";
const T = GH + "tree/" + SNAP + "/RoboticsScienceAndSystems-main/";

const FONT = "Cambria";
const BODY = 21;            // 10.5 pt, as in the group's revised file
const SMALL = 18;           // 9 pt captions / tables / evidence
const INK = "1A1A1A", HEAD = "1F3864", LINK = "1F5F8B";
const PAGE_W = 11906, MARGIN = 1020, GAP = 340;
const TEXT_W = PAGE_W - 2 * MARGIN;          // 9866
const COL_W = (TEXT_W - GAP) / 2;            // 4763
const cm = (x) => Math.round((x / 2.54) * 96);

// inline markup: **bold**, ~italic~, [label](url)
function runs(text, o = {}) {
  const size = o.size || BODY;
  const out = [];
  const re = /\*\*(.+?)\*\*|~(.+?)~|\[([^\]]+)\]\((https?:[^)]+)\)/g;
  let last = 0, m;
  const plain = (s, extra = {}) => s && out.push(new TextRun({ text: s, font: FONT, size, color: INK, bold: o.bold, italics: o.italics, ...extra }));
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
const P = (text, o = {}) => new Paragraph({
  children: runs(text, o),
  spacing: { before: o.before || 0, after: o.after === undefined ? 70 : o.after, line: o.line || 240 },
  alignment: o.align || AlignmentType.LEFT,
  keepNext: o.keepNext, keepLines: true,
});
const H1 = (t) => new Paragraph({ children: [new TextRun({ text: t, font: FONT, size: 27, bold: true, color: HEAD })], spacing: { before: 110, after: 50 }, keepNext: true });
const H2 = (t) => new Paragraph({ children: [new TextRun({ text: t, font: FONT, size: 21, bold: true, color: HEAD })], spacing: { before: 60, after: 30 }, keepNext: true });
const CAP = (label, text, o = {}) => new Paragraph({
  children: [new TextRun({ text: label + " ", font: FONT, size: SMALL, bold: true, color: INK }), ...runs(text, { size: SMALL })],
  spacing: { before: o.before || 30, after: o.after === undefined ? 90 : o.after }, keepNext: o.keepNext, keepLines: true,
});
function FIG(file, wcm) {
  const buf = fs.readFileSync(path.join(IMG, file));
  const w = buf.readUInt32BE(16), h = buf.readUInt32BE(20);
  return new Paragraph({
    alignment: AlignmentType.CENTER, keepNext: true, spacing: { before: 40, after: 0 },
    children: [new ImageRun({ type: "png", data: buf, transformation: { width: cm(wcm), height: cm((wcm * h) / w) } })],
  });
}
const line = { style: BorderStyle.SINGLE, size: 4, color: "8C8C8C" };
const none = { style: BorderStyle.NONE, size: 0, color: "FFFFFF" };
function TABLE(widths, rows) {
  return new Table({
    width: { size: widths.reduce((a, b) => a + b, 0), type: WidthType.DXA },
    columnWidths: widths,
    borders: { top: line, bottom: line, left: none, right: none, insideHorizontal: { style: BorderStyle.SINGLE, size: 2, color: "D0D0D0" }, insideVertical: none },
    rows: rows.map((r, i) => new TableRow({
      tableHeader: i === 0, cantSplit: true,
      children: r.map((c, j) => new TableCell({
        width: { size: widths[j], type: WidthType.DXA },
        shading: i === 0 ? { type: ShadingType.CLEAR, fill: "E8EDF3", color: "auto" } : undefined,
        margins: { top: 25, bottom: 25, left: 70, right: 70 },
        children: [new Paragraph({ children: runs(c, { size: SMALL, bold: i === 0 }), spacing: { after: 0 } })],
      })),
    })),
  });
}

// ---------------- content ----------------
const title = [
  new Paragraph({ children: [new TextRun({ text: "Modelling a robot stall after a left turn", font: FONT, size: 36, bold: true, color: INK })], spacing: { after: 30 } }),
  new Paragraph({ children: [new TextRun({ text: "Group 42  ·  Path reproduction  |  2967577   2867575   2837150", font: "Calibri", size: 19, color: "555555" })], spacing: { after: 40 },
    border: { bottom: { style: BorderStyle.SINGLE, size: 4, color: "8C8C8C", space: 4 } } }),
];

const sec1 = [
  H1("1  Introduction"),
  P("Our robot follows a path drawn by the operator. On 25 November it stopped near a left turn in two runs: the encoder counts stayed fixed even though the controller still sent wheel commands. We tested whether a digital twin could predict the time and heading of each stop if small wheel commands produced no motion, a range of commands called a motor dead band."),
  FIG("fig1.png", 7.8),
  CAP("Figure 1.", "Reconstructed route and nominal start pose. The physical logs contain no route file."),
  H1("2  Implementation"),
  P("The StampC3 reads the wheel encoders of a Pololu 3pi+ through the course interface [2]. Our controller resamples the path every 1 mm. Every 50 ms Tree1 chooses an action using a target 20 mm ahead; during forward motion Tree2 uses heading error to set the difference between the wheel commands [1]. The robot estimates heading from the difference in wheel travel, using a nominal wheel radius of 16 mm and wheel spacing of 90 mm."),
  FIG("fig2.png", 7.8),
  CAP("Figure 2.", "The two actions used at this corner. Branch labels come from replaying the logged poses."),
  P("In this replay, Tree1 returned to forward motion while the target was still about 72° to the left, and Tree2 then set different left and right commands."),
  H1("3  Experimental method"),
  CAP("Table 1.", "Variables for the physical runs (E1), command replay (E2) and closed-loop test (E3).", { before: 0, after: 40, keepNext: true }),
  TABLE([1150, COL_W - 1150], [
    ["Type", "What we used"],
    ["Compared", "E1: two physical runs. E2: three motor models. E3: original and modified controllers within each motor model."],
    ["Measured", "Wheel commands, encoder counts and heading (°); in E3 also time and distance to the goal."],
    ["Held fixed", "E2: each run’s recorded commands and start pose for every model. E3: the same route, timing and goal rule for each pair."],
  ]),
  H2("Physical runs"),
  P("We analysed one run per setting. Replaying the logged poses on the route in Figure 1, with the route fixed, favoured a forward command of 80 and rotation limits of 45 (run A) and 60 (run B). The logs omit the firmware version, surface and battery voltage. The robot reported its latest wheel commands and counts about every 50 ms. We timed the stall from the last count change to the last active sample with a non-zero command. Heading came from the same encoders; we had no independent record of body angle."),
  H2("Simulation"),
  P("In E2 each command was held until the next sample and wheel speed was integrated every 10 ms. We compared ideal motors (1.25 mm/s per PWM unit), a forward-speed fit, and the same fit with a dead band that blocks a wheel below 20 units on the left or 23 on the right. Start and running thresholds were assumed equal; the available tests did not establish their values."),
  P("In E3 the controller chose its own next command. A run passed if the controller stopped in its terminal state within 5 mm of the goal. We kept failures and used a 300 s timeout."),
];

const sec2 = [
  H1("4  Results"),
  P("Both runs entered the turn at similar straight-line speeds: median odometry speeds were 269 mm/s (A) and 272 mm/s (B). Each run then produced four samples (about 0.20 s) with opposite wheel commands. When these ended, the controller reduced both commands; the last left–right pair was (−4, 16) in A and (−3, 18) in B."),
  FIG("fig3.png", 17.0),
  CAP("Figure 3.", "Physical wheel commands and changes in encoder count during the turn; one column per run. Time starts at the first active sample; the full records extend past the window shown."),
  P("The last encoder change came at 1.15 s in A and 1.16 s in B. The counters then stayed fixed for 13.81 s and 9.11 s, until the end of the active records. From the first low-command sample to the last count change, heading still rose by 3.57° and 3.93°. Command and motion can fall one sample apart, so these increments alone cannot tell us how long each wheel coasted."),
  FIG("fig4.png", 17.0),
  CAP("Figure 4.", "The same two runs replayed with each motor model. Positive heading is anticlockwise. Curves show the first 3 s; end values use the first inactive sample and retain complete turns."),
  P("The final encoder headings were 38.2° and 51.3°. The ideal and forward-fit models kept turning under the final command, and their accumulated rotation exceeded the logged heading by 124.5–407.7°. The dead-band model reached its final heading at about 1.00 s in both runs, about 0.15 s before the last physical count change, and stopped at 23.2° and 29.0°: errors of −15.1° (A) and −22.2° (B)."),
  P("In closed loop, the original controller also stalled with the 20/23 dead band at setting 80/45, stopping about 7 mm before the corner at a heading of 2°. On the robot, both logs show a turn before the counts settled. The team therefore tested, in simulation, a change that raises small wheel commands or pivots on the inner wheel (Table 2).", { keepNext: true }),
  CAP("Table 2.", "Matched closed-loop tests on the reconstructed route. Setting = forward command / rotation limit (PWM units). Each cell is one deterministic simulation; distances are final goal errors.", { before: 0, after: 40, keepNext: true }),
  TABLE([1000, 1700, 3300, TEXT_W - 6000], [
    ["Setting", "Motor model", "Original controller", "With command change"],
    ["45/35", "Dead band 20/23", "Timeout · 180.54 mm", "Pass · 5.50 s · 4.56 mm"],
    ["80/45", "Dead band 20/23", "Timeout · 180.78 mm", "Timeout · 178.92 mm"],
    ["45/35", "Ideal", "Pass · 12.90 s · 4.71 mm", "Stopped · 12.55 s · 5.06 mm"],
  ]),
  P("With 45/35 the modified controller completed the route under all three dead-band settings; with 80/45, under only one of the three. Even with ideal motors at 45/35 the change increased maximum lateral deviation from 13.71 to 24.22 mm, and its final error of 5.06 mm just exceeded the 5 mm limit. The simulation archive has no matched 80/60 test for physical run B.", { before: 60 }),
];

const sec3 = [
  H1("5  Discussion and conclusion"),
  H2("Why the command stayed small"),
  P("At a large heading error the forward controller reduces the common wheel speed twice: by a cosine factor and by a second scale from Tree2. In run A these reduced the common command to 5.9 PWM units. Once both encoders stopped changing, the controller saw the same pose and kept issuing the same pair, which explains why it made no further progress within either record."),
  P("The replay matched 296 of 300 commands in A and 203 of 206 in B, but the long stationary periods dominate those figures; up to the last count change the matches were 20/24 and 21/24. The reconstruction fits the two runs well enough to examine this branch; the actual firmware remains uncertain."),
  H2("What the model still misses"),
  P("Before the first strong turn command, the dead-band model already underestimated heading by 5.7° in A and 6.4° in B. The forward calibration covered 22–41 PWM units on the left and 25–41 on the right, whereas the approach reached about 80, and reverse wheel speed used an assumed gain. Either speed error or delayed wheel response could contribute; encoders alone cannot distinguish these effects from slip."),
  P("A useful next test would apply both recorded command pairs from rest and while rolling, repeating each condition at least five times on one surface, logging battery voltage and filming a body marker from above. Continued motion under the weak commands would weaken the threshold explanation; motion confined to the transition would help estimate stopping time."),
  H2("Checks from other runs"),
  P("A separate unpowered odometry test gave a reason to measure body angle independently: on one robot, calibrating wheel geometry reduced held-out error from 9.50 to 1.19 mm RMS on 200 mm runs and from 15.66° to 1.89° RMS on half-turns [3]. Those values apply to that robot on paper. In a separate seven-route test, both wheels received reverse commands for at least 0.20 s on the crossing route in both systems, and both counts fell during the first such hardware event [4]. This was a moving reversal; it provides no matched hardware trial of the stall correction."),
  P("**Conclusion.** A dead band reproduced the persistent stop under recorded commands, but it missed the two stopping headings by 15–22°, and the closed-loop model stalled before the corner. We would measure the low-speed wheel response before using this controller change on the team robot."),
];

const E = (text) => P(text, { size: SMALL, after: 45 });
const sec4 = [
  new Paragraph({ children: [new TextRun({ text: "Evidence and sources (not part of the report body)", font: FONT, size: 22, bold: true, color: HEAD })], spacing: { before: 120, after: 40 }, keepNext: true,
    border: { top: { style: BorderStyle.SINGLE, size: 4, color: "8C8C8C", space: 6 } } }),
  E(`All links point to one archive of the project ([evidence snapshot · baf0d50](${GH}tree/${SNAP})). The two hardware logs were recorded on 25 November 2026; their firmware commit was not saved ([25 November diagnostic snapshot](${GH}tree/e666378a5a43707b80142752db19ae0e4a991adb)). The main branch now uses 80/60 with additional control logic ([current controller settings](${R}StampC3_Template/Tree2MotorController.h#L39-L41)).`),
  E(`**Figure 3 · physical records.** Run A = physical-1795627750891.csv, run B = physical-1795627938649.csv. The StampC3 sends the latest wheel command, cumulative counts and encoder pose, which TCPTelemetry.pde reads; the program that saved the two CSV files is unidentified. [Run A](${R}hardware_tests/tree2_physical_runs/physical-1795627750891.csv) · [Run B](${R}hardware_tests/tree2_physical_runs/physical-1795627938649.csv) · [Controller.cpp](${R}StampC3_Template/Controller.cpp) · [TCPTelemetry.pde](${R}DigitalTwin/TCPTelemetry.pde)`),
  E(`**Figures 1–2 · route and controller reconstruction.** The parameter search fixes the path geometry; branch traces compare commands computed from the logged poses with those in the hardware CSVs. [analyze_physical_runs.py](${R}tools/analyze_physical_runs.py) · [Branch traces and parameter fits](${T}simulation-results/tree2-stall-fix/physical) · [Tree1PathController.h](${R}StampC3_Template/Tree1PathController.h) · [Tree2MotorController.cpp](${R}StampC3_Template/Tree2MotorController.cpp)`),
  E(`**Figure 4 · open-loop replay.** PhysicalCommandReplay.java integrates the command held between log samples; the six archived CSVs carry the suffixes _ideal, _calibrated and _deadzone. MotorCalibration.java and MotorStiction.java define the two changes to the ideal wheel-speed model. [PhysicalCommandReplay.java](${R}tests/offline_sim/PhysicalCommandReplay.java) · [Six replay CSVs](${T}simulation-results/tree2-stall-fix/physical/open_loop_replay) · [MotorCalibration.java](${R}DigitalTwin/MotorCalibration.java) · [MotorStiction.java](${R}DigitalTwin/MotorStiction.java)`),
  E(`**Table 2 · closed loop.** Select scenario right_angle in all_runs_metrics.csv and compare A_original with B_original_plus_constraint within each config and dynamics pair. The three dead-band models used left/right start and sustain thresholds of 20/23 and 20/23, 24/26 and 22/25, or 30/32 and 25/27 PWM units. [all_runs_metrics.csv](${R}simulation-results/tree2-stall-fix/ablation/all_runs_metrics.csv) · [run_config.json](${R}simulation-results/tree2-stall-fix/ablation/run_config.json) · [Source hashes](${R}simulation-results/tree2-stall-fix/ablation/source_sha256.json) · [MotorFeasibility.java](${R}DigitalTwin/MotorFeasibility.java)`),
  E(`**Reproduction.** The accompanying reproduce_figures.py reads the archived CSVs and draws Figures 3 and 4; Figures 1 and 2 show the assumed route and the two controller branches relevant to the test.`),
  new Paragraph({ children: [new TextRun({ text: "References", font: FONT, size: 20, bold: true, color: HEAD })], spacing: { before: 60, after: 30 }, keepNext: true }),
  E(`[1] Group 42. Tree2 retraining report: 720 turning trials, 440 for training, 120 for validation and 160 for testing. [Training and evaluation record](${R}docs/TREE2_RETRAINING_REPORT.md)`),
  E(`[2] Pololu Corporation. Pololu 3pi+ 32U4 robot user’s guide. [Hardware documentation](https://www.pololu.com/docs/0J83)`),
  E(`[3] Group 42 subsystem study. Calibrating wheel odometry for distance and heading. SEMTM0043_42_Individual_Odometry.pdf and held-out trial tables in Odometry_Evidence.zip.`),
  E(`[4] Group 42. Seven-route experiment, 26 November; the crossing comparison uses the second active hardware run and the first simulated run. [Seven paired route logs](${GH}tree/${SNAP}/%E8%B7%AF%E5%BE%84%E5%A4%8D%E7%8E%B0/logs)`),
];

// ---------------- assemble ----------------
const footer = new Footer({ children: [new Paragraph({
  tabStops: [{ type: TabStopType.RIGHT, position: TEXT_W }],
  children: [
    new TextRun({ text: "SEMTM0043 Assessment 2 · Group scientific report", font: FONT, size: 16, color: "777777" }),
    new TextRun({ children: ["\tGroup 42 · ", PageNumber.CURRENT], font: FONT, size: 16, color: "777777" }),
  ] })] });
const page = { size: { width: PAGE_W, height: 16838 }, margin: { top: 900, bottom: 900, left: MARGIN, right: MARGIN, footer: 450, header: 450 } };
const sect = (children, cols, first) => ({
  properties: { page, type: first ? undefined : SectionType.CONTINUOUS, column: { count: cols, space: GAP, equalWidth: true } },
  footers: { default: footer }, children,
});

const doc = new Document({
  creator: "Group 42", title: "Modelling a robot stall after a left turn",
  styles: { default: { document: { run: { font: FONT, size: BODY } } } },
  sections: [sect(title, 1, true), sect(sec1, 2), sect(sec2, 1), sect(sec3, 1), sect(sec4, 1)],
});
Packer.toBuffer(doc).then((b) => { fs.writeFileSync(OUT, b); console.log("wrote", OUT); });
