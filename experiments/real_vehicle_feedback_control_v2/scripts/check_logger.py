#!/usr/bin/env python3
"""Headless check of the Processing physical-run logger (DigitalTwin.pde, user code + this round's
additions). Extracts the logger class, the L-key handlers and recordPhysical*() verbatim from the
.pde file, compiles them against minimal stubs (no Processing install needed), then:
  * L-key: auto-repeat while held and a second press inside 800 ms do not toggle again;
  * TX lines, DBG/DBX/CFG/ACK/STATUS/telemetry lines all reach the TSV unchanged;
  * <run>.meta.json is valid JSON with the route and the CFG line;
  * the user's convert_tsv.py still parses the file (DBG/telemetry rows, new lines -> events).
Usage: check_logger.py WORKDIR"""
import json, re, subprocess, sys, shutil
from pathlib import Path
EXP = Path(__file__).resolve().parents[1]; REPO = EXP.parents[1]
pde = (REPO / "RoboticsScienceAndSystems-main/DigitalTwin/DigitalTwin.pde").read_text(encoding="utf-8")
work = Path(sys.argv[1]); shutil.rmtree(work, ignore_errors=True); work.mkdir(parents=True)
cls = pde[pde.index("public class PhysicalTcpLogger"):]
start = pde.index("final int L_KEY_DEBOUNCE_MS"); guard = pde[start:pde.index("\n\n", pde.index("int lastLToggleMs"))]
# keyPressed() and keyReleased() (both before the next section banner)
kp = pde[pde.index("void keyPressed()"):pde.index("/* =========", pde.index("void keyPressed()"))]
rec = pde[pde.index("void recordPhysicalTcpLine"):pde.index("/* =========", pde.index("void recordPhysicalTcpLine"))]
pub = lambda s: re.sub(r"^void ", "public void ", s, flags=re.M)
src = f"""import java.io.*; import java.nio.file.*; import java.nio.charset.StandardCharsets;
import java.time.LocalDateTime; import java.time.format.DateTimeFormatter;
public class LoggerHarness {{
  public static int clock = 0; public int millis() {{ return clock; }}
  public void println(String s) {{ System.out.println(s); }}
  public char key = 'l'; public int keyCode = 0;
  final String PHYSICAL_LOG_DIR = "{(work / 'logs').as_posix()}";
  public static class PVector {{ public float x, y; PVector(float x, float y) {{ this.x = x; this.y = y; }} }}
  public class RouteEditorStub {{ public java.util.ArrayList<PVector> uploadPoints = new java.util.ArrayList<PVector>(); }}
  public class SimStub {{ public boolean simulationMode = false; public RouteEditorStub routeEditor = new RouteEditorStub();
    public void handleKey(char k, int c) {{}} }}
  public class SurfaceStub {{ public void setTitle(String t) {{ System.out.println("TITLE " + t); }} }}
  public SimStub simulator = new SimStub(); public SurfaceStub surface = new SurfaceStub();
  public PhysicalTcpLogger physicalLogger;
  {guard}
  {pub(kp)}
  {pub(rec)}
  {cls}
}}
"""
(work / "LoggerHarness.java").write_text(src, encoding="utf-8")
(work / "Main.java").write_text("""public class Main { public static void main(String[] a) {
  LoggerHarness h = new LoggerHarness(); h.physicalLogger = h.new PhysicalTcpLogger();
  h.simulator.routeEditor.uploadPoints.add(new LoggerHarness.PVector(0, 0));
  h.simulator.routeEditor.uploadPoints.add(new LoggerHarness.PVector(180, 0));
  LoggerHarness.clock = 1000; h.keyPressed();                 // start
  LoggerHarness.clock = 1030; h.keyPressed();                 // OS auto-repeat while held: ignored
  LoggerHarness.clock = 1060; h.keyPressed();
  h.keyReleased();
  LoggerHarness.clock = 1300; h.keyPressed(); h.keyReleased(); // second press inside 800 ms: ignored
  if (!h.physicalLogger.isRecording()) throw new AssertionError("repeat stopped the recording");
  h.recordPhysicalTxLine("ROUTE_POINT 0.180000 0.000000");
  h.recordPhysicalTcpLine("ACK START\\n");
  h.recordPhysicalTcpLine("CFG,fw=real_vehicle_feedback_v2,fwd=45,rev=35,rot=35,floors=26/22/27/25,dz=1,move=2,pivot_fb=2/10,ceil=45,wheel_abort=20,abort=60,gate=40,feas=6/0.010/4/4/20\\n");
  h.recordPhysicalTcpLine("DBG,883100,FORWARD,FORWARD_MEASURED_CART,0.00,-0.20,0,0.000,0.000,0.000,0.000,1.0000,1.0000,1.0000,45.000,45,45,UNCHANGED,26,27,0,0,0,0,0.00,45,45,0,0,-,0.00,0,-0.20,1.000,20.0,0\\n");
  h.recordPhysicalTcpLine("DBX,883100,UNCHANGED,45,45,26,27,0,0,0,0,45,45,45,0,0,0,0,0,0,0.0,0,0,0,-\\n");
  h.recordPhysicalTcpLine("883157,0.44,0.00,0.01020,45,45,1368,1383,5000,900,1350,900,5000,1\\n");
  h.recordPhysicalTcpLine("STATUS mode=STOPPED route_ready=0 action=STOP progress=1 points=721 error=motor stall: no encoder motion while driven (safe stop)\\n");
  LoggerHarness.clock = 2500; h.keyPressed(); h.keyReleased(); // stop
  if (h.physicalLogger.isRecording()) throw new AssertionError("stop failed");
}}""", encoding="utf-8")
subprocess.run(["java", "-m", "jdk.compiler/com.sun.tools.javac.Main", "-nowarn", "-d", str(work), str(work / "LoggerHarness.java"), str(work / "Main.java")], check=True)
out = subprocess.run(["java", "-cp", str(work), "Main"], capture_output=True, text=True)
assert out.returncode == 0, out.stderr
tsv = sorted((work / "logs").glob("*.tsv")); assert len(tsv) == 1, tsv
lines = tsv[0].read_text(encoding="utf-8").splitlines()
assert lines[0] == "host_ms\traw_tcp_line" and any("\tTX ROUTE_POINT 0.180000" in l for l in lines)
assert sum(l.split("\t", 1)[1].startswith(("DBG,", "DBX,", "CFG,", "ACK", "STATUS")) for l in lines[1:]) == 5
meta = json.loads((tsv[0].parent / (tsv[0].stem + ".meta.json")).read_text(encoding="utf-8"))
assert meta["state"] == "stopped" and meta["route_mm_last_upload"] == [[0.0, 0.0], [180.0, 0.0]]
assert meta["firmware_cfg_line"].startswith("CFG,fw=") and meta["lines"]["tx"] == 1 and meta["lines"]["dbx"] == 1
# the user's converter must still accept the file
conv = work / "conv"; conv.mkdir(); shutil.copy(REPO / "experiments/real_vehicle_validation/convert_tsv.py", conv); shutil.copy(tsv[0], conv)
r = subprocess.run([sys.executable, str(conv / "convert_tsv.py")], capture_output=True, text=True, cwd=conv)
assert r.returncode == 0 and "Debug:     1" in r.stdout and "Telemetry: 1" in r.stdout, r.stdout + r.stderr
print("logger check passed:", tsv[0].name, meta["lines"])
