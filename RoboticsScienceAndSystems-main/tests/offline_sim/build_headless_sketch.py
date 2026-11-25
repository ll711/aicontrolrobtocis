"""Wrap the physics/controller PDE files into one Java class, like Processing's
preprocessor does, and compile them headless on Linux with the JDK compiler.

Only the files needed for closed-loop rollouts are included. Unsuffixed decimal
literals become float literals (Processing semantics). The generated source is
written next to the classes so it can be inspected.
"""
import re, subprocess, sys
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
PDE = ["MotorsModel.pde", "OdometryModel.pde", "RobotSimulation.pde", "Controller.pde", "SurfaceSensorModel.pde"]
LITERAL = re.compile(r"(?<![\w.])(\d+\.\d*|\.\d+)([eE][+-]?\d+)?(?![\w.])")


def floatify(code):
    out = []
    for line in code.splitlines():
        # Keep comments untouched; convert literals in code part only.
        head, sep, tail = line.partition("//")
        def repl(m):
            end = m.end()
            nxt = head[end:end + 1]
            return m.group(0) if nxt in ("d", "D", "f", "F") else m.group(0) + "f"
        out.append(LITERAL.sub(repl, head) + sep + tail)
    return "\n".join(out)


def main(build):
    build = Path(build); build.mkdir(parents=True, exist_ok=True)
    body = "\n".join(floatify((ROOT / "DigitalTwin" / f).read_text(encoding="utf-8")) for f in PDE)
    src = build / "DigitalTwin.java"
    src.write_text("import java.util.*;\npublic class DigitalTwin extends PAppletStub {\n" + body + "\n}\n", encoding="utf-8")
    java_sources = [str(p) for p in sorted((ROOT / "DigitalTwin").glob("*.java"))]
    stubs = [str(HERE / n) for n in ("PAppletStub.java", "PImage.java", "PVector.java")]
    extra = [str(p) for p in sys.argv[2:]]
    cmd = ["java", "-m", "jdk.compiler/com.sun.tools.javac.Main", "-nowarn", "-encoding", "UTF-8", "-d", str(build), str(src), *stubs, *java_sources, *extra]
    subprocess.run(cmd, check=True)
    print("compiled", len(java_sources) + 4 + len(extra), "sources into", build)


if __name__ == "__main__":
    main(sys.argv[1])
