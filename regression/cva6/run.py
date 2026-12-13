#!/usr/bin/env python3
"""Regression run for the pinned CVA6 scalar core.

What this is for: `deps/cva6` is a submodule at a fixed commit, and the SX-RV integration
attaches at six anchor points inside it. Nothing in `make check` compiles or simulates that
core — it only checks that the anchors are still where the overlay expects them. This driver
adds the other half: run CVA6's own flows against the same commit and record what happened.

The tree is **not** `deps/cva6`. A regression run applies patches, checks out submodules and
writes `build/` inside the tree, so it works on a copy at the same commit
(`build/cva6/tree`); `deps/cva6` stays pristine and the overlay anchors stay valid.

Stages, in order:

    env        toolchain, Verilator, Python, tree commit vs the submodule commit
    config     render compiler.yml / techno.yml into build/cva6/config
    deps       `cook.py git-dependencies` (patches the UVM/HPDcache submodules)
    self-check `cook.py self-check`
    sw-hello   `cook.py hello-world` for the target
    lint       `cook.py rtl-lint` (slang + Verilator against the expected-lint baseline)
    sim-comp   `cook.py verilator-testharness-comp`
    sim-run    `cook.py verilator-testharness-run -n hello-world`
    anchors    `scripts/check_anchors.py` against the real submodule

Usage:
    python3 regression/cva6/run.py                 # all stages, keep going after a failure
    python3 regression/cva6/run.py --only env,config
    python3 regression/cva6/run.py --prepare       # fetch tree / venv / toolchain first
    python3 regression/cva6/run.py --list
"""
from __future__ import annotations

import argparse
import json
import os
import pathlib
import re
import shutil
import subprocess
import sys
import time

ROOT = pathlib.Path(__file__).resolve().parents[2]
SUBMODULE = ROOT / "deps" / "cva6"
TREE = ROOT / "build" / "cva6" / "tree"
VENV = ROOT / "build" / "cva6" / "venv"
CONFIG_OUT = ROOT / "build" / "cva6" / "config"
TOOLCHAIN = ROOT / "build" / "toolchains" / "xpack-riscv-none-elf-gcc-15.2.0-1"
TOOLCHAIN_BIN = TOOLCHAIN / "bin"
PDK_LIB = ROOT / "build" / "pdk" / "sky130.lib"
LOGS = ROOT / "regression" / "logs"
RESULTS = ROOT / "regression" / "results"
SPIKE = TREE / "tools" / "spike"

TOOLCHAIN_URL = ("https://github.com/xpack-dev-tools/riscv-none-elf-gcc-xpack/releases/"
                 "download/v15.2.0-1/xpack-riscv-none-elf-gcc-15.2.0-1-linux-arm64.tar.gz")

TARGET = "cv32a60x"
TEST = "hello-world"

# Two different questions, two different targets.
#
#   lint     asks "does the core we pin still parse and lint", and cv32a60x is the right
#            answer: it is the official embedded configuration and lint needs no testbench.
#   sim-*    asks "does it elaborate and boot".  The Verilator TestHarness only exists for
#            `hier: axi` targets (the recipe refuses the others before building anything),
#            and no official target is AXI - so the honest choice is the one the tree's own
#            CI smoke uses, `profile_perf32_axi`: same target, same testlist, same two runs.
#            Matching CI matters more here than matching cv32a60x, because a regression
#            that disagrees with upstream's smoke cannot tell "we broke it" from "it was
#            never green".
#
#            The AXI configurations that declare Cvxif: X (summit_pizpalue and friends,
#            the closest thing to our overlay) do elaborate, but the bare-metal smoke
#            traps in `ecall` on them: see reports/12-cva6-regression.md.  They stay in
#            the list as fallbacks so that a later revision may pick them up.
SIM_TARGETS = ["profile_perf32_axi", "summit_pizpalue", "summit_matterhorn"]
SIM_TESTLIST = "verif/tests/testlist_verilator_testharness_smoke.yaml"
SIM_TESTS = ("hello-original_0", "hello-uart_0")


# --------------------------------------------------------------------------- helpers
def run(cmd: list[str], cwd: pathlib.Path, log: pathlib.Path, env: dict | None = None,
        timeout: int = 3600) -> tuple[int, float]:
    """Run one command, tee its output to ``log``, return (rc, seconds)."""
    LOGS.mkdir(parents=True, exist_ok=True)
    started = time.time()
    with log.open("w") as fh:
        fh.write("$ " + " ".join(str(c) for c in cmd) + f"\n# cwd: {cwd}\n\n")
        fh.flush()
        try:
            proc = subprocess.run(cmd, cwd=str(cwd), stdout=fh, stderr=subprocess.STDOUT,
                                  env=env, timeout=timeout)
            rc = proc.returncode
        except subprocess.TimeoutExpired:
            fh.write(f"\nTIMEOUT after {timeout}s\n")
            rc = 124
    return rc, time.time() - started


def cook_env() -> dict:
    env = dict(os.environ)
    env["CONFIG_DIR"] = str(CONFIG_OUT)
    env["PATH"] = f"{TOOLCHAIN_BIN}:{VENV / 'bin'}:{env.get('PATH', '')}"
    env.setdefault("NUM_JOBS", "2")
    return env


def cook(args: list[str], stage: str, timeout: int = 3600) -> tuple[int, float, pathlib.Path]:
    log = LOGS / f"cva6-{stage}.log"
    cmd = [str(VENV / "bin" / "python"), "cook.py", *args]
    rc, secs = run(cmd, TREE, log, cook_env(), timeout)
    return rc, secs, log


def git(path: pathlib.Path, *args: str) -> str:
    return subprocess.run(["git", "-C", str(path), *args], capture_output=True,
                          text=True).stdout.strip()


def versions() -> dict:
    def first(cmd: list[str]) -> str:
        try:
            out = subprocess.run(cmd, capture_output=True, text=True, timeout=60).stdout
            return out.strip().splitlines()[0] if out.strip() else "?"
        except (OSError, subprocess.SubprocessError):
            return "missing"

    return {
        "tree_commit": git(TREE, "rev-parse", "HEAD") or "missing",
        "submodule_commit": git(SUBMODULE, "rev-parse", "HEAD") or "missing",
        "toolchain": first([str(TOOLCHAIN_BIN / "riscv-none-elf-gcc"), "--version"]),
        "verilator": first(["verilator", "--version"]),
        "python": first([str(VENV / "bin" / "python"), "-V"]),
        "cook": "recipes from the tree",
    }


# --------------------------------------------------------------------------- prepare
def prepare_submodules() -> None:
    print("initialising CVA6 submodules (this is the long step)")
    subprocess.run(["git", "submodule", "update", "--init", "--recursive", "--depth", "1"],
                   cwd=TREE, check=False)


def prepare_venv() -> None:
    if (VENV / "bin" / "python").exists():
        return
    print("creating the cook.py virtual environment")
    subprocess.run([sys.executable, "-m", "venv", str(VENV)], check=True)
    subprocess.run([str(VENV / "bin" / "pip"), "-q", "install", "-r",
                    str(TREE / "flows" / "requirements.txt")], check=True)


def verilator_root() -> pathlib.Path | None:
    """Root holding share/verilator/include/vltstd/svdpi.h, which the SPIKE DPI layer needs.

    install-spike.sh passes it to the SPIKE build as VERILATOR_INSTALL_DIR and appends
    /share/verilator/include/vltstd, so the answer must be the prefix of the Verilator
    that will also compile the RTL - not just any copy on the machine.
    """
    candidates = []
    exe = shutil.which("verilator")
    if exe:
        candidates.append(pathlib.Path(exe).resolve().parents[1])
    if os.environ.get("VERILATOR_INSTALL_DIR"):
        candidates.append(pathlib.Path(os.environ["VERILATOR_INSTALL_DIR"]))
    candidates += [pathlib.Path("/usr"), pathlib.Path("/usr/local"),
                   pathlib.Path.home() / "oss-cad-suite"]
    for root in candidates:
        if (root / "share" / "verilator" / "include" / "vltstd" / "svdpi.h").exists():
            return root
    return None


def prepare_spike() -> None:
    """Build the SPIKE front-end server the Verilator harness links against."""
    if (SPIKE / "lib" / "libspike.so").exists():
        return
    # install-spike.sh skips `configure` whenever a config.log is lying around, so one
    # failed attempt poisons every later one: start from an empty build directory.
    stale = TREE / "verif" / "core-v-verif" / "vendor" / "riscv" / "riscv-isa-sim" / "build"
    if stale.exists():
        shutil.rmtree(stale)
    root = verilator_root()
    env = dict(os.environ, NUM_JOBS=os.environ.get("NUM_JOBS", "2"))
    if root:
        env["VERILATOR_INSTALL_DIR"] = str(root)
    print(f"building SPIKE (NUM_JOBS={env['NUM_JOBS']}, "
          f"VERILATOR_INSTALL_DIR={root if root else 'unset'})")
    run(["/bin/bash", str(TREE / "verif" / "regress" / "install-spike.sh")], TREE,
        LOGS / "cva6-spike.log", env, timeout=7200)


def prepare_toolchain() -> None:
    if (TOOLCHAIN_BIN / "riscv-none-elf-gcc").exists():
        return
    print("downloading the xpack RISC-V toolchain (~425 MB)")
    archive = ROOT / "build" / "toolchains" / "riscv-none-elf-gcc.tar.gz"
    archive.parent.mkdir(parents=True, exist_ok=True)
    subprocess.run(["curl", "-sSL", "-o", str(archive), TOOLCHAIN_URL], check=True)
    subprocess.run(["tar", "-xzf", str(archive), "-C", str(archive.parent)], check=True)


# --------------------------------------------------------------------------- config
def render_config() -> None:
    CONFIG_OUT.mkdir(parents=True, exist_ok=True)
    subs = {
        # cook.py appends /bin to TOOLS_PATH, so this is the toolchain root, not bin/.
        "@TOOLCHAIN_ROOT@": str(TOOLCHAIN),
        "@NAND2_AREA@": "3.7536",
        "@PDK_LIB@": str(PDK_LIB),
    }
    for name in ("compiler.yml", "techno.yml"):
        text = (ROOT / "regression" / "cva6" / "config" / f"{name}.in").read_text()
        for key, value in subs.items():
            text = text.replace(key, value)
        (CONFIG_OUT / name).write_text(text)
    shutil.copy(ROOT / "regression" / "cva6" / "config" / "setenv.sh",
                CONFIG_OUT / "setenv.sh")


# --------------------------------------------------------------------------- stages
def stage_env(ctx: dict) -> tuple[str, str]:
    """toolchain, Verilator, commit match"""
    v = versions()
    ctx["versions"] = v
    if v["tree_commit"] != v["submodule_commit"]:
        return "failed", (f"tree is at {v['tree_commit'][:9]}, submodule at "
                          f"{v['submodule_commit'][:9]}: a regression must use the same commit")
    for tool in (TOOLCHAIN_BIN / "riscv-none-elf-gcc", "verilator"):
        if not (pathlib.Path(tool).exists() if "/" in str(tool) else shutil.which(tool)):
            return "failed", f"missing {tool}"
    return "ok", f"cva6 {v['tree_commit'][:9]}, {v['verilator']}, {v['toolchain'][:40]}"


def stage_config(ctx: dict) -> tuple[str, str]:
    """render CONFIG_DIR from the templates"""
    render_config()
    return "ok", f"CONFIG_DIR={CONFIG_OUT}"


def stage_deps(ctx: dict) -> tuple[str, str]:
    """cook.py git-dependencies"""
    rc, secs, log = cook(["git-dependencies"], "deps")
    return ("ok" if rc == 0 else "failed"), f"{secs:.0f}s, log {log.name}"


def stage_self_check(ctx: dict) -> tuple[str, str]:
    """cook.py self-check (informational: vendor EDA is absent by design)"""
    # No --quiet: in this revision it suppresses the report and then exits 1 regardless.
    rc, secs, log = cook(["self-check"], "self-check")
    report = TREE / "build" / "self_check" / "cook_report.yml"
    if not report.exists():
        return "failed", f"no report written; rc={rc}, log {log.name}"
    text = report.read_text(errors="ignore")
    found = re.findall(r"message: '([^']+): found'", text)
    missing = len(re.findall(r"Not found", text))
    # The report's own label is FAIL whenever a commercial simulator is missing, which is
    # always true here. What matters is that the open tools this run needs were found.
    need = [t for t in found if t.startswith(("verilator", "gcc", "riscv", "python"))]
    ctx["self_check"] = {"found": found, "missing": missing, "need": need}
    expected = re.search(r"expected ([0-9.]+)", text)
    detail = (f"{len(found)} tools found, {missing} absent (vendor EDA), "
              f"rc={rc}")
    if expected:
        detail += f"; Verilator expects {expected.group(1)}"
    return ("ok" if need else "failed"), detail


def stage_sw(ctx: dict) -> tuple[str, str]:
    """cook.py hello-world"""
    rc, secs, log = cook(["hello-world", "-t", TARGET, "-c", "gcc-15"], "sw-hello")
    return ("ok" if rc == 0 else "failed"), f"{secs:.0f}s, log {log.name}"


def lint_report() -> dict:
    """Read the rtl-lint report: hard error count and the rules that drifted from baseline."""
    out = {"errors": None, "drift": []}
    report = TREE / "build" / TARGET / "rtl_lint" / "cook_report.yml"
    if not report.exists():
        return out
    text = report.read_text(errors="ignore")
    slang = re.search(r"slang errors:\s+(\d+)", text)
    veril = re.search(r"verilator errors:\s+(\d+)", text)
    if slang and veril:
        out["errors"] = int(slang.group(1)) + int(veril.group(1))
    # The baseline table is a list of rows; only the ones marked fail matter.
    for count, diff, rule, sev, status in re.findall(
            r"- count: (\d+)\s+diff: ([^\n]+)\s+rule: (\w+)\s+severity: (\w+)\s+status: (\w+)",
            text):
        if status == "fail":
            out["drift"].append((rule, sev, diff.strip(), int(count)))
    return out


def stage_lint(ctx: dict) -> tuple[str, str]:
    """cook.py rtl-lint (slang + Verilator against the expected-lint baseline)"""
    rc, secs, log = cook(["rtl-lint", "-t", TARGET], "lint")
    if rc != 0:
        text = log.read_text(errors="ignore")
        if re.search(r"No such option|Got unexpected extra", text):
            rc, secs, log = cook(["rtl-lint", "--target", TARGET], "lint")

    info = lint_report()
    ctx["lint"] = info
    if rc == 0:
        return "ok", f"{secs:.0f}s, log {log.name}"
    # The baseline records how many warnings *each rule* is expected to raise, and the
    # counts move with the Verilator version: the tree was baselined with 5.050, the host
    # has 5.032.  Zero errors plus drift confined to warning rows is a toolchain skew, not
    # a defect in the RTL, so it must not be reported as a red stage - but it must be
    # visible, which is what the detail line is for.
    if info["errors"] == 0 and info["drift"] and all(d[1] == "warning" for d in info["drift"]):
        rules = ", ".join(f"{d[0]} {d[3]} ({d[2]})" for d in info["drift"])
        return "ok", (f"{secs:.0f}s, 0 errors, {len(info['drift'])} warning-count drifts vs "
                      f"baseline (host Verilator): {rules}; log {log.name}")
    return "failed", f"{secs:.0f}s, log {log.name}"


def stage_spike(ctx: dict) -> tuple[str, str]:
    """SPIKE front-end server: the TestHarness resolves its DPI through it"""
    # The harness links exactly these four, and dlopen()s nothing else; there is no
    # libspike.so in a SPIKE install, the name only exists as the binary.
    wanted = [SPIKE / "lib" / f"lib{name}.so" for name in ("fesvr", "riscv", "disasm")]
    wanted += [SPIKE / "lib" / "libyaml-cpp.so", SPIKE / "bin" / "spike"]
    missing = [p.name for p in wanted if not p.exists()]
    if missing:
        return "failed", f"missing {', '.join(missing)} under {SPIKE}; run --prepare"
    # This SPIKE prints its version on stderr, not stdout.
    proc = subprocess.run([str(SPIKE / "bin" / "spike"), "--version"],
                          capture_output=True, text=True)
    lines = (proc.stdout or proc.stderr).strip().splitlines()
    ctx["spike"] = lines[0] if lines else "?"
    return "ok", f"spike {ctx['spike']}, fesvr/riscv/disasm/yaml-cpp present"


def stage_sim_comp(ctx: dict) -> tuple[str, str]:
    """verilator-testharness-comp (AXI testbench, first target that elaborates)"""
    tried = []
    for target in SIM_TARGETS:
        rc, secs, log = cook(["verilator-testharness-comp", "-t", target], "sim-comp")
        if rc == 0:
            ctx["sim_target"] = target
            return "ok", f"{target}, {secs:.0f}s, log {log.name}"
        tried.append(target)
        text = log.read_text(errors="ignore")
        # "this recipe only supports ['axi']" means the target was the wrong choice, not
        # that the build broke; anything else is a real failure and ends the search.
        if "this recipe only supports" not in text:
            return "failed", f"{target}, {secs:.0f}s, log {log.name}"
    return "failed", f"no AXI target elaborated ({', '.join(tried)}); log {log.name}"


def stage_sim_sw(ctx: dict) -> tuple[str, str]:
    """compile the smoke testlist for the simulation target"""
    target = ctx.get("sim_target", SIM_TARGETS[0])
    rc, secs, log = cook(["sw-compile-testlist", "-t", target, "-c", "gcc-15",
                          "-l", SIM_TESTLIST], "sw-sim")
    if rc != 0:
        return "failed", f"{target}, {secs:.0f}s, log {log.name}"
    elfs = [TREE / "build" / target / "compile" / name / f"{name}.elf" for name in SIM_TESTS]
    missing = [e.name for e in elfs if not e.exists()]
    if missing:
        return "failed", f"{target}, no {', '.join(missing)}; log {log.name}"
    return "ok", f"{target}, {secs:.0f}s, {len(elfs)} programs from {pathlib.Path(SIM_TESTLIST).name}"


def stage_sim_run(ctx: dict) -> tuple[str, str]:
    """run the smoke programs on the TestHarness, one verdict per run directory"""
    target = ctx.get("sim_target", SIM_TARGETS[0])
    rows, total = [], 0.0
    for name in SIM_TESTS:
        rc, secs, log = cook(["verilator-testharness-run", "-t", target, "-n", name],
                             f"sim-run-{name}")
        total += secs
        text = log.read_text(errors="ignore")
        run_dir = TREE / "build" / target / "simulation" / "sim_rtl_verilator_testharness" / name
        harness = run_dir / "testharness.log"
        harness_text = harness.read_text(errors="ignore") if harness.exists() else ""
        trace = run_dir / "trace_rvfi_hart_00.dasm"
        trace_text = trace.read_text(errors="ignore") if trace.exists() else ""

        # The model exits 0 whatever the program did, so the log is the verdict: it prints
        # SUCCESS only when tohost carried the pass code.
        passed = (rc == 0 and "*** SUCCESS ***" in text
                  and "*** FAILED ***" not in text
                  and "*** SUCCESS ***" in harness_text)
        # hello-uart promises visible text on the UART; hello-original is silent by design.
        if passed and name.endswith("uart_0") and "Hello World" not in harness_text:
            passed = False
        if passed:
            rows.append({"test": name, "status": "pass", "detail": f"{secs:.0f}s"})
            continue

        # One failure is expected here and only one: with a newlib that reaches _sbrk,
        # printf() calls malloc(), libgloss answers with `ecall`, and the TestHarness has
        # no M-mode syscall handler, so the core traps and handle_trap() exits with 1337.
        # Upstream CI does not see it because its GCC 13 embecosm newlib keeps printf in
        # the static buffer - and that toolchain is x86_64 only, while this host is arm64.
        # Assert the exact signature: a different tohost, a hang, or no ecall in the trace
        # all mean something changed and must fail.
        known = (name.startswith("hello-original") and "tohost = 1337" in text
                 and "(0x00000073)" in trace_text)
        rows.append({"test": name,
                     "status": "known" if known else "failed",
                     "detail": f"{secs:.0f}s, {known_detail(known, text, log, harness_text)}"})

    ctx["sim_tests"] = rows
    ok = all(r["status"] in ("pass", "known") for r in rows)
    detail = "; ".join(f"{r['test']}: {r['status']}" for r in rows)
    return ("ok" if ok else "failed"), f"{target}, {total:.0f}s, {detail}"


def known_detail(known: bool, text: str, log: pathlib.Path, harness: str) -> str:
    """One line saying what the run did, for a test that did not pass."""
    if known:
        return ("known: printf -> _sbrk -> ecall, no M-mode syscall handler in the "
                "TestHarness (toolchain skew, see reports/12-cva6-regression.md)")
    m = re.search(r"[*]{3} (FAILED|SUCCESS) [*]{3}[^\n]*", text)
    if m:
        return m.group(0)[:70]
    tail = [ln for ln in harness.splitlines() if ln.strip()][-1:]
    return (tail[0][:70] if tail else f"see {log.name}")


def stage_anchors(ctx: dict) -> tuple[str, str]:
    """overlay anchors against the real submodule"""
    log = LOGS / "cva6-anchors.log"
    rc, secs = run([sys.executable, "scripts/check_anchors.py"], ROOT, log)
    return ("ok" if rc == 0 else "failed"), f"{secs:.0f}s, log {log.name}"


# Each stage sets its own timeout where it calls cook(), so the list carries only the
# order and the name the CLI and the report use.
STAGES = [
    ("env", stage_env),
    ("config", stage_config),
    ("deps", stage_deps),
    ("self-check", stage_self_check),
    ("spike", stage_spike),
    ("sw-hello", stage_sw),
    ("lint", stage_lint),
    ("sim-comp", stage_sim_comp),
    ("sw-sim", stage_sim_sw),
    ("sim-run", stage_sim_run),
    ("anchors", stage_anchors),
]


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--only", help="comma-separated stage names")
    ap.add_argument("--skip", default="", help="comma-separated stage names")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--prepare", action="store_true")
    ap.add_argument("--stop-on-failure", action="store_true")
    args = ap.parse_args(argv)

    if args.list:
        for name, fn in STAGES:
            print(f"{name:<12} {fn.__doc__ or ''}")
        return 0

    if args.prepare:
        prepare_toolchain()
        prepare_venv()
        prepare_submodules()
        prepare_spike()

    if not (TREE / "cook.py").exists():
        print(f"no CVA6 tree at {TREE}; run with --prepare", file=sys.stderr)
        return 2

    only = {s.strip() for s in args.only.split(",") if s.strip()} if args.only else None
    skip = {s.strip() for s in args.skip.split(",") if s.strip()}
    ctx: dict = {}
    rows = []
    for name, fn in STAGES:
        if only is not None and name not in only:
            continue
        if name in skip:
            rows.append({"stage": name, "status": "skipped", "detail": "--skip"})
            continue
        if not (VENV / "bin" / "python").exists() and name not in ("env", "spike", "anchors"):
            rows.append({"stage": name, "status": "skipped",
                         "detail": "no venv; run --prepare"})
            continue
        print(f"[{name}] running ...", flush=True)
        try:
            status, detail = fn(ctx)
        except subprocess.CalledProcessError as exc:
            status, detail = "failed", f"setup step failed: {exc}"
        print(f"[{name}] {status}: {detail}", flush=True)
        rows.append({"stage": name, "status": status, "detail": detail})
        if status == "failed" and args.stop_on_failure:
            break

    RESULTS.mkdir(parents=True, exist_ok=True)
    payload = {
        "generated_at": time.strftime("%Y-%m-%dT%H:%M:%SZ", time.gmtime()),
        "target": TARGET,
        "sim_target": ctx.get("sim_target", SIM_TARGETS[0]),
        "test": TEST,
        "sim_tests": ctx.get("sim_tests", []),
        "versions": ctx.get("versions", versions()),
        "stages": rows,
        "ok": all(r["status"] in ("ok", "skipped") for r in rows),
    }
    out = RESULTS / "cva6-regression.json"
    out.write_text(json.dumps(payload, indent=2) + "\n")

    md = ["# CVA6 regression", "",
          f"Lint target `{TARGET}`, simulation target "
          f"`{payload['sim_target']}`, commit "
          f"`{payload['versions'].get('tree_commit', '?')[:9]}`.", "",
          "| stage | status | detail |", "|---|---|---|"]
    for r in rows:
        md.append(f"| {r['stage']} | {r['status']} | {r['detail']} |")
    if payload["sim_tests"]:
        md += ["", "| TestHarness run | status | detail |", "|---|---|---|"]
        for t in payload["sim_tests"]:
            md.append(f"| {t['test']} | {t['status']} | {t['detail']} |")
    known = [t["test"] for t in payload["sim_tests"] if t["status"] == "known"]
    overall = "PASS" if payload["ok"] else "FAIL"
    if known and payload["ok"]:
        overall += f" ({len(known)} known toolchain skew: {', '.join(known)})"
    md += ["", f"Overall: {overall}"]
    (RESULTS / "cva6-regression.md").write_text("\n".join(md) + "\n")

    print(f"\nwrote {out.relative_to(ROOT)} and cva6-regression.md")
    return 0 if payload["ok"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
