#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Out-of-context Quartus Pro 26.3 fit runner for the FES PowerPC 603e core.

Adapted from FES sources/misteross/boards/de25nano/x87/build.py. Runs
quartus_syn -> quartus_fit -> quartus_sta -> timing.tcl (no assembler) with
every data/control port marked VIRTUAL_PIN ON and registered once inside
ppc603e_ooc_top. Always invoke under scripts/quartus_jobs.py run --edition pro.
"""
from __future__ import annotations

import argparse
from datetime import datetime, timezone
import hashlib
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import time

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[3]
RTL_DIR = REPO / "cores" / "fes-model3" / "rtl" / "ppc603e"
PROJECT = "fes_ppc603e_ooc"
TOP = "ppc603e_ooc_top"
DEVICE = "A5EB013BB23BE4SCS"
FAMILY = "Agilex 5"
EXPECTED_VERSION = "Version 26.3.0 Build 114"
EXPECTED_QUARTUS_SH_SHA256 = "06c1bd805bc078d9636015c472e09a054160c405f3f06b7c555e7a4b6f7d3f14"
TIMEOUT_SECONDS = 90 * 60
MIN_FREE_BYTES = 30 * 1024 ** 3


class FitError(RuntimeError):
    pass


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def now_iso() -> str:
    return datetime.now(timezone.utc).astimezone().isoformat()


def require_disk(path: Path) -> None:
    p = path
    while not p.exists():
        p = p.parent
    free = shutil.disk_usage(p).free
    if free < MIN_FREE_BYTES:
        raise FitError(f"refusing fit with {free / 1024**3:.1f} GiB free; need >= 30 GiB")


def git_info(diagnostic: bool) -> tuple[str, bool]:
    head = subprocess.check_output(["git", "-C", str(REPO), "rev-parse", "HEAD"], text=True).strip()
    porcelain = subprocess.check_output(["git", "-C", str(REPO), "status", "--porcelain"], text=True).strip()
    dirty = bool(porcelain)
    if dirty and not diagnostic:
        raise FitError("working tree is dirty; commit changes or pass --diagnostic")
    return head, dirty


def verify_quartus(quartus_root: Path) -> tuple[Path, str, str, str]:
    qbin = quartus_root / "quartus" / "bin" / "quartus_sh"
    qlin = quartus_root / "quartus" / "linux64" / "quartus_sh"
    if not qbin.is_file():
        raise FitError(f"missing {qbin}")
    bin_sha = sha256_file(qbin)
    if bin_sha != EXPECTED_QUARTUS_SH_SHA256:
        raise FitError(f"{qbin} sha256 mismatch: {bin_sha} != {EXPECTED_QUARTUS_SH_SHA256}")
    lin_sha = sha256_file(qlin) if qlin.is_file() else ""
    out = subprocess.check_output([str(qbin), "--version"], text=True, stderr=subprocess.STDOUT)
    if EXPECTED_VERSION not in out:
        raise FitError(f"unexpected Quartus version:\n{out}")
    ver_line = next((ln.strip() for ln in out.splitlines() if "Version " in ln), out.strip())
    return qbin, ver_line, bin_sha, lin_sha


def collect_rtl() -> list[Path]:
    files = sorted(RTL_DIR.glob("*.sv"))
    ordered: list[Path] = []
    # Package files must precede their consumers in Quartus Pro.
    for pkg_name in ("ppc603e_fp_cvt.sv", "ppc603e_pkg.sv", "ppc603e_mmu.sv"):
        p = RTL_DIR / pkg_name
        if p in files:
            files.remove(p)
            ordered.append(p)
    if not ordered:
        raise FitError("missing package files in RTL dir")
    ordered.extend(files)
    return ordered


def wrapper_ports(wrapper_text: str) -> list[str]:
    """Return every port name except clk from ppc603e_ooc_top."""
    # Extract module header up to closing ");"
    m = re.search(r"module\s+ppc603e_ooc_top\b.*?\((.*?)\)\s*;", wrapper_text, re.S)
    if not m:
        raise FitError("cannot parse ports from ppc603e_ooc_top.sv")
    ports: list[str] = []
    for raw in m.group(1).splitlines():
        line = re.sub(r"//.*", "", raw).strip().rstrip(",")
        if not line:
            continue
        pm = re.match(r"(?:input|output)\s+(?:logic\s+)?(\[[^\]]+\]\s+)?(\w+)$", line)
        if pm:
            is_bus, name = bool(pm.group(1)), pm.group(2)
            if name == "clk":
                continue
            ports.append(f"{name}[*]" if is_bus else name)
    if not ports:
        raise FitError("parsed zero virtual ports from ppc603e_ooc_top.sv")
    return ports


def prepare(output: Path, period_ns: float, clock_hz: int, rtl_files: list[Path],
            head: str, dirty: bool, diagnostic: bool) -> list[str]:
    output.mkdir(parents=True, exist_ok=True)
    project = output / "project"
    if project.exists():
        raise FitError(f"{project} already exists")
    project.mkdir()

    sv_names: list[str] = []
    src_sha: dict[str, str] = {}
    for src in rtl_files:
        dst = project / src.name
        shutil.copy2(src, dst)
        sv_names.append(src.name)
        src_sha[src.name] = sha256_file(dst)

    wrapper_src = HERE / "ppc603e_ooc_top.sv"
    shutil.copy2(wrapper_src, project / wrapper_src.name)
    sv_names.append(wrapper_src.name)
    src_sha[wrapper_src.name] = sha256_file(project / wrapper_src.name)

    timing_src = HERE / "timing.tcl"
    shutil.copy2(timing_src, project / timing_src.name)

    vports = wrapper_ports(wrapper_src.read_text())

    (project / "clocks.sdc").write_text(
        "# Out-of-context virtual-pin fit only; no board I/O timing established.\n"
        f"create_clock -name ppc_clock -period {period_ns:.3f} [get_ports clk]\n"
        "derive_clock_uncertainty\n"
        "set data_inputs [remove_from_collection [all_inputs] [get_ports clk]]\n"
        "set_input_delay -clock ppc_clock -max 0.000 $data_inputs\n"
        "set_input_delay -clock ppc_clock -min 0.000 $data_inputs\n"
        "set_output_delay -clock ppc_clock -max 0.000 [all_outputs]\n"
        "set_output_delay -clock ppc_clock -min 0.000 [all_outputs]\n"
    )
    (project / f"{PROJECT}.qpf").write_text(
        f'QUARTUS_VERSION = "26.3"\nPROJECT_REVISION = "{PROJECT}"\n'
    )
    assignments = (
        ("FAMILY", f'"{FAMILY}"'),
        ("DEVICE", DEVICE),
        ("TOP_LEVEL_ENTITY", TOP),
        ("PROJECT_OUTPUT_DIRECTORY", "output_files"),
        ("LAST_QUARTUS_VERSION", '"26.3.0 Pro Edition"'),
        ("NUM_PARALLEL_PROCESSORS", "4"),
        ("SEED", "1"),
        ("SDC_FILE", "clocks.sdc"),
    )
    qsf = "# Out-of-context virtual-pin fit; never assemble or program.\n"
    qsf += "".join(f"set_global_assignment -name {k} {v}\n" for k, v in assignments)
    qsf += "".join(f"set_global_assignment -name SYSTEMVERILOG_FILE {n}\n" for n in sv_names)
    qsf += "".join(f"set_instance_assignment -name VIRTUAL_PIN ON -to {{{p}}}\n" for p in vports)
    qsf += 'set_instance_assignment -name IO_STANDARD "1.1-V" -to clk\n'
    (project / f"{PROJECT}.qsf").write_text(qsf)

    (output / "inputs.json").write_text(json.dumps({
        "head": head, "dirty": dirty, "diagnostic": diagnostic,
        "device": DEVICE, "family": FAMILY, "top": TOP,
        "clock_hz": clock_hz, "period_ns": period_ns,
        "rtl_files": sv_names, "virtual_ports": vports,
        "source_sha256": src_sha,
    }, indent=2, sort_keys=True) + "\n")
    return sv_names


def run_step(command: list[str], output: Path, label: str, deadline: float) -> None:
    log_path = output / f"{label}.log"
    print(f"ppc603e fit: {label} started ({log_path})", flush=True)
    with log_path.open("w") as log:
        proc = subprocess.Popen(command, cwd=output / "project", stdout=log,
                                stderr=subprocess.STDOUT, start_new_session=True)
        try:
            while True:
                try:
                    rc = proc.wait(timeout=min(30, max(0.01, deadline - time.monotonic())))
                    break
                except subprocess.TimeoutExpired:
                    if time.monotonic() >= deadline:
                        raise FitError(f"timeout expired during {label}")
                    print(f"ppc603e fit heartbeat: {label} pid={proc.pid} "
                          f"remain={int(deadline - time.monotonic())}s", flush=True)
        except BaseException:
            os.killpg(proc.pid, signal.SIGTERM)
            try:
                proc.wait(timeout=10)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait()
            raise
    if rc != 0:
        raise FitError(f"{label} failed (rc={rc}); see {log_path}")


def parse_summary_resources(text: str) -> dict:
    labels = {
        "alms": ("Logic utilization (ALMs needed / total ALMs on device)",
                 "Logic utilization (in ALMs)"),
        "registers": ("Dedicated logic registers", "Total registers", "Total dedicated logic registers"),
        "dsp_blocks": ("DSP Blocks Needed [=A+B+C-D]", "Total DSP Blocks", "DSP blocks"),
        "m20k_blocks": ("M20K blocks", "M20K Blocks", "Total M20K Blocks"),
        "block_memory_bits": ("Total block memory bits",),
    }
    res: dict = {}
    for key, names in labels.items():
        for name in names:
            m = re.search(rf"^;\s*{re.escape(name)}\s*;\s*([\d,]+(?:\.\d+)?)"
                          r"(?:\s*/\s*([\d,]+(?:\.\d+)?))?", text, re.M)
            if m:
                entry = {"used": float(m.group(1).replace(",", ""))}
                if m.group(2):
                    entry["available"] = float(m.group(2).replace(",", ""))
                res[key] = entry
                break
    return res


def parse_entity_row(text: str, entity_instance: str) -> dict | None:
    """Extract a row from Fitter Resource Utilization by Entity."""
    idx = text.find("; Fitter Resource Utilization by Entity")
    if idx < 0:
        return None
    section = text[idx:]
    lines = section.splitlines()
    headers: list[str] = []
    for i, ln in enumerate(lines):
        if ln.startswith("; Compilation Hierarchy Node"):
            headers = [c.strip() for c in ln.strip().strip(";").split(";")]
            data_start = i + 2
            break
    else:
        return None

    def num(s: str) -> float:
        m = re.match(r"([\d,]+(?:\.\d+)?)", s.strip())
        return float(m.group(1).replace(",", "")) if m else 0.0

    for ln in lines[data_start:]:
        if ln.startswith("+---") or not ln.startswith(";"):
            if headers and ln.startswith("+---") and "data_seen" in locals():
                break
            continue
        data_seen = True
        cols = [c.strip() for c in ln.strip().strip(";").split(";")]
        if len(cols) != len(headers):
            continue
        row = dict(zip(headers, cols))
        node = row.get("Compilation Hierarchy Node", "")
        full = row.get("Full Hierarchy Name", "")
        if re.search(rf":{re.escape(entity_instance)}\|\s*$", node) or full.endswith(f"|{entity_instance}") or full == entity_instance:
            return {
                "node": node,
                "entity": row.get("Entity Name", ""),
                "alms": num(row.get("ALMs needed [=A-B+C]", "0")),
                "aluts": num(row.get("Combinational ALUTs", "0")),
                "registers": num(row.get("Dedicated Logic Registers", "0")),
                "block_memory_bits": num(row.get("Block Memory Bits", "0")),
                "m20k_blocks": num(row.get("M20Ks", "0")),
                "dsp_blocks": num(row.get("DSP Blocks needed [=A-B]", "0")),
            }
    return None


def summarize_timing(timing: dict) -> dict:
    worst_setup = None
    worst_hold = None
    worst_pulse = None
    min_fmax = None
    for c in timing.get("corners", []):
        a = c.get("analyses", {})
        s = a.get("setup", {}).get("worst_slack_ns")
        if s is not None:
            worst_setup = s if worst_setup is None else min(worst_setup, s)
        h = a.get("hold", {}).get("worst_slack_ns")
        if h is not None:
            worst_hold = h if worst_hold is None else min(worst_hold, h)
        p = a.get("minimum_pulse_width", {}).get("worst_slack_ns")
        if p is not None:
            worst_pulse = p if worst_pulse is None else min(worst_pulse, p)
    for f in timing.get("fmax", []):
        v = f.get("restricted_fmax_mhz") or f.get("fmax_mhz")
        if v is not None:
            min_fmax = v if min_fmax is None else min(min_fmax, v)
    return {
        "worst_setup_slack_ns": worst_setup,
        "worst_hold_slack_ns": worst_hold,
        "worst_min_pulse_slack_ns": worst_pulse,
        "min_restricted_fmax_mhz": min_fmax,
    }


def copy_reports(output: Path) -> None:
    of = output / "project" / "output_files"
    if not of.is_dir():
        return
    rep_dir = output / "reports"
    rep_dir.mkdir(exist_ok=True)
    for ext in ("*.rpt", "*.summary"):
        for f in of.glob(ext):
            shutil.copy2(f, rep_dir / f.name)


def main() -> int:
    ap = argparse.ArgumentParser(description="OOC Quartus Pro 26.3 fit for ppc603e")
    ap.add_argument("--quartus-root", required=True, type=Path)
    ap.add_argument("--clock-mhz", required=True, type=float)
    ap.add_argument("--out", required=True, type=Path)
    ap.add_argument("--diagnostic", action="store_true")
    args = ap.parse_args()

    started_at = now_iso()
    output = args.out.resolve()
    require_disk(output)
    head, dirty = git_info(args.diagnostic)
    qbin, ver_line, bin_sha, lin_sha = verify_quartus(args.quartus_root.resolve())

    clock_hz = int(round(args.clock_mhz * 1_000_000))
    period_ns = 1000.0 / args.clock_mhz
    rtl_files = collect_rtl()
    prepare(output, period_ns, clock_hz, rtl_files, head, dirty, args.diagnostic)

    tools = {n: qbin.with_name(n) for n in ("quartus_syn", "quartus_fit", "quartus_sta")}
    deadline = time.monotonic() + TIMEOUT_SECONDS
    result: dict = {
        "repo": "fes-system/fes-model3",
        "head": head,
        "dirty": dirty,
        "diagnostic": args.diagnostic,
        "started_at": started_at,
        "finished_at": None,
        "quartus_version": ver_line,
        "quartus_sh_bin_sha256": bin_sha,
        "quartus_sh_linux64_sha256": lin_sha,
        "device": DEVICE,
        "family": FAMILY,
        "top": TOP,
        "clock_mhz": args.clock_mhz,
        "clock_hz": clock_hz,
        "period_ns": round(period_ns, 6),
        "status": "fail",
        "error": None,
    }
    try:
        for label, cmd in (
            ("synthesis", [str(tools["quartus_syn"]), PROJECT]),
            ("fit", [str(tools["quartus_fit"]), PROJECT]),
            ("sta", [str(tools["quartus_sta"]), "--multicorner", PROJECT]),
            ("timing-gate", [str(tools["quartus_sta"]), "-t", "timing.tcl",
                             str(output), f"{period_ns:.3f}", str(clock_hz)]),
        ):
            require_disk(output)
            run_step(cmd, output, label, deadline)

        copy_reports(output)
        fit_rpt = output / "project" / "output_files" / f"{PROJECT}.fit.rpt"
        fit_text = fit_rpt.read_text(errors="replace")
        result["resources_top"] = parse_summary_resources(fit_text)
        result["resources_u_cpu"] = parse_entity_row(fit_text, "u_cpu")
        timing = json.loads((output / "timing.json").read_text())
        result["timing"] = timing
        result["timing_summary"] = summarize_timing(timing)

        sta_rpt = output / "project" / "output_files" / f"{PROJECT}.sta.rpt"
        sta_text = sta_rpt.read_text(errors="replace")
        unc = re.findall(r"^;\s*(Illegal Clocks|Unconstrained Clocks)\s*;\s*(\d+)\s*;\s*(\d+)\s*;",
                         sta_text, re.M)
        unconstrained_ok = (
            {r[0] for r in unc} == {"Illegal Clocks", "Unconstrained Clocks"}
            and all(int(s) == 0 and int(h) == 0 for _, s, h in unc)
        )
        result["clock_coverage_ok"] = unconstrained_ok
        result["status"] = "pass" if (timing.get("status") == "pass" and unconstrained_ok) else "fail"
    except BaseException as exc:
        result["error"] = str(exc)
        copy_reports(output)
        fit_rpt = output / "project" / "output_files" / f"{PROJECT}.fit.rpt"
        if fit_rpt.is_file():
            txt = fit_rpt.read_text(errors="replace")
            result["resources_top"] = parse_summary_resources(txt)
            result["resources_u_cpu"] = parse_entity_row(txt, "u_cpu")
        result["finished_at"] = now_iso()
        (output / "fit-result.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
        print(f"FIT_ERROR: {exc}", file=sys.stderr)
        return 1

    result["finished_at"] = now_iso()
    (output / "fit-result.json").write_text(json.dumps(result, indent=2, sort_keys=True) + "\n")
    print(json.dumps({
        "status": result["status"],
        "clock_mhz": result["clock_mhz"],
        "resources_u_cpu": result["resources_u_cpu"],
        "timing_summary": result["timing_summary"],
    }, indent=2))
    return 0 if result["status"] == "pass" else 2


if __name__ == "__main__":
    raise SystemExit(main())
