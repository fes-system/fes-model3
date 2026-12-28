#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Generate and compile the full-chip DE25-Nano Model 3 Step 1.0 Quartus Pro 26.3 project."""
from argparse import ArgumentParser
import hashlib
import os
from pathlib import Path
import re
import shutil
import subprocess
import xml.etree.ElementTree as ET
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
CORE_DIR = HERE.parents[1]
RTL_DIR = CORE_DIR / "rtl"

PROJECT = "de25nano_model3"
DEVICE = "A5EB013BB23BE4SCS"
VENDOR_PREFIX = "Demonstration/FPGA/RTL_LPDDR4_AXI4_Test/"
VENDOR_FILES = (
    "EMIF_Qsys.qsys",
    "golden_top.v",
    "axil_driver_calibration.sv",
    *(f"ip/EMIF_Qsys/{n}.ip" for n in (
        "EMIF_Qsys_clock_bridge_0",
        "EMIF_Qsys_emif_io96b_lpddr4_0",
        "EMIF_Qsys_emif_ddr4a_0",
        "EMIF_Qsys_iopll_0",
        "EMIF_Qsys_reset_in",
    )),
)
EXPECTED_VENDOR_SHA256 = "f79f0eff3b0f9d042fdb61ddcf43efec77b0ebc13248eea100b94e47a1189b66"

PPC_SRCS = (
    "ppc603e_fp_cvt.sv", "ppc603e_pkg.sv", "ppc603e_mmu.sv", "ppc603e_sdpram.sv",
    "ppc603e_regfile.sv", "ppc603e_fpr.sv", "ppc603e_fp_mul.sv", "ppc603e_fp_div.sv",
    "ppc603e_fp_rsqrte.sv", "ppc603e_fpu.sv", "ppc603e_icache.sv", "ppc603e_dcache.sv",
    "ppc603e_alu.sv", "ppc603e_rotate.sv", "ppc603e_muldiv.sv", "ppc603e_decode.sv",
    "ppc603e_spr.sv", "ppc603e_except.sv", "ppc603e_lsu.sv", "ppc603e.sv",
)
R3D_SRCS = (
    "r3d_pkg.sv", "r3d_sdpram.sv", "r3d_fp32.sv", "r3d_fp32_mul_pipe.sv", "r3d_fast_rcp.sv", "r3d_tex_upload.sv",
    "r3d_tex_cache.sv", "r3d_tex_sample.sv", "r3d_geom.sv", "r3d_raster.sv", "r3d_top.sv",
)
PERIPH_SRCS = (
    "m3_sdpram.sv", "m3_tilegen.sv", "m3_53c810.sv", "m3_mpc105.sv",
    "m3_jtag.sv", "m3_io_5649.sv", "m3_rtc_72421.sv", "m3_usart_8251.sv",
    "m3_sys_regs.sv", "m3_periph_top.sv",
)
SYS_SRCS = ("m3_ppc_bridge.sv", "m3_r3d_host.sv", "m3_bus.sv", "model3_sys.sv")
DE25_SRCS = (
    "m3_bankb_axi.sv", "m3_fvc1_capture.sv",
    "m3_de25_loader.sv", "m3_de25_system.sv",
)


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def parse_ports(text: str) -> dict[str, tuple[str, str]]:
    header = text.split(");", 1)[0]
    decls = {}
    for m in re.finditer(r"^\s*(input|output|inout)\s+(?:logic|wire)?\s*(\[[^\]]+\])?\s*([^;/\n]+)", header, re.M):
        direction, width, names = m.groups()
        for name in names.strip().rstrip(",").split(","):
            name = name.strip()
            if name:
                decls[name] = (direction, width or "")
    return decls


def emif_b_ip(system_qsys: Path) -> Path:
    ns = {
        "a": "http://www.altera.com/XMLSchema/IPXact2014/extensions",
        "i": "http://www.accellera.org/XMLSchema/IPXACT/1685-2014",
    }
    tree = ET.parse(system_qsys)
    selected = [
        n for n in tree.findall(".//a:module", ns)
        if n.findtext("a:entity_info/i:library", namespaces=ns) == "emif_lpddr4b"
    ]
    if len(selected) != 1:
        raise ValueError("Expected exactly one emif_lpddr4b module in EMIF_Qsys.qsys")
    vals = selected[0].findall('.//i:parameter[@parameterId="logicalView"]/i:value', ns)
    if len(vals) != 1:
        raise ValueError("Unexpected logicalView in emif_lpddr4b module")
    p = Path(vals[0].text)
    if p.is_absolute() or ".." in p.parts:
        raise ValueError(f"Unsafe emif_lpddr4b IP path: {p}")
    return p


def patch_fabric_pll(data: bytes) -> bytes:
    """Retarget Terasic's 50 MHz -> 310/155 MHz IOPLL IP to 100/50 MHz."""
    data = data.replace(b"A5EB013BB23BE4SR1", DEVICE.encode())
    for old, new, expected in (
        (b"310000000", b"100000000", 3),
        (b"155000000", b"50000000", 3),
        (b"310.0", b"100.0", 1),
        (b"155.0", b"50.0", 1),
    ):
        cnt = data.count(old)
        if cnt != expected:
            raise ValueError(f"Expected {expected} occurrences of {old!r} in IOPLL IP, got {cnt}")
        data = data.replace(old, new)
    return data


def generate_top_sv(emif_ports: dict[str, tuple[str, str]], lpddr_map: dict[str, str]) -> str:
    prefix = "emif_lpddr4b_"
    axi_p = prefix + "s0_axi4_"
    lite_p = prefix + "s0_axi4lite_"

    lines = [
        "// SPDX-License-Identifier: GPL-3.0-or-later",
        f"module {PROJECT} (",
        "    input  wire         CLOCK0_50,",
        "    output wire [7:0]   LED,",
    ]
    for emif_name, pin_name in lpddr_map.items():
        d, w = emif_ports[emif_name]
        wstr = f" {w}" if w else ""
        lines.append(f"    {d:<6s} wire{wstr:<8s} {pin_name},")
    lines.extend([
        "    // Virtual-pin FVC1 capture interface (connected to fes_de25_hps_window_capture in M4b)",
        "    output wire [27:0]  cap_avm_address,",
        "    output wire [7:0]   cap_avm_burstcount,",
        "    output wire         cap_avm_write,",
        "    output wire [127:0] cap_avm_writedata,",
        "    output wire [15:0]  cap_avm_byteenable,",
        "    input  wire         cap_avm_waitrequest,",
        "    input  wire         beacon_valid,",
        "    input  wire [31:0]  beacon_word",
        ");",
        "",
        "    wire ninit_done;",
        "    agilex_reset_release configuration_reset (.ninit_done(ninit_done));",
        "",
        "    wire clk, clk_unused_50, pll_locked, fabric_reset_n, calibration_reset_n;",
        "    wire calibrated, controller_ready;",
        '    (* async_reg = "true" *) reg [1:0] calibration_sync;',
        '    (* async_reg = "true" *) reg [1:0] controller_sync;',
        "",
        "    always @(posedge clk) begin",
        "        if (!fabric_reset_n) begin",
        "            calibration_sync <= 2'b00;",
        "            controller_sync  <= 2'b00;",
        "        end else begin",
        "            calibration_sync <= {calibration_sync[0], calibrated};",
        "            controller_sync  <= {controller_sync[0], controller_ready};",
        "        end",
        "    end",
        "    wire memory_ready = calibration_sync[1] && controller_sync[1];",
        "",
        "    EMIF_Qsys_iopll_0 fabric_pll (",
        "        .refclk   (CLOCK0_50),",
        "        .rst      (ninit_done),",
        "        .outclk_0 (clk),",
        "        .outclk_1 (clk_unused_50),",
        "        .locked   (pll_locked)",
        "    );",
        "    fes_de25_top_reset fabric_reset (",
        "        .clk(clk), .ninit_done(ninit_done), .pll_locked(pll_locked), .reset_n(fabric_reset_n)",
        "    );",
        "    fes_de25_top_reset calibration_reset (",
        "        .clk(CLOCK0_50), .ninit_done(ninit_done), .pll_locked(1'b1), .reset_n(calibration_reset_n)",
        "    );",
        "",
        "    // JTAG-to-Avalon loader wires (32-bit byte-addressed master)",
        "    wire [31:0] ldr_jtag_address;",
        "    wire [3:0]  ldr_jtag_byteenable;",
        "    wire        ldr_jtag_read, ldr_jtag_write;",
        "    wire [31:0] ldr_jtag_writedata, ldr_jtag_readdata;",
        "    wire        ldr_jtag_waitrequest, ldr_jtag_readdatavalid;",
        "",
        "    // 256-bit AXI4 Bank B wires",
        "    wire [27:0]  axi_awaddr, axi_araddr;",
        "    wire [7:0]   axi_awlen, axi_arlen;",
        "    wire         axi_awvalid, axi_awready, axi_wlast, axi_wvalid, axi_wready;",
        "    wire [255:0] axi_wdata, axi_rdata;",
        "    wire [31:0]  axi_wstrb;",
        "    wire         axi_bvalid, axi_bready, axi_arvalid, axi_arready, axi_rlast, axi_rvalid, axi_rready;",
        "    wire [1:0]   axi_bresp, axi_rresp;",
        "",
        "    // Status wires",
        "    wire        running, axi_fault, cap_dropped_any, checkstop;",
        "    wire [31:0] cap_frame_count;",
        "    // Active-low DE25 LEDs",
        "    assign LED = ~{cap_frame_count[0], cap_dropped_any, checkstop, axi_fault,",
        "                   memory_ready, running, calibrated, pll_locked};",
        "",
        "    m3_de25_system u_model3 (",
        "        .clk                (clk),",
        "        .rst                (!fabric_reset_n),",
        "        .memory_ready       (memory_ready),",
        "        .memory_reset       (!controller_sync[1]),",
        "        .host_address       (ldr_jtag_address[28:0]),",
        "        .host_byteenable    (ldr_jtag_byteenable),",
        "        .host_read          (ldr_jtag_read),",
        "        .host_write         (ldr_jtag_write),",
        "        .host_writedata     (ldr_jtag_writedata),",
        "        .host_waitrequest   (ldr_jtag_waitrequest),",
        "        .host_readdatavalid (ldr_jtag_readdatavalid),",
        "        .host_readdata      (ldr_jtag_readdata),",
        "        .axi_awaddr         (axi_awaddr),",
        "        .axi_awlen          (axi_awlen),",
        "        .axi_awvalid        (axi_awvalid),",
        "        .axi_awready        (axi_awready),",
        "        .axi_wdata          (axi_wdata),",
        "        .axi_wstrb          (axi_wstrb),",
        "        .axi_wlast          (axi_wlast),",
        "        .axi_wvalid         (axi_wvalid),",
        "        .axi_wready         (axi_wready),",
        "        .axi_bvalid         (axi_bvalid),",
        "        .axi_bresp          (axi_bresp),",
        "        .axi_bready         (axi_bready),",
        "        .axi_araddr         (axi_araddr),",
        "        .axi_arlen          (axi_arlen),",
        "        .axi_arvalid        (axi_arvalid),",
        "        .axi_arready        (axi_arready),",
        "        .axi_rdata          (axi_rdata),",
        "        .axi_rresp          (axi_rresp),",
        "        .axi_rlast          (axi_rlast),",
        "        .axi_rvalid         (axi_rvalid),",
        "        .axi_rready         (axi_rready),",
        "        .cap_avm_address    (cap_avm_address),",
        "        .cap_avm_burstcount (cap_avm_burstcount),",
        "        .cap_avm_write      (cap_avm_write),",
        "        .cap_avm_writedata  (cap_avm_writedata),",
        "        .cap_avm_byteenable (cap_avm_byteenable),",
        "        .cap_avm_waitrequest(cap_avm_waitrequest),",
        "        .beacon_valid       (beacon_valid),",
        "        .beacon_word        (beacon_word),",
        "        .cap_rst            (1'b0),",
        "        .guest_hold         (1'b0),",
        "        .ext_sys_b0         (8'hFF),",
        "        .ext_sys_b1         (8'hFF),",
        "        .ext_p1             (8'hFF),",
        "        .ext_p2             (8'hFF),",
        "        .running            (running),",
        "        .axi_fault          (axi_fault),",
        "        .cap_frame_count    (cap_frame_count),",
        "        .cap_dropped_any    (cap_dropped_any),",
        "        .checkstop          (checkstop)",
        "    );",
        "",
    ])

    cal_conns = {
        "axil_driver_clk": "CLOCK0_50",
        "axil_driver_rst_n": "calibration_reset_n",
        "cal_done_rst_n": "calibrated",
    }
    emif_conns = {
        "fabric100_clk": "clk",
        "control50_clk": "CLOCK0_50",
        "reset_reset_n": "fabric_reset_n",
        lite_p + "reset_n_reset_n": "calibration_reset_n",
        axi_p + "ctrl_ready_reset_n": "controller_ready",
        **lpddr_map,
        "loader_address": "ldr_jtag_address",
        "loader_byteenable": "ldr_jtag_byteenable",
        "loader_read": "ldr_jtag_read",
        "loader_write": "ldr_jtag_write",
        "loader_writedata": "ldr_jtag_writedata",
        "loader_waitrequest": "ldr_jtag_waitrequest",
        "loader_readdatavalid": "ldr_jtag_readdatavalid",
        "loader_readdata": "ldr_jtag_readdata",
    }
    axi_map = {
        "awaddr": "{2'b00, axi_awaddr}", "awlen": "axi_awlen", "awvalid": "axi_awvalid", "awready": "axi_awready",
        "awsize": "3'd5", "awburst": "2'b01",
        "wdata": "axi_wdata", "wstrb": "axi_wstrb", "wlast": "axi_wlast", "wvalid": "axi_wvalid", "wready": "axi_wready",
        "bvalid": "axi_bvalid", "bresp": "axi_bresp", "bready": "axi_bready",
        "araddr": "{2'b00, axi_araddr}", "arlen": "axi_arlen", "arvalid": "axi_arvalid", "arready": "axi_arready",
        "arsize": "3'd5", "arburst": "2'b01",
        "rdata": "axi_rdata", "rresp": "axi_rresp", "rlast": "axi_rlast", "rvalid": "axi_rvalid", "rready": "axi_rready",
    }

    for name, (d, w) in emif_ports.items():
        if name in emif_conns:
            continue
        if name.startswith(axi_p):
            fld = name.removeprefix(axi_p)
            emif_conns[name] = axi_map.get(fld, "'0" if d == "input" else "")
        elif name.startswith(lite_p):
            fld = name.removeprefix(lite_p)
            if fld in ("clock_clk", "reset_n_reset_n"):
                continue
            sig = f"cal_{fld}"
            lines.append(f"    wire {w} {sig};" if w else f"    wire {sig};")
            emif_conns[name] = sig
            cal_conns["axil_driver_" + fld] = sig

    lines.append("")
    lines.append("    model3_emif_b u_emif (")
    emif_items = list(emif_conns.items())
    for i, (k, v) in enumerate(emif_items):
        comma = "," if i + 1 < len(emif_items) else ""
        lines.append(f"        .{k} ({v}){comma}")
    lines.append("    );")
    lines.append("")
    lines.append("    axil_driver_calibration #(.AXIL_DRIVER_ADDRESS_WIDTH(27)) u_cal (")
    cal_items = list(cal_conns.items())
    for i, (k, v) in enumerate(cal_items):
        comma = "," if i + 1 < len(cal_items) else ""
        lines.append(f"        .{k} ({v}){comma}")
    lines.append("    );")
    lines.append("endmodule")
    lines.append("")
    return "\n".join(lines)


def prepare(output: Path, vendor_archive: Path) -> None:
    actual_sha = sha256_file(vendor_archive)
    if actual_sha != EXPECTED_VENDOR_SHA256:
        raise ValueError(f"Vendor archive SHA-256 mismatch: got {actual_sha}, expected {EXPECTED_VENDOR_SHA256}")

    output.mkdir(parents=True, exist_ok=False)
    with ZipFile(vendor_archive) as zf:
        vendor_bytes = {
            name: zf.read(VENDOR_PREFIX + name)
            for name in (*VENDOR_FILES, "golden_top.qsf", "EMIF_Qsys/EMIF_Qsys_bb.v", "agilex_reset_release.ip")
        }

    for name in (*VENDOR_FILES, "agilex_reset_release.ip"):
        if name == "golden_top.v":
            continue
        dst = output / name
        dst.parent.mkdir(parents=True, exist_ok=True)
        data = vendor_bytes[name]
        if name == "ip/EMIF_Qsys/EMIF_Qsys_iopll_0.ip":
            data = patch_fabric_pll(data)
        elif name.endswith((".ip", ".qsys")):
            data = data.replace(b"A5EB013BB23BE4SR1", DEVICE.encode())
            if name == "ip/EMIF_Qsys/EMIF_Qsys_reset_in.ip":
                data = data.replace(b">310000000<", b">100000000<")
                data = data.replace(b"&gt;310000000&lt;", b"&gt;100000000&lt;")
        dst.write_bytes(data)

    emif_ports = parse_ports(vendor_bytes["EMIF_Qsys/EMIF_Qsys_bb.v"].decode())
    lpddr_map = dict(re.findall(
        r"\.(emif_lpddr4b_(?:mem|oct|ref_clk)\w*)\s*\(\s*(LPDDR4B_\w+)\s*\)",
        vendor_bytes["golden_top.v"].decode(),
    ))
    if len(lpddr_map) != 12:
        raise ValueError(f"Expected 12 LPDDR4B pins, got {len(lpddr_map)}")

    rtl_files = []
    for sub, names in (
        ("ppc603e", PPC_SRCS),
        ("real3d", R3D_SRCS),
        ("periph", PERIPH_SRCS),
        ("sys", SYS_SRCS),
        ("de25", DE25_SRCS),
    ):
        for n in names:
            shutil.copyfile(RTL_DIR / sub / n, output / n)
            rtl_files.append(n)

    shutil.copyfile(RTL_DIR / "real3d" / "r3d_fp32_luts.svh", output / "r3d_fp32_luts.svh")
    shutil.copyfile(RTL_DIR / "real3d" / "r3d_fast_rcp_lut.svh", output / "r3d_fast_rcp_lut.svh")
    shutil.copyfile(HERE / "fes_de25_top_reset.v", output / "fes_de25_top_reset.v")
    shutil.copyfile(HERE / "clocks.sdc", output / "clocks.sdc")

    tcl = (HERE / "emif-b.tcl").read_text()
    tcl = tcl.replace("@EMIF_SOURCE@", "EMIF_Qsys.qsys").replace("@EMIF_SYSTEM@", "model3_emif_b.qsys")
    (output / "prepare-emif.tcl").write_text(tcl)

    (output / f"{PROJECT}.sv").write_text(generate_top_sv(emif_ports, lpddr_map))

    physical = {"CLOCK0_50", "LED", *lpddr_map.values()}
    pins = []
    for line in vendor_bytes["golden_top.qsf"].decode().splitlines():
        m = re.search(r" -to (\w+)(?:\[\d+\])?(?:\s|$)", line)
        if m and m.group(1) in physical:
            pins.append(line)

    b_ip = emif_b_ip(output / "EMIF_Qsys.qsys")
    virtual_pins = (
        ("cap_avm_address", "[*]"),
        ("cap_avm_burstcount", "[*]"),
        ("cap_avm_write", ""),
        ("cap_avm_writedata", "[*]"),
        ("cap_avm_byteenable", "[*]"),
        ("cap_avm_waitrequest", ""),
        ("beacon_valid", ""),
        ("beacon_word", "[*]"),
    )
    qsf = [
        'set_global_assignment -name FAMILY "Agilex 5"',
        f"set_global_assignment -name DEVICE {DEVICE}",
        f"set_global_assignment -name TOP_LEVEL_ENTITY {PROJECT}",
        "set_global_assignment -name NUM_PARALLEL_PROCESSORS 4",
        "set_global_assignment -name PROJECT_OUTPUT_DIRECTORY output_files",
        'set_global_assignment -name OPTIMIZATION_MODE "HIGH PERFORMANCE EFFORT"',
        'set_global_assignment -name STRATIXV_CONFIGURATION_SCHEME "ACTIVE SERIAL X4"',
        "set_global_assignment -name DEVICE_INITIALIZATION_CLOCK OSC_CLK_1_125MHZ",
        "set_global_assignment -name SDC_FILE clocks.sdc",
        "set_global_assignment -name QSYS_FILE model3_emif_b.qsys",
        "set_global_assignment -name IP_FILE ip/EMIF_Qsys/EMIF_Qsys_iopll_0.ip",
        "set_global_assignment -name IP_FILE agilex_reset_release.ip",
        f"set_global_assignment -name IP_FILE {b_ip}",
        "set_global_assignment -name IP_FILE ip/EMIF_Qsys/EMIF_Qsys_reset_in.ip",
        "set_global_assignment -name SYSTEMVERILOG_FILE axil_driver_calibration.sv",
        "set_global_assignment -name VERILOG_FILE fes_de25_top_reset.v",
        f"set_global_assignment -name SYSTEMVERILOG_FILE {PROJECT}.sv",
        *(f"set_global_assignment -name SYSTEMVERILOG_FILE {n}" for n in rtl_files),
        *pins,
        *(f"set_instance_assignment -name VIRTUAL_PIN ON -to {n}{w}" for n, w in virtual_pins),
    ]
    (output / f"{PROJECT}.qsf").write_text("\n".join(qsf) + "\n")
    (output / f"{PROJECT}.qpf").write_text(f'PROJECT_REVISION = "{PROJECT}"\n')


def run_logged(cmd: list[str], cwd: Path, log_path: Path) -> None:
    print("+", " ".join(cmd), flush=True)
    with log_path.open("w") as log:
        proc = subprocess.run(cmd, cwd=cwd, stdout=log, stderr=subprocess.STDOUT)
    if proc.returncode != 0:
        tail = "\n".join(log_path.read_text(errors="replace").splitlines()[-40:])
        raise RuntimeError(f"Command failed (rc={proc.returncode}), log tail:\n{tail}")


def main() -> int:
    ap = ArgumentParser(description=__doc__)
    ap.add_argument("action", choices=("project", "build"))
    ap.add_argument("--output", type=Path, required=True)
    ap.add_argument("--vendor-archive", type=Path, default=os.environ.get("FES_DE25_VENDOR_ARCHIVE"))
    ap.add_argument("--quartus-root", type=Path, default=os.environ.get("QUARTUS_ROOTDIR"))
    args = ap.parse_args()

    if args.vendor_archive is None:
        ap.error("--vendor-archive or FES_DE25_VENDOR_ARCHIVE is required")
    vendor_archive = Path(args.vendor_archive).resolve()
    output = args.output.resolve()
    prepare(output, vendor_archive)

    if args.action == "project":
        print(f"Prepared DE25-Nano project in {output}")
        return 0

    if args.quartus_root is None:
        ap.error("--quartus-root or QUARTUS_ROOTDIR is required for build")
    quartus_root = Path(args.quartus_root).resolve()
    quartus_sh = quartus_root / "bin" / "quartus_sh"
    quartus_ipgen = quartus_root / "bin" / "quartus_ipgenerate"
    qsys_script = quartus_root.parent / "qsys" / "bin" / "qsys-script"

    ver = subprocess.check_output([str(quartus_sh), "--version"], text=True).strip()
    (output / "quartus-version.txt").write_text(ver + "\n")
    run_logged(
        [str(qsys_script), f"--quartus-project={PROJECT}", "--script=prepare-emif.tcl"],
        output, output / "emif-generation.log",
    )
    if not (output / "model3_emif_b.qsys").is_file():
        raise RuntimeError("qsys-script did not generate model3_emif_b.qsys")
    run_logged(
        [str(quartus_ipgen), "--generate_project_ip_files", "--synthesis=verilog", PROJECT],
        output, output / "ip-generation.log",
    )
    run_logged(
        [str(quartus_sh), "--flow", "compile", PROJECT],
        output, output / "compile.log",
    )
    sof = output / "output_files" / f"{PROJECT}.sof"
    if sof.is_file():
        (output / "sof.sha256").write_text(f"{sha256_file(sof)}  {sof.name}\n")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
