#!/usr/bin/env python3
# SPDX-License-Identifier: GPL-3.0-or-later
"""Integrate Sega Model 3 Step 1.0 into the managed DE25 GHRD for build_machine_package."""
from __future__ import annotations

QUARTUS_NEEDS_VENDOR = "de25"
import hashlib
import importlib.util
import json
from pathlib import Path
import re
import shutil
import subprocess
import sys
import types
import xml.etree.ElementTree as ET
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[2]  # sources/misteross
BOARD = "sources/misteross/boards/de25nano/"
LOCAL = BOARD + "model3/"
CORE_RTL = "sources/misteross/cores/fes-model3/rtl/"
COMMON = "sources/misteross/cores/fes-common/"
NAME = "Sega Model 3"
DIRECTORY = "model3"
CORE_ID = "fes.model3"
COMPONENT = "fes_de25_model3_standard"
SDC = LOCAL + "model3-clocks.sdc"
MODELS = {"step1": None}
WINDOW = True
MINIMAL_SCANOUT = True
STEREO_AUDIO = True
MACHINE_HZ = 100_000_000
PPC_HZ = 150_000_000
PLL_IP = LOCAL + "machine_pll.ip"
PLL_PARAMETERS = {
    "gui_number_of_clocks": "3",
    "gui_output_clock_frequency0": "100.0",
    "gui_output_clock_frequency1": "12.295082",
    "gui_output_clock_frequency2": "150.0",
    "gui_phase_shift0": "0.0",
    "gui_phase_shift1": "0.0",
    "gui_phase_shift2": "0.0",
}
COMPUTER_OFFSET = 0x10300
LOADER_OFFSET = 0x10440
DEVICE = "A5EB013BB23BE4SCS"
OPTIMIZATION_MODE = "HIGH PERFORMANCE EFFORT"
RECORD = "standard_zx81"

VENDOR_PREFIX = "Demonstration/FPGA/RTL_LPDDR4_AXI4_Test/"
VENDOR_FILES = (
    "EMIF_Qsys.qsys",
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
    "r3d_pkg.sv", "r3d_sdpram.sv", "r3d_fp32.sv", "r3d_fp32_mul_pipe.sv", "r3d_fast_rcp.sv",
    "r3d_tex_upload.sv", "r3d_tex_cache.sv", "r3d_tex_sample.sv", "r3d_geom.sv", "r3d_raster.sv",
    "r3d_top.sv",
)
PERIPH_SRCS = (
    "m3_sdpram.sv", "m3_tilegen.sv", "m3_53c810.sv", "m3_mpc105.sv",
    "m3_jtag.sv", "m3_io_5649.sv", "m3_rtc_72421.sv", "m3_usart_8251.sv",
    "m3_sys_regs.sv", "m3_periph_top.sv",
)
SYS_SRCS = ("m3_ppc_bridge.sv", "m3_r3d_host.sv", "m3_bus.sv", "model3_sys.sv")
M68K_SRCS = (
    "m68000_pkg.sv", "m68000_ucode.sv", "m68000_decode.sv",
    "m68000_alu.sv", "m68000_muldiv.sv", "m68000_bus.sv", "m68000.sv",
)
SOUND_SRCS = (
    "m3_scsp_pkg.sv", "m3_scsp_sdpram.sv", "m3_scsp_timers.sv", "m3_scsp_dsp.sv",
    "m3_scsp_voice.sv", "m3_sound_board.sv", "m3_audio_resampler.sv",
)
DE25_CORE_SRCS = (
    "m3_bankb_axi.sv", "m3_fvc1_capture.sv",
    "m3_de25_loader.sv", "m3_hps_loader_bridge.sv", "m3_de25_system.sv",
)
DE25_SHELL_WRAPPER = ("fes_de25_model3_standard.sv", "fes_de25_model3_standard_hw.tcl")
RTL_HEADERS = (
    "real3d/r3d_fp32_luts.svh",
    "real3d/r3d_fast_rcp_lut.svh",
    "sound/m3_scsp_att_lut.svh",
)
SHELL_FILES = (
    "fes_gp_crossing.v",
    "fes_computer_mailbox.v",
    "fes_menu_control.v",
    "fes_de25_hps_window_capture.v",
    "fes_de25_hps_window_control.v",
)
COMMON_RTL = ("fes_hps_ddr_guard.v", "fes_display_cdc.v", "fes_audio_output.v", "fes_audio_i2s.v")
DISPLAY_RTL = ("fes_de25_min_session_display.v", "fes_de25_min_scanout.v")

WINDOW_BRIDGE = {
    "DATA_WIDTH": 128, "SYMBOL_WIDTH": 8, "ADDRESS_WIDTH": 32, "USE_AUTO_ADDRESS_WIDTH": 0,
    "MAX_BURST_SIZE": 128, "COMMAND_FIFO_DEPTH": 4, "RESPONSE_FIFO_DEPTH": 512,
    "MASTER_SYNC_DEPTH": 2, "SLAVE_SYNC_DEPTH": 2, "ENABLE_RESPONSE": 1, "SYNC_RESET": 0,
    "PIPELINE_ENABLE": 0,
}
WINDOW_MAX_ADDITIONAL_LATENCY = 0

SOURCES = (
    {LOCAL + name for name in ("build.py", "emif-b-hps.tcl", "model3-clocks.sdc", "model_clocks.py", "signoff_bases.py")} |
    {CORE_RTL + "ppc603e/" + n for n in PPC_SRCS} |
    {CORE_RTL + "real3d/" + n for n in R3D_SRCS} |
    {CORE_RTL + "periph/" + n for n in PERIPH_SRCS} |
    {CORE_RTL + "sys/" + n for n in SYS_SRCS} |
    {CORE_RTL + "sound/" + n for n in SOUND_SRCS} |
    {CORE_RTL + "de25/" + n for n in (*DE25_CORE_SRCS, *DE25_SHELL_WRAPPER)} |
    {CORE_RTL + n for n in RTL_HEADERS} |
    {COMMON + "rtl/m68000/" + n for n in M68K_SRCS} |
    {COMMON + "rtl/" + n for n in COMMON_RTL} |
    {BOARD + "shared-rtl/" + n for n in (*SHELL_FILES, "fes_de25_machine_audio.v", "fes_de25_pcm_capture.v",
                                           "generated/fes_firmware_upload.vh", "generated/fes_de25_hps_window.vh")} |
    {BOARD + "scanout/" + n for n in (*DISPLAY_RTL, "generated/fes_de25_scanout.vh")} |
    {COMMON + "generated/" + n for n in ("fes_computer.vh", "fes_application.vh", "fes_display_plane.vh")} |
    {BOARD + "zx81-hps/fes_de25_computer.v", BOARD + "zx81-hps/generated/fes_de25_computer.vh",
     BOARD + "atari-st/derive.py", PLL_IP}
)


def load(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    sys.modules[name] = module
    spec.loader.exec_module(module)
    return module


def sha(data: bytes) -> str:
    return hashlib.sha256(data).hexdigest()


def replace_once(text: str, old: str, new: str) -> str:
    count = text.count(old)
    if count != 1:
        raise ValueError(f"Expected exactly 1 occurrence of anchor, got {count}:\n{old!r}")
    return text.replace(old, new, 1)


def record_parameters(_root) -> dict:
    from boards.de25nano.scanout import machine_findings
    return {
        "signoff_findings_review_policy": machine_findings.POLICY,
        "emif_lpddr4_bankb": True,
        "ppc_clock_hz": PPC_HZ,
    }


def _repo_root() -> Path:
    return ROOT.parents[1]


def _read_source(path: str, revision: str | None) -> bytes:
    if revision is None:
        return (_repo_root() / path).read_bytes()
    return subprocess.check_output(["git", "show", f"{revision}:{path}"], cwd=_repo_root())


def _emif_b_ip(system_qsys: Path) -> Path:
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


def _parse_ports(text: str) -> dict[str, tuple[str, str]]:
    header = text.split(");", 1)[0]
    decls = {}
    for m in re.finditer(r"^\s*(input|output|inout)\s+(?:logic|wire)?\s*(\[[^\]]+\])?\s*([^;/\n]+)", header, re.M):
        direction, width, names = m.groups()
        for name in names.strip().rstrip(",").split(","):
            name = name.strip()
            if name:
                decls[name] = (direction, width or "")
    return decls


def _window_offset(sources: dict[str, bytes]) -> int:
    text = sources[BOARD + "shared-rtl/generated/fes_de25_hps_window.vh"].decode()
    vals = re.findall(r"^`define FES_DE25_HPS_WINDOW_PERIPHERAL_OFFSET 32'h([0-9a-f]{8})$", text, re.M)
    if len(vals) != 1:
        raise ValueError("Missing FES_DE25_HPS_WINDOW_PERIPHERAL_OFFSET")
    return int(vals[0], 16)


def _build_sidecar_sv(lpddr_map: dict[str, str]) -> str:
    prefix = "emif_lpddr4b_"
    axi_p = prefix + "s0_axi4_"
    lite_p = prefix + "s0_axi4lite_"
    lines = [
        "",
        "    // -------------------------------------------------------------------------",
        "    // Model 3 Step 1.0 Option 2 Sidecar (machine_clk = 100 MHz, Bank B EMIF)",
        "    // -------------------------------------------------------------------------",
        "    wire        m3_memory_ready;",
        "    wire        m3_calibrated, m3_controller_ready;",
        "    wire        m3_fabric_reset_n, m3_cal_reset_n;",
        '    (* async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)',
        "    reg [1:0] m3_cal_done_sync = 2'b00;",
        "    reg [1:0] m3_emif_ok_sync  = 2'b00;",
        "",
        "    always @(posedge machine_clk) begin",
        "        m3_cal_done_sync <= {m3_cal_done_sync[0], m3_calibrated};",
        "        m3_emif_ok_sync  <= {m3_emif_ok_sync[0],  m3_controller_ready};",
        "    end",
        "    assign m3_memory_ready = m3_cal_done_sync[1] & m3_emif_ok_sync[1];",
        "",
        "    // Separate 2-FF synchronizers per source clock domain (avoids CDC-50011/CDC-50012)",
        '    (* async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)',
        "    reg [1:0] m3_top_rst_sync  = 2'b00;",
        '    (* async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)',
        "    reg [1:0] m3_pll_lock_sync = 2'b00;",
        '    (* async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)',
        "    reg [1:0] m3_cal_rst_sync  = 2'b00;",
        '    (* async_reg = "true", altera_attribute = "-name SYNCHRONIZER_IDENTIFICATION FORCED_IF_ASYNCHRONOUS" *)',
        "    reg [1:0] m3_cal_lock_sync = 2'b00;",
        "    reg m3_fabric_reset_n_r = 1'b0;",
        "    reg m3_cal_reset_n_r    = 1'b0;",
        "    always @(posedge machine_clk) begin",
        "        m3_top_rst_sync     <= {m3_top_rst_sync[0],  top_reset_n};",
        "        m3_pll_lock_sync    <= {m3_pll_lock_sync[0], machine_pll_locked};",
        "        m3_fabric_reset_n_r <= m3_top_rst_sync[1] & m3_pll_lock_sync[1];",
        "    end",
        "    always @(posedge CLOCK0_50) begin",
        "        m3_cal_rst_sync     <= {m3_cal_rst_sync[0],  top_reset_n};",
        "        m3_cal_lock_sync    <= {m3_cal_lock_sync[0], machine_pll_locked};",
        "        m3_cal_reset_n_r    <= m3_cal_rst_sync[1] & m3_cal_lock_sync[1];",
        "    end",
        "    assign m3_fabric_reset_n = m3_fabric_reset_n_r;",
        "    assign m3_cal_reset_n    = m3_cal_reset_n_r;",
        "",
        "    wire [29:0] m3_axi_awaddr, m3_axi_araddr;",
        "    wire [27:0] m3_awaddr28, m3_araddr28;",
        "    wire [7:0]  m3_axi_awlen, m3_axi_arlen;",
        "    wire        m3_axi_awvalid, m3_axi_awready, m3_axi_wlast, m3_axi_wvalid, m3_axi_wready;",
        "    wire [255:0] m3_axi_wdata, m3_axi_rdata;",
        "    wire [31:0] m3_axi_wstrb;",
        "    wire        m3_axi_bvalid, m3_axi_bready;",
        "    wire [1:0]  m3_axi_bresp, m3_axi_rresp;",
        "    wire        m3_axi_arvalid, m3_axi_arready, m3_axi_rlast, m3_axi_rvalid, m3_axi_rready;",
        "    assign m3_axi_awaddr = {2'b00, m3_awaddr28};",
        "    assign m3_axi_araddr = {2'b00, m3_araddr28};",
        "",
        "    wire [26:0] m3_lite_awaddr, m3_lite_araddr;",
        "    wire [31:0] m3_lite_wdata, m3_lite_rdata;",
        "    wire [3:0]  m3_lite_wstrb;",
        "    wire [2:0]  m3_lite_awprot, m3_lite_arprot;",
        "    wire        m3_lite_awvalid, m3_lite_awready, m3_lite_wvalid, m3_lite_wready;",
        "    wire [1:0]  m3_lite_bresp, m3_lite_rresp;",
        "    wire        m3_lite_bvalid, m3_lite_bready, m3_lite_arvalid, m3_lite_arready;",
        "    wire        m3_lite_rvalid, m3_lite_rready;",
        "",
        "    wire [28:0] m3_host_address;",
        "    wire [3:0]  m3_host_byteenable;",
        "    wire        m3_host_read, m3_host_write, m3_host_waitrequest, m3_host_readdatavalid;",
        "    wire [31:0] m3_host_writedata, m3_host_readdata;",
        "    wire        m3_running, m3_axi_fault, m3_cap_dropped_any, m3_checkstop;",
        "    wire [31:0] m3_cap_frame_count;",
        "",
        "    model3_emif_b u_m3_emif (",
        "        .fabric100_clk         (machine_clk),",
        "        .control50_clk         (CLOCK0_50),",
        "        .reset_reset_n         (m3_fabric_reset_n),",
    ]
    for emif_name, pin_name in lpddr_map.items():
        lines.append(f"        .{emif_name:<22s} ({pin_name}),")
    lines.extend([
        f"        .{prefix}s0_axi4_ctrl_ready_reset_n (m3_controller_ready),",
        f"        .{axi_p}awid           (7'd0),",
        f"        .{axi_p}awaddr         (m3_axi_awaddr),",
        f"        .{axi_p}awlen          (m3_axi_awlen),",
        f"        .{axi_p}awlock         (1'b0),",
        f"        .{axi_p}awqos          (4'd0),",
        f"        .{axi_p}awuser         (14'd0),",
        f"        .{axi_p}awprot         (3'b000),",
        f"        .{axi_p}awsize         (3'd5),",
        f"        .{axi_p}awburst        (2'b01),",
        f"        .{axi_p}awvalid        (m3_axi_awvalid),",
        f"        .{axi_p}awready        (m3_axi_awready),",
        f"        .{axi_p}wdata          (m3_axi_wdata),",
        f"        .{axi_p}wstrb          (m3_axi_wstrb),",
        f"        .{axi_p}wlast          (m3_axi_wlast),",
        f"        .{axi_p}wvalid         (m3_axi_wvalid),",
        f"        .{axi_p}wready         (m3_axi_wready),",
        f"        .{axi_p}bid            (),",
        f"        .{axi_p}bresp          (m3_axi_bresp),",
        f"        .{axi_p}bvalid         (m3_axi_bvalid),",
        f"        .{axi_p}bready         (m3_axi_bready),",
        f"        .{axi_p}arid           (7'd0),",
        f"        .{axi_p}araddr         (m3_axi_araddr),",
        f"        .{axi_p}arlen          (m3_axi_arlen),",
        f"        .{axi_p}arlock         (1'b0),",
        f"        .{axi_p}arqos          (4'd0),",
        f"        .{axi_p}aruser         (14'd0),",
        f"        .{axi_p}arprot         (3'b000),",
        f"        .{axi_p}arsize         (3'd5),",
        f"        .{axi_p}arburst        (2'b01),",
        f"        .{axi_p}arvalid        (m3_axi_arvalid),",
        f"        .{axi_p}arready        (m3_axi_arready),",
        f"        .{axi_p}rid            (),",
        f"        .{axi_p}rdata          (m3_axi_rdata),",
        f"        .{axi_p}rresp          (m3_axi_rresp),",
        f"        .{axi_p}rlast          (m3_axi_rlast),",
        f"        .{axi_p}rvalid         (m3_axi_rvalid),",
        f"        .{axi_p}rready         (m3_axi_rready),",
        f"        .{lite_p}awaddr        (m3_lite_awaddr),",
        f"        .{lite_p}awprot        (m3_lite_awprot),",
        f"        .{lite_p}awvalid       (m3_lite_awvalid),",
        f"        .{lite_p}awready       (m3_lite_awready),",
        f"        .{lite_p}wdata         (m3_lite_wdata),",
        f"        .{lite_p}wstrb         (m3_lite_wstrb),",
        f"        .{lite_p}wvalid        (m3_lite_wvalid),",
        f"        .{lite_p}wready        (m3_lite_wready),",
        f"        .{lite_p}bresp         (m3_lite_bresp),",
        f"        .{lite_p}bvalid        (m3_lite_bvalid),",
        f"        .{lite_p}bready        (m3_lite_bready),",
        f"        .{lite_p}araddr        (m3_lite_araddr),",
        f"        .{lite_p}arprot        (m3_lite_arprot),",
        f"        .{lite_p}arvalid       (m3_lite_arvalid),",
        f"        .{lite_p}arready       (m3_lite_arready),",
        f"        .{lite_p}rdata         (m3_lite_rdata),",
        f"        .{lite_p}rresp         (m3_lite_rresp),",
        f"        .{lite_p}rvalid        (m3_lite_rvalid),",
        f"        .{lite_p}rready        (m3_lite_rready),",
        f"        .{lite_p}reset_n_reset_n (m3_cal_reset_n)",
        "    );",
        "",
        "    axil_driver_calibration #(.AXIL_DRIVER_ADDRESS_WIDTH(27)) u_m3_cal (",
        "        .axil_driver_clk      (CLOCK0_50),",
        "        .axil_driver_rst_n    (m3_cal_reset_n),",
        "        .axil_driver_araddr   (m3_lite_araddr),",
        "        .axil_driver_arprot   (m3_lite_arprot),",
        "        .axil_driver_arvalid  (m3_lite_arvalid),",
        "        .axil_driver_arready  (m3_lite_arready),",
        "        .axil_driver_rdata    (m3_lite_rdata),",
        "        .axil_driver_rresp    (m3_lite_rresp),",
        "        .axil_driver_rvalid   (m3_lite_rvalid),",
        "        .axil_driver_rready   (m3_lite_rready),",
        "        .axil_driver_awaddr   (m3_lite_awaddr),",
        "        .axil_driver_awprot   (m3_lite_awprot),",
        "        .axil_driver_awvalid  (m3_lite_awvalid),",
        "        .axil_driver_awready  (m3_lite_awready),",
        "        .axil_driver_wdata    (m3_lite_wdata),",
        "        .axil_driver_wstrb    (m3_lite_wstrb),",
        "        .axil_driver_wvalid   (m3_lite_wvalid),",
        "        .axil_driver_wready   (m3_lite_wready),",
        "        .axil_driver_bresp    (m3_lite_bresp),",
        "        .axil_driver_bvalid   (m3_lite_bvalid),",
        "        .axil_driver_bready   (m3_lite_bready),",
        "        .cal_done_rst_n       (m3_calibrated)",
        "    );",
        "",
        "    m3_hps_loader_bridge u_m3_hps_bridge (",
        "        .clk                   (machine_clk),",
        "        .rst                   (!m3_fabric_reset_n),",
        "        .avs_address           (m3_ldr_address),",
        "        .avs_read              (m3_ldr_read),",
        "        .avs_write             (m3_ldr_write),",
        "        .avs_byteenable        (m3_ldr_byteenable),",
        "        .avs_writedata         (m3_ldr_writedata),",
        "        .avs_readdata          (m3_ldr_readdata),",
        "        .avs_readdatavalid     (m3_ldr_readdatavalid),",
        "        .avs_writeresponsevalid(m3_ldr_writeresponsevalid),",
        "        .avs_response          (m3_ldr_response),",
        "        .avs_waitrequest       (m3_ldr_waitrequest),",
        "        .exec_hold             (m3_exec_hold),",
        "        .grant_valid_mon       (m3_grant_valid),",
        "        .memory_ready_mon      (m3_memory_ready),",
        "        .running_mon           (m3_running),",
        "        .host_address          (m3_host_address),",
        "        .host_byteenable       (m3_host_byteenable),",
        "        .host_read             (m3_host_read),",
        "        .host_write            (m3_host_write),",
        "        .host_writedata        (m3_host_writedata),",
        "        .host_waitrequest      (m3_host_waitrequest),",
        "        .host_readdatavalid    (m3_host_readdatavalid),",
        "        .host_readdata         (m3_host_readdata)",
        "    );",
        "",
        "    m3_de25_system u_model3 (",
        "        .clk                (machine_clk),",
        "        .ppc_clk            (ppc_clk),",
        "        .rst                (!m3_fabric_reset_n),",
        "        .memory_ready       (m3_memory_ready),",
        "        .memory_reset       (!m3_emif_ok_sync[1]),",
        "        .host_address       (m3_host_address),",
        "        .host_byteenable    (m3_host_byteenable),",
        "        .host_read          (m3_host_read),",
        "        .host_write         (m3_host_write),",
        "        .host_writedata     (m3_host_writedata),",
        "        .host_waitrequest   (m3_host_waitrequest),",
        "        .host_readdatavalid (m3_host_readdatavalid),",
        "        .host_readdata      (m3_host_readdata),",
        "        .axi_awaddr         (m3_awaddr28),",
        "        .axi_awlen          (m3_axi_awlen),",
        "        .axi_awvalid        (m3_axi_awvalid),",
        "        .axi_awready        (m3_axi_awready),",
        "        .axi_wdata          (m3_axi_wdata),",
        "        .axi_wstrb          (m3_axi_wstrb),",
        "        .axi_wlast          (m3_axi_wlast),",
        "        .axi_wvalid         (m3_axi_wvalid),",
        "        .axi_wready         (m3_axi_wready),",
        "        .axi_bvalid         (m3_axi_bvalid),",
        "        .axi_bresp          (m3_axi_bresp),",
        "        .axi_bready         (m3_axi_bready),",
        "        .axi_araddr         (m3_araddr28),",
        "        .axi_arlen          (m3_axi_arlen),",
        "        .axi_arvalid        (m3_axi_arvalid),",
        "        .axi_arready        (m3_axi_arready),",
        "        .axi_rdata          (m3_axi_rdata),",
        "        .axi_rresp          (m3_axi_rresp),",
        "        .axi_rlast          (m3_axi_rlast),",
        "        .axi_rvalid         (m3_axi_rvalid),",
        "        .axi_rready         (m3_axi_rready),",
        "        .cap_avm_address    (m3_cap_address),",
        "        .cap_avm_burstcount (m3_cap_burstcount),",
        "        .cap_avm_write      (m3_cap_write),",
        "        .cap_avm_writedata  (m3_cap_writedata),",
        "        .cap_avm_byteenable (m3_cap_byteenable),",
        "        .cap_avm_waitrequest(m3_cap_waitrequest),",
        "        .beacon_valid       (m3_beacon_valid),",
        "        .beacon_word        (m3_beacon_word),",
        "        .cap_rst            (m3_cap_rst),",
        "        .guest_hold         (m3_exec_hold),",
        "        .ext_sys_b0         (m3_ext_sys_b0),",
        "        .ext_sys_b1         (m3_ext_sys_b1),",
        "        .ext_p1             (m3_ext_p1),",
        "        .ext_p2             (m3_ext_p2),",
        "        .running            (m3_running),",
        "        .axi_fault          (m3_axi_fault),",
        "        .cap_frame_count    (m3_cap_frame_count),",
        "        .cap_dropped_any    (m3_cap_dropped_any),",
        "        .checkstop          (m3_checkstop),",
        "        .audio_left         (standard_audio_left),",
        "        .audio_right        (standard_audio_right)",
        "    );",
        "",
    ])
    return "\n".join(lines)


def _has_window(_spec, _model=None) -> bool:
    return True


def _per_model_clocks(_spec) -> bool:
    return False


def _clocks(_spec, _model=None):
    return MACHINE_HZ, PLL_IP, PLL_PARAMETERS, ()


def _capture(spec, revision=None, *, model=None) -> dict[str, bytes]:
    scanout = load(ROOT / "boards/de25nano/scanout/build.py", "model3_selected_scanout")
    sources = scanout.capture(revision, minimal_scanout=True)
    paths = set(spec.SOURCES) | {
        BOARD + "scanout/build.py",
        BOARD + "zx81-hps/build.py",
        BOARD + "zx81/build.py",
    }
    for path in sorted(paths):
        sources.setdefault(path, _read_source(path, revision))
    return sources


def _prepare(spec, vendor_archive, output, revision, model, *, package_build_id, seed=1):
    vendor_archive = Path(vendor_archive).resolve()
    if sha(vendor_archive.read_bytes()) != EXPECTED_VENDOR_SHA256:
        raise ValueError("Vendor archive SHA-256 mismatch")
    output = Path(output).resolve()
    sources = _capture(spec, revision, model=model)
    scanout = load(ROOT / "boards/de25nano/scanout/build.py", "model3_prepare_scanout")
    zx81 = load(ROOT / "boards/de25nano/zx81-hps/build.py", "model3_prepare_zx81")
    st_derive = types.ModuleType("model3_st_derive")
    st_derive.__file__ = str(ROOT / "boards/de25nano/atari-st/derive.py")
    exec(compile(sources[BOARD + "atari-st/derive.py"], st_derive.__file__, "exec"), st_derive.__dict__)

    selected, combined, hps, display = scanout.prepare(
        vendor_archive, output, revision,
        hps_first=True, linux_dma=True, package_build_id=package_build_id,
        window=True, minimal_scanout=True,
    )
    directory = selected / "combined/hps"
    project = directory / "project"
    local = project / "fes_mailbox"

    # Stage fes_de25_model3_standard + shared FES shell RTL into fes_mailbox/
    for name in DE25_SHELL_WRAPPER:
        (local / name).write_bytes(sources[CORE_RTL + "de25/" + name])
    for name in SHELL_FILES:
        (local / name).write_bytes(sources[BOARD + "shared-rtl/" + name])
    for name in COMMON_RTL:
        (local / name).write_bytes(sources[COMMON + "rtl/" + name])
    for name in DISPLAY_RTL:
        (local / name).write_bytes(sources[BOARD + "scanout/" + name])
    (local / "fes_de25_machine_audio.v").write_bytes(sources[BOARD + "shared-rtl/fes_de25_machine_audio.v"])
    transport_bytes, _ = st_derive.transport(sources[BOARD + "zx81-hps/fes_de25_computer.v"])
    (local / "fes_de25_computer_transport.v").write_bytes(transport_bytes)

    gen = local / "generated"
    gen.mkdir(parents=True, exist_ok=True)
    for path in (
        COMMON + "generated/fes_computer.vh",
        COMMON + "generated/fes_application.vh",
        COMMON + "generated/fes_display_plane.vh",
        BOARD + "shared-rtl/generated/fes_firmware_upload.vh",
        BOARD + "shared-rtl/generated/fes_de25_hps_window.vh",
        BOARD + "zx81-hps/generated/fes_de25_computer.vh",
        BOARD + "scanout/generated/fes_de25_scanout.vh",
    ):
        (gen / Path(path).name).write_bytes(sources[path])

    machine_ip = local / "machine_pll.ip"
    machine_ip.write_bytes(sources[PLL_IP])
    (local / "fes_de25_min_scanout_hw.tcl").unlink(missing_ok=True)

    # Write machine-clocks.sdc (name required by scanout/machine_findings.py)
    (local / "machine-clocks.sdc").write_bytes(sources[LOCAL + "model3-clocks.sdc"])

    # Stage Model 3 RTL + pinned shared m68000 + Bank B EMIF calibration into project/model3/
    m3_proj = project / "model3"
    m3_proj.mkdir(parents=True, exist_ok=True)
    m3_m68k_dir = m3_proj / "m68000"
    m3_m68k_dir.mkdir(parents=True, exist_ok=True)
    m3_sv_files = []
    for n in M68K_SRCS:
        (m3_m68k_dir / n).write_bytes(sources[COMMON + "rtl/m68000/" + n])
        m3_sv_files.append(f"model3/m68000/{n}")
    (m3_proj / "fes_de25_pcm_capture.v").write_bytes(sources[BOARD + "shared-rtl/fes_de25_pcm_capture.v"])
    for subdir, names in (
        ("ppc603e", PPC_SRCS),
        ("real3d", R3D_SRCS),
        ("periph", PERIPH_SRCS),
        ("sys", SYS_SRCS),
        ("sound", SOUND_SRCS),
        ("de25", DE25_CORE_SRCS),
    ):
        for n in names:
            (m3_proj / n).write_bytes(sources[CORE_RTL + subdir + "/" + n])
            m3_sv_files.append(f"model3/{n}")
    for hdr in RTL_HEADERS:
        (m3_proj / Path(hdr).name).write_bytes(sources[CORE_RTL + hdr])

    with ZipFile(vendor_archive) as zf:
        for rel in VENDOR_FILES:
            data = zf.read(VENDOR_PREFIX + rel)
            if rel.endswith((".ip", ".qsys")):
                data = data.replace(b"A5EB013BB23BE4SR1", DEVICE.encode())
                if rel == "ip/EMIF_Qsys/EMIF_Qsys_reset_in.ip":
                    data = data.replace(b">310000000<", b">100000000<")
                    data = data.replace(b"&gt;310000000&lt;", b"&gt;100000000&lt;")
            dst = m3_proj / rel
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_bytes(data)
        vendor_top = zf.read(VENDOR_PREFIX + "golden_top.v").decode()

    lpddr_map = dict(re.findall(r"\.(emif_lpddr4b_(?:mem|oct|ref_clk)\w*)\s*\(\s*(LPDDR4B_\w+)\s*\)", vendor_top))
    if len(lpddr_map) != 12:
        raise ValueError(f"Expected 12 LPDDR4B ports in vendor golden_top.v, got {len(lpddr_map)}")

    _ = (m3_proj / _emif_b_ip(m3_proj / "EMIF_Qsys.qsys")).read_text()
    emif_tcl = sources[LOCAL + "emif-b-hps.tcl"].decode()
    emif_tcl = emif_tcl.replace("@EMIF_SOURCE@", hps.tcl_word(m3_proj / "EMIF_Qsys.qsys"))
    emif_tcl = emif_tcl.replace("@EMIF_SYSTEM@", hps.tcl_word(m3_proj / "model3_emif_b.qsys"))
    (m3_proj / "prepare-emif.tcl").write_text(emif_tcl)

    # Patch integrate-mailbox.tcl: swap fes_de25_min_scanout -> fes_de25_model3_standard,
    # connect window (0x10400), win->f2sdram, m3_sidecar, and loader (0x10440) directly.
    win_off = _window_offset(sources)
    win_bridge = " ".join(f"{name} {value}" for name, value in WINDOW_BRIDGE.items())
    script_path = project / "integrate-mailbox.tcl"
    script = script_path.read_text()
    script = replace_once(
        script,
        "add_instance fes_scanout fes_de25_min_scanout 1.0",
        "add_instance fes_scanout fes_de25_model3_standard 1.0",
    )
    script = replace_once(
        script,
        "add_connection periph_clk.out_clk fes_scanout.clk_sys",
        "add_connection periph_clk.out_clk fes_scanout.clk_sys\n"
        "add_connection periph_rst_in.out_reset fes_scanout.system_reset\n"
        "add_connection pb_cpu_0.m0 fes_scanout.computer\n"
        f"set_connection_parameter_value pb_cpu_0.m0/fes_scanout.computer baseAddress {COMPUTER_OFFSET:#x}\n"
        "add_instance fes_machine_clk altera_clock_bridge 19.2.0\n"
        f"set_instance_parameter_value fes_machine_clk EXPLICIT_CLOCK_RATE {MACHINE_HZ}\n"
        "add_interface fes_scanout_machine_clk clock sink\n"
        "set_interface_property fes_scanout_machine_clk EXPORT_OF fes_machine_clk.in_clk\n"
        "add_connection fes_machine_clk.out_clk fes_scanout.machine_clk",
    )
    periph_exports = (
        "add_interface fes_scanout_audio conduit end\n"
        "set_interface_property fes_scanout_audio EXPORT_OF fes_scanout.audio\n"
        "add_interface fes_m3_sidecar conduit end\n"
        "set_interface_property fes_m3_sidecar EXPORT_OF fes_scanout.m3_sidecar\n"
        "add_connection fes_scanout_system_reset.out_reset fes_scanout.machine_reset\n"
        "add_connection pb_cpu_0.m0 fes_scanout.window\n"
        f"set_connection_parameter_value pb_cpu_0.m0/fes_scanout.window baseAddress {win_off:#x}\n"
        "add_connection pb_cpu_0.m0 fes_scanout.loader\n"
        f"set_connection_parameter_value pb_cpu_0.m0/fes_scanout.loader baseAddress {LOADER_OFFSET:#x}\n"
        "add_instance fes_win_cdc mm_ccb 19.4.1\n"
        f"foreach {{name value}} [list {win_bridge} ADDRESS_UNITS SYMBOLS] {{\n"
        "    set_instance_parameter_value fes_win_cdc $name $value\n}\n"
        "add_connection fes_machine_clk.out_clk fes_win_cdc.s0_clk\n"
        "add_connection periph_clk.out_clk fes_win_cdc.m0_clk\n"
        "add_connection fes_scanout_system_reset.out_reset fes_win_cdc.s0_reset\n"
        "add_connection fes_scanout_system_reset.out_reset fes_win_cdc.m0_reset\n"
        "add_connection fes_scanout.win fes_win_cdc.s0\n"
        "set_connection_parameter_value fes_scanout.win/fes_win_cdc.s0 baseAddress 0\n"
        "add_interface fes_win_mem avalon start\n"
        "set_interface_property fes_win_mem EXPORT_OF fes_win_cdc.m0\n"
    )
    script = replace_once(
        script,
        "add_interface fes_scanout_mem avalon start\n",
        periph_exports + "add_interface fes_scanout_mem avalon start\n",
    )
    top_anchor = (
        "add_interface fes_scanout_video conduit end\n"
        "set_interface_property fes_scanout_video EXPORT_OF subsys_periph.fes_scanout_video\n"
    )
    top_exports = (
        "add_interface fes_scanout_audio conduit end\n"
        "set_interface_property fes_scanout_audio EXPORT_OF subsys_periph.fes_scanout_audio\n"
        "add_interface fes_m3_sidecar conduit end\n"
        "set_interface_property fes_m3_sidecar EXPORT_OF subsys_periph.fes_m3_sidecar\n"
        "add_connection subsys_periph.fes_win_mem subsys_hps.f2sdram_adapter_axi4_sub\n"
        "set_connection_parameter_value subsys_periph.fes_win_mem/subsys_hps.f2sdram_adapter_axi4_sub baseAddress 0x0\n"
        f"set_domain_assignment {{$system}} qsys_mm.maxAdditionalLatency {WINDOW_MAX_ADDITIONAL_LATENCY}\n"
        "add_instance fes_scanout_machine_clock altera_clock_bridge 19.2.0\n"
        f"set_instance_parameter_value fes_scanout_machine_clock EXPLICIT_CLOCK_RATE {MACHINE_HZ}\n"
        "add_connection fes_scanout_machine_clock.out_clk subsys_periph.fes_scanout_machine_clk\n"
        "add_interface fes_scanout_machine_clk clock sink\n"
        "set_interface_property fes_scanout_machine_clk EXPORT_OF fes_scanout_machine_clock.in_clk\n"
    )
    script = replace_once(script, top_anchor, top_anchor + top_exports)
    script_path.write_text(script)

    # Patch golden_top.v with ENABLE_LPDDR4B, machine_pll, audio, window reset, and sidecar conduits
    top_path = project / "golden_top.v"
    top = top_path.read_text()
    top = replace_once(top, "//`define ENABLE_LPDDR4B", "`define ENABLE_LPDDR4B")
    for pin in ("HDMI_MCLK", "HDMI_SCLK", "HDMI_LRCLK", "HDMI_I2S"):
        top = replace_once(top, f".{pin}({pin})", f".{pin}()")
    top = replace_once(
        top,
        "wire                   top_reset_n;\n",
        "wire                   top_reset_n;\n"
        "wire                   hps_reset;\n"
        "wire                   fabric_reset_requested = ninit_done | hps_reset;\n",
    )
    top = replace_once(top, ".ninit_done (ninit_done)", ".ninit_done (fabric_reset_requested)")
    top = replace_once(
        top,
        ".reset_reset_n                             (top_reset_n),",
        ".reset_reset_n                             (top_reset_n),\n"
        ".h2f_reset_reset                           (hps_reset),",
    )
    pre_soc = """wire [15:0]  standard_audio_sample;
wire signed [15:0] standard_audio_left, standard_audio_right;
wire         standard_exec_reset;
wire         machine_clk, machine_audio_clk, ppc_clk, machine_pll_locked;
wire         m3_cap_rst, m3_cap_write, m3_cap_waitrequest;
wire [27:0]  m3_cap_address;
wire [7:0]   m3_cap_burstcount;
wire [127:0] m3_cap_writedata;
wire [15:0]  m3_cap_byteenable;
wire         m3_beacon_valid, m3_exec_hold, m3_grant_valid;
wire [31:0]  m3_beacon_word;
wire [7:0]   m3_ext_sys_b0, m3_ext_sys_b1, m3_ext_p1, m3_ext_p2;
wire [5:0]   m3_ldr_address;
wire         m3_ldr_read, m3_ldr_write, m3_ldr_waitrequest;
wire [3:0]   m3_ldr_byteenable;
wire [31:0]  m3_ldr_writedata, m3_ldr_readdata;
wire         m3_ldr_readdatavalid, m3_ldr_writeresponsevalid;
wire [1:0]   m3_ldr_response;

machine_pll fes_machine_pll (
    .refclk(CLOCK1_50), .rst(!top_reset_n), .outclk_0(machine_clk), .outclk_1(machine_audio_clk),
    .outclk_2(ppc_clk),
    .locked(machine_pll_locked) );
fes_de25_machine_audio fes_audio_inst (
    .source_clk(machine_clk), .audio_clk(machine_audio_clk), .locked(machine_pll_locked),
    .hold(standard_exec_reset), .fault(scanout_clock_fault),
    .left_sample(standard_audio_left), .right_sample(standard_audio_right),
    .HDMI_MCLK(HDMI_MCLK), .HDMI_SCLK(HDMI_SCLK),
    .HDMI_LRCLK(HDMI_LRCLK), .HDMI_I2S(HDMI_I2S) );
qsys_top soc_inst (
    .fes_scanout_audio_sample            (standard_audio_sample),
    .fes_scanout_audio_reset             (standard_exec_reset),
    .fes_scanout_machine_clk_clk         (machine_clk),
    .fes_m3_sidecar_cap_rst              (m3_cap_rst),
    .fes_m3_sidecar_cap_address          (m3_cap_address),
    .fes_m3_sidecar_cap_burstcount       (m3_cap_burstcount),
    .fes_m3_sidecar_cap_write            (m3_cap_write),
    .fes_m3_sidecar_cap_writedata        (m3_cap_writedata),
    .fes_m3_sidecar_cap_byteenable       (m3_cap_byteenable),
    .fes_m3_sidecar_cap_waitrequest      (m3_cap_waitrequest),
    .fes_m3_sidecar_beacon_valid         (m3_beacon_valid),
    .fes_m3_sidecar_beacon_word          (m3_beacon_word),
    .fes_m3_sidecar_exec_hold            (m3_exec_hold),
    .fes_m3_sidecar_grant_valid          (m3_grant_valid),
    .fes_m3_sidecar_ext_sys_b0           (m3_ext_sys_b0),
    .fes_m3_sidecar_ext_sys_b1           (m3_ext_sys_b1),
    .fes_m3_sidecar_ext_p1               (m3_ext_p1),
    .fes_m3_sidecar_ext_p2               (m3_ext_p2),
    .fes_m3_sidecar_ldr_address          (m3_ldr_address),
    .fes_m3_sidecar_ldr_read             (m3_ldr_read),
    .fes_m3_sidecar_ldr_write            (m3_ldr_write),
    .fes_m3_sidecar_ldr_byteenable       (m3_ldr_byteenable),
    .fes_m3_sidecar_ldr_writedata        (m3_ldr_writedata),
    .fes_m3_sidecar_ldr_readdata         (m3_ldr_readdata),
    .fes_m3_sidecar_ldr_readdatavalid    (m3_ldr_readdatavalid),
    .fes_m3_sidecar_ldr_writeresponsevalid(m3_ldr_writeresponsevalid),
    .fes_m3_sidecar_ldr_response         (m3_ldr_response),
    .fes_m3_sidecar_ldr_waitrequest      (m3_ldr_waitrequest),"""
    top = replace_once(top, "qsys_top soc_inst (", pre_soc)
    top = replace_once(top, "\nendmodule", _build_sidecar_sv(lpddr_map) + "\nendmodule")
    top_path.write_text(top)

    # Update golden_top.qsf
    qsf_path = project / "golden_top.qsf"
    qsf = qsf_path.read_text()
    qsf = replace_once(qsf, "set_global_assignment -name SEED 1\n", f"set_global_assignment -name SEED {seed}\n")
    qsf = replace_once(qsf, "set_global_assignment -name SDC_FILE fes_mailbox/clocks.sdc\n", "")
    extra_qsf = "\n# Model 3 Option 2 managed shell sources\n"
    extra_qsf += "set_global_assignment -name IP_FILE fes_mailbox/machine_pll.ip\n"
    extra_qsf += "set_global_assignment -name VERILOG_FILE fes_mailbox/fes_de25_machine_audio.v\n"
    extra_qsf += "set_global_assignment -name VERILOG_FILE fes_mailbox/fes_audio_output.v\n"
    extra_qsf += "set_global_assignment -name VERILOG_FILE fes_mailbox/fes_audio_i2s.v\n"
    extra_qsf += "set_global_assignment -name QSYS_FILE model3/model3_emif_b.qsys\n"
    extra_qsf += "set_global_assignment -name IP_FILE model3/ip/EMIF_Qsys/EMIF_Qsys_emif_ddr4a_0.ip\n"
    extra_qsf += "set_instance_assignment -name AUTO_CLOCK_ENABLE_RECOGNITION OFF -to u_model3|u_sys|u_cpu|u_lsu\n"
    extra_qsf += "set_global_assignment -name IP_FILE model3/ip/EMIF_Qsys/EMIF_Qsys_reset_in.ip\n"
    extra_qsf += "set_global_assignment -name SYSTEMVERILOG_FILE model3/axil_driver_calibration.sv\n"
    extra_qsf += "set_global_assignment -name VERILOG_FILE model3/fes_de25_pcm_capture.v\n"
    for sv in m3_sv_files:
        extra_qsf += f"set_global_assignment -name SYSTEMVERILOG_FILE {sv}\n"
    extra_qsf += "set_global_assignment -name SEARCH_PATH model3\n"
    extra_qsf += "set_global_assignment -name SEARCH_PATH model3/m68000\n"
    extra_qsf += 'set_instance_assignment -name AUTO_CLOCK_ENABLE_RECOGNITION OFF -to "u_model3|u_sound|u_m68k"\n'
    extra_qsf += 'set_instance_assignment -name ALLOW_SYNCH_CTRL_USAGE OFF -to "u_model3|u_sound|u_m68k"\n'
    extra_qsf += f'set_global_assignment -name OPTIMIZATION_MODE "{OPTIMIZATION_MODE}"\n'
    extra_qsf += "set_global_assignment -name VERILOG_MACRO QUARTUS=1\n"
    extra_qsf += "set_global_assignment -name SDC_FILE fes_mailbox/machine-clocks.sdc\n"
    qsf_path.write_text(qsf + extra_qsf)

    # Record standard_zx81 metadata required by scanout/machine_findings and bridge_reset
    inputs_path = directory / "inputs.json"
    inputs = json.loads(inputs_path.read_text())
    inputs[RECORD] = {
        "core": CORE_ID,
        "build_id": package_build_id,
        "model": model,
        "expansion_socket": False,
        "computer_offset": COMPUTER_OFFSET,
        "loader_offset": LOADER_OFFSET,
        "machine_clock_hz": MACHINE_HZ,
        "scope": "standard-core-board-integration",
        "runtime_admission": "not-qualified",
        "standard_sdc_sha256": sha((local / "machine-clocks.sdc").read_bytes()),
        "machine_pll": {"sha256": sha(machine_ip.read_bytes()), "parameters": dict(PLL_PARAMETERS)},
        "staged_source_sha256": zx81.standard_staged_sources(project),
        "window": {
            "contract": "fes.fabric.de25-hps-window 1.0",
            "control_offset": win_off,
            "bridge": dict(WINDOW_BRIDGE),
            "max_additional_latency": WINDOW_MAX_ADDITIONAL_LATENCY,
        },
    }
    inputs["scanout"]["build_identity_scheme"] = "canonical-standard-computer-v2"
    inputs["scanout"]["compiled_top_sha256"] = sha(top_path.read_bytes())
    inputs["scanout"]["rendered_integration_sha256"] = sha(script_path.read_bytes())
    inputs_path.write_text(json.dumps(inputs, indent=2, sort_keys=True) + "\n")
    return selected, scanout, combined, hps, display


def _generate(_spec, selected, scanout, combined, hps, display, quartus, version):
    directory = selected / "combined/hps"
    project = directory / "project"
    m3_proj = project / "model3"
    qsys_dir = quartus.parent.parent.parent / "qsys/bin"
    qsys_script = qsys_dir / "qsys-script"
    qsys_gen = qsys_dir / "qsys-generate"

    print("+ qsys-script model3/prepare-emif.tcl", flush=True)
    hps.run_logged(
        [str(qsys_script), "--quartus-project=golden_top", f"--script={m3_proj / 'prepare-emif.tcl'}"],
        project, directory / "emif-prepare.log",
    )
    print("+ qsys-generate model3/model3_emif_b.qsys --synthesis=VERILOG", flush=True)
    hps.run_logged(
        [str(qsys_gen), str(m3_proj / "model3_emif_b.qsys"),
         "--synthesis=VERILOG", f"--output-directory={m3_proj / 'model3_emif_b'}"],
        project, directory / "emif-generate.log",
    )
    _ = _parse_ports((m3_proj / "model3_emif_b/synth/model3_emif_b.v").read_text())

    print("+ scanout/combined Qsys generation", flush=True)
    combined.generate(selected / "combined", hps, display, quartus, version)

    extra_sdcs = tuple(
        path.relative_to(project).as_posix()
        for path in sorted(m3_proj.rglob("altera_reset_controller.sdc"))
    )
    print(f"+ write_vendor_reset_timing (extra_reset_sdcs={extra_sdcs})", flush=True)
    scanout.write_vendor_reset_timing(directory, extra_reset_sdcs=extra_sdcs)


def _compile_board(_spec, selected, _scanout, hps, display, quartus):
    directory = selected / "combined/hps"
    artifact = hps.compile_project(directory, quartus)
    hps.linux_configuration_artifacts(directory, quartus, artifact, hps_initialization="HPS FIRST")
    return artifact


board = types.SimpleNamespace(
    has_window=_has_window,
    per_model_clocks=_per_model_clocks,
    clocks=_clocks,
    capture=_capture,
    prepare=_prepare,
    generate=_generate,
    compile_board=_compile_board,
)
