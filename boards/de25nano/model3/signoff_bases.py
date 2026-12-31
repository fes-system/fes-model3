# SPDX-License-Identifier: GPL-3.0-or-later
"""Reviewed DE25 signoff bases for Sega Model 3 Step 1.0 (scanout/machine_findings.py).

The shared window-control and minimal-scanout crossings use the reviewed bases
shared with the Atari ST and Amiga machines under the same constraints. Model 3's
Bank B LPDDR4 EMIF calibration IP adds one advisory partial min/max delay entry
(TMC-20021) from Altera's generated SDC. Core-specific placement and RAM
advisories are bound explicitly to Model 3's hierarchy.
"""
import re

from boards.de25nano.scanout.machine_findings import E, PIXEL, advisory, nodes

TABLE = "boards/de25nano/model3/signoff_bases.py"
SOURCES = {
    "boards/de25nano/shared-rtl/fes_de25_hps_window_control.v":
        "e908ff30afeec9e1ea0fc51a7c85afe8d8a572b81a1604c1dde09e859ed695bf",
    "boards/de25nano/scanout/fes_de25_min_scanout.v":
        "fdf4fb6ff0914e6f2d8039e32c936111b51b7c9099cb4b0151e3f8ef9e620222",
    "boards/de25nano/scanout/clocks_min.sdc":
        "536df4b2c4d24e82711a08d34d13705996ebc11589eede9a3d5fe2309b988daa",
}
TOGGLE_ASSIGNMENT = ()

SYS = "pll_inst|iopll_0_outclk0"
MACHINE = "fes_machine_pll|machine_pll_outclk0"
WINDOW = E + re.escape("window_control|")
MIN_SCANOUT_MEM = E + re.escape("display|memory|")
M3_PREFIX = r"(?:u_model3|u_m3_emif|u_m3_cal|u_m3_hps_bridge)\|"


def bundle_sdc(maximum):
    return (
        f"    set_net_delay -max {maximum} -from $launches -to $captures",
        f"    set_data_delay {maximum} -from $launches -to $captures",
        f"    set_max_skew {maximum} -from $launches -to $captures",
        f"    set_max_delay {maximum} -from $launches -to $captures",
        "    set_min_delay 0.000 -from $launches -to $captures",
    )


MACHINE_BUNDLE_LIMIT_SDC = (
    "set machine_clock [get_clocks -nowarn {fes_machine_pll|machine_pll_outclk0}]",
    "set machine_period [get_clock_info -period $machine_clock]",
    "set machine_bundle_max_ns [format %.3f [expr {min(10.0, (floor($machine_period * 1000.0) - 1.0) / 1000.0)}]]",
)

WINDOW_BASE_SDC = (
    "    window_base         {window_control|base_lo[*] window_control|base_lo[*]~DUPLICATE*} {window_control|base_machine[*]} 20 64 20 32",
    "    window_granted       {window_control|granted}              {window_control|granted_sync[0]}       1",
    '    set first_d [get_pins -compatibility_mode -nocase -nowarn "${base}|${head}|d"]',
    "    set_false_path -from $launches -to $first_d",
    *MACHINE_BUNDLE_LIMIT_SDC,
    *bundle_sdc("$machine_bundle_max_ns"),
)
WINDOW_FAULT_SDC = (
    "    window_fault_record {window_control|fault_launch[*]}                                 {window_control|machine_fault[*]} 5 5 5 5",
    "    window_fault_request {window_control|fault_request}        {window_control|fault_request_sync[0]} 1",
    "    window_fault_ack     {window_control|fault_ack}            {window_control|fault_ack_sync[0]}     1",
    '    set first_d [get_pins -compatibility_mode -nocase -nowarn "${base}|${head}|d"]',
    "    set_false_path -from $launches -to $first_d",
    *MACHINE_BUNDLE_LIMIT_SDC,
    *bundle_sdc("$machine_bundle_max_ns"),
)
LDR_SDC = (
    "    ldr_req_tgl      {ldr_req_toggle}                1 {ldr_req_sync[0]}                    {ldr_req_sync[1]}",
    "    ldr_ack_tgl      {ldr_ack_toggle}                1 {ldr_ack_sync[0]}                    {ldr_ack_sync[1]}",
    *MACHINE_BUNDLE_LIMIT_SDC,
    *bundle_sdc("$machine_bundle_max_ns"),
)
MIN_SCANOUT_SDC = (
    "set fes_de25_min_scanout_base {soc_inst|subsys_periph|fes_scanout|fes_scanout|display|memory}",
    "source [file join [file dirname [info script]] clocks.sdc]",
)

WINDOW_BASE = (
    "Shared FES fes_de25_hps_window_control.v base_lo -> base_machine held-bundle crossing "
    "bounded to 10 ns or one machine period rounded down."
)
WINDOW_FAULT = (
    "Shared FES fes_de25_hps_window_control.v fault_launch -> machine_fault held-bundle crossing "
    "bounded to 10 ns or one machine period rounded down."
)
LDR_BUNDLE = (
    "2-FF toggle handshake in fes_de25_model3_standard.sv crossing the 64-byte loader Avalon-MM "
    "transaction between clk_sys and machine_clk; payload registers remain held from request/ack "
    "toggle launch until the opposite domain observes the synchronized toggle."
)
MIN_SCANOUT_GRAY = (
    "Dual-clock M20K pixel FIFO pointer crossing in fes_de25_min_scanout.v (clk_sys <-> pixel_clk): "
    "13-bit Gray-coded pointers bounded by clocks_min.sdc."
)
MIN_SCANOUT_CROP = (
    "Sys to pixel held crop control in fes_de25_min_scanout.v bounded by clocks_min.sdc."
)
MIN_SCANOUT_FAULT = (
    "Pixel to sys held fault-coordinate metadata in fes_de25_min_scanout.v bounded by clocks_min.sdc."
)
MIN_SCANOUT_FRAME_STATUS = (
    "Pixel to sys frame status flag in fes_de25_min_scanout.v bounded by clocks_min.sdc."
)

# The AXI adapter accepts 16 outstanding requests. Its response queues
# need one read and one write per clock regardless of depth. Bind the
# four physical slices by payload, utilization and generated hierarchy.
def response_slice(direction, bits, percent, count):
    node = (
        "soc_inst|mm_interconnect_0|subsys_hps_f2sdram_adapter_axi4_sub_agent|"
        f"{direction}_rsp_fifo|my_altera_avalon_sc_fifo_wr|"
        "gen_blk9.gen_blk10_else.altera_syncram_component|auto_generated|"
        "altera_syncram_impl1|ALTERA_SYNCRAM"
    )
    return {
        "rule": "FLP-10000", "name": f"axi-{direction}-response-{bits}",
        "count": count, "sdc": (),
        "qualifier": "Shallow Platform Designer response FIFO sized for the AXI acceptance limit.",
        "match": {1: str(bits), 2: re.escape(percent), 3: re.escape(node)},
    }


BASES = (
    response_slice("read", 144, "0.7", 1),
    response_slice("write", 288, "1.4", 1),
    response_slice("write", 640, "3.1", 2),
    {
        "rule": "CDC-50001", "name": "window-base", "count": None, "sdc": WINDOW_BASE_SDC,
        "qualifier": WINDOW_BASE,
        "match": {0: nodes(WINDOW + r"base_lo\[\d+\](?:~DUPLICATE\d*)?"),
                  1: nodes(WINDOW + r"base_machine\[\d+\]"),
                  2: re.escape(SYS), 3: re.escape(MACHINE)},
    },
    {
        "rule": "CDC-50001", "name": "window-fault-record", "count": None, "sdc": WINDOW_FAULT_SDC,
        "qualifier": WINDOW_FAULT,
        "match": {0: nodes(WINDOW + r"fault_launch\[\d+\]"),
                  1: nodes(WINDOW + r"machine_fault\[\d+\]"),
                  2: re.escape(MACHINE), 3: re.escape(SYS)},
    },
    {
        "rule": "CDC-50001", "name": "loader-req-bundle", "count": None, "minimum": 0, "sdc": LDR_SDC,
        "qualifier": LDR_BUNDLE,
        "match": {0: nodes(E + r"ldr_req_(?:wr|addr\[\d+\]|be\[\d+\]|wdata\[\d+\])"),
                  1: nodes(E + r"ldr_m_(?:wr|addr\[\d+\]|be\[\d+\]|wdata\[\d+\])"),
                  2: re.escape(SYS), 3: re.escape(MACHINE)},
    },
    {
        "rule": "CDC-50001", "name": "loader-resp-bundle", "count": None, "minimum": 0, "sdc": LDR_SDC,
        "qualifier": LDR_BUNDLE,
        "match": {0: nodes(E + r"ldr_resp_(?:rdata\[\d+\]|code\[\d+\])"),
                  1: nodes(E + r"ldr_resp_(?:rdata_sys\[\d+\]|code_sys\[\d+\])"),
                  2: re.escape(MACHINE), 3: re.escape(SYS)},
    },
    {
        "rule": "CDC-50001", "name": "min-scanout-frame-started-ok", "count": 1, "minimum": 0,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_FRAME_STATUS,
        "match": {0: nodes(MIN_SCANOUT_MEM + "frame_started_ok_pix"),
                  1: nodes(MIN_SCANOUT_MEM + "frame_started_ok_cap"),
                  2: re.escape(PIXEL), 3: re.escape(SYS)},
    },
    {
        "rule": "CDC-50001", "name": "min-scanout-frame-underflow", "count": 1, "minimum": 0,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_FRAME_STATUS,
        "match": {0: nodes(MIN_SCANOUT_MEM + "frame_underflow_pix"),
                  1: nodes(MIN_SCANOUT_MEM + "frame_underflow_cap"),
                  2: re.escape(PIXEL), 3: re.escape(SYS)},
    },
    {
        "rule": "CDC-50008", "name": "min-scanout-wr-gray", "count": 1,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_GRAY,
        "match": {0: nodes(MIN_SCANOUT_MEM + r"wr_gray_sys\[\*\]"),
                  1: nodes(MIN_SCANOUT_MEM + r"wr_gray_sync0\[\*\]"),
                  2: re.escape(SYS), 3: re.escape(PIXEL), 4: "2"},
    },
    {
        "rule": "CDC-50008", "name": "min-scanout-rd-gray", "count": 1,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_GRAY,
        "match": {0: nodes(MIN_SCANOUT_MEM + r"rd_gray_pix\[\*\]"),
                  1: nodes(MIN_SCANOUT_MEM + r"rd_gray_sync0\[\*\]"),
                  2: re.escape(PIXEL), 3: re.escape(SYS), 4: "2"},
    },
    {
        "rule": "CDC-50102", "name": "min-scanout-arm-crop", "count": 1, "minimum": 0,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_CROP,
        "match": {0: nodes(MIN_SCANOUT_MEM + "arm_crop_sys"),
                  1: nodes(MIN_SCANOUT_MEM + "armed_crop_pix"),
                  2: re.escape(SYS), 3: re.escape(PIXEL)},
    },
    {
        "rule": "CDC-50002", "name": "min-scanout-arm-crop-single-path", "count": 1, "minimum": 0,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_CROP,
        "match": {0: nodes(MIN_SCANOUT_MEM + "arm_crop_sys"),
                  1: nodes(MIN_SCANOUT_MEM + "armed_crop_pix"),
                  2: re.escape(SYS), 3: re.escape(PIXEL), 4: re.escape("Asynchronous transfer")},
    },
    {
        "rule": "CDC-50102", "name": "min-scanout-fault-h", "count": 1,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_FAULT,
        "match": {0: nodes(MIN_SCANOUT_MEM + r"fault_h_pix\[\*\]"),
                  1: nodes(MIN_SCANOUT_MEM + r"fault_h_cap\[\*\]"),
                  2: re.escape(PIXEL), 3: re.escape(SYS)},
    },
    {
        "rule": "CDC-50102", "name": "min-scanout-fault-lane", "count": 1,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_FAULT,
        "match": {0: nodes(MIN_SCANOUT_MEM + r"fault_lane_pix\[\*\]"),
                  1: nodes(MIN_SCANOUT_MEM + r"fault_lane_cap\[\*\]"),
                  2: re.escape(PIXEL), 3: re.escape(SYS)},
    },
    {
        "rule": "CDC-50102", "name": "min-scanout-fault-v", "count": 1,
        "sdc": MIN_SCANOUT_SDC, "qualifier": MIN_SCANOUT_FAULT,
        "match": {0: nodes(MIN_SCANOUT_MEM + r"fault_v_pix\[\*\]"),
                  1: nodes(MIN_SCANOUT_MEM + r"fault_v_cap\[\*\]"),
                  2: re.escape(PIXEL), 3: re.escape(SYS)},
    },
    advisory(
        "FLP-10000", "f2sdram-win-cdc-cmd-rsp", 3,
        nodes(
            r"(?:" + re.escape("soc_inst|subsys_periph|fes_win_cdc|fes_win_cdc|cmd_fifo|") + r"[^ ]+|"
            + re.escape("soc_inst|subsys_periph|fes_win_cdc|fes_win_cdc|rsp_fifo|") + r"[^ ]+)(?:\|[^ ]+)?"
        ),
        "Platform Designer mm_ccb clock-crossing FIFOs for fes_win_cdc.",
    ),
    advisory(
        "FLP-10000", "window-port0-fifo", 3,
        nodes(re.escape("soc_inst|subsys_periph|fes_scanout|fes_scanout|window|port0|") + r"[^ ]+"),
        "Shared FES fes_de25_hps_window_capture port0 command/data FIFO M20K blocks.",
    ),
    advisory(
        "FLP-10000", "model3-m20k-utilization", 3,
        nodes(M3_PREFIX + r"[^ ]+"),
        "Model 3 M20K RAM blocks sized for architectural widths or single-cycle access.",
    ),
    advisory(
        "FLP-40006", "model3-recoverable-pipeline", 0,
        M3_PREFIX + r".+",
        "Model 3 timing pipeline registers kept for 100 MHz closure on Agilex 5.",
    ),
    advisory(
        "TMC-20602", "model3-endpoint-tension", 0,
        r"(?:" + M3_PREFIX + r"|" + re.escape("soc_inst|") + r"|m3_[a-z0-9_]+(?:\[\d+\])?).*",
        "Placement endpoint tension advisory; timing is closed across all 4 STA corners.",
    ),
    advisory(
        "RES-50010", "model3-constant-reset-sync", 0,
        r".+",
        "Low-severity constant reset synchronizer advisory from Quartus Pro 26.3.",
    ),
    advisory(
        "TMC-20021", "emif-ip-partial-min-max", 2,
        r"EMIF_Qsys_emif_ddr4a_0_emif_io96b_lpddr4_.*\.sdc:\d+ \(from IP\)",
        "Altera-generated LPDDR4 Bank B EMIF IP SDC partial min-delay constraint.",
    ),
    {
        "rule": "LNT-30010",
        "name": "ppc-bridge-sync-reset",
        "count": None,
        "minimum": 0,
        "sdc": (),
        "qualifier": (
            "m3_ppc_bridge.sv: ppc_rst_o is a synchronous reset register on ppc_clk (150 MHz) "
            "feeding u_cpu synchronous clears (SCLR) and datapath clock enables (ENA) in one clock "
            "domain with zero asynchronous reset loads."
        ),
        "match": {
            0: re.escape("u_model3|u_sys|u_ppc_bridge|ppc_rst_o") + r"(?:~_Duplicate_\d+|~DUPLICATE\d*)?",
            1: re.escape("--"),
        },
    },
)


def toggle_assignment(_record: dict) -> tuple[str, ...]:
    """No extra QSF toggle assignments needed."""
    return TOGGLE_ASSIGNMENT


def select_bases(_record: dict) -> tuple[dict, ...]:
    """Return the Model 3 signoff bases."""
    return BASES
