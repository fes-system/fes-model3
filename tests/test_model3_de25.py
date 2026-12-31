# SPDX-License-Identifier: GPL-3.0-or-later
"""Unit checks for the DE25 Sega Model 3 ADR 0013 contract, wrapper, and producer.

Runs in an assembled FES tree: python3 -m unittest -v tests.test_model3_de25
"""
import hashlib
import importlib.util
import json
from pathlib import Path
import re
import tempfile
import tomllib
import unittest

from boards.de25nano.producers import build_model3_package as producer

ROOT = Path(__file__).resolve().parents[1]
MODEL3_DIR = ROOT / "boards/de25nano/model3"
CORE_RTL = ROOT / "cores/fes-model3/rtl"


def _load(path: Path, name: str):
    spec = importlib.util.spec_from_file_location(name, path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod


def _sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


class Model3De25ContractTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.build_mod = _load(MODEL3_DIR / "build.py", "test_m3_build")
        cls.bases_mod = _load(MODEL3_DIR / "signoff_bases.py", "test_m3_bases")

    def test_response_queue_review(self):
        from boards.de25nano.scanout import machine_findings as findings

        def row(direction, bits, percent):
            return (
                f"; M20K ; {bits} ; {percent} ; soc_inst|mm_interconnect_0|"
                f"subsys_hps_f2sdram_adapter_axi4_sub_agent|{direction}_rsp_fifo|"
                "my_altera_avalon_sc_fifo_wr|gen_blk9.gen_blk10_else.altera_syncram_component|"
                "auto_generated|altera_syncram_impl1|ALTERA_SYNCRAM ; ;"
            )

        def review(rows):
            text = "\n".join([
                f"; FLP-10000 - RAM ; Medium ; {len(rows)} ;",
                "Status: Failed", "; FLP-10000 - RAM ;",
                "; Location ; Bits ; Percent ; Node ; Waived ;", *rows,
            ])
            return findings.review(text, "", self.bases_mod.BASES)

        rows = [row("read", 144, "0.7"), row("write", 288, "1.4"),
                row("write", 640, "3.1"), row("write", 640, "3.1")]
        self.assertEqual(review(rows)[0]["violations"], 4)
        for bad in (rows[:-1], rows + rows[-1:], [row("write", 144, "0.7"), *rows[1:]],
                    [row("read", 145, "0.7"), *rows[1:]], [row("read", 144, "0.8"), *rows[1:]],
                    [rows[0].replace("agent", "other"), *rows[1:]]):
            with self.subTest(rows=bad), self.assertRaises(findings.BuildError):
                review(bad)

    def test_sources_closure_exists(self):
        repo_root = ROOT.parents[1]
        missing = [p for p in sorted(self.build_mod.SOURCES) if not (repo_root / p).is_file()]
        self.assertEqual(missing, [], f"missing files in SOURCES: {missing}")

    def test_hw_tcl_exposes_loader_slave_and_sidecar_ports(self):
        tcl = (CORE_RTL / "de25/fes_de25_model3_standard_hw.tcl").read_text()
        sv = (CORE_RTL / "de25/fes_de25_model3_standard.sv").read_text()
        self.assertIn("loader loader_ clk_sys system_reset 6 64", tcl)
        for port in (
            "m3_ldr_address", "m3_ldr_read", "m3_ldr_write", "m3_ldr_byteenable", "m3_ldr_writedata",
            "m3_ldr_readdata", "m3_ldr_readdatavalid", "m3_ldr_writeresponsevalid", "m3_ldr_response",
            "m3_ldr_waitrequest",
        ):
            self.assertIn(port, tcl)
            self.assertIn(port, sv)
        self.assertIn("ldr_req_toggle", sv)
        self.assertIn("ldr_ack_toggle", sv)

    def test_sdc_uses_port_clock_guard(self):
        sdc = (MODEL3_DIR / "model3-clocks.sdc").read_text()
        self.assertIn("get_clocks -nowarn -of_objects [get_ports {CLOCK1_50}]", sdc)
        self.assertIn("ldr_req_tgl", sdc)
        self.assertIn("ldr_ack_tgl", sdc)
        self.assertIn("m3_cal_done_sync[0]|d", sdc)
        self.assertIn("m3_top_rst_sync[0] m3_pll_lock_sync[0] m3_cal_rst_sync[0] m3_cal_lock_sync[0]", sdc)
        self.assertIn("u_m3_cal|calibrated", sdc)
        self.assertNotIn("r_cal_done_rst_n", sdc)
        self.assertNotIn("m3_emif_ok_sync[0]|d", sdc)

    def test_no_vendor_files_and_own_top_anchors(self):
        self.assertFalse(hasattr(self.build_mod, "VENDOR_FILES"))
        self.assertFalse((MODEL3_DIR / "emif-b-hps.tcl").exists())
        for path in self.build_mod.LPDDR4B:
            self.assertIn(path, self.build_mod.SOURCES)
        lpddr4b = self.build_mod._lpddr4b()
        self.assertEqual(
            [name for name in lpddr4b.ip_files(self.build_mod.MEMORY)],
            ["ip/EMIF_Qsys/EMIF_Qsys_emif_ddr4a_0.ip", "ip/EMIF_Qsys/EMIF_Qsys_reset_in.ip",
             "ip/model3_emif_b/model3_emif_b_fabric100.ip", "ip/model3_emif_b/model3_emif_b_control50.ip"],
        )
        self.assertIn(self.build_mod.CALIBRATION_RTL, self.build_mod.SOURCES)
        self.assertEqual(len(self.build_mod.LPDDR4B_PINS), 12)

        sidecar = self.build_mod._build_sidecar_sv(self.build_mod.LPDDR4B_PINS)
        self.assertIn("fes_mister_lpddr_calibration u_m3_cal (", sidecar)
        self.assertIn("27'h5000400", sidecar)
        self.assertNotIn("axil_driver_calibration", sidecar)
        for pin in self.build_mod.LPDDR4B_PINS.values():
            self.assertIn(pin, sidecar)

        combined = _load(ROOT / "boards/de25nano/combined/build.py", "test_m3_combined")
        machine_board = _load(ROOT / "boards/de25nano/machine/board.py", "test_m3_machine_board")
        top = (ROOT / "boards/de25nano/hps/golden_top.v").read_text()
        top = combined.attach_video(top, "idle")
        top = self.build_mod.replace_once(top, "//`define ENABLE_LPDDR4B", "`define ENABLE_LPDDR4B")
        for pin in ("HDMI_MCLK", "HDMI_SCLK", "HDMI_LRCLK", "HDMI_I2S"):
            top = self.build_mod.replace_once(top, f".{pin}({pin})", f".{pin}()")
        top = machine_board.connect_window_reset(top)
        top = self.build_mod.replace_once(top, "\nendmodule", sidecar + "\nendmodule")
        self.assertIn(".h2f_reset_reset (hps_reset),", top)
        self.assertIn("fes_mister_lpddr_calibration u_m3_cal (", top)

    def test_signoff_bases_sources_match_tree(self):
        for rel, expected_sha in self.bases_mod.SOURCES.items():
            actual = _sha256(ROOT / rel)
            self.assertEqual(actual, expected_sha, f"digest mismatch for {rel}")
        self.assertTrue(len(self.bases_mod.BASES) >= 10)
        for basis in self.bases_mod.BASES:
            self.assertIn("rule", basis)
            self.assertIn("name", basis)
            self.assertIn("match", basis)
            self.assertIn("qualifier", basis)

    def test_lnt_30010_ppc_bridge_sync_reset_basis(self):
        matches = [b for b in self.bases_mod.BASES if b["name"] == "ppc-bridge-sync-reset"]
        self.assertEqual(len(matches), 1)
        basis = matches[0]
        self.assertEqual(basis["rule"], "LNT-30010")
        self.assertIsNone(basis["count"])
        self.assertEqual(basis["minimum"], 0)
        self.assertEqual(basis["sdc"], ())
        self.assertIsNotNone(re.fullmatch(basis["match"][0], "u_model3|u_sys|u_ppc_bridge|ppc_rst_o~_Duplicate_1"))
        self.assertIsNotNone(re.fullmatch(basis["match"][0], "u_model3|u_sys|u_ppc_bridge|ppc_rst_o"))
        self.assertIsNone(re.fullmatch(basis["match"][0], "u_model3|u_sys|u_cpu|other_rst"))
        self.assertIsNotNone(re.fullmatch(basis["match"][1], "--"))
        self.assertIsNone(re.fullmatch(basis["match"][1], "u_model3|u_sys|u_cpu|some_reg|ACLR"))

    def test_producer_manifest_metadata(self):
        repo_url = "https://github.com/fes-system/fes-model3"
        with tempfile.TemporaryDirectory() as tmp:
            payload = Path(tmp) / "core.rbf"
            payload.write_bytes(b"test-rbf-bytes")
            fake_root = Path(tmp) / "sources/misteross"
            fake_root.mkdir(parents=True)
            record = json.dumps({
                "repository": repo_url,
                "revision": "a" * 40,
                "recipe_sha256": "b" * 64,
                "tools": {"quartus": "26.3.0 sha256:" + "c" * 64},
                "source_inputs": {},
                "parameters": {
                    "core_id": "fes.model3",
                    "model": "step1",
                    "programming_profile": "de25-linux-computer-v1",
                    "guest_memory": "hps-window",
                },
            }).encode()
            raw = producer.manifest(record, payload, root=fake_root)
            doc = tomllib.loads(raw.decode())
            self.assertEqual(doc["core"]["id"], "fes.model3")
            self.assertEqual(doc["target"]["programming_profile"], "de25-linux-computer-v1")
            self.assertEqual(doc["abi"], {"id": "fes.computer", "major": 1, "minor": 0})
            iface_ids = {i["id"] for i in doc["interfaces"]}
            self.assertIn("fes.fabric.de25-model3-loader", iface_ids)
            self.assertIn("fes.fabric.de25-hps-window", iface_ids)
            self.assertIn("fes.fabric.de25-scanout", iface_ids)
            self.assertEqual(doc["source"]["license"], "GPL-3.0-or-later")


if __name__ == "__main__":
    unittest.main()
