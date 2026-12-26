#!/usr/bin/env bash
# SPDX-License-Identifier: GPL-3.0-or-later
# Live DE25-Nano bring-up harness for the Option 2 (CPU-HDMI) Sega Model 3 core.
#
# Designed to run under FES's de25_pool.py --run, which supplies:
#   DE25_SERIAL, DE25_KIT_ID, DE25_RESTORE_BASELINE, DE25_CLAIM_TOKEN
#
# Usage:
#   run_de25_kit.sh \
#     --fcore <path.fcore> \
#     --loader <aarch64 m3_kit_loader> \
#     --vf3-dir <dir with fixed_crom.bin, vrom.bin, banked_crom.bin> \
#     --run-dir <output directory with OWNER file> \
#     --fes-scripts <dir with de25_restore.py, de25_menu_ready.py> \
#     --kssh <path to kssh helper> \
#     --fogcast-bin <path to fogcast CLI> \
#     --fogcast-api-bin <path to fogcast-api> \
#     --repo-dir <fes-model3 git checkout> \
#     [--pr <num>]
set -euo pipefail

FCORE=""
LOADER=""
VF3_DIR=""
RUN_DIR=""
FES_SCRIPTS=""
KSSH=""
FOGCAST_BIN=""
FOGCAST_API_BIN=""
REPO_DIR=""
PR_NUM="unopened"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --fcore)           FCORE="$2"; shift 2 ;;
    --loader)          LOADER="$2"; shift 2 ;;
    --vf3-dir)         VF3_DIR="$2"; shift 2 ;;
    --run-dir)         RUN_DIR="$2"; shift 2 ;;
    --fes-scripts)     FES_SCRIPTS="$2"; shift 2 ;;
    --kssh)            KSSH="$2"; shift 2 ;;
    --fogcast-bin)     FOGCAST_BIN="$2"; shift 2 ;;
    --fogcast-api-bin) FOGCAST_API_BIN="$2"; shift 2 ;;
    --repo-dir)        REPO_DIR="$2"; shift 2 ;;
    --pr)              PR_NUM="$2"; shift 2 ;;
    *) echo "Unknown arg: $1" >&2; exit 2 ;;
  esac
done

for req in FCORE LOADER RUN_DIR FES_SCRIPTS KSSH FOGCAST_BIN FOGCAST_API_BIN REPO_DIR; do
  if [[ -z "${!req}" ]]; then
    echo "Missing required flag for $req" >&2
    exit 2
  fi
done

SERIAL="${DE25_SERIAL:?DE25_SERIAL required (run via de25_pool.py)}"
KIT_ID="${DE25_KIT_ID:?DE25_KIT_ID required}"
BASE="${DE25_RESTORE_BASELINE:?DE25_RESTORE_BASELINE required}"
CLAIM_TOKEN="${DE25_CLAIM_TOKEN:-}"

mkdir -p "$RUN_DIR/out" "$RUN_DIR/frames" "$RUN_DIR/logs" "$RUN_DIR/private-home/.config/fogcast" "$RUN_DIR/private-home/.local/share"
LOG="$RUN_DIR/logs/harness.log"
STARTED_AT="$(date -Is)"

log() {
  printf '%s %s\n' "$(date -Is)" "$*" | tee -a "$LOG"
}

# Resolve kit short name, MAC, target_id, and IP address from restore baseline + kssh
eval "$(python3 - "$BASE" "$SERIAL" "$KSSH" <<'PY'
import json, shlex, subprocess, sys
from pathlib import Path

base = json.loads(Path(sys.argv[1]).read_text())
serial = sys.argv[2]
kssh = Path(sys.argv[3])
short = serial[-3:].upper()
mac = str(base.get("mac") or "").lower()
target_id = str(base.get("target_id") or "")
addr = str(base.get("address") or "")
if not addr:
    # Joined kits store their IPv4 address in kits/joined/<SHORT>
    jfile = kssh.parent / "joined" / short
    if jfile.is_file():
        addr = jfile.read_text().strip()
if not addr:
    # Well-known fallback via kssh case mapping inspection
    txt = kssh.read_text()
    import re
    for pat in (rf"{short}\) H=root@([0-9.]+)", rf"D25\|{short}\) H=root@([0-9.]+)"):
        m = re.search(pat, txt)
        if m:
            addr = m.group(1)
            break
if not addr and base.get("joined", {}).get("address"):
    addr = str(base["joined"]["address"])
print(f"KIT_SHORT={shlex.quote(short)}")
print(f"KIT_MAC={shlex.quote(mac)}")
print(f"TARGET_ID={shlex.quote(target_id)}")
print(f"KIT_ADDR={shlex.quote(addr)}")
PY
)"

if [[ -z "$KIT_ADDR" || -z "$TARGET_ID" ]]; then
  log "ERROR: Could not resolve kit address ($KIT_ADDR) or target_id ($TARGET_ID) for $SERIAL"
  exit 3
fi

kssh_cmd() {
  "$KSSH" "$KIT_SHORT" "$@"
}

# Pick an unused local TCP port for our private fogcast-api instance
API_PORT="$(python3 -c 'import socket; s=socket.socket(); s.bind(("127.0.0.1",0)); print(s.getsockname()[1]); s.close()')"
API="127.0.0.1:$API_PORT"
SWAP_HOME="$RUN_DIR/private-home"
HOSTPID=""
MUTATED=0
VERDICT="FAIL"
RESTORE_VERIFIED="false"
HEAD_SHA="$(git -C "$REPO_DIR" rev-parse HEAD)"
DIRTY_BOOL="$( [[ -n "$(git -C "$REPO_DIR" status --porcelain)" ]] && echo true || echo false )"
FCORE_SHA="$(sha256sum "$FCORE" | awk '{print $1}')"
LOADER_SHA="$(sha256sum "$LOADER" | awk '{print $1}')"

snapshot() {
  local dest="$1"
  SERIAL="$SERIAL" KIT_ID="$KIT_ID" KIT_SHORT="$KIT_SHORT" KIT_MAC="$KIT_MAC" TARGET_ID="$TARGET_ID" \
    KSSH_BIN="$KSSH" API_URL="http://$API" DEST="$dest" python3 - <<'PY'
import hashlib, json, os, subprocess, urllib.request
api = os.environ["API_URL"]
kit = os.environ["KIT_SHORT"]
kssh = os.environ["KSSH_BIN"]
def get(url):
    with urllib.request.urlopen(url, timeout=15) as r:
        return json.load(r)
health = get(api + "/api/v1/health")
def kjson(ep):
    cmd = f'T=$(grep "^token" /media/fat/fogcast/agent.toml | cut -d= -f2 | xargs); curl -fsS -H "Authorization: Bearer $T" http://127.0.0.1:8182{ep}'
    return json.loads(subprocess.check_output([kssh, kit, cmd], text=True, timeout=20))
agent_health = kjson("/v1/health")
agent_status = kjson("/v1/status")
lease = kjson("/v1/kit/lease")
native = subprocess.check_output([
    kssh, kit,
    "printf 'boot_id='; cat /proc/sys/kernel/random/boot_id; "
    "printf '\\nkernel='; uname -r; "
    "printf '\\nmac='; cat /sys/class/net/eth0/address; "
    "printf '\\nmounts\\n'; awk '$2==\"/\" || $2==\"/media/fat\" || $2==\"/run/fogcast/fesdata3\"' /proc/mounts"
], text=True, timeout=20)
conn = (health.get("target") or {}).get("connection") or {}
actual_mac = native.split("mac=", 1)[-1].splitlines()[0].strip().lower()
expected_mac = os.environ["KIT_MAC"].strip().lower()
mac_ok = (not expected_mac) or (actual_mac == expected_mac)
raw = {
    "kit": os.environ["KIT_ID"],
    "serial": os.environ["SERIAL"] if mac_ok else "",
    "target_id": conn.get("target_id"),
    "boot_id": conn.get("boot_id"),
    "host_health": health,
    "agent_health": agent_health,
    "agent_status": agent_status,
    "lease": lease,
    "native_readonly": native,
    "native_sha256": hashlib.sha256(native.encode()).hexdigest(),
}
open(os.environ["DEST"], "w").write(json.dumps(raw, indent=2, sort_keys=True) + "\n")
if not mac_ok:
    raise SystemExit(f"MAC mismatch: got {actual_mac}, expected {expected_mac}")
if raw["target_id"] != os.environ["TARGET_ID"]:
    raise SystemExit(f"target_id mismatch: got {raw['target_id']}, expected {os.environ['TARGET_ID']}")
PY
}

write_verdict() {
  local finished_at
  finished_at="$(date -Is)"
  python3 - "$RUN_DIR/verdict.json" "$PR_NUM" "$HEAD_SHA" "$DIRTY_BOOL" \
    "$FCORE" "$FCORE_SHA" "$LOADER" "$LOADER_SHA" "$KIT_ID" "$SERIAL" \
    "$STARTED_AT" "$finished_at" "$VERDICT" "$RESTORE_VERIFIED" "$CLAIM_TOKEN" "$0" "$RUN_DIR" <<'PY'
import json, os, subprocess, sys
from pathlib import Path

out, pr, head, dirty, fcore, fcore_sha, loader, loader_sha, kit_id, serial, \
    started, finished, verdict, restore_ok, claim_token, harness, run_dir = sys.argv[1:]

live_head = ""
head_match = None
if pr.isdigit():
    try:
        live_head = subprocess.check_output(
            ["gh", "pr", "view", pr, "--repo", "fes-system/fes-model3", "--json", "headRefOid", "-q", ".headRefOid"],
            text=True, timeout=20,
        ).strip()
        head_match = (live_head == head)
    except Exception:
        pass

doc = {
    "kind": "de25_pool restore receipt",
    "repo": "fes-system/fes-model3",
    "pr": int(pr) if pr.isdigit() else pr,
    "head": head,
    "dirty": dirty == "true",
    "images": {
        Path(fcore).name: fcore_sha,
        Path(loader).name: loader_sha,
    },
    "kit": kit_id,
    "serial": serial,
    "started_at": started,
    "finished_at": finished,
    "verdict": verdict,
    "restore_verified": restore_ok == "true",
    "harness": str(Path(harness).resolve()),
}
if live_head:
    doc["live_head"] = live_head
if head_match is True:
    doc["head_match"] = True
if claim_token:
    doc["claim_token"] = claim_token
summary_file = Path(run_dir) / "out/test-summary.json"
if summary_file.is_file():
    doc["tests"] = json.loads(summary_file.read_text())
Path(out).write_text(json.dumps(doc, indent=2, sort_keys=True) + "\n")
PY
}

cleanup() {
  local rc=$?
  set +e
  if [[ "$MUTATED" = 1 ]]; then
    log "CLEANUP: stopping Model 3, removing /tmp/m3_*, stopping FogCast session"
    kssh_cmd "if [ -x /tmp/m3_kit_loader ]; then /tmp/m3_kit_loader stop >/dev/null 2>&1 || true; fi; rm -f /tmp/m3_kit_loader /tmp/m3_fixed_crom.bin /tmp/m3_vrom.bin /tmp/m3_banked_crom.bin /tmp/m3_sound_prg.bin /tmp/m3_sound_samples.bin" >/dev/null 2>&1 || true
    if [[ -n "$HOSTPID" ]]; then
      curl --noproxy '*' -sS --max-time 30 -H 'Content-Type: application/json' -d '{"target":"de25"}' "http://$API/api/v1/session/stop" > "$RUN_DIR/out/stop-final.json" 2>&1 || true
    fi
    # Wait for kit to return to idle and verify restore against baseline
    for attempt in $(seq 1 24); do
      if snapshot "$RUN_DIR/out/baseline-after.json" >/dev/null 2>&1; then
        if python3 "$FES_SCRIPTS/de25_restore.py" --baseline "$BASE" \
            --before "$RUN_DIR/out/baseline-before.json" \
            --after "$RUN_DIR/out/baseline-after.json" \
            > "$RUN_DIR/out/restore-verification.json" 2> "$RUN_DIR/logs/restore-verification.log"; then
          RESTORE_VERIFIED="true"
          log "RESTORE_VERIFIED=true (attempt $attempt)"
          break
        fi
      fi
      sleep 5
    done
    if [[ -n "$CLAIM_TOKEN" && -s "$RUN_DIR/out/restore-verification.json" ]]; then
      python3 - "$RUN_DIR/out/restore-verification.json" "$CLAIM_TOKEN" <<'PY' || true
import json, os, sys
from pathlib import Path
p = Path(sys.argv[1])
d = json.loads(p.read_text())
d["claim_token"] = sys.argv[2]
tmp = p.with_name(p.name + ".tmp")
tmp.write_text(json.dumps(d, indent=2, sort_keys=True) + "\n")
os.replace(tmp, p)
PY
    fi
    if [[ "$RESTORE_VERIFIED" != "true" ]]; then
      log "ERROR: restore verification failed! See $RUN_DIR/out/restore-verification.json"
      VERDICT="FAIL"
    fi
  fi
  if [[ -n "$HOSTPID" ]]; then
    kill "$HOSTPID" 2>/dev/null || true
    wait "$HOSTPID" 2>/dev/null || true
  fi
  write_verdict
  log "DONE verdict=$VERDICT restore_verified=$RESTORE_VERIFIED rc=$rc"
  if [[ "$MUTATED" = 1 && "$RESTORE_VERIFIED" != "true" ]]; then
    exit 75
  fi
  exit "$rc"
}
trap cleanup EXIT

log "START serial=$SERIAL kit=$KIT_ID ($KIT_SHORT) addr=$KIT_ADDR fcore=$FCORE"

# 1. Verify MAC + read agent token (never logged)
if [[ -n "$KIT_MAC" ]]; then
  ACTUAL_MAC="$(kssh_cmd 'cat /sys/class/net/eth0/address' | tr -d '\r\n' | tr 'A-F' 'a-f')"
  if [[ "$ACTUAL_MAC" != "$KIT_MAC" ]]; then
    log "PREFLIGHT FAIL: MAC mismatch ($ACTUAL_MAC != $KIT_MAC)"
    exit 3
  fi
fi

AGENT_TOKEN="$(kssh_cmd 'grep "^token" /media/fat/fogcast/agent.toml | cut -d= -f2 | xargs')"
if [[ ! "$AGENT_TOKEN" =~ ^[A-Za-z0-9._~-]{32,256}$ ]]; then
  log "PREFLIGHT FAIL: invalid agent token"
  exit 3
fi

AGENT_TOKEN="$AGENT_TOKEN" KIT_ADDR="$KIT_ADDR" TARGET_ID="$TARGET_ID" python3 - "$SWAP_HOME/.config/fogcast/config.toml" <<'PY'
import os, sys
from pathlib import Path
def q(v): return '"' + v.replace('\\', '\\\\').replace('"', '\\"') + '"'
cfg = (
    'selected_target = "de25"\n'
    'request_timeout_seconds = 5\n'
    'upload_timeout_seconds = 60\n\n'
    '[[targets]]\n'
    'name = "de25"\n'
    'enabled = true\n'
    f'address = "http://{os.environ["KIT_ADDR"]}:8182"\n'
    f'target_id = {q(os.environ["TARGET_ID"])}\n'
    f'agent = {q(os.environ["AGENT_TOKEN"])}\n\n'
    '[remote_input]\n'
    'enabled = true\n'
)
p = Path(sys.argv[1])
p.write_text(cfg)
p.chmod(0o600)
PY
unset AGENT_TOKEN

# 2. Start private fogcast-api
HOME="$SWAP_HOME" XDG_CONFIG_HOME="$SWAP_HOME/.config" XDG_DATA_HOME="$SWAP_HOME/.local/share" \
  "$FOGCAST_API_BIN" --config "$SWAP_HOME/.config/fogcast/config.toml" --listen "$API" --headless \
  > "$RUN_DIR/logs/private-host.log" 2>&1 &
HOSTPID=$!

for _ in $(seq 1 40); do
  if curl --noproxy '*' -fsS "http://$API/api/v1/health" -o "$RUN_DIR/out/host-health-before.json" 2>/dev/null; then
    break
  fi
  sleep 1
done
test -s "$RUN_DIR/out/host-health-before.json" || { log "PREFLIGHT FAIL: private fogcast-api did not start"; exit 3; }

# 3. Capture baseline-before.json and verify kit is on baseline BEFORE mutating
snapshot "$RUN_DIR/out/baseline-before.json" || { log "PREFLIGHT FAIL: baseline-before snapshot failed"; exit 3; }
if ! python3 "$FES_SCRIPTS/de25_restore.py" --baseline "$BASE" \
  --before "$RUN_DIR/out/baseline-before.json" \
  --after "$RUN_DIR/out/baseline-before.json" \
  > "$RUN_DIR/out/baseline-before-check.json"; then
  log "PREFLIGHT FAIL: kit not on baseline before run"
  cat "$RUN_DIR/out/baseline-before-check.json" | tee -a "$LOG" >&2 || true
  exit 3
fi
if python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); raise SystemExit(0 if d.get("boot_id_changed") else 1)' "$RUN_DIR/out/baseline-before-check.json"; then
  log "NOTE: kit boot_id changed from recorded baseline; substantive checks all passed"
fi

# Check kit /tmp free space
TMP_AVAIL_KB="$(kssh_cmd "df -k /tmp | awk 'NR==2{print \$4}'")"
log "Kit /tmp available: ${TMP_AVAIL_KB} KiB"

# 4. Install & launch fes.model3.fcore (NO kit-software mutation!)
MUTATED=1
HOME="$SWAP_HOME" XDG_CONFIG_HOME="$SWAP_HOME/.config" XDG_DATA_HOME="$SWAP_HOME/.local/share" \
  "$FOGCAST_BIN" --api "http://$API" --json core-install "$FCORE" > "$RUN_DIR/out/core-install.json" 2> "$RUN_DIR/logs/core-install.log"
PKG_ID="$(python3 -c 'import json,sys; print(json.load(open(sys.argv[1]))["package_id"])' "$RUN_DIR/out/core-install.json")"
log "Installed core package_id=$PKG_ID"

ENTRY_JSON="$(curl --noproxy '*' -fsS -H 'Content-Type: application/json' \
  -d "{\"title\":\"Model3 Step1 Bringup\",\"package_id\":\"$PKG_ID\"}" \
  "http://$API/api/v1/library/core-entries")"
printf '%s\n' "$ENTRY_JSON" > "$RUN_DIR/out/entry.json"
GAME_ID="$(python3 -c 'import json,sys; print(json.loads(sys.argv[1])["game_id"])' "$ENTRY_JSON")"

log "Launching fes.model3 session game_id=$GAME_ID"
LAUNCH_JSON="$(curl --noproxy '*' -fsS --max-time 180 -H 'Content-Type: application/json' \
  -d "{\"game_id\":\"$GAME_ID\",\"target\":\"de25\"}" \
  "http://$API/api/v1/session/launch")"
printf '%s\n' "$LAUNCH_JSON" > "$RUN_DIR/out/launch.json"

sleep 5
SESSION_JSON="$(curl --noproxy '*' -fsS "http://$API/api/v1/session")"
printf '%s\n' "$SESSION_JSON" > "$RUN_DIR/out/session-live.json"
SESSION_STATE="$(python3 -c 'import json,sys; print(json.loads(sys.argv[1]).get("state",""))' "$SESSION_JSON")"
SESSION_ID="$(python3 -c 'import json,sys; print(json.loads(sys.argv[1]).get("id",""))' "$SESSION_JSON")"
CORE_GEN="$(python3 -c 'import json,sys; print((json.loads(sys.argv[1]).get("core_package") or {}).get("generation", 1))' "$SESSION_JSON")"
log "Session state=$SESSION_STATE id=$SESSION_ID core_gen=$CORE_GEN"
[[ "$SESSION_STATE" = "active" ]] || { log "ERROR: session did not become active"; exit 1; }

# Check shared CPU-HDMI worker status; start it if not already running
log "Checking CPU-HDMI worker via POST /api/v1/session/cpu-hdmi (core_gen=$CORE_GEN)"
curl --noproxy '*' -sS --max-time 30 -X POST \
  -H 'Content-Type: application/json' \
  -H "X-FogCast-Session-ID: $SESSION_ID" \
  -H "X-FogCast-Target-ID: $TARGET_ID" \
  -H "X-FogCast-Package-ID: $PKG_ID" \
  -H "X-FogCast-Core-Generation: $CORE_GEN" \
  -d '{"action":"status"}' \
  "http://$API/api/v1/session/cpu-hdmi" > "$RUN_DIR/out/cpu-hdmi-start.json" 2>&1 || true

if ! python3 -c 'import json,sys; d=json.load(open(sys.argv[1])); raise SystemExit(0 if d.get("state")=="running" else 1)' "$RUN_DIR/out/cpu-hdmi-start.json" 2>/dev/null; then
  log "Starting CPU-HDMI worker via POST /api/v1/session/cpu-hdmi"
  curl --noproxy '*' -sS --max-time 30 -X POST \
    -H 'Content-Type: application/json' \
    -H "X-FogCast-Session-ID: $SESSION_ID" \
    -H "X-FogCast-Target-ID: $TARGET_ID" \
    -H "X-FogCast-Package-ID: $PKG_ID" \
    -H "X-FogCast-Core-Generation: $CORE_GEN" \
    -d '{"action":"start","mode":"stripe","scale":"bilinear"}' \
    "http://$API/api/v1/session/cpu-hdmi" > "$RUN_DIR/out/cpu-hdmi-start.json" 2>&1 || true
  sleep 2
fi

# 5. Upload m3_kit_loader and verify SHA-256 on kit
log "Uploading m3_kit_loader (sha256=$LOADER_SHA)"
kssh_cmd -i 'cat > /tmp/m3_kit_loader && chmod 755 /tmp/m3_kit_loader' < "$LOADER"
REMOTE_SHA="$(kssh_cmd 'sha256sum /tmp/m3_kit_loader' | awk '{print $1}')"
[[ "$REMOTE_SHA" = "$LOADER_SHA" ]] || { log "ERROR: loader sha mismatch ($REMOTE_SHA != $LOADER_SHA)"; exit 1; }

# 6. Test A: probe + synthetic 2D+3D bring-up ROM
log "=== TEST A: probe + diag ==="
kssh_cmd '/tmp/m3_kit_loader probe' | tee "$RUN_DIR/out/testA-probe-before.txt"
kssh_cmd '/tmp/m3_kit_loader diag'  | tee "$RUN_DIR/out/testA-diag.txt"
kssh_cmd '/tmp/m3_kit_loader watch 2' | tee "$RUN_DIR/out/testA-watch.txt"
kssh_cmd '/tmp/m3_kit_loader probe' | tee "$RUN_DIR/out/testA-probe-after.txt"

curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=raw&format=png" -o "$RUN_DIR/frames/diag-raw.png"
curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=display&format=png" -o "$RUN_DIR/frames/diag-display.png"

TESTA_OK=0
if python3 - "$RUN_DIR/frames/diag-raw.png" "$RUN_DIR/out/testA-probe-after.txt" "$RUN_DIR/out/testA-verify.json" <<'PY'
import json, re, struct, subprocess, sys
from pathlib import Path

png_path, probe_path, out_path = Path(sys.argv[1]), Path(sys.argv[2]), Path(sys.argv[3])
data = png_path.read_bytes()
assert data[:8] == b"\x89PNG\r\n\x1a\n", "not PNG"
w, h = struct.unpack(">II", data[16:24])
rgb = subprocess.check_output(
    ["ffmpeg", "-nostdin", "-loglevel", "error", "-i", str(png_path), "-f", "rawvideo", "-pix_fmt", "rgb24", "-"],
    stdin=subprocess.DEVNULL, timeout=15,
)
def close(p, t, tol=16):
    return all(abs(int(p[i]) - int(t[i])) <= tol for i in range(3))
cnt_fg = cnt_3d = cnt_bg = 0
for i in range(0, len(rgb), 3):
    px = (rgb[i], rgb[i + 1], rgb[i + 2])
    if close(px, (0xFF, 0x00, 0xFF)): cnt_fg += 1
    elif close(px, (0xEF, 0x10, 0x10), tol=32): cnt_3d += 1
    elif close(px, (0x00, 0x00, 0x84)): cnt_bg += 1
probe = probe_path.read_text()
def grab(pat, default=-1):
    m = re.search(pat, probe)
    return int(m.group(1)) if m else default
axi_fault = grab(r"axi_fault=(\d+)")
checkstop = grab(r"checkstop=(\d+)")
cap_drop = grab(r"CAP_DROPPED=(\d+)")
frames = grab(r"frames=(\d+)")
ok = (w == 496 and h == 384 and cnt_fg > 100 and cnt_3d > 50 and cnt_bg > 1000
      and axi_fault == 0 and checkstop == 0 and cap_drop == 0 and frames > 0)
res = {
    "ok": ok, "w": w, "h": h,
    "px_fg_magenta": cnt_fg, "px_3d_red": cnt_3d, "px_bg_blue": cnt_bg,
    "axi_fault": axi_fault, "checkstop": checkstop, "cap_dropped": cap_drop, "frames": frames,
}
out_path.write_text(json.dumps(res, indent=2) + "\n")
print(json.dumps(res))
raise SystemExit(0 if ok else 1)
PY
then
  TESTA_OK=1
  log "TEST A PASSED"
else
  log "TEST A FAILED"
fi

# 7. Test B: real Virtua Fighter 3 ROMs (stream one file at a time to keep /tmp peak <= 64 MiB)
TESTB_RAN=0
TESTB_SOUND_LOADED=0
if [[ -n "$VF3_DIR" && -f "$VF3_DIR/fixed_crom.bin" && -f "$VF3_DIR/vrom.bin" && -f "$VF3_DIR/banked_crom.bin" ]]; then
  log "=== TEST B: Virtua Fighter 3 (vf3-bankb) ==="
  TESTB_RAN=1
  kssh_cmd '/tmp/m3_kit_loader clear' | tee "$RUN_DIR/out/testB-clear.txt"

  log "Streaming fixed_crom.bin -> 0x00800000"
  kssh_cmd -i 'cat > /tmp/m3_fixed_crom.bin && /tmp/m3_kit_loader load 0x00800000 /tmp/m3_fixed_crom.bin; rc=$?; rm -f /tmp/m3_fixed_crom.bin; exit $rc' < "$VF3_DIR/fixed_crom.bin" | tee -a "$RUN_DIR/out/testB-load.txt"

  log "Streaming vrom.bin -> 0x04000000"
  kssh_cmd -i 'cat > /tmp/m3_vrom.bin && /tmp/m3_kit_loader load 0x04000000 /tmp/m3_vrom.bin; rc=$?; rm -f /tmp/m3_vrom.bin; exit $rc' < "$VF3_DIR/vrom.bin" | tee -a "$RUN_DIR/out/testB-load.txt"

  log "Streaming banked_crom.bin -> 0x08000000 and 0x0C000000"
  kssh_cmd -i 'cat > /tmp/m3_banked_crom.bin && /tmp/m3_kit_loader load 0x08000000 /tmp/m3_banked_crom.bin && /tmp/m3_kit_loader load 0x0C000000 /tmp/m3_banked_crom.bin; rc=$?; rm -f /tmp/m3_banked_crom.bin; exit $rc' < "$VF3_DIR/banked_crom.bin" | tee -a "$RUN_DIR/out/testB-load.txt"

  if [[ -f "$VF3_DIR/sound_prg.bin" && -f "$VF3_DIR/sound_samples.bin" ]]; then
    TESTB_SOUND_LOADED=1
    log "Streaming sound_prg.bin -> 0x06200000"
    kssh_cmd -i 'cat > /tmp/m3_sound_prg.bin && /tmp/m3_kit_loader load 0x06200000 /tmp/m3_sound_prg.bin; rc=$?; rm -f /tmp/m3_sound_prg.bin; exit $rc' < "$VF3_DIR/sound_prg.bin" | tee -a "$RUN_DIR/out/testB-load.txt"

    log "Streaming sound_samples.bin -> 0x07000000 and 0x07800000"
    kssh_cmd -i 'cat > /tmp/m3_sound_samples.bin && /tmp/m3_kit_loader load 0x07000000 /tmp/m3_sound_samples.bin && /tmp/m3_kit_loader load 0x07800000 /tmp/m3_sound_samples.bin; rc=$?; rm -f /tmp/m3_sound_samples.bin; exit $rc' < "$VF3_DIR/sound_samples.bin" | tee -a "$RUN_DIR/out/testB-load.txt"
  fi

  kssh_cmd '/tmp/m3_kit_loader run' | tee "$RUN_DIR/out/testB-run.txt"

  for t in 15 30 45 60 75; do
    log "VF3 attract checkpoint t=${t}s"
    kssh_cmd '/tmp/m3_kit_loader watch 15' | tee "$RUN_DIR/out/testB-watch-${t}s.txt"
    kssh_cmd '/tmp/m3_kit_loader probe' | tee "$RUN_DIR/out/testB-probe-${t}s.txt"
    curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=raw&format=png" -o "$RUN_DIR/frames/vf3-raw-${t}s.png" || true
    if [[ "$t" = 60 || "$t" = 75 ]]; then
      curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=display&format=png" -o "$RUN_DIR/frames/vf3-display-${t}s.png" || true
    fi
  done

  log "VF3 input injection: 2x coin1 (Credit 0/2 -> 1 credit)"
  kssh_cmd '/tmp/m3_kit_loader pulse coin1 250 && sleep 0.5 && /tmp/m3_kit_loader pulse coin1 250' | tee "$RUN_DIR/out/testB-input-coin.txt"
  kssh_cmd '/tmp/m3_kit_loader watch 3' | tee "$RUN_DIR/out/testB-watch-coin.txt"
  kssh_cmd '/tmp/m3_kit_loader probe' | tee "$RUN_DIR/out/testB-probe-coin.txt"
  curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=raw&format=png" -o "$RUN_DIR/frames/vf3-raw-coin.png" || true

  log "VF3 input injection: start1"
  kssh_cmd '/tmp/m3_kit_loader pulse start1 250' | tee "$RUN_DIR/out/testB-input-start.txt"
  kssh_cmd '/tmp/m3_kit_loader watch 10' | tee "$RUN_DIR/out/testB-watch-start.txt"
  kssh_cmd '/tmp/m3_kit_loader probe' | tee "$RUN_DIR/out/testB-probe-start.txt"
  curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=raw&format=png" -o "$RUN_DIR/frames/vf3-raw-start.png" || true
  curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=display&format=png" -o "$RUN_DIR/frames/vf3-display-start.png" || true

  log "VF3 input injection: p1_p + start1 (character select -> gameplay)"
  kssh_cmd '/tmp/m3_kit_loader pulse p1_p 250 && sleep 1 && /tmp/m3_kit_loader pulse start1 250' | tee "$RUN_DIR/out/testB-input-game1.txt"
  kssh_cmd '/tmp/m3_kit_loader watch 12' | tee "$RUN_DIR/out/testB-watch-game1.txt"
  kssh_cmd '/tmp/m3_kit_loader probe' | tee "$RUN_DIR/out/testB-probe-game1.txt"
  curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=raw&format=png" -o "$RUN_DIR/frames/vf3-raw-game1.png" || true

  log "VF3 gameplay checkpoint 2"
  kssh_cmd '/tmp/m3_kit_loader watch 12' | tee "$RUN_DIR/out/testB-watch-game2.txt"
  kssh_cmd '/tmp/m3_kit_loader probe' | tee "$RUN_DIR/out/testB-probe-game2.txt"
  curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=raw&format=png" -o "$RUN_DIR/frames/vf3-raw-game2.png" || true
  curl --noproxy '*' -fsS --max-time 15 "http://$API/api/v1/session/frame?source=display&format=png" -o "$RUN_DIR/frames/vf3-display-game2.png" || true

  # M5b: Capture 8s of live stereo 48 kHz network PCM2 audio (and physical HDMI I2S audio on J8G)
  if [[ "$TESTB_SOUND_LOADED" = 1 ]]; then
    log "VF3 live audio capture (network PCM2 stream, 8s)"
    HDMI_AUDIO_EXPECTED=0
    curl --noproxy '*' -sS --max-time 12 -D "$RUN_DIR/out/vf3-network-audio-headers.txt" \
      "http://$API/api/v1/session/audio/stream?format=wav" \
      -o "$RUN_DIR/out/vf3-network-audio.wav" || true
    if [[ "$KIT_SHORT" = "J8G" && -e /proc/asound/S3 ]]; then
      HDMI_AUDIO_EXPECTED=1
      log "VF3 physical HDMI I2S audio capture (ALSA hw:CARD=S3,DEV=0, 8s)"
      ffmpeg -nostdin -hide_banner -loglevel warning \
        -f alsa -ac 2 -ar 48000 -i hw:CARD=S3,DEV=0 -t 8 -c:a pcm_s16le -y \
        "$RUN_DIR/out/vf3-hdmi-audio.wav" 2> "$RUN_DIR/logs/hdmi-audio.stderr" || true
    fi
    python3 - "$RUN_DIR/out/vf3-network-audio.wav" "$RUN_DIR/out/vf3-network-audio-headers.txt" \
      "$RUN_DIR/out/testB-audio-verify.json" "$RUN_DIR/out/vf3-hdmi-audio.wav" \
      "$RUN_DIR/out/testB-hdmi-audio-verify.json" "$HDMI_AUDIO_EXPECTED" <<'PY' || true
import json, math, struct, sys
from pathlib import Path

def analyze_wav(wav_path: Path):
    if not wav_path.is_file() or wav_path.stat().st_size < 44:
        return {"ok": False, "error": "missing or truncated wav"}
    data = wav_path.read_bytes()
    if data[:4] != b"RIFF" or data[8:12] != b"WAVE":
        return {"ok": False, "error": "not RIFF/WAVE"}
    # Walk RIFF chunks to find fmt and data
    pos = 12
    fmt = None
    pcm = None
    while pos + 8 <= len(data):
        cid = data[pos:pos+4]
        csz = struct.unpack_from("<I", data, pos + 4)[0]
        pos += 8
        if cid == b"fmt " and csz >= 16:
            fmt = struct.unpack_from("<HHIIHH", data, pos)
        elif cid == b"data":
            end = len(data) if csz in (0, 0xFFFFFFFF) else min(len(data), pos + csz)
            pcm = data[pos:end]
            break
        pos += csz + (csz & 1)
    if fmt is None or pcm is None:
        return {"ok": False, "error": "missing fmt or data chunk"}
    audio_fmt, ch, rate, _, _, bits = fmt
    frame_bytes = ch * (bits // 8)
    frames = len(pcm) // frame_bytes if frame_bytes else 0
    if audio_fmt != 1 or ch != 2 or rate != 48000 or bits != 16:
        return {"ok": False, "error": f"bad fmt {audio_fmt}/{ch}/{rate}/{bits}"}
    sum_l = sum_r = 0.0
    peak_l = peak_r = 0
    diff_cnt = 0
    usable = frames * 4
    for i in range(0, usable, 4):
        l, r = struct.unpack_from("<hh", pcm, i)
        al, ar = abs(l), abs(r)
        if al > peak_l: peak_l = al
        if ar > peak_r: peak_r = ar
        sum_l += float(l) * float(l)
        sum_r += float(r) * float(r)
        if l != r:
            diff_cnt += 1
    rms_l = math.sqrt(sum_l / frames) if frames else 0.0
    rms_r = math.sqrt(sum_r / frames) if frames else 0.0
    return {
        "frames": frames,
        "seconds": round(frames / 48000.0, 3),
        "sample_rate": rate,
        "channels": ch,
        "bits": bits,
        "peak_l": peak_l,
        "peak_r": peak_r,
        "rms_l": round(rms_l, 2),
        "rms_r": round(rms_r, 2),
        "stereo_diff_frames": diff_cnt,
        "ok": frames >= 192000 and peak_l > 500 and peak_r > 500 and rms_l > 50.0 and rms_r > 50.0 and diff_cnt > 0,
    }

net_wav, net_hdr, net_out, hdmi_wav, hdmi_out = map(Path, sys.argv[1:6])
hdmi_expected = sys.argv[6] == "1"
source = ""
if net_hdr.is_file():
    for ln in net_hdr.read_text(errors="replace").splitlines():
        if ln.lower().startswith("x-fes-audio-source:"):
            source = ln.split(":", 1)[1].strip().lower()
res = analyze_wav(net_wav)
res["status"] = "checked"
res["source"] = source
res["ok"] = bool(res.get("ok")) and (source == "pcm2")
net_out.write_text(json.dumps(res, indent=2) + "\n")
print("NET_AUDIO:", json.dumps(res))

if hdmi_expected:
    hres = analyze_wav(hdmi_wav)
    hres["status"] = "checked"
else:
    hres = {"status": "skipped", "reason": "not J8G or /proc/asound/S3 absent", "ok": True}
hdmi_out.write_text(json.dumps(hres, indent=2) + "\n")
print("HDMI_AUDIO:", json.dumps(hres))
PY
  else
    log "Skipping Test B live audio verification (sound ROMs not present in vf3-dir)"
  fi

  log "Dumping VF3 Bank B diagnostic words at end of Test B"
  kssh_cmd 'for a in 0x014F8000 0x01500000 0x02400000 0x02400004 0x02000400; do /tmp/m3_kit_loader read32 "$a"; done' | tee "$RUN_DIR/out/testB-diag-words.txt" || true
fi

# Capture final CPU-HDMI worker stats if available
curl --noproxy '*' -sS --max-time 15 -X POST \
  -H 'Content-Type: application/json' \
  -H "X-FogCast-Session-ID: $SESSION_ID" \
  -H "X-FogCast-Target-ID: $TARGET_ID" \
  -H "X-FogCast-Package-ID: $PKG_ID" \
  -H "X-FogCast-Core-Generation: $CORE_GEN" \
  -d '{"action":"status"}' \
  "http://$API/api/v1/session/cpu-hdmi" > "$RUN_DIR/out/cpu-hdmi-status.json" 2>&1 || true

AUDIO_OK=1
if [[ "$TESTB_SOUND_LOADED" = 1 ]]; then
  if ! python3 - "$RUN_DIR/out/testB-audio-verify.json" "$RUN_DIR/out/testB-hdmi-audio-verify.json" <<'PY'
import json, sys
from pathlib import Path
net_p, hdmi_p = Path(sys.argv[1]), Path(sys.argv[2])
net_ok = net_p.is_file() and bool(json.loads(net_p.read_text()).get("ok"))
hdmi_d = json.loads(hdmi_p.read_text()) if hdmi_p.is_file() else {"status": "missing", "ok": False}
hdmi_ok = hdmi_d.get("status") == "skipped" or bool(hdmi_d.get("ok"))
raise SystemExit(0 if (net_ok and hdmi_ok) else 1)
PY
  then
    AUDIO_OK=0
    log "TEST B AUDIO VERIFICATION FAILED"
  else
    log "TEST B AUDIO VERIFICATION PASSED"
  fi
fi

python3 - "$RUN_DIR/out/test-summary.json" "$TESTA_OK" "$TESTB_RAN" "$TESTB_SOUND_LOADED" "$AUDIO_OK" "$RUN_DIR/out/testA-verify.json" \
  "$RUN_DIR/out/testB-audio-verify.json" "$RUN_DIR/out/testB-hdmi-audio-verify.json" <<'PY'
import json, sys
from pathlib import Path
out, ta, tb, sl, aok, ta_file, ab_file, hb_file = sys.argv[1:]
skip_reason = "test B did not run" if tb != "1" else "sound ROMs not present in vf3-dir"
doc = {
    "test_a_pass": ta == "1",
    "test_b_ran": tb == "1",
    "test_b_sound_loaded": sl == "1",
    "test_b_audio_pass": (sl != "1" or aok == "1"),
}
if Path(ta_file).is_file():
    doc["test_a"] = json.loads(Path(ta_file).read_text())
if Path(ab_file).is_file():
    doc["test_b_audio"] = json.loads(Path(ab_file).read_text())
elif sl != "1":
    doc["test_b_audio"] = {"status": "skipped", "reason": skip_reason}
if Path(hb_file).is_file():
    doc["test_b_hdmi_audio"] = json.loads(Path(hb_file).read_text())
elif sl != "1":
    doc["test_b_hdmi_audio"] = {"status": "skipped", "reason": skip_reason}
Path(out).write_text(json.dumps(doc, indent=2) + "\n")
PY

if [[ "$TESTA_OK" = 1 && "$AUDIO_OK" = 1 ]]; then
  VERDICT="PASS"
  exit 0
else
  VERDICT="FAIL"
  exit 1
fi
