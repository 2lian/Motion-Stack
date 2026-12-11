#!/bin/bash
# Headless Motion Stack demo (replication helper).
#  1. bundled pytest suite (same as upstream CI: pytest ./src/motion_stack/test/)
#  2. moonbot_zero lvl1+lvl2 in simulation mode + rate_limited_sim (leg $SLOW_LEG slowed)
#     + sync_demo.py (JointSyncer unsafe/asap/lerp comparison, IkSyncer stance + circle)
# Prints "[demo] RESULT: PASS|FAIL".
set -u
cd /ws
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-119}"
export SLOW_LEG="${SLOW_LEG:-3}"
export SLOW_FACTOR="${SLOW_FACTOR:-0.3333}"
export DEMO_JSON=/tmp/sync_demo_results.json
LOGDIR=/tmp/demo_logs; mkdir -p "$LOGDIR"
fail=0

echo "[demo] ===== 1/2 pytest (pixi env jazzy) ====="
pixi run -e jazzy pytest ./src/motion_stack/test/ -q 2>&1 | tee "$LOGDIR/pytest.log" | tail -n 15
if ! grep -qE "[0-9]+ passed" "$LOGDIR/pytest.log" || grep -qE "[0-9]+ (failed|error)" "$LOGDIR/pytest.log"; then
  echo "[demo] pytest FAILED"; fail=1
fi

echo "[demo] ===== 2/2 headless multi-limb synchronisation (ROS_DOMAIN_ID=$ROS_DOMAIN_ID) ====="
pixi run -e jazzy bash -c '
  set -u
  setsid ros2 launch motion_stack moonbot_zero.launch.py MS_simu_mode:=true > '"$LOGDIR"'/launch.log 2>&1 &
  LPID=$!
  python3 /ws/docker/demo/rate_limited_sim.py --ros-args -p slow_leg:=$SLOW_LEG -p slow_factor:=$SLOW_FACTOR > '"$LOGDIR"'/sim.log 2>&1 &
  SPID=$!
  sleep 3
  timeout 400 python3 /ws/docker/demo/sync_demo.py 2>&1 | grep -v "^$"
  rc=${PIPESTATUS[0]}
  kill -INT -- -$LPID 2>/dev/null; kill -INT $SPID 2>/dev/null; sleep 3; kill -9 -- -$LPID 2>/dev/null; kill -9 $SPID 2>/dev/null
  exit $rc
'
rc=$?
echo "[demo] sync_demo exit code: $rc"
echo "[demo] --- sim.log ---"; head -n 5 "$LOGDIR/sim.log"
echo "[demo] --- launch.log (excerpt) ---"
grep -E "\\[(ERROR|FATAL)\\]" "$LOGDIR/launch.log" | sed "s/\x1b\[[0-9;]*m//g" | cut -c1-200 | head -n 10

if [ "$rc" -ne 0 ] || [ ! -f "$DEMO_JSON" ]; then
  echo "[demo] sync demo FAILED"; fail=1
else
  pixi run -e jazzy python3 - "$DEMO_JSON" <<'EOF' || fail=1
import json, sys
r = json.load(open(sys.argv[1]))
d = r["interpolation_delta_rad"]
print("[demo] summary (slow leg = %d, interpolation_delta = %.3f rad)" % (r["slow_leg"], d))
print("[demo] %-7s %-8s %9s %12s %16s  %s" % ("mode", "dir", "dur[s]", "sync_spread", "max_track_err", "t90 per limb [s]"))
for m in ["unsafe", "asap", "lerp"]:
    for k in ["forward", "back"]:
        x = r[m][k]
        print("[demo] %-7s %-8s %9.2f %12.3f %16.3f  %s" % (m, k, x["duration_s"], x["sync_spread"], x["max_tracking_err_rad"], x["t90_per_limb_s"]))
print("[demo] ik: %s" % r["ik"])
ok = True
for k in ["forward", "back"]:
    ok &= r["lerp"][k]["sync_spread"] <= 0.2
    ok &= r["lerp"][k]["max_tracking_err_rad"] <= 2 * d
    ok &= r["unsafe"][k]["sync_spread"] >= 0.4
ok &= r["ik"]["max_ee_err_at_waypoints_mm"] < 10
print("[demo] checks: lerp spread<=0.2, lerp track err<=2*delta, unsafe spread>=0.4, IK waypoint err<10mm ->", "OK" if ok else "NOT OK")
sys.exit(0 if ok else 1)
EOF
fi

if [ "$fail" -eq 0 ]; then echo "[demo] RESULT: PASS"; else echo "[demo] RESULT: FAIL"; fi
exit $fail
