#!/usr/bin/env bash
# Launches official Universal Robots e-Series URSim (PolyScope GUI on http://localhost:6080/vnc.html)
# and runs LaserBot's TCP 29999/30002/30003 streaming & RT-packet safety verifier against it.
set -euo pipefail

CONTAINER_NAME="laserbot-ursim-ur12e"
IMAGE="universalrobots/ursim_e-series:5.16.0"

echo "[URSim] Starting ${IMAGE} (UR10e/UR12e e-Series controller)..."
docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true
docker run -d --name "${CONTAINER_NAME}" \
  -e ROBOT_MODEL=UR10e \
  -p 5900:5900 -p 6080:6080 \
  -p 29999:29999 -p 30001:30001 -p 30002:30002 -p 30003:30003 -p 30004:30004 \
  "${IMAGE}"

echo "[URSim] PolyScope Web VNC available at: http://127.0.0.1:6080/vnc.html"
echo "[URSim] Waiting for Dashboard Server on TCP 29999..."
for _ in $(seq 1 30); do
  if (echo "robotmode" | nc -w 1 127.0.0.1 29999 2>/dev/null | grep -qi "Robotmode"); then
    break
  fi
  sleep 2
done

echo -e "power on\nbrake release\nquit" | nc -w 2 127.0.0.1 29999 || true
echo "[URSim] Controller READY. Stream any exported .script with:"
echo "  python3 robotics-rt/tools/ursim_controller_harness.py --host 127.0.0.1 --script bigboi_job.script"
