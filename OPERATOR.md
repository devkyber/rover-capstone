# Rover One · operator card · HOLD

**Do not deploy, start or move on this card alone.** The owner must be
present and authorize installation, starting hardware and each motion step
separately. Use the approved ARM64 archive, its independent SHA-256 and the
matching kit. A desktop result does not clear a vehicle trial.

**Stop first** on drift, blank or doubling map, unexpected steering,
lost telemetry, contact risk or repeated sidesteps. Operator uses E-STOP,
spotter secures the rover, cancel the mission and verify standstill.
Loss of Wi-Fi can leave manual input active. Keep people out of the travel
area. No glass, stairs, ledges or unsurveyed floors. Keep the stop control
within reach. Never switch services while moving.

## Parked installation · operator only

Use the existing Humble service host and user. Keep drive power isolated.
Use a fresh `/opt/rover-one`. Set `ARCHIVE` and `PIN` to the transferred
ARM64 tar.gz and separately verified digest. Run from the matching source
checkout. Installation stops the service. Obtain separate start clearance.

```bash
sudo bash tools/one/parked.sh install PARKED-AUTHORIZED "$ARCHIVE" "$PIN"
sudo bash /opt/rover-one/kit/parked.sh one PARKED-AUTHORIZED
```

On the rover as the service user, after startup, source the exact install.
Connect Station on the laptop using the usual local address. Confirm live
telemetry, exclusive control and a clear test area. Attach a separate
mounted field disk. Set `FIELD_DISK` to its mount point.

```bash
source /opt/ros/humble/setup.bash
source /opt/rover-one/rover-releases/current/src/ros2_ws/install/setup.bash
python3 /opt/rover-one/kit/hour.py --authorized "$FIELD_DISK"
```

The script runs preflight and opens a new recording. **GO** authorizes a
step, **PASS** records the operator's observation after parking. Station
controls all motion. The script cannot stop the vehicle. Any other answer
or timeout ends the sequence and attempts data recovery.

| Minutes | Action and gate |
|---|---|
| 0–7 | All checks green, cap exactly 70, battery, steering, full scan, map and E-STOP checked. A low proxy must appear in depth evidence before any obstacle test. |
| 7–12 | Supervised manual signs, release and E-STOP. Stop if any discrepancy. |
| 12–28 | Clear 0.5 m GOTO and HOME, then surveyed hallway and fixed obstacles. Verify physical endpoint, no contact, no repeated recoveries. |
| 28–36 | Soft stationary proxies only. Stop before contact. Never use a pedestrian as the target. |
| 36–48 | Cleared bounded EXPLORE. Require new coverage, smooth progress and measured HOME within 0.30 m. |
| 48–54 | Inversion only with separate handling approval. Verify the face and map, repeat preflight before a short clear GOTO. |
| 54–60 | Park, cancel, wait for closed bag and **Verified** copy. Check copy-sha256.json, step log and preflight reports. If interrupted preserve the onboard originals under ~/rover-capstone/logs/one. |

**Fallback** · Stop, cancel, verify standstill. Use Station manual takeover
only with healthy drive and separate clearance. For independent Layer 0
or rollback, park and isolate first. With restart approval run
`sudo bash /opt/rover-one/kit/parked.sh manual PARKED-AUTHORIZED`
or replace `manual` with `previous` for sealed c6ae6ff. Both use installed
bytes. Manual-only selection lasts until reboot or another switch. Recheck
cap, stop path, frame and origin after every start. Never assume HOME has
survived. Previous autonomy remains under HOLD. See the
[failure register](PAST_PROBLEMS.md) for stop conditions.
