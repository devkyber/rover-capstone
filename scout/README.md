# V22 Scout test handoff

For the Scout that talks to the Rover Station, start with the **ESP onboard**
build and the Jetson client in this repository. The 5.3 Mac GUI and its
matching sketch are archived for USB bench work.

| Use | Source |
|---|---|
| ESP32-S3, onboard attitude and jump preview, LAN `v22-exec/2` | [V22_Executor sketch and headers](esp-onboard/Jumper/V22_Executor/) |
| Jetson status CLI, ROS bridge and tests | [rover_scout](../ros2_ws/src/rover_scout/), [client provenance](../ros2_ws/src/rover_scout/SOURCE.md) |
| Rover Station control, telemetry and Scout plots | [Station setup](../docs/03_setup.md#v22-scout), [Scout WebSocket client](../station/web/scout_link.js), [plot code](../station/web/scout_plot.js) |
| Legacy USB sketch and Swift GUI | [V22 USB 5.3](usb-5.3/README.md) |

## 1. Test offline

Clone or download [the capstone repository](https://github.com/devkyber/rover-capstone).
From its root, run the Jetson client tests with Python 3 and pytest.
These tests use local simulated peers and run without ROS or a Scout.

```sh
cd ros2_ws/src/rover_scout
python -m pytest -q
```

From the repo root on Linux or macOS, use a C++17 compiler for firmware
host tests. Linux also needs the OpenSSL development headers.

```sh
sh scout/esp-onboard/Verification/wired.sh
sh scout/esp-onboard/Verification/radio.sh
sh scout/usb-5.3/tests/wired.sh
node --test station/web/test_scout_link.mjs station/web/test_scout_plot.mjs
```

The host scripts exercise simulated wiring and local TCP. The supplied
[build and host test results](esp-onboard/Verification/results.txt)
record Arduino-ESP32 3.3.12. To compile the ESP build locally, use that
version of the core with Arduino CLI and the board settings below.

```sh
arduino-cli compile --fqbn 'esp32:esp32:esp32s3:FlashSize=4M,FlashMode=dio,PSRAM=enabled,USBMode=hwcdc,CDCOnBoot=cdc,PartitionScheme=default,DebugLevel=none' scout/esp-onboard/Jumper/V22_Executor
```

## 2. Check a paired board at rest

Use the firmware already on the board for the first test. On the same
trusted LAN, use the [pairing and connection instructions](../docs/03_setup.md#v22-scout)
to locate the board and obtain the key privately. Run either the Jetson
bridge with the Station or the standalone read-only CLI. Use one client
per Scout.

```sh
cd ros2_ws/src/rover_scout
python -m v22_scout --host v22-scout.local
```

1. Capture the reported protocol, boot ID, board status and battery voltage.
2. In Station, check ONLINE, the attitude source and fresh status updates
   using the [Station connection procedure](../docs/03_setup.md#scout-in-the-existing-station).
3. Log the number of disconnects, time to fresh status and whether the boot
   ID changed. Use a stationary observation window before arranging a motion
   trial with the operator.

The documented field session received `v22-exec/2` telemetry from one Scout
and saw intermittent Wi-Fi loss. The [field notes](../docs/08_plan.md#v22-scout-update)
record the results and the open calibration, stop and motion checks.

## Source archive

The ESP sketch, firmware host tests and associated fixtures came from
`V22_ESP_Onboard.zip`. The USB sketch, Swift GUI, sample and tests came from
`V22_USB_5.3_Source.zip`. Imported files matched their supplied SHA-256 manifests.
The ESP TCP verification test now imports the Jetson package from this repository.
The Jetson package records its own adaptations in [SOURCE.md](../ros2_ws/src/rover_scout/SOURCE.md).
Pairing keys, Wi-Fi credentials and the supplied ESP flash image are kept
with the operator.
