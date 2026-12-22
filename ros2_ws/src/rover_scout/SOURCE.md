# V22 client provenance

The operator supplied `Jetson.zip` on 2026-12-16, SHA-256
`4d0698f58c308ff99c265d0f5a6417c2dfef6b59a978f01bc987f53562537e45`.
The archive's SHA256SUMS matched all 25 listed files. The files under
`v22_scout/`, the original seven test modules and `test/examples/` came
from its Jetson directory. No ESP32 firmware, pairing key or old Station
patch is included.

The 2026-12-17 onboard update uses the supplied `V22_ESP_Onboard.zip`
(SHA-256 `5c1d9c2b64cd730d2a1853a25b0c96b1cbf4fe934b9bf7363b06c722818ad077`).
Onboard validation, command mapping and tests come from its Jetson
client and `Jetson/tests/test_onboard.py`. An authenticated STATUS selects
the protocol for each session. The [firmware and USB 5.3 archive](../../../scout/README.md)
are separate from this ROS package.

Local adaptations cover portable test fixtures, the key location,
connection lifecycle, bounded operator deadlines and verified frame
capture. The ROS adapter and bridge tests live outside the client.
See [setup](../../../docs/03_setup.md#v22-scout) for operation.
