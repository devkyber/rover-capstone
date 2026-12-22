# S3 acceptance inputs

`run_s3_acceptance.py` executes the linked Astra 24 acceptance runner unchanged,
including its minimum suite counts and 18,280 schedule requirement. The original
S3 tests from Astra 15 (five mission tests), Astra 17 (20 cases) and Astra 21
(60 cases) run in separate interpreters. Astra 15's other tests concern S17
and S19 and remain with those jobs. Reviews 16, 18–20 and 22–24 concern drive,
depth or the recovery selector; they do not supply additional S3 test functions.

`sources.json` identifies each original input and its SHA256, plus a digest
that ignores Git's checkout line-ending conversion. Test code is unchanged.
The Astra 15 baseline methods come from commit
`265851a5be693fa64013e93479dfacbeeefdbc03`, used only by that review's control.
Every candidate lookup uses the current build's source packages.

The runner stages the expected workspace layout in a temporary directory so
the same files run when the Humble queue copies only `ros2_ws/src`. Each CTest
entry writes its own JUnit result. `report_linked_acceptance.py` appends only
the JUnit option to the linked runner's pytest call, preserving its original
collection, coverage plugin, completeness checks and exit status.
Normal package tests also exercise ROS action
dispatch, the mission tree and the native Smac/navigation-tree guard. Policy
command traces do not establish vehicle motion or calibrated simulation results.
