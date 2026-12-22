# Working on Rover Capstone

Read README.md, then docs/README.md for where each fact lives. Inspect the
working tree before editing and preserve unrelated changes.

- Read docs/08 "Core question and principles" first and follow them: move like a
  person (no stop-and-wait), inverted driving is the baseline, one complete
  package with no feature switches, and real recorded data decides.
- One owner per fact. Vehicle constants live in the package that uses them
  (for example `EstimatorConfig` in `rover_estimation/estimator.py`); equations in the code and
  their explanation in docs/04 and docs/05; decisions and open questions in
  docs/08. Link to the owner instead of copying values.
- Flip state selects frames and signs only. Never make it stop, limit or
  gate the wheels.
- Upper layers depend on lower ones, never the reverse. Layer 0 (drive and
  safety) must run with nothing above it.
- Write behaviour limits next to the explanation they qualify. Do not
  present planned work as existing, or old-vehicle results as evidence for
  this vehicle.
- Code carried over from devkyber/Rover keeps a note of its source file and
  commit.
- Passwords, Wi-Fi keys and credential-bearing firmware go only in ignored
  `*.local.md`, `private/` or a credential store.
- Run `python3 tools/check_docs.py` after documentation edits and the
  package tests after code edits.
- Operating or deploying to the vehicle needs task authorization; actuator
  motion tests need a specific request.
