"""Example integration. Run with python3 -m examples.rover_adapter for offline output."""
from v22_scout import JumperLink, JumperButtons, predict_jump


class ScoutAdapter:
    """Create once at startup. Use in the rover's existing control loop."""

    def __init__(self, key_path, host="v22-scout.local", *, station_feed=False):
        self.link = JumperLink(host=host, key=key_path, station_feed=station_feed)
        self.buttons = JumperButtons(self.link)

    def start(self):
        self.buttons = JumperButtons(self.link)
        return self.link.start()

    def tick(self, *, operator_live, jumper_selected, emergency_stop, pressed):
        # All arguments come from the rover's validated input layer.
        # Use a positive, fresh grant, never the connection flag alone.
        allowed = (operator_live is True and jumper_selected is True
                   and emergency_stop is False)
        return self.buttons.tick(pressed if allowed else set(), allowed=allowed)

    def telemetry(self):
        # Publish on your normal telemetry cadence. No network I/O occurs here.
        return self.link.snapshot()

    def close(self):
        self.link.control_alive(False)
        return self.link.close()


if __name__ == "__main__":
    import json
    # This path opens no connection and issues no command.
    result = predict_jump(350, 32, 45)
    print(json.dumps(result, indent=2, allow_nan=False))
