"""Optional adapter for a Rover loop that reads a set of held buttons."""
from .link import COMMANDS, STOPS


class JumperButtons:
    """Use one adapter per link. Feed a fresh full set every operator tick."""

    def __init__(self, link):
        self.link = link
        self._held = set()
        self._neutral = False

    def tick(self, pressed, *, allowed):
        """Return the ticket for a new edge, or None. Never replay held input.

        pressed must be a set of allowlisted LOCAL action names. Supply set()
        and allowed=False on operator loss. Do not pass raw network packets.
        """
        if (not isinstance(pressed, (set, frozenset)) or not pressed <= COMMANDS):
            self.link.control_alive(False)
            self._neutral = False
            self._held.clear()
            raise ValueError("Provide a set of mapped V22 buttons")
        live = self.link.control_alive(allowed is True)
        edges = pressed - self._held
        self._held = set(pressed)
        if not live:
            self._neutral = False
        stops = pressed & STOPS
        if stops:
            self._neutral = False
            if edges & STOPS:
                return self.link.request("STOP" if len(stops) > 1 else next(iter(stops)))
            return None
        if not pressed:
            self._neutral = live
        if live and self._neutral and len(pressed) == 1 and edges:
            self._neutral = False
            return self.link.request(next(iter(edges)))
        if pressed:
            self._neutral = False
        return None
