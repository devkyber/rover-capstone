"""Pilot body command in base_link, before the vehicle steering limiter."""
from dataclasses import dataclass


@dataclass(frozen=True)
class Twist:
    x: float = 0.
    y: float = 0.
    w: float = 0.
