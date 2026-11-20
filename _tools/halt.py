#!/usr/bin/env python
"""Halt the target immediately.

Used as a panic stop: once the CPU stops, FDCAN stops transmitting and a GM6020
stops driving within its own feedback timeout, which is far faster than a
rebuild-and-flash round trip.
"""
import sys

from pyocd.core.helpers import ConnectHelper

session = ConnectHelper.session_with_chosen_probe(
    target_override="stm32h723xx",
    options={"frequency": 1000000},
)
session.open()
try:
    session.board.target.halt()
    print("halted")
finally:
    session.close()
sys.exit(0)
