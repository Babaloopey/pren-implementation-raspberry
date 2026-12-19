"""Debounced push button between a GPIO pin and GND, read by polling.

gpiozero.Button waits for edges through lgpio, whose alert thread wakes up ~1800 times per second
(10 % of a core per button on the Pi 4). Reading the pin 50 times per second is enough for a button.
"""
import threading

from gpiozero import InputDevice

POLL_S = 0.02
STABLE_READS = 3        # a new level counts after this many equal reads in a row (debounce, ~50 ms)


class PolledButton:
    """Calls on_press / on_release from its own thread; the level at the start is not reported."""

    def __init__(self, pin, on_press, on_release):
        self.device = InputDevice(pin, pull_up=True)     # pressed = pin connected to GND
        self.on_press, self.on_release = on_press, on_release
        self.pressed, self.changed_reads = self.device.is_active, 0
        self.stop = threading.Event()
        self.thread = threading.Thread(target=self.run, name='button', daemon=True)
        self.thread.start()

    def run(self):
        while not self.stop.wait(POLL_S):
            self.update(self.device.is_active)

    def update(self, level):
        self.changed_reads = self.changed_reads + 1 if level != self.pressed else 0
        if self.changed_reads >= STABLE_READS:
            self.pressed, self.changed_reads = level, 0
            (self.on_press if level else self.on_release)()

    def close(self):
        self.stop.set()
        self.thread.join()
        self.device.close()
