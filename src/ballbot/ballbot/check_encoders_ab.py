#!/usr/bin/env python3
"""Read-only quadrature diagnostic for the three ballbot wheel encoders."""

import threading
import time

import pigpio


# A pins match ballbot_combined.cpp. B pins are from the user's wiring notes.
ENCODERS = (
    ("silnik 1", 24, 14),
    ("silnik 2", 25, 15),
    ("silnik 3", 23, 18),
)

# State bits are A*2 + B. Sign is relative; determine physical forward by test.
TRANSITION = {
    (0, 1): 1, (1, 3): 1, (3, 2): 1, (2, 0): 1,
    (1, 0): -1, (3, 1): -1, (2, 3): -1, (0, 2): -1,
}


class EncoderCheck:
    def __init__(self, pi, name, pin_a, pin_b):
        self.pi = pi
        self.name = name
        self.pin_a = pin_a
        self.pin_b = pin_b
        self.state = (pi.read(pin_a) << 1) | pi.read(pin_b)
        self.count = 0
        self.forward = 0
        self.reverse = 0
        self.illegal = 0
        self.lock = threading.Lock()
        self.last_report = time.monotonic()
        # Pass the changed GPIO and its sampled level into the decoder. Do not
        # reread both GPIOs in the callback; doing that can invent 2-bit jumps.
        self.cbs = [
            pi.callback(pin_a, pigpio.EITHER_EDGE, self.edge),
            pi.callback(pin_b, pigpio.EITHER_EDGE, self.edge),
        ]

    def edge(self, gpio, level, _tick):
        if level not in (0, 1):
            return
        with self.lock:
            old = self.state
            if gpio == self.pin_a:
                new = (level << 1) | (old & 1)
            else:
                new = (old & 2) | level
            if new == old:
                return
            self.state = new
            step = TRANSITION.get((old, new))
            if step is None:
                self.illegal += 1
            elif step > 0:
                self.count += 1
                self.forward += 1
            else:
                self.count -= 1
                self.reverse += 1

    def report(self):
        now = time.monotonic()
        with self.lock:
            dt = now - self.last_report
            self.last_report = now
            print(
                f"{self.name} A=GPIO{self.pin_a} B=GPIO{self.pin_b} "
                f"stan={self.state:02b} delta={self.count:+d} "
                f"(+{self.forward}/-{self.reverse}) "
                f"nielegalne={self.illegal} [{dt:.1f}s]",
                flush=True,
            )

    def close(self):
        for cb in self.cbs:
            cb.cancel()


def main():
    pi = pigpio.pi()
    if not pi.connected:
        raise RuntimeError(
            "Nie można połączyć z pigpiod. "
            "Uruchom: sudo systemctl start pigpiod"
        )

    checks = []
    try:
        for name, pin_a, pin_b in ENCODERS:
            for pin in (pin_a, pin_b):
                pi.set_mode(pin, pigpio.INPUT)
                pi.set_pull_up_down(pin, pigpio.PUD_UP)
                pi.set_glitch_filter(pin, 100)
            checks.append(EncoderCheck(pi, name, pin_a, pin_b))

        print("Test A/B tylko do odczytu. Unieś koła; obracaj po jednym kole.")
        print("Zapisz znak delta przy obrocie do przodu i do tyłu.")
        print("Ctrl+C kończy test. Nielegalne przejścia powinny być bliskie 0.")
        while True:
            time.sleep(1.0)
            for check in checks:
                check.report()
    except KeyboardInterrupt:
        print("Koniec testu.")
    finally:
        for check in checks:
            check.close()
        pi.stop()


if __name__ == "__main__":
    main()
