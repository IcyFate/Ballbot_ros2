#!/usr/bin/env python3
"""Read-only quadrature diagnostic for the three ballbot wheel encoders.

Run with the wheels safely lifted. This program never drives the motors.
"""

import time

import pigpio


# A pins match ballbot_combined.cpp. B pins are from the user's wiring notes.
ENCODERS = (
    ("silnik 1", 24, 14),
    ("silnik 2", 25, 15),
    ("silnik 3", 23, 18),
)

# Gray-code transitions. Positive/negative are relative directions; establish
# which one is physical forward by manually turning each wheel.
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
        self.state = self.read_state()
        self.count = 0
        self.forward = 0
        self.reverse = 0
        self.illegal = 0
        self.last_report = time.monotonic()
        self.cbs = [
            pi.callback(pin_a, pigpio.EITHER_EDGE, self.edge),
            pi.callback(pin_b, pigpio.EITHER_EDGE, self.edge),
        ]

    def read_state(self):
        return (self.pi.read(self.pin_a) << 1) | self.pi.read(self.pin_b)

    def edge(self, _gpio, _level, _tick):
        new = self.read_state()
        old = self.state
        self.state = new
        if new == old:
            return
        step = TRANSITION.get((old, new))
        if step is None:
            self.illegal += 1
            return
        self.count += step
        if step > 0:
            self.forward += 1
        else:
            self.reverse += 1

    def report(self):
        now = time.monotonic()
        dt = now - self.last_report
        self.last_report = now
        print(
            f"{self.name} A=GPIO{self.pin_a} B=GPIO{self.pin_b} "
            f"stan={self.state:02b} delta={self.count:+d} "
            f"(+{self.forward}/-{self.reverse}) "
            f"nielegalne={self.illegal} [{dt:.1f}s]"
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
