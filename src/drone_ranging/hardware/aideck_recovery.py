"""Bench-only recovery for a frozen AI-deck WiFi stream (upstream aideck-gap8-examples #150).

Power-cycles the whole Crazyflie over the radio (nRF51 power switch; motors stay off), optionally
re-joins the laptop to the deck's access point, and waits until the deck answers ping. Cutting power
in flight would drop the vehicle, so this must only be used for bench recording.
"""
from __future__ import annotations

import subprocess
import time
from typing import Callable


def stm_power_cycle(uri: str) -> None:
    import cflib.crtp
    from cflib.utils.power_switch import PowerSwitch
    cflib.crtp.init_drivers()
    PowerSwitch(uri).stm_power_cycle()


class PowerCycleRecovery:
    def __init__(self, uri: str, host: str, *, wifi_connection: str | None = None,
                 boot_wait_s: float = 20.0, reachable_timeout_s: float = 60.0,
                 power_cycle: Callable[[str], None] = stm_power_cycle,
                 run: Callable[..., subprocess.CompletedProcess] = subprocess.run,
                 sleep: Callable[[float], None] = time.sleep,
                 clock: Callable[[], float] = time.monotonic) -> None:
        self.uri, self.host, self.wifi_connection = uri, host, wifi_connection
        self.boot_wait_s, self.reachable_timeout_s = boot_wait_s, reachable_timeout_s
        self._power_cycle, self._run, self._sleep, self._clock = power_cycle, run, sleep, clock
        self.attempts = 0

    def _command(self, *args: str) -> bool:
        return self._run(list(args), capture_output=True, text=True, timeout=30).returncode == 0

    def __call__(self) -> None:
        self.attempts += 1
        self._power_cycle(self.uri)
        self._sleep(self.boot_wait_s)
        deadline = self._clock() + self.reachable_timeout_s
        while True:
            joined = self.wifi_connection is None or self._command("nmcli", "con", "up", self.wifi_connection)
            if joined and self._command("ping", "-c", "1", "-W", "2", self.host):
                return
            if self._clock() >= deadline:
                raise TimeoutError(f"{self.host} not reachable {self.reachable_timeout_s:g} s after power cycle")
            self._sleep(3.0)
