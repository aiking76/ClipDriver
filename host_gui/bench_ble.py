"""Stationary test: only encrypted echo requests, never actuator commands."""
import argparse
import asyncio
from collections import Counter
import statistics
import time
from ble_link import BleLink, RX
from protocol import parse_feedback


class Probe(BleLink):
    def __init__(self, options):
        super().__init__("BLE")
        self.options = options
        self.states = Counter()
        self.times = []
        self.axes = Counter()
        self.frames = {}
        self.bad = {}
        self.max_gap = 0
        self.started = time.monotonic()

    def outgoing(self, last_target):
        return [], last_target

    def echo(self, elapsed):
        self.times.append(1000*elapsed)

    def _event(self, kind, data=""):
        if kind == "connected":
            print("connected", round(time.monotonic()-self.started, 2), "s MTU", self.mtu, flush=True)
        elif kind == "line":
            for axis in range(1, 5):
                sample = parse_feedback(data, axis)
                if sample:
                    if sample.output or sample.fields["cmd"] != "0":
                        raise RuntimeError("Unexpected output or command")
                    if axis not in self.options.axes:
                        break
                    self.states[axis, sample.state] += 1
                    self.axes[axis] += 1
                    self.bad[axis] = int(sample.fields["badT"])
                    self.max_gap = max(self.max_gap, sample.ms-self.frames.get(axis,sample.ms))
                    self.frames[axis] = sample.ms
                    break

    async def exchange(self, client):
        if self.options.pause:
            token = b"?1"
            self.pings[token] = time.monotonic()
            await client.write_gatt_char(RX, self.session.packet(token), response=True)
            await asyncio.sleep(1.5)
            if not self.last_echo or client.is_connected:
                raise ConnectionError("Timeout disconnect not confirmed")
            print("Authenticated echo received, disconnected after heartbeat pause")
            return
        loop = asyncio.get_running_loop()
        loop.call_later(self.options.seconds, self._closing.set)
        try:
            await super().exchange(client)
            # Leave the subscription open briefly for the last in-flight echo.
            if self.pings and client.is_connected:
                await asyncio.sleep(.25)
            if self.failure:
                raise self.failure
        finally:
            print("sent", self.session.sent, "echo", len(self.times), "notification gaps",
                  self.session.gaps, "axes", dict(self.axes), "max frame gap ms", self.max_gap,
                  "encoder badT", self.bad, "states", dict(self.states))
            if self.times:
                values = sorted(self.times)
                print("RTT ms median/p95/max", *(round(v,2) for v in (
                    statistics.median(values), values[int(.95*(len(values)-1))], max(values))))
        if not self._closing.is_set() or set(self.axes) != set(self.options.axes):
            raise ConnectionError("Incomplete BLE test")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("seconds", type=float, nargs="?", default=10)
    parser.add_argument("--pause", action="store_true")
    parser.add_argument("--axes", nargs="+", type=int, choices=range(1,5), default=range(1,5))
    asyncio.run(Probe(parser.parse_args()).communicate())
