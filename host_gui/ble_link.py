"""One authenticated GATT connection per GUI link. No automatic reconnect."""
import asyncio
import hmac
import secrets
import struct
import time
from serial_link import SerialLink
from setup_ble import KEY

SERVICE = "926bd751-3534-46d1-a314-cdc61c7ce351"
CHALLENGE, RX, TX = [SERVICE.replace("751-", f"75{i}-") for i in (2, 3, 4)]


class Session:
    def __init__(self, key, nonce):
        from cryptography.hazmat.primitives.ciphers.aead import AESGCM
        if len(key) != 32 or len(nonce) != 16:
            raise ValueError("BLE 密钥或挑战长度错误")
        self.random = secrets.token_bytes(16)
        self.cipher = AESGCM(hmac.digest(key, nonce + self.random, "sha256"))
        self.sent = self.received = self.stamp = self.gaps = 0
        self.pending = b""

    def packet(self, payload):
        self.sent += 1
        header = struct.pack("<II", self.sent, self.stamp)
        iv = bytes(8) + header[:4]
        prefix = self.random if self.sent == 1 else b""
        return prefix + header + self.cipher.encrypt(iv, payload, header)

    def unpack(self, packet):
        seq, stamp = struct.unpack_from("<II", packet)
        if seq <= self.received:
            raise ValueError("BLE 重复或乱序包")
        iv = b"\x01" + bytes(7) + packet[:4]
        part = self.cipher.decrypt(iv, packet[8:], packet[:8])
        if seq != self.received + 1:
            self.gaps += seq - self.received - 1
            self.pending = b""
        self.received, self.stamp = seq, stamp
        if part.startswith(b"?"):
            return part
        if part.startswith(b"[SERVO]"):
            self.pending = part
        elif self.pending:
            self.pending += part
        if self.pending.endswith(b"\n"):
            line, self.pending = self.pending, b""
            return line


class BleLink(SerialLink):
    def run(self):
        try:
            asyncio.run(self.communicate())
        except Exception as exc:
            self._event("error", str(exc) or type(exc).__name__)
        finally:
            self.connected = False
            with self._lock:
                self._targets.clear()
                self._stops.clear()
                self._speed = None
            self._event("closed")

    async def communicate(self):
        from bleak import BleakClient, BleakScanner
        if not KEY.exists():
            raise ValueError("缺少烧录时使用的本地 BLE 密钥")
        key = bytes(map(int, KEY.read_text().split(",")))
        device = await BleakScanner.find_device_by_filter(
            lambda d, a: SERVICE in a.service_uuids, timeout=8)
        if device is None:
            raise ConnectionError("找不到 ClipDriver，请检查供电、蓝牙和其他连接")
        async with BleakClient(device, timeout=12) as client:
            # Windows may expose the default MTU before negotiation completes.
            for _ in range(60):
                if client.mtu_size >= 80:
                    break
                await asyncio.sleep(.05)
            if client.mtu_size < 80:
                raise ConnectionError(f"BLE MTU 太小 ({client.mtu_size})")
            nonce = await client.read_gatt_char(CHALLENGE, use_cached=False)
            self.session = Session(key, bytes(nonce))
            self.mtu = client.mtu_size
            self.last_echo = 0
            self.pings = {}
            self.last_frame = {}
            self.failure = None
            await client.start_notify(TX, self.notify)
            await self.exchange(client)

    def notify(self, _, data):
        try:
            value = self.session.unpack(bytes(data))
            if not value:
                return
            if value.startswith(b"?"):
                start = self.pings.pop(value, None)
                if start is not None:
                    self.last_echo = time.monotonic()
                    self.pings = {k: v for k, v in self.pings.items() if v > start}
                    if not self.last_frame:
                        self.last_frame = dict.fromkeys(range(1, 5), self.last_echo)
                    self.echo(self.last_echo - start)
            elif self.connected:
                line = value.decode("ascii").strip()
                axis = int(line.split(" axis=", 1)[1][:2])
                self.last_frame[axis] = time.monotonic()
                self._event("line", line)
        except Exception as exc:
            self.failure = exc

    def echo(self, elapsed):
        pass  # Optional latency measurement in bench_ble.

    async def exchange(self, client):
        last_target = last_ping = 0
        started = time.monotonic()
        while client.is_connected and not self._closing.is_set():
            if self.failure:
                raise self.failure
            now = time.monotonic()
            if self.last_frame and now-min(self.last_frame.values()) > .5:
                raise ConnectionError("BLE 四轴反馈超时")
            if not last_ping or (self.connected and now-last_ping >= .1):
                token = f"?{self.session.sent+1}".encode()
                self.pings[token] = last_ping = now
                await client.write_gatt_char(RX, self.session.packet(token), response=False)
            if not self.last_echo:
                if now-started > 2:
                    raise ConnectionError("BLE 验证超时，请检查密钥")
            elif now-self.last_echo > .4:
                raise ConnectionError("BLE 心跳超时")
            else:
                if not self.connected:
                    self.connected = True
                    self._event("connected", self.port)
                payloads, last_target = self.outgoing(last_target)
                for payload in payloads:
                    if self._closing.is_set():
                        break
                    if time.monotonic()-now > .2:
                        raise ConnectionError("BLE 写入延迟过高")
                    command = payload.strip()
                    await asyncio.wait_for(client.write_gatt_char(
                        RX, self.session.packet(command), response=True), .35)
                    self._event("tx", command.decode())
            await asyncio.sleep(.005)
        self.connected = False
