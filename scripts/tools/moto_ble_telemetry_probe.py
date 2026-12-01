"""PC-side BLE probe for the Moto round display's idle sensor stream.

Connects to the ESP32-S3 as if it were the "外设数据流" phone app, runs the
v1 handshake (ConnectionStatus Ready + heartbeats) and then streams scripted
RiderTelemetry (0x17) and AltitudeState (0x15) frames at 1 Hz. The device's
serial log must show ``telemetry:`` lines and finally ``telemetry stale``.

Usage (needs ``pip install bleak``):
    python scripts/tools/moto_ble_telemetry_probe.py [--seconds 25] [--address MAC]
"""

from __future__ import annotations

import argparse
import asyncio
import struct
import sys
import time

from bleak import BleakClient, BleakScanner

SERVICE_UUID = "7e57a000-b50c-4b6a-9c57-40a54e8e1000"
PHONE_TO_DEVICE_UUID = "7e57a001-b50c-4b6a-9c57-40a54e8e1000"
DEVICE_TO_PHONE_UUID = "7e57a002-b50c-4b6a-9c57-40a54e8e1000"

FRAME_MAGIC = 0xB7
PROTOCOL_VERSION = 1
PAYLOAD_REVISION = 1
FRAME_START = 0x01
FRAME_END = 0x02
ACK_REQUESTED = 0x04

CONNECTION_STATUS = 0x01
HEARTBEAT = 0x02
ACK = 0x03
ALTITUDE_STATE = 0x15
RIDER_TELEMETRY = 0x17
SENSOR_FIX = 0x18
MOTION_RAW = 0x19
MOTION_FUSED = 0x1A
BAROMETER = 0x1B
PEDOMETER = 0x1C
ACTIVITY = 0x1D
ENVIRONMENT = 0x1E

CAPABILITY_ALTITUDE = 1 << 8

TELEMETRY_HAS_FIX = 1 << 0
TELEMETRY_HAS_SPEED = 1 << 1
TELEMETRY_HAS_HEADING = 1 << 2

ACK_STATUS_NAMES = {
    0: "Ok",
    1: "Unsupported",
    2: "InvalidState",
    3: "InvalidArgument",
    4: "OutOfRange",
    5: "Duplicate",
}


def crc16_ccitt_false(data: bytes) -> int:
    crc = 0xFFFF
    for byte in data:
        crc ^= byte << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1021) if crc & 0x8000 else (crc << 1)
            crc &= 0xFFFF
    return crc


def frame(message_type: int, sequence: int, body: bytes,
         request_ack: bool = False) -> bytes:
    # Every payload starts with the payload revision byte (v1).
    payload = bytes([PAYLOAD_REVISION]) + body
    if len(payload) > 512 - 12:
        raise ValueError("payload too large for a single frame")
    flags = FRAME_START | FRAME_END | (ACK_REQUESTED if request_ack else 0)
    header = struct.pack(
        "<BBBBHHH", FRAME_MAGIC, PROTOCOL_VERSION, message_type, flags,
        sequence, 0, len(payload))
    body = header + payload
    return body + struct.pack("<H", crc16_ccitt_false(body))


def connection_status(session_id: int) -> bytes:
    # role=Phone, state=Ready, versions 1..1, capabilities, session, max frame,
    # heartbeat interval (ms). Altitude capability lets the device open the
    # altitude page.
    return struct.pack("<BBBBIIHH", 1, 1, 1, 1, CAPABILITY_ALTITUDE, session_id,
                       244, 1000)


def heartbeat(session_id: int, monotonic_ms: int) -> bytes:
    return struct.pack("<IIH", session_id, monotonic_ms & 0xFFFFFFFF, 0)


def telemetry(lat_e6: int, lon_e6: int, accuracy_dm: int, speed_dkph: int,
              heading_cdeg: int, flags: int, source: int,
              heading_accuracy_deg: int) -> bytes:
    # coordinate system 1 = WGS-84
    return struct.pack("<BiiHHHBBB", 1, lat_e6, lon_e6, accuracy_dm,
                       speed_dkph, heading_cdeg, flags, source,
                       heading_accuracy_deg)


def altitude(altitude_m: int, ascent_m: int, descent_m: int) -> bytes:
    return struct.pack("<BHHH", 0x01, altitude_m & 0xFFFF, ascent_m, descent_m)


def sensor_fix(lat_e6: int, lon_e6: int, tick: int) -> bytes:
    # All nine flag bits set; body follows SensorFix field order.
    return struct.pack("<BiiHiHhHHHhBIHHBhhh", 1, lat_e6, lon_e6, 0x01FF,
                       412, 65, 1234, 30, 9_050, 1_200, -2, 1,
                       1_765_100_000 + tick, 35_990, 4_321, 12,
                       234, -1_020, 380)


def motion_raw(tick: int) -> bytes:
    return struct.pack("<H9h", 0x07, 12, -9, 1_004, -35 + tick % 10, 710, 0,
                       234, -1_020, 380)


def motion_fused(tick: int) -> bytes:
    return struct.pack("<H16h", 0x1F, -15, 230, (3_595 + tick) % 3_600,
                       7_071, 0, 1_250, -7_071, -35, 710, 0,
                       0, 0, 1_000, 12, -9, 4)


def barometer(tick: int) -> bytes:
    return struct.pack("<HIii", 0x07, 101_325 + tick, 128 + tick * 2, 41_200)


def pedometer(tick: int) -> bytes:
    return struct.pack("<HIIHHHI", 0x1F, 1_024 + tick, 78_500 + tick * 8,
                       3, 1, 92, 85)


def activity(tick: int) -> bytes:
    # Automotive at 77 %, fall detector on; a fall event on the last tick.
    flags = 0x01 | 0x08 | (0x02 if tick % 7 == 6 else 0)
    return struct.pack("<HBBI", flags, 5, 77, 1_765_100_000 if tick % 7 == 6 else 0)


def environment(tick: int) -> bytes:
    return struct.pack("<HiiIIIBBhB", 0x0F, 31_230_416,
                       121_473_700, 20_807, 1_765_096_600, 1_765_100_500,
                       96, 68, -58 - tick % 5, 84)


def decode_device_frame(data: bytes) -> str:
    if len(data) < 12 or data[0] != FRAME_MAGIC:
        return f"raw {data.hex()}"
    _, version, message_type, flags, sequence, offset, length = struct.unpack(
        "<BBBBHHH", data[:10])
    payload = data[10:10 + (length if offset == 0 else len(data) - 12)]
    if payload[:1] != bytes([PAYLOAD_REVISION]):
        return f"type=0x{message_type:02x} seq={sequence} (bad revision) {payload.hex()}"
    payload = payload[1:]
    if message_type == ACK and len(payload) >= 5:
        acked, status, command_id = struct.unpack("<HBH", payload[:5])
        return (f"ack seq={acked} status={ACK_STATUS_NAMES.get(status, status)}"
                f" command={command_id}")
    if message_type == CONNECTION_STATUS and len(payload) >= 16:
        role, state, _min_v, _max_v, caps, session, max_frame, hb = struct.unpack(
            "<BBBBIIHH", payload[:16])
        return (f"device status role={role} state={state} caps=0x{caps:08x} "
                f"session={session} max_frame={max_frame} heartbeat={hb}ms")
    return f"type=0x{message_type:02x} seq={sequence} flags=0x{flags:02x} len={length}"


class Probe:
    def __init__(self, client: BleakClient, session_id: int) -> None:
        self.client = client
        self.session_id = session_id
        self.sequence = 1
        self.started = time.monotonic()
        self.acks: list[str] = []
        self.last_heartbeat = 0.0

    def next_sequence(self) -> int:
        value = self.sequence
        self.sequence = value + 1 if value < 0xFFFF else 1
        return value

    async def send(self, message_type: int, payload: bytes,
                   request_ack: bool = False) -> None:
        packet = frame(message_type, self.next_sequence(), payload, request_ack)
        await self.client.write_gatt_char(PHONE_TO_DEVICE_UUID, packet,
                                          response=True)

    async def keep_alive(self) -> None:
        now = time.monotonic()
        if now - self.last_heartbeat >= 1.0:
            self.last_heartbeat = now
            elapsed_ms = int((now - self.started) * 1000)
            await self.send(HEARTBEAT, heartbeat(self.session_id, elapsed_ms))


async def run(address: str | None, seconds: float) -> int:
    print("scanning for the round display ...", flush=True)
    device = await BleakScanner.find_device_by_filter(
        lambda d, ad: SERVICE_UUID in (ad.service_uuids or [])
        or (address is not None and d.address.lower() == address.lower()),
        timeout=15.0)
    if device is None:
        print("ERROR: no advertising round display found", flush=True)
        return 2
    print(f"found {device.name} ({device.address})", flush=True)

    session_id = int(time.time()) & 0xFFFFFFFF
    async with BleakClient(device) as client:
        print("connected", flush=True)
        probe = Probe(client, session_id)

        def on_notification(_handle, data: bytearray) -> None:
            text = decode_device_frame(bytes(data))
            probe.acks.append(text)
            print(f"  <- {text}", flush=True)

        # The Moto characteristics require an encrypted link. Pair once with
        # Just Works (NimBLE has no display or keyboard) and retry.
        try:
            await client.start_notify(DEVICE_TO_PHONE_UUID, on_notification)
        except Exception as error:  # noqa: BLE001 - pairing is a one-time fix
            print(f"encrypting link ({error}); pairing ...", flush=True)
            await client.pair()
            await client.start_notify(DEVICE_TO_PHONE_UUID, on_notification)
            print("paired; link encrypted", flush=True)
        await probe.send(CONNECTION_STATUS, connection_status(session_id),
                         request_ack=True)
        await asyncio.sleep(1.0)
        await probe.keep_alive()

        print("streaming scripted telemetry at 1 Hz ...", flush=True)
        elapsed = 0.0
        tick = 0
        while elapsed < seconds:
            await probe.keep_alive()
            if tick % 2 == 0:
                # 10 s rolling east at 36 km/h with a GNSS course, then 10 s
                # parked facing south with a magnetic heading.
                if elapsed < seconds / 2:
                    payload = telemetry(36_651_000 + int(elapsed * 60),
                                        11_700_000, 60, 360, 9_000,
                                        TELEMETRY_HAS_FIX | TELEMETRY_HAS_SPEED
                                        | TELEMETRY_HAS_HEADING, 1, 8)
                    phase = "rolling"
                else:
                    payload = telemetry(36_651_000 + int((seconds / 2) * 60),
                                        11_700_000, 80, 0, 18_000,
                                        TELEMETRY_HAS_FIX | TELEMETRY_HAS_SPEED
                                        | TELEMETRY_HAS_HEADING, 2, 20)
                    phase = "parked"
                await probe.send(RIDER_TELEMETRY, payload, request_ack=(tick == 0))
                await probe.send(ALTITUDE_STATE,
                                 altitude(52 + tick // 4, tick * 3, 0))
                print(f"  -> {phase} telemetry #{tick}", flush=True)
            # Full-rate families: 1 Hz slow frames, raw/fused motion at 5 Hz.
            lat = 36_651_000 + int(elapsed * 60)
            await probe.send(SENSOR_FIX, sensor_fix(lat, 11_700_000, tick),
                             request_ack=(tick == 0))
            await probe.send(BAROMETER, barometer(tick))
            await probe.send(PEDOMETER, pedometer(tick))
            await probe.send(ACTIVITY, activity(tick))
            if tick % 2 == 0:
                await probe.send(ENVIRONMENT, environment(tick))
            for sub in range(5):
                await probe.send(MOTION_RAW, motion_raw(sub))
                await probe.send(MOTION_FUSED, motion_fused(sub))
            elapsed = time.monotonic() - probe.started
            tick += 1
            await asyncio.sleep(1.0)

        # Keep the session alive (heartbeats only) while telemetry stops: this
        # is the realistic case of a phone app that loses location updates but
        # keeps its BLE link. Dropping heartbeats too would trip the device's
        # 3 s link watchdog before the 5 s telemetry timeout can be observed.
        print("stopping telemetry, keeping heartbeats; the device should report"
              " 'telemetry stale' within ~5 s", flush=True)
        for _ in range(8):
            await probe.keep_alive()
            await asyncio.sleep(1.0)
        ok_acks = sum(1 for text in probe.acks if "status=Ok" in text)
        bad_acks = [text for text in probe.acks if "status=" in text
                    and "status=Ok" not in text]
        print(f"acks ok={ok_acks} rejected={len(bad_acks)}", flush=True)
        for text in bad_acks:
            print(f"  rejected: {text}", flush=True)
        await client.stop_notify(DEVICE_TO_PHONE_UUID)
        return 0 if not bad_acks else 1


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--seconds", type=float, default=20.0,
                        help="how long to stream telemetry frames")
    parser.add_argument("--address", default=None,
                        help="device MAC address (skips the UUID filter)")
    args = parser.parse_args()
    try:
        return asyncio.run(run(args.address, args.seconds))
    except Exception as error:  # noqa: BLE001 - CLI boundary
        print(f"ERROR: {error}", flush=True)
        return 3


if __name__ == "__main__":
    sys.exit(main())
