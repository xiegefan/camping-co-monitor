#!/usr/bin/env python3
"""
Wireless BLE OTA updater for sealed Camping CO Monitor Rev.C1 units.

Usage:
    1. Double-click physical SW1 on the target CO Monitor (hears short beep, unlocks 120s DFU gate).
    2. Run:  py -3 ble_ota.py
       (Optionally pass --mac F9:E4:66:10:6B:7A or --bin path/to/zephyr.signed.bin)
"""
import argparse
import asyncio
import hashlib
import pathlib
import struct
import sys
import time
from bleak import BleakClient, BleakScanner

SMP_CHR = "da2e7828-fbce-4e01-ae9e-261174997c48"
DEFAULT_BIN = pathlib.Path(__file__).resolve().parent / "build" / "firmware" / "zephyr" / "zephyr.signed.bin"
KNOWN_UNITS = [
    ("Unit B (黄标)", "F9:E4:66:10:6B:7A"),
    ("Unit A (无标)", "F4:29:E8:10:23:7A"),
]


def cbor_uint(n: int, major: int = 0) -> bytes:
    m = major << 5
    if n < 24:
        return bytes([m | n])
    if n < 256:
        return bytes([m | 24, n])
    if n < 65536:
        return bytes([m | 25]) + struct.pack(">H", n)
    return bytes([m | 26]) + struct.pack(">I", n)


def cbor_encode(obj) -> bytes:
    if isinstance(obj, bool):
        return b"\xf5" if obj else b"\xf4"
    if isinstance(obj, int):
        return cbor_uint(obj, 0)
    if isinstance(obj, bytes):
        return cbor_uint(len(obj), 2) + obj
    if isinstance(obj, str):
        b = obj.encode("utf-8")
        return cbor_uint(len(b), 3) + b
    if isinstance(obj, dict):
        out = cbor_uint(len(obj), 5)
        for k, v in obj.items():
            out += cbor_encode(k) + cbor_encode(v)
        return out
    raise TypeError(f"Unsupported CBOR type: {type(obj)}")


def cbor_decode_one(buf: bytes, pos: int):
    b = buf[pos]
    pos += 1
    major, ai = b >> 5, b & 0x1F
    if major == 7:
        if ai == 20:
            return False, pos
        if ai == 21:
            return True, pos
        if ai == 22:
            return None, pos
        if ai == 31:
            return ("BREAK",), pos
        return ai, pos
    if ai < 24:
        val = ai
    elif ai == 24:
        val = buf[pos]
        pos += 1
    elif ai == 25:
        val = struct.unpack(">H", buf[pos : pos + 2])[0]
        pos += 2
    elif ai == 26:
        val = struct.unpack(">I", buf[pos : pos + 4])[0]
        pos += 4
    elif ai == 31:
        val = None
    else:
        raise ValueError(f"Unsupported CBOR ai={ai}")

    if major == 0:
        return val, pos
    if major == 1:
        return -1 - val, pos
    if major == 2:
        return bytes(buf[pos : pos + val]), pos + val
    if major == 3:
        return buf[pos : pos + val].decode("utf-8", errors="replace"), pos + val
    if major == 4:
        arr = []
        if val is None:
            while buf[pos] != 0xFF:
                item, pos = cbor_decode_one(buf, pos)
                arr.append(item)
            pos += 1
        else:
            for _ in range(val):
                item, pos = cbor_decode_one(buf, pos)
                arr.append(item)
        return arr, pos
    if major == 5:
        d = {}
        if val is None:
            while buf[pos] != 0xFF:
                k, pos = cbor_decode_one(buf, pos)
                v, pos = cbor_decode_one(buf, pos)
                d[k] = v
            pos += 1
        else:
            for _ in range(val):
                k, pos = cbor_decode_one(buf, pos)
                v, pos = cbor_decode_one(buf, pos)
                d[k] = v
        return d, pos
    raise ValueError(f"Unsupported CBOR major={major}")


def cbor_decode(buf: bytes):
    val, _ = cbor_decode_one(buf, 0)
    return val


async def smp_rpc(client, rx_buf, rx_ev, op, grp, cid, seq, payload_dict, retries=3):
    cbor = cbor_encode(payload_dict)
    hdr = struct.pack(">BBHHBB", op, 0, len(cbor), grp, seq & 0xFF, cid)
    pkt = hdr + cbor
    step = max(20, client.mtu_size - 3)
    for attempt in range(retries):
        rx_buf.clear()
        rx_ev.clear()
        for i in range(0, len(pkt), step):
            await client.write_gatt_char(SMP_CHR, pkt[i : i + step], response=False)
        t0 = time.time()
        try:
            while True:
                if len(rx_buf) >= 8:
                    _, _, r_len, _, _, _ = struct.unpack(">BBHHBB", rx_buf[:8])
                    if len(rx_buf) >= 8 + r_len:
                        return cbor_decode(bytes(rx_buf[8 : 8 + r_len]))
                rem = 4.0 - (time.time() - t0)
                if rem <= 0:
                    raise TimeoutError(f"SMP timeout (rx={len(rx_buf)} B)")
                rx_ev.clear()
                await asyncio.wait_for(rx_ev.wait(), timeout=rem)
        except TimeoutError:
            if attempt + 1 >= retries:
                raise
            print(f"    [retry {attempt + 1}/{retries - 1}] chunk seq={seq & 0xFF} timed out, resending...", flush=True)
            await asyncio.sleep(0.25)


async def upgrade_unit(label: str, mac: str, img_data: bytes, expected_ver: str | None) -> bool:
    img_sha = hashlib.sha256(img_data).digest()
    print(f"\n>>> Probing {label} ({mac})...", flush=True)
    dev = await BleakScanner.find_device_by_address(mac, timeout=10.0)
    client = BleakClient(dev or mac, timeout=15.0)
    try:
        await client.connect()
    except Exception as e:
        print(f"    Connect skipped/failed: {e}", flush=True)
        return False

    try:
        print(f"    Connected! MTU={client.mtu_size}", flush=True)
        rx_buf = bytearray()
        rx_ev = asyncio.Event()
        await client.start_notify(SMP_CHR, lambda _, d: (rx_buf.extend(d), rx_ev.set()))

        st0 = await smp_rpc(client, rx_buf, rx_ev, 0, 1, 0, 1, {})
        imgs0 = st0.get("images", [])
        ver0 = imgs0[0].get("version") if imgs0 else "?"
        print(f"    Current Slot0 version: {ver0}", flush=True)

        chunk_sz = min(384, max(128, client.mtu_size - 80))
        rsp = await smp_rpc(
            client, rx_buf, rx_ev, 2, 1, 1, 2,
            {"data": img_data[:chunk_sz], "len": len(img_data), "off": 0, "sha": img_sha},
        )
        if rsp.get("rc", 0) != 0:
            print(f"    SW1 gate LOCKED on {label} (rc={rsp.get('rc')}) -> skipping safely.", flush=True)
            await client.stop_notify(SMP_CHR)
            await client.disconnect()
            return False

        off = rsp["off"]
        print(f"    SW1 GATE UNLOCKED on {label}! Uploading {len(img_data)} B...", flush=True)
        t_start = time.time()
        seq = 3
        last_pct = 0
        while off < len(img_data):
            chunk = img_data[off : off + chunk_sz]
            rsp = await smp_rpc(client, rx_buf, rx_ev, 2, 1, 1, seq, {"data": chunk, "off": off})
            seq += 1
            if rsp.get("rc", 0) != 0:
                raise RuntimeError(f"Upload failed at off={off}: {rsp}")
            off = rsp["off"]
            pct = (off * 100) // len(img_data)
            if pct >= last_pct + 20 or off == len(img_data):
                dt = max(time.time() - t_start, 0.1)
                print(f"    Progress: {pct:3d}% ({off}/{len(img_data)} B, {off / 1024 / dt:.1f} KB/s)", flush=True)
                last_pct = pct

        dt_up = time.time() - t_start
        print(f"    Upload complete in {dt_up:.1f}s ({len(img_data) / 1024 / dt_up:.1f} KB/s)!", flush=True)

        st1 = await smp_rpc(client, rx_buf, rx_ev, 0, 1, 0, seq, {})
        seq += 1
        slot1 = next((im for im in st1.get("images", []) if im.get("slot") == 1), None)
        if not slot1:
            raise RuntimeError(f"Slot 1 missing after upload: {st1}")
        new_ver = slot1.get("version")
        print(f"    Slot1 staged: version={new_ver} bootable={slot1.get('bootable')} hash={slot1['hash'].hex()[:16]}...", flush=True)

        st_test = await smp_rpc(client, rx_buf, rx_ev, 2, 1, 0, seq, {"confirm": False, "hash": slot1["hash"]})
        seq += 1
        slot1_t = next((im for im in st_test.get("images", []) if im.get("slot") == 1), None)
        if not (slot1_t and slot1_t.get("pending") is True):
            raise RuntimeError(f"Failed to mark Test pending: {st_test}")
        print("    Marked Slot1 PENDING (Test Only - rollback protected). Resetting...", flush=True)

        rsp_rst = await smp_rpc(client, rx_buf, rx_ev, 2, 0, 5, seq, {})
        print(f"    OS Reset ACK: {rsp_rst}", flush=True)
        try:
            await client.stop_notify(SMP_CHR)
            await client.disconnect()
        except Exception:
            pass

        print("    Waiting 36s for MCUboot 20.5s swap + 10s health-gated auto-confirm...", flush=True)
        await asyncio.sleep(36.0)

        dev2 = await BleakScanner.find_device_by_address(mac, timeout=12.0)
        async with BleakClient(dev2 or mac, timeout=15.0) as c2:
            rx2 = bytearray()
            ev2 = asyncio.Event()
            await c2.start_notify(SMP_CHR, lambda _, d: (rx2.extend(d), ev2.set()))
            st_fin = await smp_rpc(c2, rx2, ev2, 0, 1, 0, 1, {})
            await c2.stop_notify(SMP_CHR)
            s0f = next((im for im in st_fin.get("images", []) if im.get("slot") == 0), None)
            print(f"\n=== BLE OTA COMPLETE ON {label} ({mac}) ===", flush=True)
            print(
                f"    Slot0 NOW: version={s0f.get('version')} active={s0f.get('active')} "
                f"confirmed={s0f.get('confirmed')} hash={s0f['hash'].hex()[:16]}...",
                flush=True,
            )
            if not (s0f and s0f.get("active") and s0f.get("confirmed")):
                raise RuntimeError(f"Post-OTA verification failed: {s0f}")
            if expected_ver and s0f.get("version") != expected_ver:
                raise RuntimeError(f"Expected {expected_ver}, got {s0f.get('version')}")
        return True
    except Exception:
        try:
            await client.disconnect()
        except Exception:
            pass
        raise


async def run(args):
    bin_path = pathlib.Path(args.bin)
    if not bin_path.exists():
        raise FileNotFoundError(f"Signed image not found: {bin_path}")
    img_data = bin_path.read_bytes()

    if args.mac:
        candidates = [(f"Target ({args.mac})", args.mac.upper())]
    else:
        counts = {mac: 0 for _, mac in KNOWN_UNITS}
        def cb(dev, _adv):
            a = dev.address.upper()
            if a in counts:
                counts[a] += 1
        async with BleakScanner(detection_callback=cb):
            await asyncio.sleep(2.5)
        candidates = sorted(KNOWN_UNITS, key=lambda x: counts[x[1]], reverse=True)
        print("Fast-adv scan counts (2.5s):", {lbl: counts[mac] for lbl, mac in candidates}, flush=True)

    for lbl, mac in candidates:
        if await upgrade_unit(lbl, mac, img_data, args.expect_version):
            return
    print("ERROR: No unit had SW1 DFU gate unlocked. Double-click SW1 and re-run.", flush=True)
    sys.exit(2)


def main():
    ap = argparse.ArgumentParser(description="Wireless BLE OTA updater for CO Monitor Rev.C1")
    ap.add_argument("--bin", default=str(DEFAULT_BIN), help="Path to zephyr.signed.bin")
    ap.add_argument("--mac", default=None, help="Specific BLE MAC (auto-detects SW1-unlocked unit if omitted)")
    ap.add_argument("--expect-version", default=None, help="Expected version string after swap (e.g. 1.0.2)")
    asyncio.run(run(ap.parse_args()))


if __name__ == "__main__":
    main()
