#!/usr/bin/env python3
"""UDP listener for MK2 W5500 HW_Test.

Set laptop Ethernet IPv4 to 192.168.50.1 / 255.255.255.0 and run:
  python3 udp_listener.py   (or `py udp_listener.py` on Windows)
If the board prints TX SENT but nothing shows up here, check your firewall for UDP 5005.
"""

import argparse
import datetime
import json
import socket


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Listen for Feather Duo MK2 W5500 HW_Test UDP JSON packets."
    )
    parser.add_argument("--host", default="0.0.0.0", help="Local IPv4 bind address (default: 0.0.0.0)")
    parser.add_argument("--port", type=int, default=5005, help="Local UDP port (default: 5005)")
    parser.add_argument(
        "--timeout",
        type=float,
        default=5.0,
        help="Receive timeout in seconds (default: 5.0)",
    )
    args = parser.parse_args()
    if args.timeout <= 0:
        parser.error("--timeout must be greater than 0")

    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    sock.bind((args.host, args.port))
    sock.settimeout(args.timeout)

    print(f"Listening for UDP packets on {args.host}:{args.port} (Ctrl+C to stop)...", flush=True)

    valid_count = 0
    invalid_count = 0
    dropped_count = 0
    last_seq = None

    try:
        while True:
            try:
                data, addr = sock.recvfrom(2048)
            except socket.timeout:
                now = datetime.datetime.now().strftime("%H:%M:%S")
                print(
                    f"[{now}] Waiting for UDP packets on {args.host}:{args.port}...",
                    flush=True,
                )
                continue

            now = datetime.datetime.now().strftime("%H:%M:%S")
            text = data.decode("utf-8", errors="replace").strip()
            total = valid_count + invalid_count + 1

            try:
                parsed = json.loads(text)
            except json.JSONDecodeError as exc:
                invalid_count += 1
                print(
                    f"[{now}] #{total} from {addr[0]}:{addr[1]} ({len(data)} B) "
                    f"JSON ERROR ({exc.msg}): {text}",
                    flush=True,
                )
            else:
                valid_count += 1
                if isinstance(parsed, dict) and isinstance(parsed.get("value"), dict):
                    msg_type = parsed.get("type", "N/A")
                    val = parsed["value"]
                    seq = val.get("seq", "N/A")
                    if isinstance(seq, int) and not isinstance(seq, bool):
                        if last_seq is not None and seq > last_seq + 1:
                            missed = seq - last_seq - 1
                            dropped_count += missed
                            print(
                                f"[{now}] [WARN] sequence gap: missed {missed} packet(s) "
                                f"(expected {last_seq + 1}, got {seq})",
                                flush=True,
                            )
                        last_seq = seq
                    print(
                        f"[{now}] #{total} from {addr[0]}:{addr[1]} ({len(data)} B) "
                        f"type={msg_type} serial={val.get('serial', 'N/A')} seq={seq} "
                        f"alt={val.get('barometer_altitude', 'N/A')} "
                        f"batt={val.get('battery_voltage', 'N/A')}V "
                        f"rssi={val.get('RSSI', 'N/A')} "
                        f"fsm={val.get('FSM_State', 'N/A')}",
                        flush=True,
                    )
                else:
                    print(
                        f"[{now}] #{total} from {addr[0]}:{addr[1]} ({len(data)} B) "
                        f"OK: {json.dumps(parsed)}",
                        flush=True,
                    )
    except KeyboardInterrupt:
        print(
            f"\nStopped. Received {valid_count + invalid_count} packets "
            f"({valid_count} valid JSON, {invalid_count} invalid, {dropped_count} dropped).",
            flush=True,
        )
    finally:
        sock.close()


if __name__ == "__main__":
    main()
