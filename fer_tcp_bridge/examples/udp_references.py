#!/usr/bin/env python3
"""TCP session owner and a separate UDP reference producer; uses only Python's standard library."""

import argparse
import json
import math
import os
from pathlib import Path
import socket
import struct
import tempfile
import time


def receive_exact(connection, size):
    data = bytearray()
    while len(data) < size:
        chunk = connection.recv(size - len(data))
        if not chunk:
            raise ConnectionError('TCP owner connection closed')
        data.extend(chunk)
    return data


def statuses(connection):
    while True:
        _, kind, size = struct.unpack('<III', receive_exact(connection, 12))
        if size > 64:
            raise ValueError('Invalid TCP report size')
        payload = receive_exact(connection, size)
        if kind == 6 and size == 16:
            yield struct.unpack('<QII', payload)


def control(args):
    """Hold TCP ownership and pass the acknowledged session to another process via a JSON file."""
    session_file = Path(args.session_file)
    if session_file.exists():
        raise ValueError(f'{session_file} already exists; choose a new session file or remove the stale file')
    with socket.create_connection((args.host, args.tcp_port), timeout=3.0) as connection:
        published = False
        try:
            connection.sendall(struct.pack('<III', 0, 19, 0))
            for token, state, port in statuses(connection):
                if state == 1 and not published:
                    metadata = {'host': args.host, 'port': port, 'session': token}
                    # Atomic publication lets a waiting producer read a complete session file.
                    with tempfile.NamedTemporaryFile(mode='w', dir=session_file.parent, delete=False) as file:
                        temporary = Path(file.name)
                        json.dump(metadata, file)
                    try:
                        os.replace(temporary, session_file)
                    finally:
                        temporary.unlink(missing_ok=True)
                    published = True
                    print(f'UDP armed on port {port}; session written to {session_file}', flush=True)
                elif state == 2:
                    print('UDP streaming; Ctrl-C releases ownership', flush=True)
                elif state == 3 and published:
                    print('UDP revoked; waiting for the controller stop response', flush=True)
                elif state == 0 and published:
                    print('UDP session revoked; start a new TCP session to stream again', flush=True)
                    return
        finally:
            try:
                connection.sendall(struct.pack('<III', 0, 20, 0))
            except OSError:
                pass
            if published:
                session_file.unlink(missing_ok=True)


def send(args):
    """Wait for TCP authorization, then send a constant reference from this independent process."""
    kinds = {'joint-position': 1, 'joint-velocity': 2, 'cartesian-pose': 3}
    expected = 6 if args.type == 'cartesian-pose' else 7
    if len(args.values) != expected or not all(math.isfinite(value) for value in args.values):
        raise ValueError(f'{args.type} requires {expected} finite values')
    if not math.isfinite(args.rate) or not 1 <= args.rate <= 1000:
        raise ValueError('rate must be in 1..1000 Hz')
    if not math.isfinite(args.duration) or args.duration <= 0:
        raise ValueError('duration must be finite and positive')
    deadline = time.monotonic() + 30.0
    while not Path(args.session_file).exists():
        if time.monotonic() >= deadline:
            raise TimeoutError('TCP owner did not publish a session within 30 seconds')
        time.sleep(0.01)
    metadata = json.loads(Path(args.session_file).read_text())
    host = args.host or metadata['host']
    addresses = socket.getaddrinfo(host, metadata['port'], type=socket.SOCK_DGRAM)
    family, kind, protocol, _, endpoint = addresses[0]
    values = struct.pack('<' + 'd' * expected, *args.values)
    start = time.monotonic()
    sequence = 0
    with socket.socket(family, kind, protocol) as connection:
        while time.monotonic() - start < args.duration:
            header = struct.pack('<IHHQQ', 0x55524546, 1, kinds[args.type], metadata['session'], sequence)
            connection.sendto(header + values, endpoint)
            sequence += 1
            time.sleep(max(0.0, start + sequence / args.rate - time.monotonic()))
    print(f'Sent {sequence} references; the bridge watchdog will stop and revoke the session', flush=True)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    modes = parser.add_subparsers(dest='mode', required=True)
    owner = modes.add_parser('control', help='keep TCP connected and publish UDP authorization')
    owner.add_argument('--host', default='127.0.0.1')
    owner.add_argument('--tcp-port', type=int, default=9999)
    owner.add_argument('--session-file', required=True)
    producer = modes.add_parser('send', help='send references from a separate process')
    producer.add_argument('--session-file', required=True)
    producer.add_argument('--host', help='override the bridge address from the session file')
    producer.add_argument('--type', choices=['joint-position', 'joint-velocity', 'cartesian-pose'], required=True)
    producer.add_argument('--values', type=float, nargs='+', required=True)
    producer.add_argument('--rate', type=float, default=100.0)
    producer.add_argument('--duration', type=float, default=5.0)
    args = parser.parse_args()
    try:
        (control if args.mode == 'control' else send)(args)
    except KeyboardInterrupt:
        pass
    except (OSError, ValueError) as error:
        parser.exit(1, f'{error}\n')


if __name__ == '__main__':
    main()
