#!/usr/bin/env python3
"""Host-side audio player for a single rover launch (private localhost protocol)."""
import argparse
import os
import signal
import socket
import subprocess
import time


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('music')
    parser.add_argument('ready_file')
    parser.add_argument('token')
    args = parser.parse_args()
    player = None

    def stop():
        nonlocal player
        if player is not None:
            if player.poll() is None:
                player.terminate()
                try:
                    player.wait(timeout=2)
                except subprocess.TimeoutExpired:
                    player.kill()
                    player.wait()
            player = None

    def shutdown(_signum, _frame):
        raise SystemExit

    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        with socket.socket() as server:
            server.bind(('127.0.0.1', 0))
            server.listen(4)
            with open(args.ready_file, 'w', encoding='utf-8') as ready:
                ready.write(str(server.getsockname()[1]))
            while True:
                connection, _ = server.accept()
                with connection:
                    connection.settimeout(1)
                    try:
                        parts = connection.recv(1024).decode().strip().split()
                        if len(parts) != 2 or parts[0] != args.token:
                            reply = 'error unauthorized'
                        elif parts[1] == 'start':
                            stop()
                            started = time.monotonic()
                            player = subprocess.Popen(
                                ['ffplay', '-nodisp', '-autoexit', '-loglevel', 'error',
                                 '-loop', '0', args.music], stdin=subprocess.DEVNULL)
                            time.sleep(.25)
                            reply = (f'ok {time.monotonic() - started}' if player.poll() is None
                                     else 'error playback_failed')
                        elif parts[1] == 'status':
                            reply = 'ok' if player is not None and player.poll() is None else 'error playback_stopped'
                        elif parts[1] == 'stop':
                            stop()
                            reply = 'ok'
                        else:
                            reply = 'error unknown_command'
                        connection.sendall((reply + '\n').encode())
                    except (OSError, UnicodeError, subprocess.SubprocessError) as error:
                        print(f'Music helper: {error}', flush=True)
    finally:
        stop()
        try:
            os.unlink(args.ready_file)
        except FileNotFoundError:
            pass


if __name__ == '__main__':
    main()
