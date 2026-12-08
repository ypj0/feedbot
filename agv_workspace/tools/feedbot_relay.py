#!/usr/bin/env python3
"""RK3588 -> NUC 端口转发：把本地 8088/9090/22088 转发到车机 NUC。"""
import socket
import threading
import time

PAIRS = [
    (8088, '10.7.5.88', 8088),
    (9090, '10.7.5.88', 9090),
    (22088, '10.7.5.88', 22),
]


def pipe(a, b):
    try:
        while True:
            data = a.recv(65536)
            if not data:
                break
            b.sendall(data)
    except Exception:
        pass
    finally:
        for s in (a, b):
            try:
                s.close()
            except Exception:
                pass


def handle(local, rhost, rport):
    try:
        remote = socket.create_connection((rhost, rport), timeout=10)
    except Exception as error:
        print('connect %s:%d fail: %s' % (rhost, rport, error), flush=True)
        local.close()
        return
    threading.Thread(target=pipe, args=(local, remote), daemon=True).start()
    threading.Thread(target=pipe, args=(remote, local), daemon=True).start()


def serve(listener, rhost, rport):
    while True:
        try:
            conn, _ = listener.accept()
        except Exception:
            break
        threading.Thread(target=handle, args=(conn, rhost, rport), daemon=True).start()


def main():
    for local_port, rhost, rport in PAIRS:
        listener = socket.socket()
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(('0.0.0.0', local_port))
        listener.listen(50)
        threading.Thread(target=serve, args=(listener, rhost, rport), daemon=True).start()
        print('relay 0.0.0.0:%d -> %s:%d' % (local_port, rhost, rport), flush=True)
    print('relay running', flush=True)
    while True:
        time.sleep(3600)


if __name__ == '__main__':
    main()
