#!/usr/bin/env python3
"""测量 IMU 的 MQTT 批次到达间隔（诊断发布频率用）。"""
import socket
import struct
import sys
import time

sys.path.insert(0, '/opt/feedbot-imu-log')
import imu_cbor_logger  # noqa: E402
from imu_cbor_logger import (  # noqa: E402
    cbor_decode, mqtt_connect, mqtt_subscribe, read_mqtt_packet,
)

BROKER = '10.7.5.88'
PORT = 1883
TOPIC = 'imu_probe/288485026D38/axis'
def main():
    imu_cbor_logger.CLIENT_ID = 'rk_measure_probe_%d' % int(time.time())
    seconds = float(sys.argv[1]) if len(sys.argv) > 1 else 30
    sock = socket.create_connection((BROKER, PORT), timeout=10)
    sock.settimeout(30)
    mqtt_connect(sock)
    read_mqtt_packet(sock)
    mqtt_subscribe(sock, TOPIC)
    read_mqtt_packet(sock)
    print('measuring %.0fs...' % seconds, flush=True)
    start = time.time()
    last = None
    count = 0
    while time.time() - start < seconds:
        try:
            ptype, payload = read_mqtt_packet(sock)
        except socket.timeout:
            continue
        if ptype != 3:
            continue
        tlen = struct.unpack('>H', payload[:2])[0]
        data = payload[2 + tlen:]
        frame = cbor_decode(data)
        samples = frame.get('batch_samples') or []
        now = time.time()
        gap = (now - last) if last is not None else 0.0
        last = now
        count += 1
        print('batch %d  gap=%.2fs  smp_ts=%s  roll=%.2f  vel=%.3f' % (
            count, gap, frame.get('smp_ts_ms'),
            samples[0] if samples else float('nan'),
            samples[1] if len(samples) > 1 else float('nan')), flush=True)
    print('total %d batches in %.0fs, avg gap %.2fs' % (
        count, seconds, (seconds / count) if count else 0), flush=True)


if __name__ == '__main__':
    main()
