#!/usr/bin/env python3
"""通过 MQTT 命令通道向 IMU 下发命令并读取响应。"""
import socket
import struct
import sys
import time

sys.path.insert(0, '/opt/feedbot-imu-log')
import imu_cbor_logger  # noqa: E402
from imu_cbor_logger import (  # noqa: E402
    encode_remaining_length, mqtt_connect, mqtt_subscribe, read_mqtt_packet,
)

BROKER = '10.7.5.88'
PORT = 1883
CLIENT_ID_BASE = 'rk3588_imu_cmd'
DEVICE_ID = '288485026D38'
CMD_TOPIC = 'imu_probe/%s/cmd' % DEVICE_ID
RESP_TOPIC = 'imu_probe/%s/resp' % DEVICE_ID


def mqtt_publish(sock, topic, payload):
    t = topic.encode()
    p = payload.encode()
    body = struct.pack('>H', len(t)) + t + p
    packet = bytes([0x30]) + encode_remaining_length(len(body)) + body
    sock.sendall(packet)


def main():
    imu_cbor_logger.CLIENT_ID = '%s_%d' % (CLIENT_ID_BASE, int(time.time()))
    sock = socket.create_connection((BROKER, PORT), timeout=10)
    sock.settimeout(5)
    mqtt_connect(sock)
    read_mqtt_packet(sock)
    mqtt_subscribe(sock, RESP_TOPIC)
    read_mqtt_packet(sock)
    print('subscribed %s' % RESP_TOPIC, flush=True)

    command = ' '.join(sys.argv[1:]) if len(sys.argv) > 1 else 'info'
    mqtt_publish(sock, CMD_TOPIC, command)
    print('sent: %s' % command, flush=True)

    deadline = time.time() + 8
    while time.time() < deadline:
        try:
            ptype, payload = read_mqtt_packet(sock)
        except socket.timeout:
            continue
        if ptype != 3:
            continue
        tlen = struct.unpack('>H', payload[:2])[0]
        topic = payload[2:2 + tlen].decode('utf-8', 'replace')
        data = payload[2 + tlen:]
        print('[%s] %s' % (topic, data.decode('utf-8', 'replace')), flush=True)
        if topic == RESP_TOPIC:
            return
    print('(no response in 8s)', flush=True)


if __name__ == '__main__':
    main()
