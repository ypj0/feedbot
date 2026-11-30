#!/usr/bin/env python3
"""IMU 实时曲线 GTK3 显示（RK3588 本机屏幕，无需浏览器）。

订阅车机 NUC 上的 MQTT broker，解码 CBOR 遥测帧，用 GTK3 + cairo
在本机屏幕实时绘制横滚角与横滚角速度曲线。
"""

import os
import socket
import struct
import sys
import threading
import time

os.environ.setdefault('GDK_GL', 'gles')

sys.path.insert(0, '/opt/feedbot-imu-log')
from imu_cbor_logger import (  # noqa: E402
    cbor_decode, mqtt_connect, mqtt_subscribe, read_mqtt_packet,
)

import gi  # noqa: E402
gi.require_version('Gtk', '3.0')
from gi.repository import Gtk, GLib  # noqa: E402

BROKER_HOST = os.environ.get('IMU_BROKER_HOST', '127.0.0.1')
BROKER_PORT = 1883
CLIENT_ID = 'rk3588_imu_gtk_view'
TOPIC = 'imu_probe/288485026D38/axis'
MAX_POINTS = 300

lock = threading.Lock()
roll_data = []
vel_data = []
status_text = '等待数据…'
last_update = 0


def mqtt_loop():
    global status_text, last_update
    while True:
        try:
            _mqtt_session()
        except Exception as error:
            status_text = 'MQTT 断开：%s，2 秒后重连…' % error
            time.sleep(2)


def _mqtt_session():
    global status_text, last_update
    sock = socket.create_connection((BROKER_HOST, BROKER_PORT), timeout=10)
    sock.settimeout(35)
    mqtt_connect(sock)
    read_mqtt_packet(sock)
    mqtt_subscribe(sock, TOPIC)
    read_mqtt_packet(sock)
    status_text = '已订阅 %s' % TOPIC
    last_ping = time.time()
    while True:
        try:
            ptype, payload = read_mqtt_packet(sock)
        except socket.timeout:
            if time.time() - last_ping > 30:
                sock.sendall(b'\xc0\x00')
                last_ping = time.time()
            continue
        if ptype != 0x03:
            continue
        tlen = struct.unpack('>H', payload[:2])[0]
        data = payload[2 + tlen:]
        try:
            frame = cbor_decode(data)
        except Exception:
            continue
        samples = frame.get('batch_samples') or []
        if len(samples) < 2:
            continue
        print('RX batch roll=%.2f vel=%.3f' % (samples[0], samples[1]), flush=True)
        with lock:
            roll_data.append(samples[0])
            vel_data.append(samples[1])
            if len(roll_data) > MAX_POINTS:
                roll_data.pop(0)
                vel_data.pop(0)
        status_text = '批次 %d | roll=%.2f deg | vel=%.3f rad/s' % (
            len(roll_data), samples[0], samples[1])
        last_update = time.time()


def draw_chart(widget, cr, data, color, label, unit):
    alloc = widget.get_allocation()
    w = alloc.width
    h = alloc.height
    cr.set_source_rgb(0.05, 0.08, 0.12)
    cr.paint()
    cr.set_source_rgb(0.16, 0.20, 0.26)
    cr.set_line_width(1)
    cr.move_to(0, h / 2)
    cr.line_to(w, h / 2)
    cr.stroke()
    cr.set_source_rgb(0.55, 0.62, 0.70)
    cr.set_font_size(14)
    cr.move_to(12, 22)
    cr.show_text('%s (%s)' % (label, unit))
    with lock:
        data = list(data)
    if len(data) < 2:
        cr.set_source_rgb(0.5, 0.5, 0.5)
        cr.set_font_size(13)
        cr.move_to(12, h - 14)
        cr.show_text('暂无数据（IMU 静止时暂停发布）')
        return
    mn = min(data)
    mx = max(data)
    if mn == mx:
        mn -= 1
        mx += 1
    pad = (mx - mn) * 0.15
    mn -= pad
    mx += pad
    cr.set_source_rgb(*color)
    cr.set_line_width(2)
    n = len(data)
    step = max(1, n // 300)
    for i in range(0, n, step):
        v = data[i]
        x = i / (MAX_POINTS - 1) * w
        y = h - (v - mn) / (mx - mn) * h
        if i == 0:
            cr.move_to(x, y)
        else:
            cr.line_to(x, y)
    cr.stroke()
    cr.set_source_rgb(0.55, 0.62, 0.70)
    cr.set_font_size(12)
    cr.move_to(12, h - 12)
    cr.show_text('min %.2f  max %.2f' % (min(data), max(data)))


def on_roll_draw(widget, cr):
    draw_chart(widget, cr, roll_data, (0.34, 0.85, 0.54), '横滚角 roll', 'deg')


def on_vel_draw(widget, cr):
    draw_chart(widget, cr, vel_data, (1.0, 0.58, 0.0), '横滚角速度 roll_vel', 'rad/s')


def update_ui():
    status_label.set_text(status_text)
    roll_da.queue_draw()
    vel_da.queue_draw()
    return True


def build_ui():
    global roll_da, vel_da, status_label
    win = Gtk.Window(title='IMU 实时监控')
    win.set_default_size(1024, 600)
    win.fullscreen()
    vbox = Gtk.Box(orientation=Gtk.Orientation.VERTICAL, spacing=0)
    win.add(vbox)

    status_label = Gtk.Label(label='连接 MQTT…')
    status_label.set_xalign(0)
    status_label.set_margin_start(12)
    status_label.set_margin_top(6)
    status_label.set_margin_bottom(6)
    vbox.pack_start(status_label, False, False, 0)

    roll_da = Gtk.DrawingArea()
    roll_da.set_hexpand(True)
    roll_da.set_vexpand(True)
    roll_da.connect('draw', on_roll_draw)
    vbox.pack_start(roll_da, True, True, 0)

    vel_da = Gtk.DrawingArea()
    vel_da.set_hexpand(True)
    vel_da.set_vexpand(True)
    vel_da.connect('draw', on_vel_draw)
    vbox.pack_start(vel_da, True, True, 0)

    win.connect('destroy', Gtk.main_quit)
    win.show_all()
    return win


def main():
    win = build_ui()
    threading.Thread(target=mqtt_loop, daemon=True).start()
    GLib.timeout_add(300, update_ui)
    Gtk.main()


if __name__ == '__main__':
    main()
