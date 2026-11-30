#!/usr/bin/env python3
"""IMU 实时可视化：订阅 MQTT，解码 CBOR，通过 SSE 把曲线推给网页。

纯标准库实现（Python 3.6 兼容），在 RK3588 上运行后，
用浏览器打开 http://127.0.0.1:8091 即可看到横滚角/横滚角速度实时曲线。
"""

import json
import os
import socket
import struct
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, HTTPServer
from socketserver import ThreadingMixIn

sys.path.insert(0, '/opt/feedbot-imu-log')
from imu_cbor_logger import (  # noqa: E402
    cbor_decode, mqtt_connect, mqtt_subscribe, read_mqtt_packet,
)

BROKER_HOST = os.environ.get('IMU_BROKER_HOST', '127.0.0.1')
BROKER_PORT = 1883
CLIENT_ID = 'rk_feedbot_imu_dashboard'
TOPIC = 'imu_probe/288485026D38/axis'
HTTP_HOST = '0.0.0.0'
HTTP_PORT = int(os.environ.get('IMU_HTTP_PORT', '8092'))

MAX_POINTS = 1200

lock = threading.Lock()
buffer = {'t': [], 'roll': [], 'vel': []}
listeners = []


def add_point(t, roll, vel):
    with lock:
        buffer['t'].append(t)
        buffer['roll'].append(roll)
        buffer['vel'].append(vel)
        if len(buffer['t']) > MAX_POINTS:
            buffer['t'] = buffer['t'][-MAX_POINTS:]
            buffer['roll'] = buffer['roll'][-MAX_POINTS:]
            buffer['vel'] = buffer['vel'][-MAX_POINTS:]
        snapshot = {
            't': t,
            'roll': roll,
            'vel': vel,
            'n': len(buffer['t']),
        }
    for q in list(listeners):
        try:
            q.put(snapshot)
        except Exception:
            pass


def mqtt_loop():
    sock = socket.create_connection((BROKER_HOST, BROKER_PORT), timeout=10)
    sock.settimeout(35)
    mqtt_connect(sock)
    read_mqtt_packet(sock)
    mqtt_subscribe(sock, TOPIC)
    read_mqtt_packet(sock)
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
        add_point(time.time(), samples[0], samples[1])


class ThreadingHTTPServer(ThreadingMixIn, HTTPServer):
    daemon_threads = True


INDEX_HTML = '''<!DOCTYPE html>
<html lang="zh-CN">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>IMU 实时监控</title>
<style>
html,body{margin:0;height:100%;background:#101820;color:#e8eef5;
font-family:system-ui,'PingFang SC','Microsoft YaHei',sans-serif;overflow:hidden}
.hdr{height:46px;display:flex;align-items:center;justify-content:space-between;
padding:0 16px;background:#18232d;border-bottom:1px solid #2b3a46}
.hdr b{font-size:15px}
.meta{font-size:12px;color:#8fa3b5}
.panes{display:grid;grid-template-rows:1fr 1fr;height:calc(100% - 46px)}
.pane{position:relative;border-bottom:1px solid #2b3a46}
.pane .lab{position:absolute;left:12px;top:10px;font-size:12px;color:#8fa3b5;
background:rgba(16,24,32,.6);padding:4px 8px;border-radius:6px}
.pane .val{position:absolute;right:12px;top:10px;font-size:14px;font-weight:700;
font-family:monospace;color:#ffd400}
canvas{display:block;width:100%;height:100%}
</style>
</head>
<body>
<header class="hdr">
  <b>IMU 实时监控</b>
  <span class="meta" id="meta">连接中…</span>
</header>
<main class="panes">
  <div class="pane">
    <span class="lab">横滚角 roll (deg)</span>
    <span class="val" id="rollVal">--</span>
    <canvas id="rollCv"></canvas>
  </div>
  <div class="pane">
    <span class="lab">横滚角速度 roll_vel (rad/s)</span>
    <span class="val" id="velVal">--</span>
    <canvas id="velCv"></canvas>
  </div>
</main>
<script>
const MAX=1200;
const rollData=[], velData=[];
function draw(cv, data, label, color){
  const dpr=window.devicePixelRatio||1;
  const w=cv.clientWidth, h=cv.clientHeight;
  if(cv.width!==w*dpr||cv.height!==h*dpr){cv.width=w*dpr;cv.height=h*dpr;}
  const c=cv.getContext('2d');c.setTransform(dpr,0,0,dpr,0,0);
  c.clearRect(0,0,w,h);
  c.strokeStyle='#22323f';c.lineWidth=1;
  c.beginPath();c.moveTo(0,h/2);c.lineTo(w,h/2);c.stroke();
  if(data.length<2)return;
  let mn=Math.min(...data), mx=Math.max(...data);
  if(mn===mx){mn-=1;mx+=1;}
  const pad=(mx-mn)*0.15;mn-=pad;mx+=pad;
  c.strokeStyle=color;c.lineWidth=2;c.beginPath();
  for(let i=0;i<data.length;i++){
    const x=i/(MAX-1)*w;
    const y=h-((data[i]-mn)/(mx-mn))*h;
    i?c.lineTo(x,y):c.moveTo(x,y);
  }
  c.stroke();
}
function render(){
  draw(document.getElementById('rollCv'), rollData, 'roll', '#57d98a');
  draw(document.getElementById('velCv'), velData, 'vel', '#ff9500');
}
function onmsg(m){
  rollData.push(m.roll);if(rollData.length>MAX)rollData.shift();
  velData.push(m.vel);if(velData.length>MAX)velData.shift();
  document.getElementById('rollVal').textContent=m.roll.toFixed(2)+' deg';
  document.getElementById('velVal').textContent=m.vel.toFixed(3)+' rad/s';
  document.getElementById('meta').textContent='批次 '+m.n+' | '+new Date().toLocaleTimeString();
  render();
}
const es=new EventSource('/stream');
es.onmessage=e=>{try{onmsg(JSON.parse(e.data));}catch(err){}};
es.onerror=()=>{document.getElementById('meta').textContent='连接中断，重连中…';};
window.addEventListener('resize',render);
render();
</script>
</body>
</html>'''


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *_):
        pass

    def _reply(self, code, body, ctype):
        if isinstance(body, str):
            body = body.encode()
        self.send_response(code)
        self.send_header('Content-Type', ctype)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Cache-Control', 'no-store')
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == '/':
            return self._reply(200, INDEX_HTML, 'text/html; charset=utf-8')
        if self.path == '/stream':
            return self.stream()
        if self.path == '/data':
            with lock:
                snap = {k: list(v) for k, v in buffer.items()}
            return self._reply(200, json.dumps(snap), 'application/json')
        self._reply(404, 'not found', 'text/plain')

    def stream(self):
        import queue
        q = queue.Queue(maxsize=200)
        listeners.append(q)
        self.send_response(200)
        self.send_header('Content-Type', 'text/event-stream')
        self.send_header('Cache-Control', 'no-cache')
        self.send_header('Connection', 'keep-alive')
        self.end_headers()
        try:
            while True:
                try:
                    item = q.get(timeout=15)
                except queue.Empty:
                    self.wfile.write(b': ping\n\n')
                    self.wfile.flush()
                    continue
                self.wfile.write(
                    ('data: ' + json.dumps(item) + '\n\n').encode())
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError):
            pass
        finally:
            try:
                listeners.remove(q)
            except ValueError:
                pass


def main():
    threading.Thread(target=mqtt_loop, daemon=True).start()
    server = ThreadingHTTPServer((HTTP_HOST, HTTP_PORT), Handler)
    print('imu dashboard at http://%s:%d' % (HTTP_HOST, HTTP_PORT), flush=True)
    server.serve_forever()


if __name__ == '__main__':
    main()
