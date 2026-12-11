"""
控制 process：網頁 + WebSocket + Arduino 序列埠

影像由另一個獨立的 process（ustreamer）負責，這支程式完全不碰攝影機，
所以影像再忙、甚至當掉，都不會影響車子的控制。

架構：

    瀏覽器 ──WebSocket──▶ DesiredState（想要的狀態，只留最新的一筆）
                                 │
                                 ▼
                     ArduinoLink 傳送執行緒（唯一會寫序列埠的地方）
                         每 20 ms 送一次，狀態一變立刻送
                                 │
                              Arduino ──回覆 K ...──▶ 讀取執行緒 ──▶ 網頁顯示

重點：
  - WebSocket 收到指令只是「改變數」，不會去寫序列埠，所以不會被序列埠卡住
  - 沒有指令佇列：按再多按鍵，送給 Arduino 的永遠是最新狀態，不會堆積、不會亂序
"""

import itertools
import json
import os
import threading
import time
import urllib.request

import serial

from flask import Flask, render_template
from flask_sock import Sock
from simple_websocket import ConnectionClosed


# ==========================================
# CONFIGURATION
# ==========================================

ARDUINO_PORT = "/dev/ttyACM0"
ARDUINO_BAUDRATE = 115200

# 樹莓派 → Arduino 的狀態更新頻率（Hz）
SEND_HZ = 50

# 按住方向鍵時瀏覽器每 0.1 秒會重送一次；
# 超過這個秒數沒收到（Wi-Fi 斷線、網頁當掉）就自動停車
CLIENT_TIMEOUT = 0.5

# 吸塵器狀態每隔幾秒重送一次（狀態改變時會立刻送）
CLEANER_REFRESH = 0.5

# 打開序列埠後 Uno 會重開機，等它送出 READY 的最長時間（秒）
READY_TIMEOUT = 3.0

# 每隔幾秒把狀態推給網頁
STATUS_PUSH_INTERVAL = 0.1

# 影像 process（ustreamer）的埠號，只用來查 FPS 顯示在網頁上
VIDEO_PORT = int(os.environ.get("VIDEO_PORT", "8080"))
VIDEO_STATE_URL = f"http://127.0.0.1:{VIDEO_PORT}/state"

VALID_DIRECTIONS = ("F", "B", "L", "R", "S")


# ==========================================
# DESIRED STATE
# 瀏覽器「想要」的狀態。只保留最新的一筆。
# ==========================================

class DesiredState:

    def __init__(self):

        self.lock = threading.Lock()

        # 狀態一改變就 set()，叫醒傳送執行緒立刻送出
        self.changed = threading.Event()

        self.direction = "S"
        self.speed = 0
        self.cleaner = False

        self.owner = None        # 最後下移動指令的瀏覽器
        self.last_input = 0.0    # 最後一次收到移動指令的時間

    def set_drive(self, direction, speed, owner):

        with self.lock:

            is_new = (direction, speed) != (self.direction, self.speed)

            self.direction = direction
            self.speed = speed
            self.owner = owner
            self.last_input = time.monotonic()

        if is_new:
            self.changed.set()

    def set_cleaner(self, on):

        with self.lock:

            is_new = on != self.cleaner

            self.cleaner = on

        if is_new:
            self.changed.set()

    def stop(self):

        with self.lock:

            self.direction = "S"
            self.speed = 0

        self.changed.set()

    def release(self, owner):

        # 正在開車的那個瀏覽器斷線了 → 停車

        with self.lock:

            if self.owner != owner:
                return

            self.owner = None
            self.direction = "S"
            self.speed = 0

        self.changed.set()

    def snapshot(self):

        with self.lock:

            # 瀏覽器太久沒消息 → 停車

            if (
                self.direction != "S"
                and time.monotonic() - self.last_input > CLIENT_TIMEOUT
            ):

                self.direction = "S"
                self.speed = 0

            return self.direction, self.speed, self.cleaner


# ==========================================
# ARDUINO LINK
# 一條執行緒專門寫、一條執行緒專門讀。
# 其他地方都不會碰序列埠。
# ==========================================

class ArduinoLink:

    def __init__(self, desired):

        self.desired = desired

        self.running = False

        self.port = None
        self.port_lock = threading.Lock()

        self.ready = False
        self.opened_at = 0.0
        self.last_error = None

        self.seq = 0
        self.sent_at = {}                # seq → 送出的時間，用來算延遲
        self.stats_lock = threading.Lock()

        self.cleaner_sent = None
        self.cleaner_sent_at = 0.0

        self.rx_buffer = b""

        # 以下是顯示在網頁上的資訊

        self.applied = None              # Arduino 回報的實際狀態
        self.latency_ms = None           # 指令送出 → 收到回覆的時間
        self.ack_hz = 0                  # 每秒收到幾次回覆
        self.last_ack = 0.0
        self.resets = 0                  # Arduino 意外重開機的次數

        self.ack_count = 0
        self.ack_window_start = time.monotonic()

        self.sender = threading.Thread(target=self.send_loop, daemon=True)
        self.reader = threading.Thread(target=self.read_loop, daemon=True)

    def start(self):

        self.running = True

        self.sender.start()
        self.reader.start()

    # --------------------------------------
    # 連線管理
    # --------------------------------------

    def open_port(self):

        try:

            port = serial.Serial(
                ARDUINO_PORT,
                ARDUINO_BAUDRATE,
                timeout=0.1,          # 只影響讀取執行緒
                write_timeout=0.05    # 寫不出去就當作斷線，不會一直卡著
            )

        except (serial.SerialException, OSError) as error:

            # 同樣的錯誤只印一次，不要每秒洗版

            if str(error) != self.last_error:

                self.last_error = str(error)

                print("Arduino connection error:", error)

            return

        self.last_error = None

        # 打開序列埠會讓 Uno 重開機，吸塵器回到關閉。
        # 把想要的狀態也歸零，避免重新連線後車子或吸塵器自己動起來。

        self.desired.stop()
        self.desired.set_cleaner(False)

        with self.stats_lock:
            self.sent_at.clear()

        self.rx_buffer = b""
        self.ready = False
        self.opened_at = time.monotonic()
        self.cleaner_sent = None

        with self.port_lock:
            self.port = port

        print("Arduino port opened, waiting for READY")

    def drop_port(self, port):

        with self.port_lock:

            if self.port is not port:
                return

            self.port = None

        self.applied = None
        self.latency_ms = None

        try:
            port.close()
        except Exception:
            pass

        print("Arduino disconnected")

    # --------------------------------------
    # 傳送執行緒
    # --------------------------------------

    def send_loop(self):

        period = 1.0 / SEND_HZ

        next_open = 0.0

        while self.running:

            # 平常每 20 ms 醒來一次；狀態一改變會被立刻叫醒

            self.desired.changed.wait(period)
            self.desired.changed.clear()

            now = time.monotonic()

            port = self.port

            if port is None:

                if now >= next_open:

                    next_open = now + 1.0

                    self.open_port()

                continue

            if not self.ready:

                # Uno 還在開機。這時候送資料會干擾 bootloader，先等 READY。
                # 等太久（舊版韌體沒有 READY）就直接開始送。

                if now - self.opened_at < READY_TIMEOUT:
                    continue

                self.ready = True

            try:

                self.send_state(port, now)

            except (serial.SerialException, OSError):

                self.drop_port(port)

    def next_seq(self, now):

        self.seq = (self.seq + 1) % 10000

        with self.stats_lock:

            self.sent_at[self.seq] = now

            # 清掉一直沒收到回覆的舊紀錄

            if len(self.sent_at) > 8:

                for key in [
                    k for k, t in self.sent_at.items() if now - t > 1.0
                ]:
                    del self.sent_at[key]

        return self.seq

    def send_state(self, port, now):

        direction, speed, cleaner = self.desired.snapshot()

        lines = f"{direction} {speed} {self.next_seq(now)}\n"

        if (
            cleaner != self.cleaner_sent
            or now - self.cleaner_sent_at >= CLEANER_REFRESH
        ):

            lines += f"C {1 if cleaner else 0} {self.next_seq(now)}\n"

            self.cleaner_sent = cleaner
            self.cleaner_sent_at = now

        # 不呼叫 flush()：flush 會等資料全部送完，沒有必要

        port.write(lines.encode("ascii"))

    # --------------------------------------
    # 讀取執行緒
    # --------------------------------------

    def read_loop(self):

        while self.running:

            port = self.port

            if port is None:

                time.sleep(0.05)

                continue

            try:

                # 有資料會立刻回來，沒資料最多等 0.1 秒

                data = port.read(1)

                if data:
                    data += port.read(port.in_waiting)

            except Exception:

                self.drop_port(port)

                continue

            if not data:
                continue

            self.rx_buffer += data

            *lines, self.rx_buffer = self.rx_buffer.split(b"\n")

            # 緩衝區異常變大（一直沒有換行）就丟掉

            if len(self.rx_buffer) > 256:
                self.rx_buffer = b""

            now = time.monotonic()

            for line in lines:
                self.handle_line(line.strip(), now)

    def handle_line(self, line, now):

        if line == b"READY":

            if self.ready:

                # 運作中又收到 READY：Arduino 自己重開機了
                # （常見原因：吸塵馬達啟動時把電源拉低）。
                # 把吸塵器設回關閉，避免「一開就重開機」的無限循環。

                self.resets += 1

                self.desired.stop()
                self.desired.set_cleaner(False)

                print("Arduino restarted unexpectedly")

            else:

                print("Arduino ready")

            self.ready = True
            self.cleaner_sent = None

            return

        parts = line.split()

        if len(parts) != 5 or parts[0] != b"K":
            return

        try:

            seq = int(parts[1])

            applied = {
                "dir": parts[2].decode("ascii"),
                "speed": int(parts[3]),
                "cleaner": parts[4] == b"1"
            }

        except (ValueError, UnicodeDecodeError):

            return

        self.applied = applied
        self.last_ack = now

        with self.stats_lock:
            sent = self.sent_at.pop(seq, None)

        if sent is not None:

            sample = (now - sent) * 1000.0

            if self.latency_ms is None:
                self.latency_ms = sample
            else:
                self.latency_ms = 0.8 * self.latency_ms + 0.2 * sample

        self.ack_count += 1

        elapsed = now - self.ack_window_start

        if elapsed >= 1.0:

            self.ack_hz = round(self.ack_count / elapsed)
            self.ack_count = 0
            self.ack_window_start = now

    # --------------------------------------
    # 給網頁的狀態
    # --------------------------------------

    def status(self):

        if self.port is None:

            state = "offline"       # 序列埠打不開

        elif time.monotonic() - self.last_ack < 1.0:

            state = "ok"            # 有持續收到 Arduino 回覆

        else:

            state = "silent"        # 序列埠有開，但 Arduino 沒回應

        ok = state == "ok"

        latency = self.latency_ms

        return {
            "arduino": state,
            "applied": self.applied if ok else None,
            "latency_ms": round(latency, 1) if ok and latency is not None else None,
            "ack_hz": self.ack_hz if ok else 0,
            "resets": self.resets
        }

    def shutdown(self):

        self.running = False

        self.sender.join(timeout=1)

        port = self.port

        if port is None:
            return

        try:

            port.write(b"S 0\nC 0\n")
            port.flush()

        except Exception:
            pass

        self.drop_port(port)


# ==========================================
# VIDEO MONITOR
# 每秒問一次影像 process 的狀態，只用來顯示 FPS。
# 影像 process 沒回應也只是這條執行緒等 0.5 秒，不影響控制。
# ==========================================

class VideoMonitor(threading.Thread):

    def __init__(self):

        super().__init__(daemon=True)

        self.online = False
        self.fps = None

    def run(self):

        while True:

            try:

                with urllib.request.urlopen(
                    VIDEO_STATE_URL, timeout=0.5
                ) as response:

                    data = json.load(response)

                source = data.get("result", {}).get("source", {})

                self.online = bool(source.get("online"))
                self.fps = source.get("captured_fps")

            except Exception:

                self.online = False
                self.fps = None

            time.sleep(1.0)

    def status(self):

        return {
            "online": self.online,
            "fps": self.fps
        }


# ==========================================
# WEB APP
# ==========================================

app = Flask(__name__)

sock = Sock(app)

desired = DesiredState()

link = ArduinoLink(desired)

video = VideoMonitor()

client_ids = itertools.count(1)


@app.route("/")

def index():

    return render_template("index.html", video_port=VIDEO_PORT)


def build_status():

    status = link.status()

    status["type"] = "status"
    status["video"] = video.status()

    return status


def handle_message(ws, client, message):

    try:

        data = json.loads(message)

    except (TypeError, ValueError):

        return

    if not isinstance(data, dict):
        return

    kind = data.get("type")

    if kind == "drive":

        direction = data.get("dir")

        try:

            speed = int(data.get("speed", 0))

        except (TypeError, ValueError):

            return

        if direction not in VALID_DIRECTIONS:
            return

        speed = max(0, min(255, speed))

        if direction == "S":
            speed = 0

        desired.set_drive(direction, speed, client)

    elif kind == "cleaner":

        desired.set_cleaner(bool(data.get("on")))

    elif kind == "ping":

        ws.send(json.dumps({
            "type": "pong",
            "t": data.get("t")
        }))


@sock.route("/ws")

def control_socket(ws):

    client = next(client_ids)

    last_push = 0.0

    try:

        while True:

            # 有訊息立刻處理；沒訊息最多等 0.05 秒再回來推狀態

            message = ws.receive(timeout=0.05)

            if message is not None:
                handle_message(ws, client, message)

            now = time.monotonic()

            if now - last_push >= STATUS_PUSH_INTERVAL:

                last_push = now

                ws.send(json.dumps(build_status()))

    except ConnectionClosed:

        pass

    finally:

        desired.release(client)


# ==========================================
# MAIN
# ==========================================

if __name__ == "__main__":

    print("Starting control server (video runs in a separate process)")

    link.start()

    video.start()

    try:

        app.run(
            host="0.0.0.0",
            port=5000,
            threaded=True,
            debug=False
        )

    finally:

        link.shutdown()
