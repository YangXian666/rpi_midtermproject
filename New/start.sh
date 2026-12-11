#!/usr/bin/env bash
#
# 啟動兩個互相獨立的 process：
#
#   1. 影像：ustreamer（C 寫的多執行緒串流程式），固定在 CPU 核心 2、3
#   2. 控制：control_server.py（WebSocket + Arduino 序列埠），固定在 CPU 核心 0、1
#
# 兩邊不共用任何 CPU 核心，影像再忙也搶不到控制用的核心。
# 其中一個結束、或按 Ctrl+C 時，另一個也會一起關掉。
#
# 第一次使用前先安裝：
#   sudo apt install ustreamer
#   venv/bin/pip install flask-sock     （沒有用 venv 的話：pip install flask-sock）
#
# 執行：
#   chmod +x start.sh
#   ./start.sh
#
# 網頁：http://<樹莓派 IP>:5000

cd "$(dirname "$0")" || exit 1


# ==========================================
# Python：資料夾裡有 venv 就用 venv 的，沒有才用系統的
# ==========================================

if [ -x venv/bin/python ]; then
    PYTHON=venv/bin/python
else
    PYTHON=python3
fi

if [ ! -f control_server.py ]; then

    echo "找不到 control_server.py，請把它放到和 start.sh 同一個資料夾：$(pwd)"

    exit 1

fi

if ! "$PYTHON" -c "import flask, flask_sock, serial" 2>/dev/null; then

    echo "$PYTHON 缺少套件，請先執行："
    echo "  $PYTHON -m pip install flask flask-sock pyserial"

    exit 1

fi


# ==========================================
# 影像設定
# ==========================================

VIDEO_DEVICE=/dev/video0
VIDEO_RESOLUTION=640x480
VIDEO_FPS=30
VIDEO_PORT=8080

# HW        : 直接轉送 webcam 內建晶片壓好的 MJPEG，樹莓派完全不用解碼或編碼
#             （最快、最省 CPU；一般 USB webcam 都支援）
# M2M-IMAGE : webcam 只支援 YUYV 時改用這個，由樹莓派 4 的 GPU 做 JPEG 編碼
# CPU       : 純軟體編碼（最慢，只在上面兩種都不能用時才用）

VIDEO_ENCODER=HW


# ==========================================
# 檢查
# ==========================================

if ! command -v ustreamer >/dev/null; then

    echo "找不到 ustreamer，請先執行：sudo apt install ustreamer"

    exit 1

fi

if [ "$VIDEO_ENCODER" = "HW" ]; then

    # 新版 ustreamer 的格式名稱是 MJPEG，舊版是 JPEG

    if ustreamer --help 2>&1 | grep -q "MJPEG, JPEG"; then
        VIDEO_FORMAT=MJPEG
    else
        VIDEO_FORMAT=JPEG
    fi

else

    VIDEO_FORMAT=YUYV

fi


# 樹莓派 4 有 4 個核心：影像用 2、3，控制用 0、1。
# 核心數不足 4 個的機器就不指定，交給系統排程。

if [ "$(nproc)" -ge 4 ]; then
    VIDEO_CPUS="taskset -c 2,3"
    CONTROL_CPUS="taskset -c 0,1"
else
    VIDEO_CPUS=""
    CONTROL_CPUS=""
fi


# ==========================================
# 結束時把兩個 process 都關掉
# ==========================================

cleanup() {

    kill "$VIDEO_PID" "$CONTROL_PID" 2>/dev/null

    wait 2>/dev/null

}

trap cleanup EXIT
trap 'exit 0' INT TERM


# ==========================================
# Process 1：影像（核心 2、3）
# ==========================================

$VIDEO_CPUS ustreamer \
    --device="$VIDEO_DEVICE" \
    --format="$VIDEO_FORMAT" \
    --encoder="$VIDEO_ENCODER" \
    --resolution="$VIDEO_RESOLUTION" \
    --desired-fps="$VIDEO_FPS" \
    --host=0.0.0.0 \
    --port="$VIDEO_PORT" \
    --tcp-nodelay &

VIDEO_PID=$!


# ==========================================
# Process 2：控制（核心 0、1）
# ==========================================

VIDEO_PORT="$VIDEO_PORT" $CONTROL_CPUS "$PYTHON" control_server.py &

CONTROL_PID=$!


# 任何一個 process 結束就整個收掉

wait -n
