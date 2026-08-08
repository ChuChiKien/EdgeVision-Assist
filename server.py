"""
server.py — FastAPI + YOLOv8 + WebSocket
Kien truc: Frame Dropping + Background YOLO + Background Audio

Pipeline:
  [ESP32] --JPEG--> [Receiver] --> latest_frame (drop old)
                                        |
                                  [YOLO Processor] (background task)
                                        |
                                  [Viewer] + [Audio Sender] (background)
"""
import asyncio
import concurrent.futures
import time
import struct
import os

from dotenv import load_dotenv
load_dotenv()

import cv2
import numpy as np
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import HTMLResponse, StreamingResponse
import uvicorn
from ultralytics import YOLO

app = FastAPI()

# YOLO Model
print("[YOLO] Dang load model...")
model = YOLO("yolov8n.pt")
print("[YOLO] Load xong!")

# Thread pool — 1 worker duy nhat cho YOLO (tranh tranh chap GPU/CPU)
yolo_executor = concurrent.futures.ThreadPoolExecutor(max_workers=1)

# Obstacle Classes — chi canh bao vat can nguy hiem
OBSTACLE_CLASSES = {
    0: "nguoi",      1: "xe dap",     2: "o to",       3: "xe may",
    5: "xe buyt",    7: "xe tai",     9: "den giao thong",
    10: "bien bao",  13: "ghe dai",   15: "meo",       16: "cho",
    24: "ba lo",     25: "o (du)",    28: "vali",       39: "chai",
    56: "ghe",       57: "sofa",      58: "cay",        60: "ban",
    62: "tivi",      63: "laptop",
}

# Vietnamese Audio Warnings — PCM 16kHz mono 16bit
WARNINGS_TEXT = {
    "front_near": "Canh bao! Vat can phia truoc, rat gan!",
    "front_mid":  "Chu y! Vat can phia truoc.",
    "left_near":  "Canh bao! Vat can ben trai, rat gan!",
    "left_mid":   "Chu y! Vat can ben trai.",
    "right_near": "Canh bao! Vat can ben phai, rat gan!",
    "right_mid":  "Chu y! Vat can ben phai.",
}

AUDIO_CACHE = {}


def preload_audio():
    """Load tat ca file PCM vao RAM."""
    print("[AUDIO] Dang load audio files...")
    for key in WARNINGS_TEXT:
        pcm_path = f"audio/{key}.pcm"
        if os.path.exists(pcm_path):
            with open(pcm_path, "rb") as f:
                AUDIO_CACHE[key] = f.read()
            print(f"  [OK] {key}: {len(AUDIO_CACHE[key]):,} bytes")
        else:
            print(f"  [THIEU] {key}: thieu file! Chay create_audio.py truoc.")
    print(f"[AUDIO] Load xong! ({len(AUDIO_CACHE)}/{len(WARNINGS_TEXT)} files)")


# Global State
viewer_ws = None                 # Browser viewer WebSocket
warning_queue: asyncio.Queue = None  # SSE push

# Frame dropping — chi giu frame moi nhat
latest_frame_jpeg = None         # Raw JPEG bytes tu ESP32

# Audio send lock — tranh gui audio chong cheo
audio_lock = asyncio.Lock()
audio_sending = False            # Flag cho UI biet dang gui audio

# Cau hinh lat anh camera
FLIP_HORIZONTAL = True   # True neu bi nguoc Trai / Phai
FLIP_VERTICAL = False    # True neu camera bi nguoc dau (Tren / Duoi)

# Warning cooldown
WARN_COOLDOWN = 5.0             # giay

# Stats
stats = {
    "frames_received": 0,
    "frames_processed": 0,
    "frames_dropped": 0,
    "warnings_sent": 0,
    "yolo_ms": 0,
}


# ========================================
# YOLO Analysis — chay trong thread pool
# ========================================
def analyze_frame(frame: np.ndarray):
    """Phan tich frame voi YOLO. Chay trong ThreadPoolExecutor.

    Dung imgsz=320 tren CPU de giam inference time tu ~300ms xuong ~80ms.
    YOLO se tu resize va tra bbox o toa do goc.
    """
    h, w = frame.shape[:2]

    t0 = time.time()
    results = model(frame, verbose=False, conf=0.45, imgsz=320)[0]
    yolo_time = (time.time() - t0) * 1000
    stats["yolo_ms"] = int(yolo_time)

    closest_key = None
    max_ratio = 0.0
    detected_count = 0

    for box in results.boxes:
        cls_id = int(box.cls[0])

        if cls_id not in OBSTACLE_CLASSES:
            continue

        x1, y1, x2, y2 = map(int, box.xyxy[0].tolist())
        conf = float(box.conf[0])
        cx = (x1 + x2) / 2
        area_ratio = ((x2 - x1) * (y2 - y1)) / (w * h)

        if area_ratio < 0.04:
            continue

        detected_count += 1

        color = (0, 0, 255) if area_ratio > 0.15 else (0, 165, 255)
        cv2.rectangle(frame, (x1, y1), (x2, y2), color, 2)
        label = OBSTACLE_CLASSES.get(cls_id, results.names[cls_id])
        cv2.putText(frame, f"{label} {conf:.2f}", (x1, max(y1 - 8, 10)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.55, color, 2)

        if area_ratio > max_ratio:
            max_ratio = area_ratio
            pos = "left" if cx < w * 0.35 else ("right" if cx > w * 0.65 else "front")
            level = "near" if area_ratio > 0.15 else "mid"
            key = f"{pos}_{level}"
            if key in WARNINGS_TEXT:
                closest_key = key

    if closest_key:
        status_text = WARNINGS_TEXT[closest_key]
        color_s = (0, 0, 255) if "near" in closest_key else (0, 165, 255)
    else:
        status_text = "OK - Duong thong thoang"
        color_s = (0, 255, 0)

    cv2.putText(frame, status_text, (10, 25),
                cv2.FONT_HERSHEY_SIMPLEX, 0.55, color_s, 2)
    cv2.putText(frame, f"YOLO: {int(yolo_time)}ms | Obj: {detected_count}",
                (10, h - 10), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (200, 200, 200), 1)

    return closest_key, frame


# ========================================
# Background: Audio Sender
# ========================================
audio_stream_queue = asyncio.Queue()

def make_wav_header(sample_rate=16000, channels=1, bits_per_sample=16) -> bytes:
    data_size = 0x7FFFFFF0
    riff_size = 36 + data_size
    byte_rate = sample_rate * channels * (bits_per_sample // 8)
    block_align = channels * (bits_per_sample // 8)
    return struct.pack(
        "<4sI4s4sIHHIIHH4sI",
        b"RIFF", riff_size, b"WAVE",
        b"fmt ", 16,
        1, channels, sample_rate, byte_rate, block_align, bits_per_sample,
        b"data", data_size
    )

async def send_audio_bg(warning_key: str):
    """Day du lieu PCM cua canh bao vao queue de stream qua /stream.wav."""
    global audio_sending

    if audio_lock.locked():
        print(f"[AUDIO] Bo qua {warning_key} — dang gui audio truoc do")
        return

    async with audio_lock:
        audio_sending = True
        try:
            pcm = AUDIO_CACHE[warning_key]
            await audio_stream_queue.put(pcm)

            stats["warnings_sent"] += 1
            print(f"[AUDIO] Da day {warning_key} vao hang doi stream ({len(pcm):,} bytes)")

            # Khoa lock trong khoang thoi gian file chay de tranh bi de tieng
            # File 16kHz mono 16bit -> byte_rate = 16000 * 2 = 32000 B/s
            play_time = len(pcm) / 32000.0
            await asyncio.sleep(play_time + 0.3)
        except Exception as e:
            print(f"[AUDIO] Loi gui: {e}")
        finally:
            audio_sending = False


# ========================================
# Background: YOLO Processor
# ========================================
async def yolo_processor(esp32_ws: WebSocket):
    """Background task: lay frame moi nhat, chay YOLO, gui ket qua.

    Tu dong bo qua frames cu — chi xu ly frame moi nhat.
    Khong bao gio block frame reception.
    """
    global latest_frame_jpeg

    last_warn_time = 0.0

    print("[YOLO] Background processor started")

    while True:
        if latest_frame_jpeg is None:
            await asyncio.sleep(0.02)
            continue

        jpeg_data = latest_frame_jpeg
        latest_frame_jpeg = None

        try:
            arr = np.frombuffer(jpeg_data, np.uint8)
            frame = cv2.imdecode(arr, cv2.IMREAD_COLOR)
            if frame is None:
                continue

            if FLIP_HORIZONTAL and FLIP_VERTICAL:
                frame = cv2.flip(frame, -1)
            elif FLIP_HORIZONTAL:
                frame = cv2.flip(frame, 1)
            elif FLIP_VERTICAL:
                frame = cv2.flip(frame, 0)
        except Exception:
            continue

        try:
            warning, annotated = await asyncio.to_thread(analyze_frame, frame.copy())
        except Exception as e:
            print(f"[YOLO] Error: {e}")
            continue

        stats["frames_processed"] += 1

        if viewer_ws:
            try:
                _, jpeg_out = cv2.imencode(
                    ".jpg", annotated, [cv2.IMWRITE_JPEG_QUALITY, 65]
                )
                await viewer_ws.send_bytes(jpeg_out.tobytes())
            except Exception:
                pass

        now = time.time()
        if warning:
            if (now - last_warn_time) > WARN_COOLDOWN:
                print(f"[CANH BAO] {warning} -> {WARNINGS_TEXT[warning]}")
                last_warn_time = now

                if warning_queue:
                    try:
                        warning_queue.put_nowait(warning)
                    except asyncio.QueueFull:
                        pass

                asyncio.create_task(send_audio_bg(warning))

        del frame, annotated


# ========================================
# WebSocket: ESP32 Camera — CHI nhan frame
# ========================================
@app.websocket("/ws/camera")
async def camera_ws(ws: WebSocket):
    global latest_frame_jpeg
    await ws.accept()
    print("[WS] ESP32 da ket noi")

    processor_task = asyncio.create_task(yolo_processor(ws))

    try:
        while True:
            data = await ws.receive_bytes()
            stats["frames_received"] += 1

            if latest_frame_jpeg is not None:
                stats["frames_dropped"] += 1
            latest_frame_jpeg = data

    except WebSocketDisconnect:
        print("[WS] ESP32 ngat ket noi")
    except Exception as e:
        print(f"[WS] Loi: {e}")
    finally:
        processor_task.cancel()
        try:
            await processor_task
        except asyncio.CancelledError:
            pass
        latest_frame_jpeg = None
        print("[WS] Cleanup done")


# ========================================
# WebSocket: Viewer (trinh duyet)
# ========================================
@app.websocket("/ws/viewer")
async def viewer_ws_handler(ws: WebSocket):
    global viewer_ws
    await ws.accept()
    viewer_ws = ws
    print("[VIEWER] Trinh duyet da ket noi")
    try:
        while True:
            await ws.receive_text()
    except WebSocketDisconnect:
        viewer_ws = None
        print("[VIEWER] Trinh duyet ngat ket noi")


# ========================================
# API: Stats endpoint
# ========================================
@app.get("/api/stats")
async def get_stats():
    return {
        **stats,
        "audio_sending": audio_sending,
        "audio_cached": len(AUDIO_CACHE),
    }


# ========================================
# Web UI
# ========================================
@app.get("/")
async def index():
    return HTMLResponse("""<!DOCTYPE html>
<html lang="vi">
<head>
<meta charset="utf-8"/>
<meta name="viewport" content="width=device-width,initial-scale=1"/>
<title>Ho tro Nhan dien Vat can — ESP32</title>
<style>
  @import url('https://fonts.googleapis.com/css2?family=Inter:wght@400;500;600;700&display=swap');
  *{box-sizing:border-box;margin:0;padding:0}
  body{
    background:linear-gradient(135deg,#0a0e17 0%,#111927 50%,#0d1420 100%);
    color:#e2e8f0;font-family:'Inter',system-ui,sans-serif;
    min-height:100vh;padding:16px;
  }
  .header{
    display:flex;align-items:center;justify-content:space-between;
    padding:12px 20px;
    background:rgba(17,25,39,0.8);border:1px solid rgba(99,179,237,0.15);
    border-radius:16px;margin-bottom:16px;backdrop-filter:blur(12px);
  }
  .header h1{
    font-size:1.2rem;font-weight:700;
    background:linear-gradient(135deg,#63b3ed,#4fd1c5);
    -webkit-background-clip:text;-webkit-text-fill-color:transparent;
  }
  .badges{display:flex;gap:8px;flex-wrap:wrap}
  .badge{
    font-size:.75rem;padding:4px 10px;border-radius:999px;
    border:1px solid rgba(99,179,237,0.3);color:#94a3b8;
    background:rgba(15,23,42,0.6);font-weight:500;
    transition:all .3s ease;
  }
  .badge.ok{color:#4ade80;border-color:rgba(74,222,128,0.4)}
  .badge.err{color:#f87171;border-color:rgba(248,113,113,0.4)}

  .main{display:grid;grid-template-columns:1fr 340px;gap:16px;height:calc(100vh - 100px)}

  .video-panel{
    position:relative;background:#0a1017;
    border:1px solid rgba(99,179,237,0.12);border-radius:16px;
    overflow:hidden;display:flex;align-items:center;justify-content:center;
  }
  #frame{max-width:100%;max-height:100%;border-radius:8px;object-fit:contain}
  .status-overlay{
    position:absolute;top:12px;left:12px;right:12px;
    display:flex;justify-content:space-between;z-index:10;
  }
  #status{
    padding:8px 16px;border-radius:12px;font-size:.85rem;font-weight:600;
    backdrop-filter:blur(8px);transition:all .3s ease;max-width:70%;
  }
  .s-ok{background:rgba(22,101,52,0.8);color:#4ade80;border:1px solid rgba(74,222,128,0.3)}
  .s-warn{background:rgba(154,52,18,0.8);color:#fb923c;border:1px solid rgba(251,146,60,0.3)}
  .s-danger{
    background:rgba(153,27,27,0.8);color:#f87171;border:1px solid rgba(248,113,113,0.3);
    animation:pulse 1s ease-in-out infinite;
  }
  @keyframes pulse{
    0%,100%{box-shadow:0 0 0 0 rgba(248,113,113,0.4)}
    50%{box-shadow:0 0 20px 4px rgba(248,113,113,0.2)}
  }

  .sidebar{display:flex;flex-direction:column;gap:12px}
  .card{
    background:rgba(17,25,39,0.7);border:1px solid rgba(99,179,237,0.1);
    border-radius:14px;padding:14px;backdrop-filter:blur(8px);
  }
  .card h3{
    font-size:.78rem;color:#94a3b8;text-transform:uppercase;
    letter-spacing:.05em;margin-bottom:10px;font-weight:600;
  }
  .info-grid{display:grid;grid-template-columns:1fr 1fr;gap:8px}
  .info-item{
    background:rgba(15,23,42,0.5);padding:8px 10px;border-radius:8px;
    border:1px solid rgba(51,65,85,0.3);
  }
  .info-item .label{font-size:.68rem;color:#64748b}
  .info-item .value{font-size:.95rem;font-weight:600;margin-top:2px}

  .log-panel{flex:1;min-height:0;display:flex;flex-direction:column}
  #log{
    flex:1;overflow-y:auto;font-size:.78rem;
    font-family:'Cascadia Code','Fira Code',monospace;
    padding:8px;background:rgba(15,23,42,0.4);border-radius:8px;
    border:1px solid rgba(51,65,85,0.2);
  }
  .le{padding:4px 8px;margin-bottom:4px;border-radius:6px;border-left:3px solid;animation:slideIn .3s ease}
  .le-near{border-color:#f87171;background:rgba(153,27,27,0.2)}
  .le-mid{border-color:#fb923c;background:rgba(154,52,18,0.15)}
  .le-ok{border-color:#4ade80;background:rgba(22,101,52,0.15)}
  .le-time{color:#64748b;margin-right:6px}

  @keyframes slideIn{from{opacity:0;transform:translateX(-8px)}to{opacity:1;transform:translateX(0)}}
  #log::-webkit-scrollbar{width:6px}
  #log::-webkit-scrollbar-thumb{background:#334155;border-radius:3px}
  #log::-webkit-scrollbar-track{background:transparent}

  @media(max-width:900px){
    .main{grid-template-columns:1fr;height:auto}
    .sidebar{max-height:40vh}
  }
</style>
</head>
<body>
<div class="header">
  <h1>Ho tro Nhan dien Vat can</h1>
  <div class="badges">
    <span class="badge" id="espBadge">ESP32: Cho...</span>
    <span class="badge" id="fpsBadge">FPS: --</span>
    <span class="badge" id="yoloBadge">YOLO: --</span>
  </div>
</div>
<div class="main">
  <div class="video-panel">
    <div class="status-overlay">
      <div id="status" class="s-ok">Dang cho ket noi...</div>
    </div>
    <img id="frame" src="" alt="Camera"/>
  </div>
  <div class="sidebar">
    <div class="card">
      <h3>Ket noi ESP32</h3>
      <p style="font-size:.78rem;color:#94a3b8;margin-bottom:6px">WebSocket URL cho ESP32:</p>
      <code id="ws-url" style="font-size:.72rem;color:#63b3ed;word-break:break-all;background:rgba(15,23,42,0.6);padding:4px 8px;border-radius:6px;display:block"></code>
    </div>
    <div class="card">
      <h3>Thong tin he thong</h3>
      <div class="info-grid">
        <div class="info-item"><div class="label">Trang thai</div><div class="value" id="sysStatus">Cho...</div></div>
        <div class="info-item"><div class="label">Frames nhan</div><div class="value" id="fRecv">0</div></div>
        <div class="info-item"><div class="label">Frames xu ly</div><div class="value" id="fProc">0</div></div>
        <div class="info-item"><div class="label">Frames bo</div><div class="value" id="fDrop">0</div></div>
        <div class="info-item"><div class="label">Canh bao</div><div class="value" id="wCount">0</div></div>
        <div class="info-item"><div class="label">Audio</div><div class="value" id="aStatus">--</div></div>
      </div>
    </div>
    <div class="card log-panel">
      <h3>Lich su canh bao</h3>
      <div id="log"></div>
    </div>
  </div>
</div>
<script>
document.addEventListener('DOMContentLoaded', function() {
    const wsUrl = `ws://${location.hostname}:8081/ws/camera`;
    document.getElementById('ws-url').textContent = wsUrl;
});

const img=document.getElementById("frame"),
      stEl=document.getElementById("status"),
      logEl=document.getElementById("log"),
      espB=document.getElementById("espBadge"),
      fpsB=document.getElementById("fpsBadge"),
      yoloB=document.getElementById("yoloBadge"),
      fRecvEl=document.getElementById("fRecv"),
      fProcEl=document.getElementById("fProc"),
      fDropEl=document.getElementById("fDrop"),
      wcEl=document.getElementById("wCount"),
      ssEl=document.getElementById("sysStatus"),
      asEl=document.getElementById("aStatus");

let fc=0,wc=0,fpsBuf=[];

const WARN_VI={
  front_near:"Canh bao! Vat can phia truoc, rat gan!",
  front_mid:"Chu y! Vat can phia truoc.",
  left_near:"Canh bao! Vat can ben trai, rat gan!",
  left_mid:"Chu y! Vat can ben trai.",
  right_near:"Canh bao! Vat can ben phai, rat gan!",
  right_mid:"Chu y! Vat can ben phai.",
};

function addLog(msg,lvl){
  const t=new Date().toLocaleTimeString("vi-VN");
  const c=lvl==="near"?"le-near":lvl==="mid"?"le-mid":"le-ok";
  const d=document.createElement("div");
  d.className="le "+c;
  d.innerHTML='<span class="le-time">'+t+"</span>"+msg;
  logEl.insertBefore(d,logEl.firstChild);
  while(logEl.children.length>50)logEl.removeChild(logEl.lastChild);
}

function updFPS(){
  const n=Date.now();fpsBuf.push(n);
  while(fpsBuf.length>30)fpsBuf.shift();
  if(fpsBuf.length>1){
    const e=(fpsBuf[fpsBuf.length-1]-fpsBuf[0])/1000;
    const fps=((fpsBuf.length-1)/e).toFixed(1);
    fpsB.textContent="FPS: "+fps;
  }
}

const ws=new WebSocket("ws://"+location.host+"/ws/viewer");
ws.binaryType="arraybuffer";
ws.onopen=()=>{
  espB.textContent="Server: OK";espB.className="badge ok";
  ssEl.textContent="Online";addLog("Ket noi server OK","ok");
};
ws.onmessage=(e)=>{
  const b=new Blob([e.data],{type:"image/jpeg"});
  const u=URL.createObjectURL(b);
  const o=img.src;img.src=u;
  if(o&&o.startsWith("blob:"))URL.revokeObjectURL(o);
  fc++;updFPS();
};
ws.onclose=()=>{
  espB.textContent="Server: Mat ket noi";espB.className="badge err";
  stEl.textContent="Mat ket noi";stEl.className="s-danger";
  ssEl.textContent="Offline";addLog("Mat ket noi — tai lai trang","near");
};

const sse=new EventSource("/events");
sse.onmessage=(e)=>{
  const k=e.data;if(k==="ping")return;
  const txt=WARN_VI[k]||k;
  wc++;wcEl.textContent=wc;
  asEl.textContent="Dang phat";
  setTimeout(()=>{asEl.textContent="San sang"},3000);

  if(k.includes("near")){
    stEl.textContent="[!] "+txt;stEl.className="s-danger";
    addLog("[!] "+txt,"near");
  }else if(k.includes("mid")){
    stEl.textContent="[!] "+txt;stEl.className="s-warn";
    addLog("[!] "+txt,"mid");
  }
  clearTimeout(window._st);
  window._st=setTimeout(()=>{
    stEl.textContent="Duong thong thoang";stEl.className="s-ok";
  },4000);
};

setInterval(async()=>{
  try{
    const r=await fetch("/api/stats");
    const d=await r.json();
    fRecvEl.textContent=d.frames_received;
    fProcEl.textContent=d.frames_processed;
    fDropEl.textContent=d.frames_dropped;
    wcEl.textContent=d.warnings_sent;
    yoloB.textContent="YOLO: "+d.yolo_ms+"ms";
    if(d.audio_sending){asEl.textContent="Dang phat";}
  }catch(e){}
},2000);
</script>
</body>
</html>""")


# ========================================
# WAV Stream — truyen file am thanh truc tiep xuong ESP32
# ========================================
@app.get("/stream.wav")
async def stream_wav():
    while not audio_stream_queue.empty():
        try:
            audio_stream_queue.get_nowait()
        except asyncio.QueueEmpty:
            break

    async def generate_audio():
        yield make_wav_header(16000, 1, 16)
        while True:
            pcm_chunk = await audio_stream_queue.get()
            yield pcm_chunk

    headers = {
        "Content-Length": "2147483668",
        "Connection": "keep-alive"
    }
    return StreamingResponse(generate_audio(), media_type="audio/wav", headers=headers)


# ========================================
# SSE — push canh bao realtime len Web UI
# ========================================
@app.get("/events")
async def events():
    async def generate():
        while True:
            try:
                msg = await asyncio.wait_for(warning_queue.get(), timeout=30)
                yield f"data: {msg}\n\n"
            except asyncio.TimeoutError:
                yield f"data: ping\n\n"
    return StreamingResponse(generate(), media_type="text/event-stream")


# ========================================
# Startup
# ========================================
@app.on_event("startup")
async def startup():
    global warning_queue
    warning_queue = asyncio.Queue()
    preload_audio()
    print(f"\n{'='*55}")
    print(f"  Server — Frame Dropping Architecture")
    print(f"  ESP32  -> ws://<IP>:8081/ws/camera")
    print(f"  Web UI -> http://localhost:8081")
    print(f"  Stats  -> http://localhost:8081/api/stats")
    print(f"{'='*55}\n")


if __name__ == "__main__":
    uvicorn.run(app, host="0.0.0.0", port=int(os.getenv("SERVER_PORT", "8081")))