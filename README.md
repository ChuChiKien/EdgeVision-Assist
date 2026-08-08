# EdgeVision-Assist 🤖👓

A wearable smart camera and audio warning system designed to help visually impaired individuals (Low Vision) safely detect and avoid high-level obstacles (chest/head level) that traditional white canes cannot reach.

---



---

## 🛠️ Technologies & Libraries Used

### Hardware Components
* **Microcontroller:** ESP32-S3 (Dual-core, Wi-Fi enabled)
* **Camera Module:** OV5640 (DVP 8-bit parallel interface)
* **Audio Output:** MAX98357A I2S Class D Amplifier & Speaker

### Software & Backend
* **Firmware:** C/C++ (Arduino Core / ESP-IDF), `ArduinoWebsockets`, FreeRTOS (Multi-tasking)
* **Server Framework:** Python 3, FastAPI, Uvicorn, WebSockets
* **Computer Vision / AI:** Ultralytics YOLOv8, OpenCV, NumPy
* **Audio Generation:** gTTS (Google Text-to-Speech), FFmpeg

---

## 🏗️ System Architecture & Workflow

The current system operates on a **Distributed Client-Server Architecture** to offload heavy AI computations to a local PC over Wi-Fi.

**Step-by-Step Data Flow:**
1. **Capture:** The ESP32-S3 captures images via the OV5640 camera, compresses them into JPEG format, and pushes them into an internal FreeRTOS queue.
2. **Video Streaming:** A dedicated core on the ESP32 streams the binary JPEG frames to the PC server via a low-latency WebSocket connection (`/ws/camera`).
3. **AI Inference:** The FastAPI server receives the frames. To prevent latency buildup, it actively drops old frames and only runs YOLOv8 object detection on the most recent frame.
4. **Analysis:** The AI detects obstacles and calculates their bounding box area to estimate distance (Near/Mid) and position (Left/Right/Front).
5. **Audio Feedback:** Based on the threat level, the server streams pre-generated Vietnamese voice warnings (WAV PCM) back to the ESP32 via HTTP chunking (`/stream.wav`).
6. **Playback:** The ESP32 decodes the audio stream and plays it directly to the MAX98357A amplifier using the I2S protocol.

---

## 🚀 Installation & Usage

### 1. Python Server Setup
1. Clone this repository to your local machine.
2. Install Python dependencies:
   ```bash
   pip install -r requirements.txt
   ```
3. Install **FFmpeg** and ensure it is added to your system `PATH` (or define `FFMPEG_PATH` in `.env`).
4. Generate the audio warning files (Run this once):
   ```bash
   python create_audio.py
   ```
5. Start the FastAPI server:
   ```bash
   # On Windows, you can simply double click start_server.bat
   python server.py
   ```

### 2. ESP32-S3 Firmware Setup
1. Copy `firmware/config.h.example` and rename it to `firmware/config.h`.
2. Edit `firmware/config.h` with your Wi-Fi credentials and the IP address of your PC running the Python server.
3. Open `firmware/esp32s3_n16r8/esp32s3_cam.ino` in the Arduino IDE.
4. Install the `ArduinoWebsockets` library via Library Manager.
5. Compile and upload the code to your ESP32-S3 board.

*(Once powered on, the ESP32 will automatically connect to your Wi-Fi and start streaming. You can open `http://<YOUR_SERVER_IP>:8081` in a browser to view the real-time YOLO tracking).*

---

## 🚧 Current Limitations & Future Roadmap (Graduation Thesis)

### Current Limitations (Project III Phase)
* **Network Dependency:** The system heavily relies on a PC Server and Wi-Fi infrastructure. High network jitter can delay life-saving audio warnings.
* **Power & Thermal:** Handling Wi-Fi transmission, camera interfacing, and I2S audio simultaneously causes the ESP32-S3 to generate significant heat.
* **Depth Estimation:** A single monocular camera (OV5640) can only guess distances based on 2D bounding boxes, which is not highly accurate.

### Future Upgrade: 100% Edge AI (Graduation Thesis Direction)
To make this product truly wearable and practical, the next phase will completely eliminate the PC Server and Wi-Fi dependency:
1. **TinyML (FOMO):** Transitioning from YOLOv8 to the **FOMO (Faster Objects, More Objects)** architecture. By predicting only object centroids instead of bounding boxes, the model's RAM footprint will drop below 250KB, allowing it to run natively on the ESP32-S3 via INT8 quantization.
2. **Sensor Fusion:** Integrating a **VL53L1X ToF (Time of Flight)** laser sensor. The camera will answer "What is the object?", while the ToF sensor will answer "Exactly how many millimeters away is it?", solving the depth estimation issue even in low-light conditions.
3. **Firmware Overhaul:** Moving completely to ESP-IDF and FreeRTOS to implement deterministic sensor fusion algorithms and direct PWM haptic feedback (vibration motors).
