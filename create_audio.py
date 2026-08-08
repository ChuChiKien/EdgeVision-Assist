# create_audio.py — Chay 1 lan de tao file PCM cho server.py
# Yeu cau: gtts, ffmpeg cai dat tai C:\ffmpeg\bin\ffmpeg.exe
from gtts import gTTS
import subprocess
import os

from dotenv import load_dotenv
load_dotenv()

WARNINGS = {
    "front_near": "Canh bao! Vat can phia truoc, rat gan!",
    "front_mid":  "Chu y! Vat can phia truoc.",
    "left_near":  "Canh bao! Vat can ben trai!",
    "left_mid":   "Chu y! Vat can ben trai.",
    "right_near": "Canh bao! Vat can ben phai!",
    "right_mid":  "Chu y! Vat can ben phai.",
}

os.makedirs("audio", exist_ok=True)
ffmpeg = os.getenv("FFMPEG_PATH", r"C:\ffmpeg\bin\ffmpeg.exe")

for key, text in WARNINGS.items():
    mp3 = f"audio/{key}.mp3"
    pcm = f"audio/{key}.pcm"
    gTTS(text=text, lang="vi").save(mp3)
    result = subprocess.run(
        [ffmpeg, "-y", "-i", mp3, "-ar", "16000", "-ac", "1", "-f", "s16le", pcm],
        capture_output=True
    )
    if result.returncode == 0:
        print(f"[OK] {key}.pcm ({os.path.getsize(pcm):,} bytes)")
    else:
        print(f"[LOI] {key}:", result.stderr.decode())

print("\nXong! Kiem tra thu muc audio/")