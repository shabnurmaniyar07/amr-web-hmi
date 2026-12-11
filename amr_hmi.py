from flask import Flask, render_template_string, jsonify, request, redirect, url_for, session
from functools import wraps
from pyModbusTCP.client import ModbusClient
import struct
import time
import threading
import math
import socket
import json
import os

# Set these as environment variables before running; never commit real credentials
LOGIN_USER = os.environ.get("AMR_HMI_USER", "admin")
LOGIN_PASS = os.environ.get("AMR_HMI_PASS", "change-me")
SESSION_TIMEOUT = 300

# ================= ROBOT CONFIG =================
ROBOT_IP = os.environ.get("AMR_ROBOT_IP", "192.168.1.50")
MODBUS_PORT = 502
TCP_STATUS_PORT = 19204  # SEER TCP Status API

# ===== HOLDING REGISTERS (0-based) =====
REG_VX = 4
REG_VY = 6
REG_W = 8
REG_STOP = 2
REG_MODE = 27
REG_SRC = 55

# ===== INPUT REGISTERS (0-based) =====
IR_X = 0
IR_Y = 2
IR_YAW = 4

IR_BATT = 12
IR_BATT_T = 14
IR_BATT_V = 16  # kept, not displayed

IR_VX = 50
IR_VY = 52
IR_W = 54

IR_FATAL = 30
IR_ERROR = 31
IR_WARN = 32

IR_BLOCK_R = 43
IR_BLOCK_X = 46
IR_BLOCK_Y = 48

IR_MILEAGE = 26
IR_RUNTIME = 28

# ===== DISCRETE INPUT =====
DI_BLOCKED = 1

# ===== SPEED SETTINGS =====
VX_SPEED = 0.08
VY_SPEED = 0.08
W_SPEED = 0.25
REFRESH = 0.15

# ================= MODBUS CLIENT =================
client = ModbusClient(
    host=ROBOT_IP,
    port=MODBUS_PORT,
    auto_open=True,
    timeout=3
)

motion_lock = threading.Lock()
modbus_lock = threading.Lock()

# ================= TCP MOTOR ANGLES =================
motor_angles_deg = [0.0, 0.0]

# ================= ERROR DECODING =================
def decode_error(code):
    if code == 0:
        return "No Error"
    if 1000 <= code < 2000:
        return "Motion / Drive System Error"
    if 2000 <= code < 3000:
        return "Localization / Mapping Error"
    if 3000 <= code < 4000:
        return "Navigation / Path Error"
    if 4000 <= code < 5000:
        return "Safety / Sensor Error"
    if 5000 <= code < 6000:
        return "Controller / System Error"
    return "Unknown / Internal Controller Error"

BLOCK_REASON_MAP = {
    0: "Ultrasonic",
    1: "Laser",
    2: "Fall",
    3: "Collision",
    4: "IR",
    5: "Lock",
    6: "Dynamic",
    7: "Virtual",
    8: "3D Camera",
    9: "Distance",
    10: "DI Ultrasound"
}

# ================= UTILS =================
def f2r(val):
    b = struct.pack('<f', val)
    return list(struct.unpack('<HH', b))

def r2f(regs):
    b = struct.pack('<HH', regs[0], regs[1])
    return struct.unpack('<f', b)[0]

def write_float(addr, val):
    with modbus_lock:
        client.write_multiple_registers(addr, f2r(val))

def read_float_input(addr):
    with modbus_lock:
        r = client.read_input_registers(addr, 2)
    return r2f(r) if r else 0.0

def read_reg(addr):
    with modbus_lock:
        r = client.read_input_registers(addr, 1)
    return r[0] if r else 0

def read_di(addr):
    with modbus_lock:
        r = client.read_discrete_inputs(addr, 1)
    return r[0] if r else 0

# ================= INIT ROBOT =================
with modbus_lock:
    client.write_single_register(REG_MODE, 0)
    client.write_single_register(REG_SRC, 1)

time.sleep(0.2)

# ================= STATE =================
vx = vy = w = 0.0
enabled = False
status = {}

error_log = []
ERROR_LOG_LIMIT = 50

def log_error(level, code, text):
    ts = time.strftime("%H:%M:%S")
    msg = f"[{ts}] {level}: ({code}) {text}"
    error_log.append(msg)
    if len(error_log) > ERROR_LOG_LIMIT:
        error_log.pop(0)

# ================= MOTION LOOP =================
def motion_loop():
    global vx, vy, w, enabled
    while True:
        try:
            with motion_lock:
                if enabled:
                    write_float(REG_VX, vx)
                    write_float(REG_VY, vy)
                    write_float(REG_W, w)
                else:
                    write_float(REG_VX, 0)
                    write_float(REG_VY, 0)
                    write_float(REG_W, 0)
        except Exception as e:
            log_error("SYS", -1, str(e))
            client.close()
            time.sleep(2)
            client.open()
        time.sleep(REFRESH)

# ================= TCP STATUS LOOP =================
def tcp_status_loop():
    global motor_angles_deg
    while True:
        try:
            s = socket.create_connection((ROBOT_IP, TCP_STATUS_PORT), timeout=2)
            req = bytes.fromhex("5A 01 00 01 00 00 00 00 03 ED 00 00 00 00 00 00")
            s.sendall(req)

            data = s.recv(2048)
            s.close()

            idx = data.find(b'{')
            if idx == -1:
                continue

            payload = json.loads(data[idx:].decode())
            angles = payload.get("steer_angles", [])

            if len(angles) >= 2:
                motor_angles_deg[0] = angles[0] * 57.295779513
                motor_angles_deg[1] = angles[1] * 57.295779513

        except Exception as e:
            log_error("TCP", -1, str(e))

        time.sleep(0.5)

# ================= STATUS + ERROR LOOP =================
def status_loop():
    global status
    last_fatal = last_error = last_warn = None

    while True:
        try:
            fatal = read_reg(IR_FATAL)
            error = read_reg(IR_ERROR)
            warn = read_reg(IR_WARN)

            blocked = read_di(DI_BLOCKED)
            block_reason = read_reg(IR_BLOCK_R)

            if fatal != last_fatal and fatal != 0:
                log_error("FATAL", fatal, decode_error(fatal))
                last_fatal = fatal

            if error != last_error and error != 0:
                log_error("ERROR", error, decode_error(error))
                last_error = error

            if warn != last_warn and warn != 0:
                log_error("WARN", warn, decode_error(warn))
                last_warn = warn

            if blocked:
                log_error(
                    "BLOCK",
                    block_reason,
                    BLOCK_REASON_MAP.get(block_reason, "Unknown Block Reason")
                )

            status = {
                "x": read_float_input(IR_X),
                "y": read_float_input(IR_Y),
                "yaw": read_float_input(IR_YAW) * 57.295779513,
                "battery": read_reg(IR_BATT),
                "motor1_angle": motor_angles_deg[0],
                "motor2_angle": motor_angles_deg[1],
                "vx": read_float_input(IR_VX),
                "vy": read_float_input(IR_VY),
                "w": read_float_input(IR_W),
                "blocked": blocked,
                "block_reason": BLOCK_REASON_MAP.get(block_reason, "None"),
                "fatal": fatal,
                "error": error,
                "warning": warn,
                "mileage": read_float_input(IR_MILEAGE),
                "runtime": read_float_input(IR_RUNTIME),
            }

        except Exception as e:
            log_error("SYS", -1, str(e))
            client.close()
            time.sleep(2)
            client.open()

        time.sleep(1)

# ================= THREADS =================
threading.Thread(target=motion_loop, daemon=True).start()
threading.Thread(target=status_loop, daemon=True).start()
threading.Thread(target=tcp_status_loop, daemon=True).start()

# ================= FLASK APP =================
app = Flask(__name__)
app.secret_key = os.environ.get("AMR_HMI_SECRET", os.urandom(24).hex())

@app.before_request
def auth_gate():
    if request.path == "/login":
        return
    if not session.get("logged_in"):
        session.clear()
        return redirect("/login")

    now = time.time()
    if now - session.get("last_activity", now) > SESSION_TIMEOUT:
        session.clear()
        return redirect("/login")

    session["last_activity"] = now

@app.after_request
def no_cache(resp):
    resp.headers["Cache-Control"] = "no-store"
    return resp

# ================= LOGIN =================
@app.route("/login", methods=["GET", "POST"])
def login():
    session.clear()
    error = ""

    if request.method == "POST":
        if (
            request.form["username"] == LOGIN_USER
            and request.form["password"] == LOGIN_PASS
        ):
            session["logged_in"] = True
            session["last_activity"] = time.time()
            return redirect("/")
        error = "❌ Wrong credentials"

    return render_template_string(
        """
        <body style="background:#020617;color:white;text-align:center">
        <h2>🔐 AMR Secure Login</h2>
        <form method="post">
          <input name="username" required><br><br>
          <input type="password" name="password" required><br><br>
          <button>Login</button>
        </form>
        <div style="color:red">{{error}}</div>
        </body>
        """,
        error=error,
    )

@app.route("/clear_errors", methods=["POST"])
def clear_errors():
    error_log.clear()
    return "CLEARED"

@app.route("/logout")
def logout():
    session.clear()
    return redirect("/login")

@app.route("/")
def gui():
    return render_template_string("""
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">
<title>AMR HMI</title>

<style>
body{
    margin:0;
    background:#0f172a;
    color:white;
    font-family:Arial;
}
/* Remove mobile tap highlight */
* {
    -webkit-tap-highlight-color: transparent;
}

/* Prevent button focus and selection */
button {
    outline: none;
    user-select: none;
    -webkit-user-select: none;
    -webkit-touch-callout: none;
}

/* Remove blue/grey pressed state */
button:focus,
button:active {
    outline: none !important;
    box-shadow: none !important;
}

/* Disable mobile "hold" menu */
body {
    -webkit-touch-callout: none;
}


/* ===== HEADER ===== */
.header{
    position:absolute;
    top:10px;
    left:50%;
    transform:translateX(-50%);
    font-size:22px;
    font-weight:bold;
}

/* ===== MAIN LAYOUT ===== */
.container{
    display:flex;
    height:100vh;
    padding:20px;
    padding-top:80px;
    box-sizing:border-box;
}

/* ===== LEFT CONTROL PANEL ===== */
.controls{
    flex:1;
    display:flex;
    flex-direction:column;
    align-items:center;
    justify-content:space-between;
}

/* ---- Direction pad (TOP) ---- */
.pad{
    display:grid;
    grid-template-columns:100px 100px 100px;
    gap:12px;
}

/* ---- Turn buttons (MIDDLE) ---- */
.turn-row{
    display:flex;
    gap:20px;
    margin-top:20px;
}

/* ---- Buttons ---- */
button{
    width:100px;
    height:100px;
    font-size:26px;
    border-radius:20px;
    border:none;
    color:white;
    cursor:pointer;
}

.move{ background:#2563eb; }
.turn{ background:#22c55e; }

/* ---- STOP (BOTTOM) ---- */
.stop{
    background:#dc2626;
    width:320px;
    height:70px;
    font-size:24px;
    margin-bottom:20px;
}

/* ===== RIGHT INFO PANEL ===== */
.info{
    flex:1;
    display:flex;
    flex-direction:column;
    gap:15px;
}

.panel{
    background:#020617;
    padding:15px;
    border-radius:12px;
}

.panel h3{
    margin-top:0;
    margin-bottom:10px;
}

pre{
    font-size:13px;
    white-space:pre-wrap;
    margin:0;
}

/* ===== ERROR PANEL ===== */
.error{
    border:2px solid #7f1d1d;
    color:#fca5a5;
    height:220px;
    overflow:auto;
}
</style>
</head>

<body>

<div class="header">🤖 AMR Control & Monitoring</div>

<div class="container">

<!-- ===== LEFT: CONTROLS ===== -->
<div class="controls">

<!-- ===== Direction Pad ===== -->
<div class="pad">
    <div></div>
    <button class="move" type="button"
        ontouchstart="start('fwd')"
        ontouchend="stop()"
        ontouchcancel="stop()"
        onmousedown="start('fwd')"
        onmouseup="stop()"
        onmouseleave="stop()">⬆</button>
    <div></div>

    <button class="move" type="button"
        ontouchstart="start('left')"
        ontouchend="stop()"
        ontouchcancel="stop()"
        onmousedown="start('left')"
        onmouseup="stop()"
        onmouseleave="stop()">⬅</button>
    <div></div>
    <button class="move" type="button"
        ontouchstart="start('right')"
        ontouchend="stop()"
        ontouchcancel="stop()"
        onmousedown="start('right')"
        onmouseup="stop()"
        onmouseleave="stop()">➡</button>

    <div></div>
    <button class="move" type="button"
        ontouchstart="start('back')"
        ontouchend="stop()"
        ontouchcancel="stop()"
        onmousedown="start('back')"
        onmouseup="stop()"
        onmouseleave="stop()">⬇</button>
    <div></div>
</div>

<!-- ===== Turn Buttons ===== -->
<div class="turn-row">
    <button class="turn" type="button"
        ontouchstart="start('ccw')"
        ontouchend="stop()"
        ontouchcancel="stop()"
        onmousedown="start('ccw')"
        onmouseup="stop()"
        onmouseleave="stop()">⟲</button>

    <button class="turn" type="button"
        ontouchstart="start('cw')"
        ontouchend="stop()"
        ontouchcancel="stop()"
        onmousedown="start('cw')"
        onmouseup="stop()"
        onmouseleave="stop()">⟳</button>
</div>

<!-- ===== STOP Button ===== -->
<button class="stop" type="button"
    ontouchstart="stop()"
    onmousedown="stop()">STOP</button>

</div>

<!-- ===== RIGHT PANEL ===== -->
<div class="info">
    <div class="panel">
        <h3>📊 Robot Status</h3>
        <pre id="status">Loading...</pre>
    </div>

    <div class="panel error">
        <h3>⚠ Errors & Warnings</h3>
        <pre id="errors">No errors</pre>
        <button onclick="clearErrors()" style="
            margin-top:10px;
            width:100%;
            height:40px;
            font-size:16px;
            border-radius:8px;
            border:none;
            background:#334155;
            color:white;
            cursor:pointer;">
            Clear
        </button>
    </div>
</div>

</div>

<script>
let active = false;

function start(cmd){
    if(active) return;
    active = true;
    fetch('/cmd/' + cmd);
}

function stop(){
    if(!active) return;
    active = false;
    fetch('/stop');
}
document.querySelectorAll("button").forEach(btn => {
    btn.addEventListener("touchend", e => {
        e.target.blur();     // remove focus
    });
    btn.addEventListener("mouseup", e => {
        e.target.blur();
    });
});
window.addEventListener("touchstart", () => {
    document.activeElement?.blur();
});



/* Safety stop if phone app changes */
document.addEventListener("touchend", stop);
document.addEventListener("touchcancel", stop);
document.addEventListener("visibilitychange", stop);
document.addEventListener("blur", stop);


function updateStatus(){
fetch('/status').then(r=>r.json()).then(d=>{
document.getElementById('status').innerText =
`Battery: ${d.battery} %

X: ${d.x.toFixed(2)}
Y: ${d.y.toFixed(2)}
Yaw: ${d.yaw.toFixed(1)}°

Motor 1 Angle: ${d.motor1_angle.toFixed(1)}°
Motor 2 Angle: ${d.motor2_angle.toFixed(1)}°

Blocked: ${d.blocked} (${d.block_reason})`;
});
}

function clearErrors(){
    fetch('/clear_errors', { method: 'POST' })
    .then(() => {
        document.getElementById('errors').innerText = "No active errors";
    });
}


function updateErrors(){
fetch('/errors').then(r=>r.json()).then(e=>{
document.getElementById('errors').innerText =
e.length ? e.join("\\n") : "No active errors";
});
}

setInterval(updateStatus,1000);
setInterval(updateErrors,1000);
</script>

</body>
</html>
""")

@app.route("/status")
def get_status():
    return jsonify(status)

@app.route("/errors")
def get_errors():
    return jsonify(error_log)

@app.route("/cmd/<c>")
def cmd(c):
    global vx, vy, w, enabled
    with motion_lock:
        enabled = True
        if c == "fwd":
            vx = VX_SPEED
            vy = 0
            w = 0
        elif c == "back":
            vx = -VX_SPEED
            vy = 0
            w = 0
        elif c == "left":
            vx = 0
            vy = VY_SPEED
            w = 0
        elif c == "right":
            vx = 0
            vy = -VY_SPEED
            w = 0
        elif c == "cw":
            vx = vy = 0
            w = -W_SPEED
        elif c == "ccw":
            vx = vy = 0
            w = W_SPEED
    return "OK"

@app.route("/stop")
def stop():
    global enabled, vx, vy, w
    with motion_lock:
        enabled = False
        vx = vy = w = 0

    with modbus_lock:
        client.write_single_register(REG_STOP, 1)
        time.sleep(0.1)
        client.write_single_register(REG_STOP, 0)

    return "STOP"

if __name__ == "__main__":
    app.run(host="0.0.0.0", port=8000, threaded=True)
