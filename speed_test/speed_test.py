import os
os.environ["TK_SILENCE_DEPRECATION"] = "1"

import tkinter as tk
from tkinter import messagebox
import time, serial, re

PORT = "COM5"
BAUD = 115200
TIMEOUT = 0.05

def open_serial():
    try:
        ser = serial.Serial(PORT, BAUD, timeout=TIMEOUT)
        return ser
    except Exception as e:
        print("Lỗi khi mở cổng:", e)
        return None

ser = open_serial()

running = False
t_start = 0.0
elapsed = 0.0
rx_buf = b""

root = tk.Tk()
root.title("Timer GUI")
root.geometry("1200x700")
root.tk.call('tk', 'scaling', 1.5)
root.configure(bg="#f5f5f5")

time_var = tk.StringVar(value="0.000 s")
status_var = tk.StringVar(value="Ready")

lbl_time = tk.Label(root, textvariable=time_var, font=("Helvetica", 72, "bold"), pady=40, bg="#f5f5f5")
lbl_time.pack(fill="both", expand=True)

lbl_status = tk.Label(root, textvariable=status_var, font=("Helvetica", 20), bg="#f5f5f5")
lbl_status.pack(pady=(0, 30))

frame_buttons = tk.Frame(root, bg="#f5f5f5")
frame_buttons.pack(pady=30)

def format_time(sec):
    return f"{sec:0.3f} s"

def start_timer(source="Manual/START"):
    global running, t_start, elapsed, rx_buf, ser
    if running:
        return
    elapsed = 0.0
    t_start = time.perf_counter()
    running = True
    status_var.set(f"Running... (source: {source})")
    btn_start.config(state="disabled", bg="#9E9E9E")
    if ser is not None and ser.is_open:
        try:
            ser.reset_input_buffer()
        except Exception:
            pass
    rx_buf = b""

def stop_timer(reason="Stopped"):
    global running, elapsed
    if running:
        elapsed = time.perf_counter() - t_start
        running = False
        time_var.set(format_time(elapsed))
        status_var.set(reason)
        btn_start.config(state="normal", bg="#4CAF50")

def reset_timer():
    global running, elapsed
    running = False
    elapsed = 0.0
    time_var.set("0.000 s")
    status_var.set("Ready")
    btn_start.config(state="normal", bg="#4CAF50")

btn_start = tk.Button(
    frame_buttons, text="START", width=12, height=2,
    font=("Helvetica", 18, "bold"), bg="#4CAF50", fg="white",
    command=lambda: start_timer("Manual")
)
btn_start.grid(row=0, column=0, padx=30)

btn_reset = tk.Button(
    frame_buttons, text="RESET", width=12, height=2,
    font=("Helvetica", 18, "bold"), bg="#F44336", fg="white",
    command=reset_timer
)
btn_reset.grid(row=0, column=1, padx=30)

def maybe_show_arduino_time(text_upper: str, original: str):
    m = re.search(r"TIME\s*=\s*(\d+)\s*MS", text_upper)
    if m:
        ms = m.group(1)
        status_var.set(f"Stopped by D9/TRIG | Arduino says: {ms} ms")
        return True
    return False

def handle_line(line: str):
    up = line.upper()
    if any(tok in up for tok in ["D10_ON", " START", "START", "D10 LOW"]) or ("D10" in up and ("LOW" in up or "ON" in up)):
        start_timer("D10")
        return
    if any(tok in up for tok in ["D9_ON", "TRIG", "STOP", "D9 LOW"]) or ("D9" in up and ("LOW" in up or "ON" in up)):
        shown = maybe_show_arduino_time(up, line)
        if shown:
            stop_timer("Stopped by D9/TRIG (TIME from Arduino)")
        else:
            stop_timer("Stopped by D9/TRIG")

def scan_tokens_in_buffer():
    global rx_buf
    up = rx_buf.upper()
    if (b"D10_ON" in up) or (b"START" in up) or (b"D10" in up and (b"LOW" in up or b"ON" in up)):
        start_timer("D10")
        rx_buf = b""
        return
    if (b"D9_ON" in up) or (b"TRIG" in up) or (b"STOP" in up) or (b"D9" in up and (b"LOW" in up or b"ON" in up)):
        maybe_show_arduino_time(up.decode(errors="ignore"), up.decode(errors="ignore"))
        stop_timer("Stopped by D9/TRIG")
        rx_buf = b""

def poll_serial():
    global ser, rx_buf
    if ser is None or not ser.is_open:
        return
    try:
        n = ser.in_waiting
        if n:
            chunk = ser.read(n)
            if chunk:
                rx_buf += chunk
                while True:
                    pos_n = rx_buf.find(b'\n')
                    pos_r = rx_buf.find(b'\r')
                    ends = [p for p in [pos_n, pos_r] if p != -1]
                    if not ends:
                        break
                    end = min(ends)
                    raw_line = rx_buf[:end]
                    rx_buf = rx_buf[end+1:]
                    line = raw_line.decode(errors="ignore").strip()
                    if line:
                        handle_line(line)
        if rx_buf:
            scan_tokens_in_buffer()
    except serial.SerialException:
        ser = None
        status_var.set("Serial disconnected")

def update_clock():
    if running:
        now = time.perf_counter()
        time_var.set(format_time(now - t_start))
    poll_serial()
    root.after(20, update_clock)

if ser is None:
    messagebox.showwarning("Serial", f"Không mở được cổng {PORT}. Hãy kiểm tra lại kết nối Arduino.")

update_clock()
root.mainloop()
