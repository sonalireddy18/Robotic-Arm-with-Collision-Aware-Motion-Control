import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports

arduino = None

MIN_ANGLE = 10
MAX_ANGLE = 170

current_a1 = 90
current_a2 = 90
current_a3 = 90

# Set of currently pressed keys
active_keys = set()


def connect_arduino():
    global arduino
    port = port_box.get()

    if not port:
        messagebox.showwarning("Warning", "Please select a COM port first.")
        return

    try:
        arduino = serial.Serial(port, 9600, timeout=0.05, write_timeout=0.05)
        status_label.config(text=f"Connected: {port}", foreground="green")
        send_packet(current_a1, current_a2, current_a3)
    except Exception as e:
        messagebox.showerror("Connection Error", str(e))


# def send_packet(a1, a2, a3):
#     global arduino, current_a1, current_a2, current_a3

#     current_a1 = max(MIN_ANGLE, min(MAX_ANGLE, a1))
#     current_a2 = max(MIN_ANGLE, min(MAX_ANGLE, a2))
#     current_a3 = max(MIN_ANGLE, min(MAX_ANGLE, a3))

#     angle1_display.config(text=f"{current_a1}°")
#     angle2_display.config(text=f"{current_a2}°")
#     angle3_display.config(text=f"{current_a3}°")

#     if arduino and arduino.is_open:
#         try:
#             payload = f"{current_a1},{current_a2},{current_a3}\n"
#             arduino.write(payload.encode("utf-8"))
#         except Exception as e:
#             status_label.config(text=f"Comm Error: {e}", foreground="red")

def send_packet(a1, a2, a3):
    global arduino, current_a1, current_a2, current_a3

    current_a1 = max(MIN_ANGLE, min(MAX_ANGLE, a1))
    current_a2 = max(MIN_ANGLE, min(MAX_ANGLE, a2))
    current_a3 = max(MIN_ANGLE, min(MAX_ANGLE, a3))

    angle1_display.config(text=f"{current_a1}°")
    angle2_display.config(text=f"{current_a2}°")
    angle3_display.config(text=f"{current_a3}°")

    if arduino and arduino.is_open:
        try:
            # Packet with explicit start '<' and end '>' markers
            payload = f"<{current_a1},{current_a2},{current_a3}>\n"
            arduino.reset_output_buffer()  # Flush any stale backlogged bytes
            arduino.write(payload.encode("utf-8"))
        except Exception as e:
            status_label.config(text=f"Comm Error: {e}", foreground="red")
# --- Key Handlers ---
def on_key_down(event):
    active_keys.add(event.keysym.lower())


def on_key_up(event):
    active_keys.discard(event.keysym.lower())


# --- Background Smooth Update Loop (Runs every 40ms) ---
def update_loop():
    step = 2  # Degrees per tick when holding a key
    changed = False

    new_a1 = current_a1
    new_a2 = current_a2
    new_a3 = current_a3

    # Servo 1 (Left / Right)
    if "left" in active_keys:
        new_a1 -= step
        changed = True
    elif "right" in active_keys:
        new_a1 += step
        changed = True

    # Servo 2 (Down / Up)
    if "down" in active_keys:
        new_a2 -= step
        changed = True
    elif "up" in active_keys:
        new_a2 += step
        changed = True

    # Servo 3 (S / W)
    if "s" in active_keys:
        new_a3 -= step
        changed = True
    elif "w" in active_keys:
        new_a3 += step
        changed = True

    if changed:
        send_packet(new_a1, new_a2, new_a3)

    # Repeat every 40 milliseconds (25 updates per second max)
    root.after(40, update_loop)


def nudge_servo1(delta):
    send_packet(current_a1 + delta, current_a2, current_a3)


def nudge_servo2(delta):
    send_packet(current_a1, current_a2 + delta, current_a3)


def nudge_servo3(delta):
    send_packet(current_a1, current_a2, current_a3 + delta)


def set_direct_angles(a1, a2, a3):
    send_packet(a1, a2, a3)


def refresh_ports():
    ports = [p.device for p in serial.tools.list_ports.comports()]
    port_box["values"] = ports
    if ports:
        port_box.current(0)


def close_app():
    global arduino
    if arduino and arduino.is_open:
        arduino.close()
    root.destroy()


# --- UI Construction ---
root = tk.Tk()
root.title("3-Axis Servo Controller")
root.geometry("480x680")
root.resizable(False, False)

# Bind both Press and Release to track hold states safely
root.bind("<KeyPress>", on_key_down)
root.bind("<KeyRelease>", on_key_up)

ttk.Label(root, text="3-Axis Robotic Arm Controller", font=("Arial", 16, "bold")).pack(pady=10)

port_frame = ttk.Frame(root)
port_frame.pack(pady=4)

ttk.Label(port_frame, text="COM Port:").pack(side="left", padx=5)
port_box = ttk.Combobox(port_frame, width=14, state="readonly")
port_box.pack(side="left", padx=5)

ttk.Button(port_frame, text="Refresh", command=refresh_ports).pack(side="left", padx=4)
ttk.Button(port_frame, text="Connect", command=connect_arduino).pack(side="left", padx=4)

status_label = ttk.Label(root, text="Not connected", foreground="red")
status_label.pack(pady=2)

ttk.Separator(root, orient="horizontal").pack(fill="x", padx=20, pady=6)


def create_servo_card(parent, title_text, color, nudge_func):
    frame = ttk.LabelFrame(parent, text=title_text, padding=8)
    frame.pack(fill="x", padx=25, pady=6)

    display = ttk.Label(frame, text="90°", font=("Arial", 20, "bold"), foreground=color)
    display.pack(pady=2)

    btn_row = ttk.Frame(frame)
    btn_row.pack()

    ttk.Button(btn_row, text="-10°", width=5, command=lambda: nudge_func(-10)).pack(side="left", padx=3)
    ttk.Button(btn_row, text="-1°", width=4, command=lambda: nudge_func(-1)).pack(side="left", padx=3)
    ttk.Button(btn_row, text="+1°", width=4, command=lambda: nudge_func(1)).pack(side="left", padx=3)
    ttk.Button(btn_row, text="+10°", width=5, command=lambda: nudge_func(10)).pack(side="left", padx=3)

    return display


angle1_display = create_servo_card(root, " Servo 1: Base (Pin 9) [Keys: ← / →] ", "#0055d4", nudge_servo1)
angle2_display = create_servo_card(root, " Servo 2: Shoulder (Pin 10) [Keys: ↓ / ↑] ", "#008030", nudge_servo2)
angle3_display = create_servo_card(root, " Servo 3: Elbow (Pin 11) [Keys: S / W] ", "#a04000", nudge_servo3)

ttk.Separator(root, orient="horizontal").pack(fill="x", padx=20, pady=6)

ttk.Label(root, text="Global Presets", font=("Arial", 10, "bold")).pack()
presets_frame = ttk.Frame(root)
presets_frame.pack(pady=4)

ttk.Button(presets_frame, text="All Min (10°)", command=lambda: set_direct_angles(10, 10, 10)).pack(side="left", padx=5)
ttk.Button(presets_frame, text="All Center (90°)", command=lambda: set_direct_angles(90, 90, 90)).pack(side="left", padx=5)
ttk.Button(presets_frame, text="All Max (170°)", command=lambda: set_direct_angles(170, 170, 170)).pack(side="left", padx=5)

ttk.Label(
    root,
    text="Keyboard controls smoothly increment while keys are held down.\nS1: ← / →  |  S2: ↓ / ↑  |  S3: S / W",
    font=("Arial", 8, "italic"),
    foreground="gray",
    justify="center"
).pack(pady=6)

refresh_ports()
root.protocol("WM_DELETE_WINDOW", close_app)

# Start the continuous rate-limited polling loop
root.after(40, update_loop)
root.mainloop()