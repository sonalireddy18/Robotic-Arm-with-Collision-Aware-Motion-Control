# import tkinter as tk
# from tkinter import ttk, messagebox
# import serial
# import serial.tools.list_ports

# arduino = None
# MIN_ANGLE, MAX_ANGLE = 10, 170
# current_a1, current_a2, current_a3 = 90, 90, 90
# active_keys = set()

# # Gripper preset angles (Adjust once cardboard fingers are glued!)
# GRIPPER_OPEN_ANGLE = 50
# GRIPPER_CLOSE_ANGLE = 130


# def connect_arduino():
#     global arduino
#     port = port_box.get()
#     if not port:
#         messagebox.showwarning("Warning", "Select a COM port first.")
#         return
#     try:
#         arduino = serial.Serial(port, 9600, timeout=0.05)
#         status_label.config(text=f"Connected: {port}", foreground="green")
#     except Exception as e:
#         messagebox.showerror("Connection Error", str(e))


# def send_command(cmd_type, a1, a2, a3):
#     global current_a1, current_a2, current_a3
#     a1 = max(MIN_ANGLE, min(MAX_ANGLE, int(a1)))
#     a2 = max(35, min(145, int(a2)))
#     a3 = max(MIN_ANGLE, min(MAX_ANGLE, int(a3)))

#     if arduino and arduino.is_open:
#         payload = f"<{cmd_type},{a1},{a2},{a3}>\n"
#         arduino.write(payload.encode("utf-8"))


# def poll_telemetry():
#     """Reads live status packets from the Arduino Uno over UART."""
#     global current_a1, current_a2, current_a3
#     if arduino and arduino.is_open:
#         while arduino.in_waiting > 0:
#             try:
#                 line = arduino.readline().decode("utf-8", errors="ignore").strip()
#                 if line.startswith("<") and line.endswith(">"):
#                     parts = line[1:-1].split(",")
#                     if len(parts) == 5:
#                         code, a1, a2, a3, msg = parts
#                         current_a1, current_a2, current_a3 = int(a1), int(a2), int(a3)
#                         angle1_display.config(text=f"{current_a1}°")
#                         angle2_display.config(text=f"{current_a2}°")
#                         angle3_display.config(text=f"{current_a3}°")

#                         color = "green" if code in ("APPROVED", "DONE", "OK", "RESET", "BOOT") else (
#                             "#d47500" if code == "REROUTED" else "red"
#                         )
#                         mcu_log.config(text=f"MCU [{code}]: {msg}", foreground=color)
#             except Exception:
#                 pass
#     root.after(30, poll_telemetry)


# def on_key_down(event):
#     if not isinstance(event.widget, ttk.Entry):
#         active_keys.add(event.keysym.lower())


# def on_key_up(event):
#     active_keys.discard(event.keysym.lower())


# def jog_loop():
#     step = 2
#     na1, na2, na3 = current_a1, current_a2, current_a3
#     changed = False

#     if "left" in active_keys:
#         na1 -= step
#         changed = True
#     elif "right" in active_keys:
#         na1 += step
#         changed = True

#     if "down" in active_keys:
#         na2 -= step
#         changed = True
#     elif "up" in active_keys:
#         na2 += step
#         changed = True

#     if "s" in active_keys:
#         na3 -= step
#         changed = True
#     elif "w" in active_keys:
#         na3 += step
#         changed = True

#     if changed:
#         send_command("J", na1, na2, na3)
#     root.after(45, jog_loop)


# def trigger_planned_move():
#     try:
#         send_command("P", int(e_a1.get()), int(e_a2.get()), int(e_a3.get()))
#     except ValueError:
#         messagebox.showerror("Error", "Enter integer angles.")


# def refresh_ports():
#     ports = [p.device for p in serial.tools.list_ports.comports()]
#     port_box["values"] = ports
#     if ports:
#         port_box.current(0)


# root = tk.Tk()
# root.title("Arduino Uno Robotic Arm HMI & Telemetry")
# root.geometry("520x800")
# root.resizable(False, False)
# root.bind("<KeyPress>", on_key_down)
# root.bind("<KeyRelease>", on_key_up)

# ttk.Label(root, text="Arduino Uno Motion Control HMI", font=("Arial", 15, "bold")).pack(pady=8)

# pf = ttk.Frame(root)
# pf.pack()
# port_box = ttk.Combobox(pf, width=14, state="readonly")
# port_box.pack(side="left", padx=4)
# ttk.Button(pf, text="Refresh", command=refresh_ports).pack(side="left", padx=4)
# ttk.Button(pf, text="Connect", command=connect_arduino).pack(side="left", padx=4)

# status_label = ttk.Label(root, text="Not connected", foreground="red")
# status_label.pack(pady=2)


# def make_card(title, color, idx, extra_gripper_btns=False):
#     f = ttk.LabelFrame(root, text=title, padding=6)
#     f.pack(fill="x", padx=25, pady=4)
#     lbl = ttk.Label(f, text="90°", font=("Arial", 18, "bold"), foreground=color)
#     lbl.pack()
#     row = ttk.Frame(f)
#     row.pack()
#     for delta in (-10, -1, 1, 10):
#         def nudge(d=delta, i=idx):
#             vals = [current_a1, current_a2, current_a3]
#             vals[i] += d
#             send_command("J", *vals)
#         ttk.Button(row, text=f"{delta:+d}°", width=5, command=nudge).pack(side="left", padx=3)

#     if extra_gripper_btns:
#         g_row = ttk.Frame(f)
#         g_row.pack(pady=4)
#         ttk.Button(
#             g_row, text=f"Open Claw ({GRIPPER_OPEN_ANGLE}°)",
#             command=lambda: send_command("J", current_a1, current_a2, GRIPPER_OPEN_ANGLE)
#         ).pack(side="left", padx=5)
#         ttk.Button(
#             g_row, text=f"Close Claw ({GRIPPER_CLOSE_ANGLE}°)",
#             command=lambda: send_command("J", current_a1, current_a2, GRIPPER_CLOSE_ANGLE)
#         ).pack(side="left", padx=5)

#     return lbl


# angle1_display = make_card(" Part 1: Base (Pin 9 / OC1A) [← / →] ", "#0055d4", 0)
# angle2_display = make_card(" Part 2: Shoulder (Pin 10 / OC1B) [↓ / ↑] ", "#008030", 1)
# angle3_display = make_card(" Part 3: Gripper (Pin 11 / PB3) [S / W] ", "#a04000", 2, extra_gripper_btns=True)

# planner_f = ttk.LabelFrame(root, text=" On-Chip MCU Trajectory Planner ", padding=8)
# planner_f.pack(fill="x", padx=25, pady=8)

# in_row = ttk.Frame(planner_f)
# in_row.pack(pady=4)
# ttk.Label(in_row, text="Base:").pack(side="left")
# e_a1 = ttk.Entry(in_row, width=5)
# e_a1.insert(0, "150")
# e_a1.pack(side="left", padx=4)

# ttk.Label(in_row, text="Shoulder:").pack(side="left")
# e_a2 = ttk.Entry(in_row, width=5)
# e_a2.insert(0, "60")
# e_a2.pack(side="left", padx=4)

# ttk.Label(in_row, text="Gripper:").pack(side="left")
# e_a3 = ttk.Entry(in_row, width=5)
# e_a3.insert(0, "90")
# e_a3.pack(side="left", padx=4)

# ttk.Button(in_row, text="Send to MCU", command=trigger_planned_move).pack(side="left", padx=6)

# btn_row = ttk.Frame(planner_f)
# btn_row.pack(pady=4)
# ttk.Button(btn_row, text="Zone A (30°,60°)", command=lambda: send_command("P", 30, 60, current_a3)).pack(side="left", padx=3)
# ttk.Button(btn_row, text="Zone B (150°,60°)", command=lambda: send_command("P", 150, 60, current_a3)).pack(side="left", padx=3)
# ttk.Button(btn_row, text="Unsafe (90°,50°)", command=lambda: send_command("P", 90, 50, current_a3)).pack(side="left", padx=3)
# ttk.Button(btn_row, text="Reset E-Stop", command=lambda: send_command("R", 0, 0, 0)).pack(side="left", padx=3)

# mcu_log = ttk.Label(planner_f, text="Waiting for Arduino Uno telemetry...", font=("Consolas", 9, "bold"))
# mcu_log.pack(pady=6)

# refresh_ports()
# root.after(30, poll_telemetry)
# root.after(45, jog_loop)
# root.mainloop()



import tkinter as tk
from tkinter import ttk, messagebox
import serial
import serial.tools.list_ports

arduino = None
MIN_ANGLE, MAX_ANGLE = 10, 170
current_a1, current_a2, current_a3 = 90, 90, 90
active_keys = set()

# Calibrate these two values once your cardboard gripper is attached
GRIPPER_OPEN_ANGLE = 50
GRIPPER_CLOSE_ANGLE = 130


def connect_arduino():
    global arduino
    port = port_box.get()
    if not port:
        messagebox.showwarning("Warning", "Select a COM port first.")
        return
    try:
        arduino = serial.Serial(port, 9600, timeout=0.05)
        status_label.config(text=f"Connected: {port}", foreground="green")
    except Exception as e:
        messagebox.showerror("Connection Error", str(e))


def send_command(cmd_type, a1, a2, a3):
    a1 = max(MIN_ANGLE, min(MAX_ANGLE, int(a1)))
    a2 = max(MIN_ANGLE, min(MAX_ANGLE, int(a2)))
    a3 = max(MIN_ANGLE, min(MAX_ANGLE, int(a3)))

    if arduino and arduino.is_open:
        payload = f"<{cmd_type},{a1},{a2},{a3}>\n"
        arduino.write(payload.encode("utf-8"))


def poll_telemetry():
    global current_a1, current_a2, current_a3
    if arduino and arduino.is_open:
        while arduino.in_waiting > 0:
            try:
                line = arduino.readline().decode("utf-8", errors="ignore").strip()
                if line.startswith("<") and line.endswith(">"):
                    parts = line[1:-1].split(",")
                    if len(parts) == 5:
                        code, a1, a2, a3, msg = parts
                        current_a1, current_a2, current_a3 = int(a1), int(a2), int(a3)
                        angle1_display.config(text=f"{current_a1}°")
                        angle2_display.config(text=f"{current_a2}°")
                        angle3_display.config(text=f"{current_a3}°")
                        mcu_log.config(text=f"Arduino [{code}]: {msg}", foreground="green")
            except Exception:
                pass
    root.after(30, poll_telemetry)


def on_key_down(event):
    if not isinstance(event.widget, ttk.Entry):
        active_keys.add(event.keysym.lower())


def on_key_up(event):
    active_keys.discard(event.keysym.lower())


def jog_loop():
    step = 2
    na1, na2, na3 = current_a1, current_a2, current_a3
    changed = False

    if "left" in active_keys:
        na1 -= step
        changed = True
    elif "right" in active_keys:
        na1 += step
        changed = True

    if "down" in active_keys:
        na2 -= step
        changed = True
    elif "up" in active_keys:
        na2 += step
        changed = True

    if "s" in active_keys:
        na3 -= step
        changed = True
    elif "w" in active_keys:
        na3 += step
        changed = True

    if changed:
        send_command("J", na1, na2, na3)
    root.after(45, jog_loop)


def trigger_smooth_move():
    try:
        send_command("M", int(e_a1.get()), int(e_a2.get()), int(e_a3.get()))
    except ValueError:
        messagebox.showerror("Error", "Please enter valid integer angles (10 to 170).")


def refresh_ports():
    ports = [p.device for p in serial.tools.list_ports.comports()]
    port_box["values"] = ports
    if ports:
        port_box.current(0)


root = tk.Tk()
root.title("3-Axis Robotic Arm — Direct Test Controller")
root.geometry("500x770")
root.resizable(False, False)
root.bind("<KeyPress>", on_key_down)
root.bind("<KeyRelease>", on_key_up)

ttk.Label(root, text="3-Axis Robotic Arm (Test Mode)", font=("Arial", 15, "bold")).pack(pady=8)

pf = ttk.Frame(root)
pf.pack()
port_box = ttk.Combobox(pf, width=14, state="readonly")
port_box.pack(side="left", padx=4)
ttk.Button(pf, text="Refresh", command=refresh_ports).pack(side="left", padx=4)
ttk.Button(pf, text="Connect", command=connect_arduino).pack(side="left", padx=4)

status_label = ttk.Label(root, text="Not connected", foreground="red")
status_label.pack(pady=2)


def make_card(title, color, idx, extra_gripper_btns=False):
    f = ttk.LabelFrame(root, text=title, padding=6)
    f.pack(fill="x", padx=25, pady=4)
    lbl = ttk.Label(f, text="90°", font=("Arial", 18, "bold"), foreground=color)
    lbl.pack()
    row = ttk.Frame(f)
    row.pack()
    for delta in (-10, -1, 1, 10):
        def nudge(d=delta, i=idx):
            vals = [current_a1, current_a2, current_a3]
            vals[i] += d
            send_command("J", *vals)
        ttk.Button(row, text=f"{delta:+d}°", width=5, command=nudge).pack(side="left", padx=3)

    if extra_gripper_btns:
        g_row = ttk.Frame(f)
        g_row.pack(pady=4)
        ttk.Button(
            g_row, text=f"Open Claw ({GRIPPER_OPEN_ANGLE}°)",
            command=lambda: send_command("J", current_a1, current_a2, GRIPPER_OPEN_ANGLE)
        ).pack(side="left", padx=5)
        ttk.Button(
            g_row, text=f"Close Claw ({GRIPPER_CLOSE_ANGLE}°)",
            command=lambda: send_command("J", current_a1, current_a2, GRIPPER_CLOSE_ANGLE)
        ).pack(side="left", padx=5)

    return lbl


angle1_display = make_card(" Part 1: Base (Pin 9) [Keys: ← / →] ", "#0055d4", 0)
angle2_display = make_card(" Part 2: Shoulder (Pin 10) [Keys: ↓ / ↑] ", "#008030", 1)
angle3_display = make_card(" Part 3: Gripper (Pin 11) [Keys: S / W] ", "#a04000", 2, extra_gripper_btns=True)

move_f = ttk.LabelFrame(root, text=" Smooth Coordinated Target Move (10°–170°) ", padding=8)
move_f.pack(fill="x", padx=25, pady=8)

in_row = ttk.Frame(move_f)
in_row.pack(pady=4)
ttk.Label(in_row, text="Base:").pack(side="left")
e_a1 = ttk.Entry(in_row, width=5)
e_a1.insert(0, "140")
e_a1.pack(side="left", padx=4)

ttk.Label(in_row, text="Shoulder:").pack(side="left")
e_a2 = ttk.Entry(in_row, width=5)
e_a2.insert(0, "60")
e_a2.pack(side="left", padx=4)

ttk.Label(in_row, text="Gripper:").pack(side="left")
e_a3 = ttk.Entry(in_row, width=5)
e_a3.insert(0, "90")
e_a3.pack(side="left", padx=4)

ttk.Button(in_row, text="Move Smoothly", command=trigger_smooth_move).pack(side="left", padx=6)

preset_row = ttk.Frame(move_f)
preset_row.pack(pady=4)
ttk.Button(preset_row, text="Center All (90°)", command=lambda: send_command("M", 90, 90, 90)).pack(side="left", padx=4)
ttk.Button(preset_row, text="Test Left (30°, 70°)", command=lambda: send_command("M", 30, 70, current_a3)).pack(side="left", padx=4)
ttk.Button(preset_row, text="Test Right (150°, 70°)", command=lambda: send_command("M", 150, 70, current_a3)).pack(side="left", padx=4)

mcu_log = ttk.Label(move_f, text="Waiting for Arduino...", font=("Consolas", 9, "bold"))
mcu_log.pack(pady=6)

refresh_ports()
root.after(30, poll_telemetry)
root.after(45, jog_loop)
root.mainloop()