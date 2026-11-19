import tkinter as tk
from tkinter import ttk, messagebox
import math
import serial
import serial.tools.list_ports

arduino = None

# =====================================================================
# === MODIFY SERVO ANGLE LIMITS HERE AFTER TESTING YOUR ARM (0-360) ===
# =====================================================================
# Keep these matched with S1/S2/S3 limits in main.cpp after testing!
S1_MIN_ANGLE, S1_MAX_ANGLE = 0, 360   # Base (Servo 1)
S2_MIN_ANGLE, S2_MAX_ANGLE = 0, 360   # Arm / Shoulder (Servo 2)
S3_MIN_ANGLE, S3_MAX_ANGLE = 0, 360   # Gripper (Servo 3)

GRIPPER_OPEN_ANGLE  = 50
GRIPPER_CLOSE_ANGLE = 130
# =====================================================================

# Calibrated physical dimensions in cm (must match main.cpp).
# H_BASE: table/base surface to shoulder servo rotation axis.
# L_ARM: shoulder servo rotation axis to gripper tip.
H_BASE = 8.0
L_ARM  = 22.5
SHOULDER_PITCH_OFFSET_DEG = 132.3

cur_a1, cur_a2, cur_a3 = 90, 90, GRIPPER_OPEN_ANGLE
cur_x, cur_y, cur_z = 0.0, 19.0, 20.0
target_x, target_y, target_z = 0.0, 0.0, 0.0
target_valid = False
trail_points = []
active_keys = set()

# Default 3D Cube Bounds [xmin, xmax, ymin, ymax, zmin, zmax]
cube_bounds = [-4.0, 4.0, 16.0, 24.0, 16.0, 24.0]
cube_enabled = True


def connect_arduino():
    global arduino
    port = port_box.get()
    if not port:
        messagebox.showwarning("Warning", "Select a COM port first.")
        return
    try:
        arduino = serial.Serial(port, 9600, timeout=0.05)
        status_label.config(text=f"Connected: {port}", foreground="green")
        root.after(1500, sync_cube_to_arduino)
    except Exception as e:
        messagebox.showerror("Connection Error", str(e))


def send_command(cmd_type, a1, a2, a3):
    a1 = max(S1_MIN_ANGLE, min(S1_MAX_ANGLE, int(a1)))
    a2 = max(S2_MIN_ANGLE, min(S2_MAX_ANGLE, int(a2)))
    a3 = max(S3_MIN_ANGLE, min(S3_MAX_ANGLE, int(a3)))
    if arduino and arduino.is_open:
        arduino.write(f"<{cmd_type},{a1},{a2},{a3}>\n".encode("utf-8"))


def update_cube_from_sliders(*args):
    """Read six editable cuboid boundaries in centimetres."""
    global cube_bounds, cube_enabled

    try:
        xmin = float(cube_entries["xmin"].get())
        xmax = float(cube_entries["xmax"].get())
        ymin = float(cube_entries["ymin"].get())
        ymax = float(cube_entries["ymax"].get())
        zmin = float(cube_entries["zmin"].get())
        zmax = float(cube_entries["zmax"].get())
    except (ValueError, KeyError):
        return False

    if not (xmin < xmax and ymin < ymax and zmin < zmax):
        messagebox.showerror(
            "Invalid cube dimensions",
            "For each axis, the minimum must be smaller than the maximum."
        )
        return False

    cube_bounds = [xmin, xmax, ymin, ymax, zmin, zmax]
    cube_enabled = bool(var_enable_cube.get())

    dx, dy, dz = xmax - xmin, ymax - ymin, zmax - zmin
    cube_dimensions_label.config(
        text=f"Dimensions: X={dx:.1f} cm  Y={dy:.1f} cm  Z={dz:.1f} cm"
    )
    draw_3d_scene()
    return True



def forward_kinematics(a1, a2):
    """Match computeTip3D() in main.cpp exactly; return X,Y,Z in cm."""
    yaw = math.radians(a1)
    pitch = math.radians(SHOULDER_PITCH_OFFSET_DEG - a2)
    radius = L_ARM * math.cos(pitch)
    x = radius * math.cos(yaw)
    y = radius * math.sin(yaw)
    z = H_BASE + L_ARM * math.sin(pitch)
    return x, y, z


def set_spinbox_value(widget, value):
    widget.delete(0, "end")
    widget.insert(0, f"{value:.1f}")


def test_target_inside_cube():
    global target_x, target_y, target_z, target_valid
    """
    Deliberately place the requested target point at the centre of a
    restricted cuboid, then send that target to the MCU. Correct behaviour
    is REJECT: TARGET_INSIDE_RESTRICTED_CUBE; the arm must NOT move into it.
    """
    if not (arduino and arduino.is_open):
        messagebox.showwarning("Arduino not connected",
                               "Connect the Arduino before running the collision test.")
        return

    try:
        a1 = int(e_a1.get())
        a2 = int(e_a2.get())
        a3 = int(e_a3.get())
        half = float(test_half_size.get())
        if half <= 0:
            raise ValueError
    except ValueError:
        messagebox.showerror("Invalid test values",
                             "Enter valid integer target angles and a positive cube half-size.")
        return

    # Compute the target using the same calibrated model as the Arduino.
    tx, ty, tz = forward_kinematics(a1, a2)

    # Build a cuboid around that exact target. The target is guaranteed
    # to lie inside the cube (at its centre).
    set_spinbox_value(cube_entries["xmin"], tx - half)
    set_spinbox_value(cube_entries["xmax"], tx + half)
    set_spinbox_value(cube_entries["ymin"], ty - half)
    set_spinbox_value(cube_entries["ymax"], ty + half)
    set_spinbox_value(cube_entries["zmin"], tz - half)
    set_spinbox_value(cube_entries["zmax"], tz + half)
    var_enable_cube.set(1)

    target_x, target_y, target_z = tx, ty, tz
    target_valid = True

    if not update_cube_from_sliders():
        return

    # Send cube configuration first, then send the target after the MCU
    # has had time to parse the cube packet.
    xmin, xmax, ymin, ymax, zmin, zmax = cube_bounds
    cube_packet = (
        f"<C,1,{xmin:.1f},{xmax:.1f},"
        f"{ymin:.1f},{ymax:.1f},{zmin:.1f},{zmax:.1f}>\\n"
    )
    arduino.write(cube_packet.encode("utf-8"))
    arduino.flush()

    mcu_log.config(
        text="TEST: target marker is centred inside the red restricted cube...",
        foreground="#b45309"
    )
    draw_3d_scene()

    def send_blocked_target():
        if arduino and arduino.is_open:
            send_command("M", a1, a2, a3)

    root.after(250, send_blocked_target)

def sync_cube_to_arduino():
    """Validate, preview and send the user-defined 3D cuboid to Arduino."""
    if not update_cube_from_sliders():
        return

    if arduino and arduino.is_open:
        en = 1 if cube_enabled else 0
        xmin, xmax, ymin, ymax, zmin, zmax = cube_bounds
        payload = (
            f"<C,{en},{xmin:.1f},{xmax:.1f},"
            f"{ymin:.1f},{ymax:.1f},{zmin:.1f},{zmax:.1f}>\\n"
        )
        arduino.write(payload.encode("utf-8"))
        mcu_log.config(
            text="Cube configuration sent to Arduino.",
            foreground="#1d4ed8"
        )
    else:
        mcu_log.config(
            text="Cube preview updated. Connect Arduino to send collision bounds.",
            foreground="#b45309"
        )


# --- 3D ISOMETRIC PROJECTION ---
VIEW_SCALE = 11.5
VIEW_CX = 340.0
VIEW_CY = 285.0


def project_3d(x, y, z):
    iso_x = (x - y * 0.55) * VIEW_SCALE
    iso_y = (y * 0.42 - z) * VIEW_SCALE
    return VIEW_CX + iso_x, VIEW_CY + iso_y


def update_view_transform():
    """Auto-fit the arm and restricted cuboid into the enlarged canvas."""
    global VIEW_SCALE, VIEW_CX, VIEW_CY

    width = max(canvas.winfo_width(), 640)
    height = max(canvas.winfo_height(), 470)

    points = [
        (0.0, 0.0, 0.0),
        (0.0, 0.0, H_BASE),
        (cur_x, cur_y, cur_z),
    ]

    if cube_enabled:
        xmin, xmax, ymin, ymax, zmin, zmax = cube_bounds
        for x in (xmin, xmax):
            for y in (ymin, ymax):
                for z in (zmin, zmax):
                    points.append((x, y, z))

    if target_valid:
        points.append((target_x, target_y, target_z))

    projected = [(x - 0.55 * y, 0.42 * y - z) for x, y, z in points]
    u_values = [p[0] for p in projected]
    v_values = [p[1] for p in projected]

    u_min, u_max = min(u_values), max(u_values)
    v_min, v_max = min(v_values), max(v_values)
    span_u = max(u_max - u_min, 1.0)
    span_v = max(v_max - v_min, 1.0)

    VIEW_SCALE = min(11.5, (width - 90) / span_u, (height - 90) / span_v)
    VIEW_SCALE = max(1.0, VIEW_SCALE)
    VIEW_CX = (width - (u_min + u_max) * VIEW_SCALE) / 2.0
    VIEW_CY = (height - (v_min + v_max) * VIEW_SCALE) / 2.0


def draw_3d_cube(xmin, xmax, ymin, ymax, zmin, zmax, color):
    pts = [
        project_3d(xmin, ymin, zmin), project_3d(xmax, ymin, zmin),
        project_3d(xmax, ymax, zmin), project_3d(xmin, ymax, zmin),
        project_3d(xmin, ymin, zmax), project_3d(xmax, ymin, zmax),
        project_3d(xmax, ymax, zmax), project_3d(xmin, ymax, zmax),
    ]
    edges = [
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7)
    ]
    canvas.create_polygon(pts[4], pts[5], pts[6], pts[7], fill="#fee2e2", outline=color)
    canvas.create_polygon(pts[0], pts[1], pts[5], pts[4], fill="#fecaca", outline=color)
    for i, j in edges:
        canvas.create_line(pts[i], pts[j], fill=color, width=2)


def draw_3d_scene():
    update_view_transform()
    canvas.delete("all")

    # 1. 3D Floor Grid
    for gx in range(-16, 17, 4):
        canvas.create_line(project_3d(gx, -8, 0), project_3d(gx, 18, 0), fill="#e2e8f0")
    for gy in range(-8, 19, 4):
        canvas.create_line(project_3d(-16, gy, 0), project_3d(16, gy, 0), fill="#e2e8f0")

    # Coordinate Axes
    canvas.create_line(project_3d(0, 0, 0), project_3d(14, 0, 0), fill="#64748b", arrow=tk.LAST)
    canvas.create_text(project_3d(15.5, 0, 0), text="+X", fill="#334155", font=("Arial", 8, "bold"))
    canvas.create_line(project_3d(0, 0, 0), project_3d(0, 18, 0), fill="#64748b", arrow=tk.LAST)
    canvas.create_text(project_3d(0, 19.5, 0), text="+Y", fill="#334155", font=("Arial", 8, "bold"))
    canvas.create_line(project_3d(0, 0, 0), project_3d(0, 0, 18), fill="#64748b", arrow=tk.LAST)
    canvas.create_text(project_3d(0, 0, 19.5), text="+Z", fill="#334155", font=("Arial", 8, "bold"))

    # 2. User-Created 3D Restricted Cube
    if cube_enabled:
        draw_3d_cube(*cube_bounds, color="#dc2626")
        lx = (cube_bounds[0] + cube_bounds[1]) / 2.0
        ly = (cube_bounds[2] + cube_bounds[3]) / 2.0
        lz = cube_bounds[5] + 1.2
        canvas.create_text(project_3d(lx, ly, lz), text="RESTRICTED CUBE", fill="#b91c1c", font=("Arial", 8, "bold"))

    # 3. Live 3D Trajectory Trail
    if len(trail_points) > 1:
        for i in range(1, len(trail_points)):
            canvas.create_line(project_3d(*trail_points[i - 1]), project_3d(*trail_points[i]), fill="#38bdf8", width=2)

    # 4. Robotic Arm Links & Shadow
    p_base = project_3d(0, 0, 0)
    p_shld = project_3d(0, 0, H_BASE)
    p_tip = project_3d(cur_x, cur_y, cur_z)
    p_shadow = project_3d(cur_x, cur_y, 0)

    canvas.create_line(p_tip, p_shadow, fill="#94a3b8", dash=(3, 3))
    canvas.create_oval(p_shadow[0]-3, p_shadow[1]-3, p_shadow[0]+3, p_shadow[1]+3, fill="#94a3b8", outline="")

    canvas.create_line(p_base, p_shld, fill="#1e293b", width=7)  # Base
    canvas.create_line(p_shld, p_tip, fill="#2563eb", width=5)   # Arm

    # Joints & Gripper Indicator
    canvas.create_oval(p_shld[0]-5, p_shld[1]-5, p_shld[0]+5, p_shld[1]+5, fill="#f8fafc", outline="#0f172a", width=2)
    claw_radius = max(4, int(10 - (cur_a3 / 45.0)))
    claw_color = "#16a34a" if cur_a3 < 90 else "#ea580c"
    canvas.create_oval(
        p_tip[0]-claw_radius, p_tip[1]-claw_radius,
        p_tip[0]+claw_radius, p_tip[1]+claw_radius,
        fill=claw_color, outline="#0f172a", width=2
    )

    # Live joint-angle labels placed directly on the 3D diagram.
    # A compact legend keeps all three values readable even when labels
    # near the joints overlap the restricted cube or trajectory.
    angle_legend = (
        f"BASE (A1): {cur_a1}°    "
        f"SHOULDER (A2): {cur_a2}°    "
        f"GRIPPER (A3): {cur_a3}°"
    )
    canvas.create_rectangle(
        10, 10, min(canvas.winfo_width() - 10, 470), 38,
        fill="#ffffff", outline="#cbd5e1"
    )
    canvas.create_text(
        18, 24, anchor="w", text=angle_legend,
        fill="#0f172a", font=("Arial", 9, "bold")
    )

    # Individual labels beside the corresponding joints / end effector.
    canvas.create_text(
        p_base[0] + 34, p_base[1] - 12,
        text=f"Base {cur_a1}°", fill="#1e293b",
        font=("Arial", 8, "bold"), anchor="w"
    )
    canvas.create_text(
        p_shld[0] + 12, p_shld[1] - 12,
        text=f"Shoulder {cur_a2}°", fill="#1d4ed8",
        font=("Arial", 8, "bold"), anchor="w"
    )
    canvas.create_text(
        p_tip[0] + 12, p_tip[1] + 12,
        text=f"Gripper {cur_a3}°", fill="#15803d",
        font=("Arial", 8, "bold"), anchor="w"
    )

    # Yellow marker = requested target; green marker = current arm tip.
    if target_valid:
        target_point = project_3d(target_x, target_y, target_z)
        canvas.create_line(p_tip, target_point, fill="#eab308", dash=(4, 3), width=2)
        canvas.create_oval(
            target_point[0]-7, target_point[1]-7,
            target_point[0]+7, target_point[1]+7,
            fill="#facc15", outline="#854d0e", width=2
        )
        canvas.create_text(
            target_point[0] + 42, target_point[1] - 12,
            text="TARGET", fill="#854d0e", font=("Arial", 8, "bold")
        )


def on_key_down(event):
    # Do not jog the arm while the user is typing cube coordinates or target angles.
    text_widgets = (ttk.Entry, tk.Entry, tk.Spinbox)
    if not isinstance(event.widget, text_widgets):
        active_keys.add(event.keysym.lower())


def on_key_up(event):
    active_keys.discard(event.keysym.lower())


def jog_loop():
    step = 2
    na1, na2, na3 = cur_a1, cur_a2, cur_a3
    changed = False

    if "right" in active_keys:
        na1 -= step; changed = True
    elif "left" in active_keys:
        na1 += step; changed = True

    # Modified: pressing "up" decreases na2 (moves pointer up), pressing "down" increases na2 (moves pointer down)
    if "up" in active_keys:
        na2 -= step; changed = True
    elif "down" in active_keys:
        na2 += step; changed = True

    if "s" in active_keys:
        na3 -= step; changed = True
    elif "w" in active_keys:
        na3 += step; changed = True

    if changed:
        send_command("J", na1, na2, na3)
    root.after(45, jog_loop)

def trigger_smooth_move():
    try:
        send_command("M", int(e_a1.get()), int(e_a2.get()), int(e_a3.get()))
    except ValueError:
        messagebox.showerror("Error", "Enter integer angles (0 to 360).")


def poll_telemetry():
    global cur_a1, cur_a2, cur_a3, cur_x, cur_y, cur_z
    if arduino and arduino.is_open:
        while arduino.in_waiting > 0:
            try:
                line = arduino.readline().decode("utf-8", errors="ignore").strip()
                if line.startswith("<") and line.endswith(">"):
                    parts = line[1:-1].split(",")
                    if len(parts) == 8:
                        code, a1, a2, a3, x, y, z, msg = parts

                        if code == "TARGET":
                            global target_x, target_y, target_z, target_valid
                            target_x, target_y, target_z = float(x), float(y), float(z)
                            target_valid = True
                            draw_3d_scene()
                            continue

                        cur_a1, cur_a2, cur_a3 = int(a1), int(a2), int(a3)
                        cur_x, cur_y, cur_z = float(x), float(y), float(z)

                        if not trail_points or trail_points[-1] != (cur_x, cur_y, cur_z):
                            trail_points.append((cur_x, cur_y, cur_z))
                            if len(trail_points) > 60:
                                trail_points.pop(0)

                        lbl_angles.config(text=f"Base: {cur_a1}°  |  Arm: {cur_a2}°  |  Gripper: {cur_a3}°")
                        lbl_xyz.config(text=f"3D Tip Position: X = {cur_x} cm,  Y = {cur_y} cm,  Z = {cur_z} cm")

                        color = "green" if code in ("APPROVED", "DONE", "OK", "BOOT", "CONFIG") else (
                            "#d97706" if code == "REROUTED" else "red"
                        )
                        mcu_log.config(text=f"MCU [{code}]: {msg}", foreground=color)
                        draw_3d_scene()
            except Exception:
                pass
    root.after(30, poll_telemetry)


def refresh_ports():
    ports = [p.device for p in serial.tools.list_ports.comports()]
    port_box["values"] = ports
    if ports:
        port_box.current(0)


root = tk.Tk()
root.title("360° 3-Axis Robotic Arm - 3D Visualizer & Cube Obstacle Creator")
root.geometry("1380x740")
root.minsize(1080, 620)
root.resizable(True, True)
root.bind("<KeyPress>", on_key_down)
root.bind("<KeyRelease>", on_key_up)

# Top Connection Bar
top_bar = ttk.Frame(root)
top_bar.pack(fill="x", padx=15, pady=8)
ttk.Label(top_bar, text="360° Robotic Arm - 3D Workspace & Collision Guard", font=("Arial", 14, "bold")).pack(side="left")
ttk.Button(top_bar, text="Connect", command=connect_arduino).pack(side="right", padx=4)
ttk.Button(top_bar, text="Refresh", command=refresh_ports).pack(side="right", padx=4)
port_box = ttk.Combobox(top_bar, width=12, state="readonly")
port_box.pack(side="right", padx=4)
status_label = ttk.Label(top_bar, text="Not connected", foreground="red")
status_label.pack(side="right", padx=10)

main_body = ttk.Frame(root)
main_body.pack(fill="both", expand=True, padx=15, pady=4)

# LEFT: 3D Visualization Viewport
left_panel = ttk.Frame(main_body)
left_panel.pack(side="left")

canvas = tk.Canvas(left_panel, width=680, height=510, bg="#f8fafc", highlightthickness=1, highlightbackground="#cbd5e1")
canvas.pack()

lbl_angles = ttk.Label(left_panel, text="Base: 90°  |  Arm: 90°  |  Gripper: 50°", font=("Consolas", 10, "bold"))
lbl_angles.pack(pady=3)
lbl_xyz = ttk.Label(left_panel, text="3D Tip Position: X = 0.0 cm,  Y = 19.0 cm,  Z = 20.0 cm", font=("Consolas", 9))
lbl_xyz.pack()
mcu_log = ttk.Label(left_panel, text="Waiting for Arduino Uno...", font=("Consolas", 10, "bold"))
mcu_log.pack(pady=4)

# RIGHT: Scrollable controls panel.
# This keeps every control reachable on laptop screens with limited height.
right_shell = ttk.Frame(main_body)
right_shell.pack(side="right", fill="both", expand=False, padx=(10, 0))

right_scroll_canvas = tk.Canvas(
    right_shell, width=500, height=560,
    highlightthickness=0, borderwidth=0
)
right_scrollbar = ttk.Scrollbar(
    right_shell, orient="vertical",
    command=right_scroll_canvas.yview
)
right_panel = ttk.Frame(right_scroll_canvas)

right_panel_window = right_scroll_canvas.create_window(
    (0, 0), window=right_panel, anchor="nw"
)

def _update_right_scroll_region(event=None):
    right_scroll_canvas.configure(
        scrollregion=right_scroll_canvas.bbox("all")
    )
    right_scroll_canvas.itemconfigure(
        right_panel_window,
        width=right_scroll_canvas.winfo_width()
    )

right_panel.bind("<Configure>", _update_right_scroll_region)
right_scroll_canvas.bind("<Configure>", _update_right_scroll_region)
right_scroll_canvas.configure(yscrollcommand=right_scrollbar.set)

right_scroll_canvas.pack(side="left", fill="both", expand=True)
right_scrollbar.pack(side="right", fill="y")

def _right_panel_mousewheel(event):
    # Windows uses delta in multiples of 120.
    right_scroll_canvas.yview_scroll(int(-event.delta / 120), "units")

def _bind_right_panel_wheel(widget):
    widget.bind("<MouseWheel>", _right_panel_mousewheel, add="+")
    for child in widget.winfo_children():
        _bind_right_panel_wheel(child)

right_scroll_canvas.bind("<Enter>", lambda event: _bind_right_panel_wheel(right_panel))

# 1. User-Friendly 3D Cube Creator (No Angles Required!)
cube_f = ttk.LabelFrame(right_panel, text=" Create Restricted 3D Cube (No Angles Needed) ", padding=8)
cube_f.pack(fill="x", pady=3)

var_enable_cube = tk.IntVar(value=1)
ttk.Checkbutton(
    cube_f, text="Flag 3D Cube as Restricted (Collision Guard ON)",
    variable=var_enable_cube, command=sync_cube_to_arduino
).pack(anchor="w", pady=2)

# Each cuboid face is entered independently in centimetres.
cube_entries = {}


def add_cube_bound_row(parent, axis_label, min_key, max_key, min_value, max_value):
    row = ttk.Frame(parent)
    row.pack(fill="x", pady=3)

    ttk.Label(row, text=axis_label, width=7).pack(side="left")
    ttk.Label(row, text="Min:", width=4).pack(side="left")

    min_box = tk.Spinbox(
        row, from_=-300.0, to=300.0, increment=0.5,
        width=8, format="%.1f"
    )
    min_box.delete(0, "end")
    min_box.insert(0, str(min_value))
    min_box.pack(side="left", padx=(0, 8))

    ttk.Label(row, text="Max:", width=4).pack(side="left")
    max_box = tk.Spinbox(
        row, from_=-300.0, to=300.0, increment=0.5,
        width=8, format="%.1f"
    )
    max_box.delete(0, "end")
    max_box.insert(0, str(max_value))
    max_box.pack(side="left")

    cube_entries[min_key] = min_box
    cube_entries[max_key] = max_box


# Initial cuboid is centred around the measured arm workspace.
add_cube_bound_row(cube_f, "X (cm)", "xmin", "xmax", -4.0, 4.0)
add_cube_bound_row(cube_f, "Y (cm)", "ymin", "ymax", 16.0, 24.0)
add_cube_bound_row(cube_f, "Z (cm)", "zmin", "zmax", 16.0, 24.0)

cube_dimensions_label = ttk.Label(
    cube_f,
    text="Dimensions: X=8.0 cm  Y=8.0 cm  Z=8.0 cm",
    font=("Consolas", 9, "bold")
)
cube_dimensions_label.pack(anchor="w", pady=4)

ttk.Label(
    cube_f,
    
    wraplength=390,
    foreground="#475569"
).pack(anchor="w", pady=2)

ttk.Button(
    cube_f,
    text="Preview & Send Restricted Cube to Arduino",
    command=sync_cube_to_arduino
).pack(fill="x", pady=5)


# 2. Manual Nudge & Gripper Controls (0-360 deg)
nudge_f = ttk.LabelFrame(right_panel, text=" Manual Testing [Keys: ←/→, ↓/↑, S/W] ", padding=6)
nudge_f.pack(fill="x", pady=4)

for label, idx in (("Base:", 0), ("Arm:", 1), ("Gripper:", 2)):
    row = ttk.Frame(nudge_f)
    row.pack(fill="x", pady=2)
    ttk.Label(row, text=label, width=8).pack(side="left")
    for d in (-15, -2, 2, 15):
        def nudge(delta=d, i=idx):
            vals = [cur_a1, cur_a2, cur_a3]
            vals[i] += delta
            send_command("J", *vals)
        ttk.Button(row, text=f"{d:+d}°", width=5, command=nudge).pack(side="left", padx=2)

g_row = ttk.Frame(nudge_f)
g_row.pack(fill="x", pady=3)
ttk.Button(g_row, text=f"Open Claw ({GRIPPER_OPEN_ANGLE}°)", command=lambda: send_command("J", cur_a1, cur_a2, GRIPPER_OPEN_ANGLE)).pack(side="left", expand=True, fill="x", padx=2)
ttk.Button(g_row, text=f"Close Claw ({GRIPPER_CLOSE_ANGLE}°)", command=lambda: send_command("J", cur_a1, cur_a2, GRIPPER_CLOSE_ANGLE)).pack(side="left", expand=True, fill="x", padx=2)

# 3. Coordinated Target Move & Collision Demo Presets
move_f = ttk.LabelFrame(right_panel, text=" Collision-Aware Move (0°–360°) ", padding=6)
move_f.pack(fill="x", pady=4)

in_row = ttk.Frame(move_f)
in_row.pack(pady=2)
ttk.Label(in_row, text="B:").pack(side="left")
e_a1 = ttk.Entry(in_row, width=4); e_a1.insert(0, "150"); e_a1.pack(side="left", padx=2)
ttk.Label(in_row, text="A:").pack(side="left")
e_a2 = ttk.Entry(in_row, width=4); e_a2.insert(0, "55"); e_a2.pack(side="left", padx=2)
ttk.Label(in_row, text="G:").pack(side="left")
e_a3 = ttk.Entry(in_row, width=4); e_a3.insert(0, "50"); e_a3.pack(side="left", padx=2)
ttk.Button(in_row, text="Plan & Move", command=trigger_smooth_move).pack(side="left", padx=4)

test_row = ttk.Frame(move_f)
test_row.pack(fill="x", pady=4)
ttk.Label(test_row, text="Test cube half-size (cm):").pack(side="left")
test_half_size = tk.StringVar(value="3.0")
ttk.Entry(test_row, textvariable=test_half_size, width=6).pack(side="left", padx=4)
ttk.Button(
    test_row,
    text="TEST: Put Target Inside Cube",
    command=test_target_inside_cube
).pack(side="left", padx=4, expand=True, fill="x")

p_row1 = ttk.Frame(move_f)
p_row1.pack(fill="x", pady=2)
ttk.Button(p_row1, text="Home (90°,90°)", command=lambda: send_command("M", 90, 90, cur_a3)).pack(side="left", expand=True, fill="x", padx=2)
ttk.Button(p_row1, text="Clear 3D Trail", command=lambda: [trail_points.clear(), draw_3d_scene()]).pack(side="left", expand=True, fill="x", padx=2)

p_row2 = ttk.Frame(move_f)
p_row2.pack(fill="x", pady=2)
ttk.Button(p_row2, text="Zone A (35°,55°)", command=lambda: send_command("M", 35, 55, cur_a3)).pack(side="left", expand=True, fill="x", padx=2)
ttk.Button(p_row2, text="Zone B (145°,55°)", command=lambda: send_command("M", 145, 55, cur_a3)).pack(side="left", expand=True, fill="x", padx=2)

draw_3d_scene()
refresh_ports()
root.after(100, _update_right_scroll_region)
root.after(150, lambda: _bind_right_panel_wheel(right_panel))
root.after(30, poll_telemetry)
root.after(45, jog_loop)
root.mainloop()