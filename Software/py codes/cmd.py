
import math
import tkinter as tk
from tkinter import ttk
from coppeliasim_zmqremoteapi_client import RemoteAPIClient

# =========================================================
# CONFIGURATION
# =========================================================
HOST = "localhost"
PORT = 23000

JOINT_NAMES = [
    "/rotate_base_joint",
    "/arm_joint",
    "/forearm_joint",
]

# Add/remove aliases here if your imported scene uses different names.
ROBOT_OBJECT_NAMES = [
    "/base_link_respondable",
    "/base_link",
    "/rotate_base_Link",
    "/rotate_base_Link_respondable",
    "/arm_Link",
    "/arm_Link_respondable",
    "/forearm_Link",
    "/forearm_Link_respondable",
    "/rotate_base_joint",
    "/arm_joint",
    "/forearm_joint",
]

# =========================================================
# CONNECT
# =========================================================
client = RemoteAPIClient(host=HOST, port=PORT)
sim = client.require("sim")

def find_object(path):
    try:
        return sim.getObject(path)
    except Exception:
        return None

joints = [sim.getObject(name) for name in JOINT_NAMES]

# Find all known robot components, without duplicate handles.
robot_objects = []
for name in ROBOT_OBJECT_NAMES:
    handle = find_object(name)
    if handle is not None and handle not in robot_objects:
        robot_objects.append(handle)

base = find_object("/base_link_respondable")
if base is None:
    base = find_object("/base_link")

if base is None:
    raise RuntimeError(
        "Cannot find the base. Check the base object alias in CoppeliaSim."
    )

if not robot_objects:
    raise RuntimeError("No robot objects found.")

# Disable gravity globally.
sim.setArrayParam(sim.arrayparam_gravity, [0.0, 0.0, 0.0])

# Save the initial world poses of all robot components.
initial_poses = {}
for obj in robot_objects:
    initial_poses[obj] = (
        sim.getObjectPosition(obj, -1),
        sim.getObjectOrientation(obj, -1)
    )

base_initial_pos = sim.getObjectPosition(base, -1)
base_initial_ori = sim.getObjectOrientation(base, -1)

# Start GUI from the current base pose.
target_x, target_y, target_z = base_initial_pos
target_yaw = math.degrees(base_initial_ori[2])

sim.startSimulation()

# =========================================================
# ARM CONTROL
# =========================================================
def set_joint(index, degrees):
    try:
        sim.setJointPosition(
            joints[index],
            math.radians(float(degrees))
        )
        status.set(f"{JOINT_NAMES[index]} = {float(degrees):.1f} deg")
    except Exception as exc:
        status.set(f"Joint error: {exc}")

# =========================================================
# MOVE WHOLE ROBOT AS A RIGID ASSEMBLY
# =========================================================
def move_robot(new_x, new_y, new_z, new_yaw_deg):
    global target_x, target_y, target_z, target_yaw

    try:
        dx = new_x - target_x
        dy = new_y - target_y
        dz = new_z - target_z
        dyaw = math.radians(new_yaw_deg - target_yaw)

        # Current base position is the rotation centre.
        pivot = sim.getObjectPosition(base, -1)
        c = math.cos(dyaw)
        s = math.sin(dyaw)

        # Apply the incremental rigid transform to every robot object.
        new_poses = {}
        for obj in robot_objects:
            p = sim.getObjectPosition(obj, -1)
            ori = sim.getObjectOrientation(obj, -1)

            rx = p[0] - pivot[0]
            ry = p[1] - pivot[1]

            new_p = [
                pivot[0] + c * rx - s * ry + dx,
                pivot[1] + s * rx + c * ry + dy,
                p[2] + dz
            ]

            new_ori = [
                ori[0],
                ori[1],
                ori[2] + dyaw
            ]
            new_poses[obj] = (new_p, new_ori)

        # Set world poses explicitly, so disconnected imported objects
        # are moved too.
        for obj, (p, ori) in new_poses.items():
            sim.setObjectPosition(obj, -1, p)

        for obj, (p, ori) in new_poses.items():
            sim.setObjectOrientation(obj, -1, ori)

        target_x, target_y, target_z = new_x, new_y, new_z
        target_yaw = new_yaw_deg

        status.set(
            f"Drone: X={new_x:.2f}, Y={new_y:.2f}, Z={new_z:.2f}, "
            f"Yaw={new_yaw_deg:.1f} deg"
        )

    except Exception as exc:
        status.set(f"Pose error: {exc}")

# =========================================================
# GUI
# =========================================================
root = tk.Tk()
root.title("Drone + Arm Controller")
root.geometry("560x690")

status = tk.StringVar(value="Connected to CoppeliaSim")

def add_slider(parent, label, minimum, maximum, initial,
               resolution, callback, unit=""):
    frame = ttk.Frame(parent)
    frame.pack(fill="x", padx=12, pady=5)

    ttk.Label(frame, text=label, width=17).pack(side="left")
    value_label = ttk.Label(frame, width=9)
    value_label.pack(side="right")

    def changed(value):
        v = float(value)
        value_label.config(text=f"{v:.2f}{unit}")
        callback(v)

    slider = tk.Scale(
        frame,
        from_=minimum,
        to=maximum,
        resolution=resolution,
        orient="horizontal",
        showvalue=False,
        command=changed
    )
    slider.set(initial)
    slider.pack(side="left", fill="x", expand=True)
    value_label.config(text=f"{initial:.2f}{unit}")
    return slider

ttk.Label(
    root, text="ARM JOINTS", font=("Arial", 12, "bold")
).pack(pady=(12, 4))

for i, name in enumerate(["Base rotation", "Arm", "Forearm"]):
    add_slider(
        root, name, -90, 90, 0, 1,
        lambda value, idx=i: set_joint(idx, value), " deg"
    )

ttk.Separator(root).pack(fill="x", padx=12, pady=12)

ttk.Label(
    root, text="WHOLE ROBOT POSITION", font=("Arial", 12, "bold")
).pack(pady=4)

def pose_changed(_=None):
    move_robot(
        x_slider.get(),
        y_slider.get(),
        z_slider.get(),
        yaw_slider.get()
    )

x_slider = add_slider(
    root, "World X", -5, 5, target_x, 0.05, pose_changed, " m"
)
y_slider = add_slider(
    root, "World Y", -5, 5, target_y, 0.05, pose_changed, " m"
)
z_slider = add_slider(
    root, "World Z", 0, 5, target_z, 0.05, pose_changed, " m"
)
yaw_slider = add_slider(
    root, "Yaw", -180, 180, target_yaw, 1, pose_changed, " deg"
)

ttk.Label(
    root, textvariable=status, wraplength=520
).pack(padx=10, pady=15)

def close_gui():
    try:
        sim.stopSimulation()
    except Exception:
        pass
    root.destroy()

root.protocol("WM_DELETE_WINDOW", close_gui)
root.mainloop()
