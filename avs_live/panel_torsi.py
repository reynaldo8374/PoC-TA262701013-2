import math
import time
import tkinter as tk
from tkinter import ttk

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger

from simulate_live import JOINTS, STEP_S, duration_steps, joint_limits


def signed(value, decimals):
    if abs(value) < 0.5 * 10 ** -decimals:
        value = 0.0
    return f"{value:+.{decimals}f}"


class TorquePanel:
    def __init__(self, root, node):
        self.root = root
        self.node = node
        self.publisher = node.create_publisher(Float64MultiArray, "/avs_sim/torque_cmd", 10)
        self.reset_client = node.create_client(Trigger, "/avs_sim/reset")
        self.gravity_client = node.create_client(SetBool, "/avs_sim/gravity_compensation")
        self.brake_client = node.create_client(SetBool, "/avs_sim/brake_after_step")
        self.subscription = node.create_subscription(JointState, "/joint_states", self.show_state, 1)
        self.component_subscription = node.create_subscription(
            Float64MultiArray, "/avs_sim/torque_components", self.show_components, 1)
        self.status_subscription = node.create_subscription(String, "/avs_sim/status", self.show_status, 1)
        self.last_sample = None
        self.paused = False

        root.title("AVS | Panel torsi")
        root.minsize(1060, 365)
        style = ttk.Style(root)
        style.theme_use("clam")
        style.configure("Title.TLabel", foreground="#172b42", font=("TkDefaultFont", 17, "bold"))
        style.configure("Column.TLabel", foreground="#314e67", font=("TkDefaultFont", 10, "bold"))
        style.configure("Number.TLabel", font=("TkFixedFont", 10))
        style.configure("Status.TLabel", foreground="#14654e")
        style.configure("Paused.TLabel", foreground="#a02a20")
        body = ttk.Frame(root, padding=18)
        body.pack(fill="both", expand=True)
        headers = ("Sendi", "Input (N·m)", "Durasi (s)", "Input aktif (N·m)", "Gravitasi (N·m)",
                   "Rem (N·m)", "Torsi total (N·m)", "Sudut (°)", "Kecepatan (°/s)", "Batas sudut (°)")
        columns = len(headers)
        ttk.Label(body, text="Kendali torsi AVS", style="Title.TLabel").grid(
            row=0, column=0, columnspan=columns, sticky="w")
        self.status = tk.StringVar(root, value="Menunggu data simulator")
        self.feedback = tk.StringVar(root)
        self.status_label = ttk.Label(body, textvariable=self.status, style="Status.TLabel")
        self.status_label.grid(row=1, column=0, columnspan=columns, sticky="w", pady=(3, 12))
        options = ttk.Frame(body)
        options.grid(row=2, column=0, columnspan=columns, sticky="ew", pady=(0, 12))
        self.gravity = tk.BooleanVar(root, value=True)
        self.gravity_button = ttk.Checkbutton(
            options, text="Kompensasi gravitasi", variable=self.gravity,
            command=lambda: self.set_switch(self.gravity_client, self.gravity_button, self.gravity))
        self.gravity_button.pack(side="left")
        self.brake = tk.BooleanVar(root, value=True)
        self.brake_button = ttk.Checkbutton(
            options, text="Rem setelah step", variable=self.brake,
            command=lambda: self.set_switch(self.brake_client, self.brake_button, self.brake))
        self.brake_button.pack(side="left", padx=(20, 0))
        for column, header in enumerate(headers):
            ttk.Label(body, text=header, style="Column.TLabel").grid(
                row=3, column=column, padx=(0, 9), pady=(0, 6), sticky="w")
            body.columnconfigure(column, weight=int(column > 0))
        ttk.Separator(body).grid(row=4, column=0, columnspan=columns, sticky="ew")

        lower, upper = joint_limits()
        self.inputs = []
        self.durations = []
        self.readouts = []
        for row, (name, min_rad, max_rad) in enumerate(zip(JOINTS, lower, upper), start=5):
            ttk.Label(body, text=name, style="Column.TLabel").grid(row=row, column=0, sticky="w")
            command = tk.StringVar(root, value="0.00")
            duration = tk.StringVar(root, value="0.20")
            for column, variable in enumerate((command, duration), start=1):
                entry = ttk.Entry(body, width=9, textvariable=variable, justify="right")
                entry.grid(row=row, column=column, sticky="w", pady=4)
                entry.bind("<Return>", lambda _event: self.apply())
            self.inputs.append(command)
            self.durations.append(duration)
            values = [tk.StringVar(root, value="-") for _ in range(6)]
            for column, value in enumerate(values, start=3):
                ttk.Label(body, textvariable=value, width=9, anchor="e", style="Number.TLabel").grid(
                    row=row, column=column, sticky="w")
            bounds = f"{math.degrees(min_rad):+.0f} … {math.degrees(max_rad):+.0f}"
            ttk.Label(body, text=bounds, style="Number.TLabel").grid(row=row, column=columns - 1, sticky="w")
            self.readouts.append(values)

        buttons = ttk.Frame(body)
        buttons.grid(row=10, column=0, columnspan=columns, sticky="w", pady=(14, 6))
        ttk.Button(buttons, text="Jalankan step", command=self.apply).pack(side="left")
        ttk.Button(buttons, text="Step tanpa kompensasi",
                   command=lambda: self.apply(without_gravity=True)).pack(side="left", padx=(8, 0))
        ttk.Button(buttons, text="Nolkan input", command=self.zero).pack(side="left", padx=8)
        self.reset_button = ttk.Button(buttons, text="Reset pose", command=self.reset)
        self.reset_button.pack(side="left", padx=8)
        ttk.Label(body, textvariable=self.feedback, wraplength=850).grid(
            row=11, column=0, columnspan=columns, sticky="w")

    def show_state(self, message):
        indices = {name: index for index, name in enumerate(message.name)}
        count = len(message.name)
        if len(message.position) != count or any(name not in indices for name in JOINTS):
            return
        self.last_sample = time.monotonic()
        has_velocity = len(message.velocity) == count
        has_effort = len(message.effort) == count
        self.paused = not has_velocity and not has_effort
        for name, (active, gravity, brake, effort, position, velocity) in zip(JOINTS, self.readouts):
            index = indices[name]
            effort.set(signed(message.effort[index], 3) if has_effort else "–")
            position.set(signed(math.degrees(message.position[index]), 2))
            velocity.set(signed(math.degrees(message.velocity[index]), 2) if has_velocity else "–")
            if self.paused:
                active.set("–")
                gravity.set("–")
                brake.set("-")

    def show_components(self, message):
        count = len(JOINTS)
        if len(message.data) != 2 + 3 * count:
            return
        gravity_flag, *values = message.data
        brake_flag = values[2 * count]
        if not self.gravity_button.instate(["disabled"]):
            self.gravity.set(bool(gravity_flag))
        if not self.brake_button.instate(["disabled"]):
            self.brake.set(bool(brake_flag))
        if self.paused:
            return
        for row, active, gravity, brake in zip(
                self.readouts, values[:count], values[count:2 * count], values[2 * count + 1:]):
            row[0].set(signed(active, 3))
            row[1].set(signed(gravity, 3))
            row[2].set(signed(brake, 3))

    def show_status(self, message):
        self.status.set(message.data)
        self.status_label.configure(style="Paused.TLabel" if self.paused else "Status.TLabel")

    def send(self, values, *, allow_paused=False):
        if self.paused and not allow_paused:
            self.feedback.set("Aktifkan kompensasi atau klik Reset pose untuk melanjutkan.")
            return False
        if self.publisher.get_subscription_count() == 0:
            self.feedback.set("Menunggu simulator. Coba lagi setelah simulator siap.")
            return False
        self.publisher.publish(Float64MultiArray(data=values))
        return True

    def apply(self, *, without_gravity=False):
        try:
            values = [float(value.get().strip().replace(",", ".")) for value in self.inputs]
        except ValueError:
            self.feedback.set("Isi setiap kolom torsi dengan angka.")
            return
        if not all(math.isfinite(value) for value in values):
            self.feedback.set("Isi setiap kolom torsi dengan angka berhingga.")
            return
        if not any(values):
            self.feedback.set("Isi torsi selain nol pada setidaknya satu sendi.")
            return
        durations = [0.0] * len(JOINTS)
        longest_step = 0
        for index, (name, torque, field) in enumerate(zip(JOINTS, values, self.durations)):
            if torque == 0.0:
                continue
            try:
                duration = float(field.get().strip().replace(",", "."))
            except ValueError:
                self.feedback.set(f"Isi durasi {name} dalam detik.")
                return
            try:
                longest_step = max(longest_step, duration_steps(duration))
            except ValueError as error:
                self.feedback.set(f"{name} · {error}")
                return
            durations[index] = duration
        command = [*values, *durations]
        mode = ""
        if without_gravity:
            command.append(0.0)
            mode = " tanpa kompensasi gravitasi"
        if self.send(command):
            self.feedback.set(f"Step{mode} dikirim. Durasi terlama {longest_step * STEP_S:.3f} s.")

    def clear_inputs(self):
        for value in self.inputs:
            value.set("0.00")

    def zero(self):
        if self.send([0.0] * len(JOINTS), allow_paused=True):
            self.clear_inputs()
            self.feedback.set("Input torsi kembali nol.")

    def set_switch(self, client, button, variable):
        enabled = variable.get()
        if not client.service_is_ready():
            variable.set(not enabled)
            self.feedback.set("Menunggu layanan simulator.")
            return
        button.state(["disabled"])

        def finish(future):
            button.state(["!disabled"])
            if not self.show_service_result(future):
                variable.set(not enabled)

        future = client.call_async(SetBool.Request(data=enabled))
        future.add_done_callback(finish)

    def reset(self):
        if not self.reset_client.service_is_ready():
            self.feedback.set("Menunggu layanan reset simulator.")
            return
        self.reset_button.state(["disabled"])
        future = self.reset_client.call_async(Trigger.Request())
        future.add_done_callback(self.finish_reset)

    def finish_reset(self, future):
        self.reset_button.state(["!disabled"])
        if self.show_service_result(future):
            self.clear_inputs()

    def show_service_result(self, future):
        try:
            result = future.result()
        except Exception:
            self.feedback.set("Layanan simulator gagal. Cek terminal ROS.")
            return False
        self.feedback.set(result.message)
        return result.success

    def poll(self):
        if not rclpy.ok():
            self.root.destroy()
            return
        try:
            for _ in range(4):
                rclpy.spin_once(self.node, timeout_sec=0)
        except ExternalShutdownException:
            self.root.destroy()
            return
        if self.last_sample is not None and time.monotonic() - self.last_sample > 1.0:
            self.last_sample = None
            self.paused = False
            self.status.set("Menunggu data simulator")
            self.status_label.configure(style="Status.TLabel")
            for row in self.readouts:
                for value in row:
                    value.set("–")
        self.root.after(10, self.poll)


def main():
    rclpy.init()
    node = None
    try:
        node = Node("avs_torque_panel")
        root = tk.Tk()
        panel = TorquePanel(root, node)
        root.after(0, panel.poll)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
