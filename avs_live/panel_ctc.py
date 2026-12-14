import math
import tkinter as tk
from tkinter import ttk

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException

from computed_torque import COMPUTED_TORQUE, METHODS, ComputedTorque
from simulasi_avs import solve_tip_position, tip_position
from simulate_live import J3_PULSE_NM, J3_PULSE_S, LiveSimulation, STEP_S


POST_TRACKING_S = 0.5


def read_number(field):
    return float(field.get().strip().replace(",", "."))


class ComputedTorquePanel:
    def __init__(self, root, simulator):
        self.root = root
        self.simulator = simulator
        self.controller = simulator.controller
        self.rows = []
        self.samples = []
        self.recording = False
        self.conditions = None
        self.runs = {}
        self.latest_method = None

        root.title("AVS | Kendali posisi")
        frame = ttk.Frame(root, padding=16)
        frame.pack(fill="both", expand=True)
        self.duration = tk.StringVar(root, value="2.0")
        self.method = tk.StringVar(root, value=COMPUTED_TORQUE)
        self.disturbance = tk.BooleanVar(root, value=False)
        self.targets = ttk.Notebook(frame)
        self.targets.grid(row=0, column=0, columnspan=5, sticky="ew", pady=(0, 8))
        self.joint_tab = ttk.Frame(self.targets, padding=8)
        self.xyz_tab = ttk.Frame(self.targets, padding=8)
        self.targets.add(self.joint_tab, text="Sudut sendi")
        self.targets.add(self.xyz_tab, text="Posisi ujung (XYZ)")
        default_angles = np.rad2deg(simulator.initial)
        default_angles[simulator.j3] = -20
        self.joint_targets = self.target_fields(self.joint_tab, simulator.names, default_angles, "°")
        default_xyz = tip_position(simulator.initial) + [-0.04, 0.04, 0.05]
        self.xyz_targets = self.target_fields(self.xyz_tab, ("X", "Y", "Z"), default_xyz, "m")
        ttk.Label(self.xyz_tab, text="Koordinat terhadap base_link").grid(row=2, column=0, columnspan=3, sticky="w")
        ttk.Label(frame, text="Durasi (s)").grid(row=1, column=0, sticky="w")
        ttk.Entry(frame, width=12, textvariable=self.duration).grid(row=2, column=0, sticky="w")
        ttk.Label(frame, text="Controller").grid(row=1, column=1, sticky="w")
        ttk.Combobox(frame, textvariable=self.method, values=METHODS, state="readonly", width=20).grid(
            row=2, column=1, columnspan=3, sticky="w")
        ttk.Checkbutton(frame, variable=self.disturbance,
                        text=f"Gangguan J3 +{J3_PULSE_NM:.2f} N·m selama {J3_PULSE_S:.2f} s").grid(
            row=3, column=0, columnspan=5, sticky="w", pady=(8, 0))

        headers = ("Sendi", "Referensi (°)", "Sudut (°)", "Kecepatan (°/s)", "Torsi (N·m)")
        for column, label in enumerate(headers):
            ttk.Label(frame, text=label).grid(row=4, column=column, sticky="w", padx=(0, 16), pady=(14, 4))
        for row, name in enumerate(simulator.names, start=5):
            ttk.Label(frame, text=name).grid(row=row, column=0, sticky="w")
            values = [tk.StringVar(root) for _ in range(4)]
            for column, value in enumerate(values, start=1):
                ttk.Label(frame, textvariable=value, width=12, anchor="e").grid(row=row, column=column, sticky="w")
            self.rows.append(values)

        buttons = ttk.Frame(frame)
        buttons.grid(row=10, column=0, columnspan=5, sticky="w", pady=(14, 6))
        self.run_button = ttk.Button(buttons, text="Jalankan dari pose awal", command=self.start)
        self.run_button.pack(side="left")
        ttk.Button(buttons, text="Reset pose", command=self.reset).pack(side="left", padx=8)
        self.plot_button = ttk.Button(buttons, text="Bandingkan hasil", command=self.show_plot, state="disabled")
        self.plot_button.pack(side="left")
        self.status = tk.StringVar(root, value="Siap di pose awal")
        ttk.Label(frame, textvariable=self.status, wraplength=500).grid(row=11, column=0, columnspan=5, sticky="w")
        self.xyz_status = tk.StringVar(root)
        ttk.Label(frame, textvariable=self.xyz_status).grid(row=12, column=0, columnspan=5, sticky="w", pady=(6, 0))
        self.update_display()

    def target_fields(self, frame, labels, defaults, unit):
        fields = []
        for column, (label, default) in enumerate(zip(labels, defaults)):
            ttk.Label(frame, text=f"{label} ({unit})").grid(row=0, column=column, sticky="w")
            value = tk.StringVar(self.root, value=f"{default:.3f}")
            ttk.Entry(frame, width=9, textvariable=value).grid(row=1, column=column, padx=(0, 8), sticky="w")
            fields.append(value)
        return fields

    def start(self):
        xyz_mode = self.targets.select() == str(self.xyz_tab)
        fields = self.xyz_targets if xyz_mode else self.joint_targets
        try:
            values = np.array([read_number(field) for field in fields])
            duration = read_number(self.duration)
        except ValueError:
            self.status.set("Isi target dan durasi dengan angka.")
            return
        if not np.all(np.isfinite(values)) or not math.isfinite(duration):
            self.status.set("Isi target dan durasi dengan angka berhingga.")
            return
        if duration < STEP_S:
            self.status.set(f"Durasi minimum satu langkah simulasi ({STEP_S:g} s).")
            return
        duration_steps = duration / STEP_S
        if not math.isfinite(duration_steps):
            self.status.set("Durasi terlalu besar untuk dikonversi ke langkah simulasi.")
            return

        lower, upper = self.simulator.lower, self.simulator.upper
        if xyz_mode:
            try:
                target = solve_tip_position(values, self.simulator.initial, lower, upper)
            except ValueError as exc:
                self.status.set(str(exc))
                return
        else:
            target = np.deg2rad(values)
            # The URDF limits are rounded in radians, so allow round-off at the endpoints.
            outside = np.flatnonzero((target < lower - 1e-10) | (target > upper + 1e-10))
            if outside.size:
                joint = outside[0]
                self.status.set(f"Batas {self.simulator.names[joint]} {math.degrees(lower[joint]):.1f}° "
                                f"hingga {math.degrees(upper[joint]):.1f}°.")
                return
            target = np.clip(target, lower, upper)

        disturbance_step = round(duration_steps / 2) if self.disturbance.get() else None
        conditions = (tuple(target), duration, disturbance_step)
        if conditions != self.conditions:
            self.runs.clear()
            self.latest_method = None
            self.conditions = conditions
        self.reset()
        self.controller.set_target(target, duration, self.method.get())
        if disturbance_step is not None:
            self.simulator.schedule_j3_disturbance(disturbance_step)
        self.recording = True
        self.run_button.state(["disabled"])
        self.plot_button.state(["disabled"])
        self.status.set(f"{self.controller.method} sedang mengikuti lintasan sendi")
        self.update_display()

    def reset(self):
        self.simulator.reset_state()
        self.samples = []
        self.recording = False
        self.run_button.state(["!disabled"])
        self.update_plot_button()
        self.status.set("Siap di pose awal")
        self.update_display()

    def update_display(self):
        sim = self.simulator
        t = sim.steps * STEP_S
        reference = self.controller.reference(t)[0]
        for row, values in zip(self.rows, zip(np.rad2deg(reference), np.rad2deg(sim.q),
                                               np.rad2deg(sim.dq), sim.effort)):
            for field, value in zip(row, values):
                field.set(f"{value:.3f}")
        xyz = ", ".join(f"{value:.4f}" for value in tip_position(sim.q))
        target_xyz = ", ".join(f"{value:.4f}" for value in tip_position(self.controller.goal))
        self.xyz_status.set(f"Ujung ({xyz}) m    Target ({target_xyz}) m")

        new_sample = self.recording and (not self.samples or t > self.samples[-1][0])
        if new_sample:
            self.samples.append((t, reference.copy(), sim.q.copy(), sim.dq.copy(), sim.effort.copy()))

        if sim.paused:
            self.recording = False
            self.run_button.state(["!disabled"])
            self.update_plot_button()
            self.status.set(f"{sim.pause_reason} Simulasi dijeda.")
        elif self.recording and t >= self.controller.duration + POST_TRACKING_S:
            self.recording = False
            self.run_button.state(["!disabled"])
            self.latest_method = self.controller.method
            self.runs[self.latest_method] = self.samples
            self.plot_button.state(["!disabled"])
            peaks = np.max([np.abs(sample[1] - sample[2]) for sample in self.samples], axis=0)
            joint = int(np.argmax(peaks))
            self.status.set(f"{self.latest_method} selesai. Error puncak {sim.names[joint]} {math.degrees(peaks[joint]):.3f}°.")

    def update_plot_button(self):
        self.plot_button.state(["!disabled"] if self.runs else ["disabled"])

    def show_plot(self):
        from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
        from matplotlib.figure import Figure

        time, reference, q, dq, torque = map(np.asarray, zip(*self.runs[self.latest_method]))
        _, duration, disturbance_step = self.conditions
        window = tk.Toplevel(self.root)
        window.title("Akhir uji kendali posisi | AVS")
        figure = Figure(figsize=(8, 7), layout="constrained")
        angle, error, speed, effort = figure.subplots(4, sharex=True)
        for name, position, ref in zip(self.simulator.names, np.rad2deg(q).T, np.rad2deg(reference).T):
            line, = angle.plot(time, position, label=name)
            angle.plot(time, ref, "--", color=line.get_color(), linewidth=1)
        angle.set_title(f"{self.latest_method} · referensi bergaris putus-putus", loc="left", fontsize=10)
        for method in METHODS:
            if method in self.runs:
                times, refs, angles, _, _ = map(np.asarray, zip(*self.runs[method]))
                error.plot(times, np.max(np.abs(np.rad2deg(refs - angles)), axis=1), label=method)
        if disturbance_step is not None:
            start = disturbance_step * STEP_S
            error.axvspan(start, start + J3_PULSE_S, alpha=0.25, color="gray", label="Gangguan J3")
        torque_time = np.maximum(time - STEP_S, 0.0)
        for name, velocity, values in zip(self.simulator.names, np.rad2deg(dq).T, torque.T):
            speed.plot(time, velocity, label=name)
            effort.plot(torque_time, values, label=name)
        angle.set_ylabel("Sudut (°)")
        error.set_ylabel("Error sendi maks (°)")
        speed.set_ylabel("Kecepatan (°/s)")
        effort.set_ylabel("Torsi perintah (N·m)")
        effort.set_xlabel("Waktu simulasi (s)")
        for axis in (angle, error, speed, effort):
            axis.axvline(duration, color="0.6", linewidth=1)
            axis.grid(alpha=0.25)
            axis.legend(loc="upper right", ncols=5)
        canvas = FigureCanvasTkAgg(figure, master=window)
        canvas.get_tk_widget().pack(fill="both", expand=True)
        canvas.draw()

    def poll(self):
        if not rclpy.ok():
            self.root.destroy()
            return
        steps = self.simulator.steps
        paused = self.simulator.paused
        try:
            rclpy.spin_once(self.simulator, timeout_sec=0)
        except ExternalShutdownException:
            self.root.destroy()
            return
        if self.simulator.steps != steps or self.simulator.paused != paused:
            self.update_display()
        self.root.after(5, self.poll)


def main():
    rclpy.init()
    simulator = None
    try:
        simulator = LiveSimulation(ComputedTorque())
        root = tk.Tk()
        panel = ComputedTorquePanel(root, simulator)
        root.after(0, panel.poll)
        root.mainloop()
    except KeyboardInterrupt:
        pass
    finally:
        if simulator is not None:
            simulator.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
