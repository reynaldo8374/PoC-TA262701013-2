from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64, Float64MultiArray, String
from std_srvs.srv import SetBool, Trigger

from simulasi_avs import ACTIVE_JOINTS, INITIAL, mechanical_terms, velocity_torque


STEP_S = 0.005
STEPS_PER_FRAME = 4
BRAKING_TIME_CONSTANT_S = 0.25
J3_PULSE_NM = 0.20
J3_PULSE_S = 0.16
J3_PULSE_STEPS = round(J3_PULSE_S / STEP_S)
JOINTS = tuple(f"J{index}" for index in range(1, ACTIVE_JOINTS + 1))
PLOT_SIGNALS = (
    "input_nm", "gravity_nm", "total_nm", "angle_deg", "velocity_deg_s",
    "angle_min_deg", "angle_max_deg", "braking_nm",
)


def joint_limits():
    robot = ET.parse(Path(__file__).with_name("avs_stik.urdf"))
    limits = [robot.find(f"./joint[@name='{name}']/limit").attrib for name in JOINTS]
    return tuple(np.array([float(limit[key]) for limit in limits]) for key in ("lower", "upper"))


def duration_steps(seconds):
    steps = seconds / STEP_S
    if not np.isfinite(steps) or steps < 1:
        raise ValueError(f"Durasi harus berhingga dan minimal {STEP_S:g} s.")
    return round(steps)


def braking_torque(mass_matrix, dq):
    # Inertia scaling gives each joint the same velocity decay time in simulation.
    return -(mass_matrix @ dq) / BRAKING_TIME_CONSTANT_S


def acceleration(q, dq, torque, *, compensate_gravity=False, braking=False):
    mass_matrix, gravity, _ = mechanical_terms(q)
    net_torque = torque - velocity_torque(q, dq)
    if not compensate_gravity:
        net_torque -= gravity
    if braking:
        net_torque += braking_torque(mass_matrix, dq)
    return np.linalg.solve(mass_matrix, net_torque)


def midpoint_step(q, dq, torque, *, compensate_gravity=False, braking=False):
    """Advance the dynamics by one fixed step, evaluating its slope at the midpoint."""
    ddq = acceleration(q, dq, torque, compensate_gravity=compensate_gravity, braking=braking)
    dq_half = dq + (STEP_S / 2) * ddq
    q_half = q + (STEP_S / 2) * dq
    ddq_half = acceleration(q_half, dq_half, torque,
                            compensate_gravity=compensate_gravity, braking=braking)
    return q + STEP_S * dq_half, dq + STEP_S * ddq_half


class LiveSimulation(Node):
    def __init__(self, controller=None):
        super().__init__("avs_live")
        self.controller = controller
        self.names = list(JOINTS)
        self.j3 = self.names.index("J3")
        self.lower, self.upper = joint_limits()
        self.lower_deg = np.rad2deg(self.lower)
        self.upper_deg = np.rad2deg(self.upper)
        self.initial = INITIAL[:ACTIVE_JOINTS]
        self.gravity_compensation = True
        self.brake_enabled = True
        self.reset_state()

        self.publisher = self.create_publisher(JointState, "/joint_states", 10)
        self.torque_publisher = self.create_publisher(Float64MultiArray, "/joint_torques", 10)
        if self.controller is None:
            self.create_subscription(Float64MultiArray, "/avs_sim/torque_cmd", self.set_command, 10)
            self.create_service(Trigger, "/avs_sim/reset", self.reset)
            self.create_service(SetBool, "/avs_sim/gravity_compensation", self.set_gravity)
            self.create_service(SetBool, "/avs_sim/brake_after_step", self.set_brake)
            self.components_publisher = self.create_publisher(
                Float64MultiArray, "/avs_sim/torque_components", 10)
            self.status_publisher = self.create_publisher(String, "/avs_sim/status", 10)
            self.plot_publishers = [
                [self.create_publisher(Float64, f"/avs_sim/plot/{name}/{signal}", 5)
                 for name in self.names]
                for signal in PLOT_SIGNALS
            ]
            self.get_logger().info("Siap menerima perintah torsi J1–J5 di /avs_sim/torque_cmd.")
        else:
            self.position_publisher = self.create_publisher(Float64, "/avs_sim/j3_position_deg", 10)
            self.reference_publisher = self.create_publisher(Float64, "/avs_sim/j3_reference_deg", 10)
            self.error_publisher = self.create_publisher(Float64, "/avs_sim/j3_error_deg", 10)
        self.create_timer(STEPS_PER_FRAME * STEP_S, self.advance)

    def reset_state(self):
        self.q = self.initial.copy()
        self.dq = np.zeros(ACTIVE_JOINTS)
        self.command = np.zeros(ACTIVE_JOINTS)
        self.step_end_by_joint = {}
        self.brake_phase = False
        self.plot_pending = False
        self.disturbance_steps = range(0)
        self.paused = False
        self.at_angle_limit = False
        self.pause_reason = ""
        self.steps = 0
        self.effort = mechanical_terms(self.q)[1] if self.gravity_compensation else self.command.copy()
        if self.controller is not None:
            self.controller.reset(self.q)

    def schedule_j3_disturbance(self, first_step):
        self.disturbance_steps = range(first_step, first_step + J3_PULSE_STEPS)

    def set_gravity(self, request, response):
        if self.paused and not self.at_angle_limit:
            response.message = "Reset pose setelah gangguan solver."
            return response
        self.gravity_compensation = request.data
        response.success = True
        if request.data and self.at_angle_limit:
            self.resume_at_current_pose()
            response.message = "Kompensasi aktif. Simulasi dilanjutkan dari pose saat ini."
            return response
        response.message = ("Kompensasi gravitasi aktif." if request.data
                            else "Kompensasi gravitasi nonaktif.")
        return response

    def set_command(self, message):
        values = np.asarray(message.data, dtype=float)
        count = len(values)
        joint_count = ACTIVE_JOINTS
        shared_duration = count in (joint_count + 1, joint_count + 2)
        individual_durations = count in (2 * joint_count, 2 * joint_count + 1)
        valid_count = count == joint_count or shared_duration or individual_durations
        if not valid_count or not np.all(np.isfinite(values)):
            self.get_logger().warning("Kirim lima torsi, dengan satu atau lima durasi opsional.")
            return
        torque = values[:joint_count]
        gravity_mode = None
        if count in (joint_count + 2, 2 * joint_count + 1):
            gravity_mode = values[-1]
            if gravity_mode not in (0.0, 1.0):
                self.get_logger().warning("Mode kompensasi untuk step harus 0 atau 1.")
                return
        end_by_joint = {}
        try:
            if shared_duration:
                end_step = self.steps + duration_steps(float(values[joint_count]))
                end_by_joint = dict.fromkeys(range(joint_count), end_step)
            elif individual_durations:
                end_by_joint = {
                    index: self.steps + duration_steps(float(seconds))
                    for index, seconds in enumerate(values[joint_count:2 * joint_count])
                    if torque[index] != 0.0
                }
        except ValueError as error:
            self.get_logger().warning(str(error))
            return
        if self.paused:
            if (self.at_angle_limit and self.gravity_compensation and gravity_mode != 0.0
                    and not torque.any()):
                self.resume_at_current_pose()
            else:
                self.get_logger().warning("Simulasi dijeda. Aktifkan kompensasi atau reset pose.")
                return
        if gravity_mode is not None:
            # Apply gravity and the step in one callback so integration sees both together.
            self.gravity_compensation = bool(gravity_mode)
        self.brake_phase = (not end_by_joint and not torque.any()
                            and (bool(self.step_end_by_joint) or self.brake_phase))
        self.command = torque.copy()
        self.step_end_by_joint = end_by_joint
        self.plot_pending = True

    def set_brake(self, request, response):
        self.brake_enabled = request.data
        response.success = True
        response.message = ("Rem setelah step aktif." if request.data else "Rem setelah step nonaktif.")
        return response

    def reset(self, _request, response):
        self.gravity_compensation = True
        self.reset_state()
        response.success = True
        response.message = "Pose awal dipulihkan. Kompensasi aktif, input kembali nol."
        return response

    def resume_at_current_pose(self):
        self.paused = False
        self.at_angle_limit = False
        self.pause_reason = ""

    def pause(self, reason, *, angle_limit=False):
        self.paused = True
        self.at_angle_limit = angle_limit
        self.pause_reason = reason
        if self.controller is None:
            self.dq.fill(0.0)
            self.command.fill(0.0)
            self.step_end_by_joint.clear()
            self.brake_phase = False
        reset = "Panggil /avs_sim/reset." if self.controller is None else "Klik Reset pose di panel."
        self.get_logger().warning(f"{reason} Simulasi dijeda. {reset}")

    def advance(self):
        if self.controller is None and self.plot_pending:
            self.publish_manual_readout()
            self.plot_pending = False
        for _ in range(STEPS_PER_FRAME):
            if self.paused:
                break
            try:
                if self.controller is None:
                    # The feedforward cancels g(q) at each integration stage.
                    q, dq = midpoint_step(self.q, self.dq, self.command,
                                          compensate_gravity=self.gravity_compensation,
                                          braking=self.brake_enabled and self.brake_phase)
                else:
                    torque = self.controller.torque(self.steps * STEP_S, self.q, self.dq)
                    applied = torque
                    if self.steps in self.disturbance_steps:
                        # The disturbance acts on the plant, separate from controller effort.
                        applied = torque.copy()
                        applied[self.j3] += J3_PULSE_NM
                    q, dq = midpoint_step(self.q, self.dq, applied)
            except (FloatingPointError, np.linalg.LinAlgError, ValueError):
                self.pause("Solver gagal melanjutkan hitungan.")
                break
            if not np.all(np.isfinite(q)) or not np.all(np.isfinite(dq)):
                self.pause("Hasil integrasi tidak berhingga.")
                break
            outside = np.flatnonzero((q < self.lower) | (q > self.upper))
            if outside.size:
                index = outside[0]
                at_upper = q[index] > self.upper[index]
                limit = self.upper_deg[index] if at_upper else self.lower_deg[index]
                self.dq.fill(0)
                self.pause(f"{self.names[index]} mencapai batas {'atas' if at_upper else 'bawah'} "
                           f"{limit:+.0f}°.", angle_limit=True)
                break

            self.q, self.dq = q, dq
            if self.controller is not None:
                self.effort = torque
            self.steps += 1
            if self.step_end_by_joint:
                expired = [joint for joint, end in self.step_end_by_joint.items() if self.steps >= end]
                for joint in expired:
                    self.command[joint] = 0.0
                    del self.step_end_by_joint[joint]
                if not self.step_end_by_joint:
                    self.brake_phase = True

        if self.controller is None:
            self.publish_manual_readout()
        message = JointState()
        message.header.stamp = self.get_clock().now().to_msg()
        message.name = self.names
        message.position = self.q.tolist()
        if not self.paused:
            message.velocity = self.dq.tolist()
            message.effort = self.effort.tolist()
        self.publisher.publish(message)
        if self.controller is None:
            status = self.pause_reason if self.paused else "Simulasi berjalan"
            if self.step_end_by_joint:
                remaining_s = (max(self.step_end_by_joint.values()) - self.steps) * STEP_S
                status = f"Step aktif · sisa terlama {remaining_s:.3f} s"
            self.status_publisher.publish(String(data=status))
        if self.paused:
            return

        self.torque_publisher.publish(Float64MultiArray(data=message.effort))
        if self.controller is not None:
            reference = self.controller.reference(self.steps * STEP_S)[0]
            actual_deg = float(np.rad2deg(self.q[self.j3]))
            reference_deg = float(np.rad2deg(reference[self.j3]))
            self.position_publisher.publish(Float64(data=actual_deg))
            self.reference_publisher.publish(Float64(data=reference_deg))
            self.error_publisher.publish(Float64(data=reference_deg - actual_deg))

    def publish_manual_readout(self):
        gravity = np.zeros_like(self.command)
        brake = np.zeros_like(self.command)
        braking = self.brake_enabled and self.brake_phase
        if not self.paused and (self.gravity_compensation or braking):
            mass_matrix, gravity_torque, _ = mechanical_terms(self.q)
            if self.gravity_compensation:
                gravity = gravity_torque
            if braking:
                brake = braking_torque(mass_matrix, self.dq)
        self.effort = self.command + gravity + brake
        self.components_publisher.publish(Float64MultiArray(data=[
            float(self.gravity_compensation), *self.command.tolist(), *gravity.tolist(),
            float(self.brake_enabled), *brake.tolist(),
        ]))
        values = (
            self.command, gravity, self.effort, np.rad2deg(self.q), np.rad2deg(self.dq),
            self.lower_deg, self.upper_deg, brake,
        )
        for publishers, series in zip(self.plot_publishers, values):
            for publisher, value in zip(publishers, series):
                if publisher.get_subscription_count():
                    publisher.publish(Float64(data=float(value)))


def main():
    rclpy.init()
    node = None
    try:
        node = LiveSimulation()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
