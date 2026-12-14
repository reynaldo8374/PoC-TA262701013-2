import numpy as np

from simulasi_avs import mechanical_terms, velocity_torque


J3_INDEX = 2
NATURAL_FREQUENCY = 10.0  # rad/s, critically damped ideal tracking error
COMPUTED_TORQUE = "Computed torque"
FEEDFORWARD_PD = "Feedforward + PD"
METHODS = (COMPUTED_TORQUE, FEEDFORWARD_PD)


def inverse_dynamics(q, dq, acceleration):
    matrix, gravity, _ = mechanical_terms(q)
    return matrix @ acceleration + velocity_torque(q, dq) + gravity


class ComputedTorque:
    def reset(self, q):
        self.initial = q.copy()
        self.goal = q.copy()
        self.zeros = np.zeros_like(q)
        self.duration = 0.0
        self.method = COMPUTED_TORQUE
        self.initial_inertia = mechanical_terms(q)[0]

    def set_target(self, target, duration, method=COMPUTED_TORQUE):
        target = np.asarray(target, dtype=float)
        if target.ndim == 0:
            # A scalar command keeps the original J3 test API.
            self.goal[J3_INDEX] = target.item()
        elif target.shape == self.initial.shape:
            self.goal = target.copy()
        else:
            raise ValueError("Expected one target angle per active joint.")
        self.duration = duration
        self.method = method

    def reference(self, t):
        if t >= self.duration:
            return self.goal, self.zeros, self.zeros

        # Quintic interpolation with zero velocity and acceleration at both ends.
        rate = 1 / self.duration
        s = t * rate
        blend = s**3 * (10 - 15 * s + 6 * s**2)
        slope = 30 * s**2 * (1 - s)**2 * rate
        curvature = 60 * s * (1 - s) * (1 - 2 * s) * rate**2
        delta = self.goal - self.initial
        return self.initial + blend * delta, slope * delta, curvature * delta

    def torque(self, t, q, dq):
        q_ref, dq_ref, ddq_ref = self.reference(t)
        omega = NATURAL_FREQUENCY
        position_error = q_ref - q
        velocity_error = dq_ref - dq
        feedback = omega**2 * position_error + 2 * omega * velocity_error
        if self.method == FEEDFORWARD_PD:
            # Match the effective feedback gains of computed torque at the initial pose.
            return inverse_dynamics(q_ref, dq_ref, ddq_ref) + self.initial_inertia @ feedback
        return inverse_dynamics(q, dq, ddq_ref + feedback)


ComputedTorqueJ3 = ComputedTorque
