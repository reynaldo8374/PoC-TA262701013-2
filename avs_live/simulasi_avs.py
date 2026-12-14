from pathlib import Path
import csv

import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import solve_ivp
from scipy.optimize import least_squares

from animate_avs import (
    A, ALPHA, COM, D, GRAVITY_Z_M_S2, INERTIA, INITIAL, MASS, OFFSET,
    dh_transform, mechanical_terms as two_joint_terms,
    velocity_torque as two_joint_velocity_torque,
)

ACTIVE_JOINTS = 5
PULSE_NM = np.array([1.0, 0.8, 0.40, 0.040, 0.015])
START, STOP, END = 0.10, 0.26, 0.44
TIMES = np.linspace(0.0, END, 89)


def link_frames(q):
    """Return base-to-link transforms for one or more poses."""
    q = np.asarray(q)
    q_full = np.broadcast_to(INITIAL, q.shape[:-1] + INITIAL.shape).copy()
    q_full[..., :q.shape[-1]] = q
    theta_by_link = np.moveaxis(q_full + OFFSET, -1, 0)
    frames = [np.broadcast_to(np.eye(4), q.shape[:-1] + (4, 4))]
    for theta, a, d, alpha in zip(theta_by_link, A, D, ALPHA):
        frames.append(frames[-1] @ dh_transform(theta, a, d, alpha))
    return np.stack(frames, axis=-3)


def tip_position(q):
    """Origin of link_6 in the base_link frame, in metres."""
    return link_frames(q)[-1, :3, 3]


def solve_tip_position(target, initial, lower, upper):
    """Find a joint pose for the target position within the URDF joint limits."""
    target = np.asarray(target, dtype=float)
    if target.shape != (3,) or not np.all(np.isfinite(target)):
        raise ValueError("Isi koordinat X, Y, dan Z dengan angka berhingga.")
    if np.any(np.abs(target) > np.hypot(A, D).sum()):
        raise ValueError("Target XYZ berada di luar jangkauan lengan.")

    def residual(q):
        return tip_position(q) - target

    def jacobian(q):
        frames = link_frames(q)
        axes = frames[:len(q), :3, 2]
        offsets = frames[-1, :3, 3] - frames[:len(q), :3, 3]
        return np.cross(axes, offsets).T

    span = upper - lower
    seeds = (initial, lower + 0.5 * span, lower + 0.25 * span, lower + 0.75 * span)
    for seed in seeds:
        result = least_squares(residual, seed, jac=jacobian, bounds=(lower, upper),
                               gtol=1e-11, max_nfev=100)
        if np.linalg.norm(result.fun) <= 1e-5:
            return result.x
    raise ValueError("IK tidak menemukan pose yang mencapai XYZ ini dalam batas sendi.")


def mechanical_terms(q):
    """Compute the joint inertia matrix, gravity torques, and potential energy."""
    q = np.asarray(q)
    active = q.shape[-1]
    frames = link_frames(q)
    rotations = frames[..., 1:, :3, :3]
    centers = frames[..., 1:, :3, 3] + np.einsum("...lij,lj->...li", rotations, COM)
    origins = frames[..., :active, :3, 3]
    axes = frames[..., :active, :3, 2]
    upstream = np.arange(len(MASS))[:, None] >= np.arange(active)
    jw = axes[..., None, :, :] * upstream[..., None]
    jv = np.cross(jw, centers[..., :, None, :] - origins[..., None, :, :])
    inertia_world = rotations @ INERTIA @ rotations.swapaxes(-2, -1)
    matrix = (
        np.einsum("l,...lki,...lpi->...kp", MASS, jv, jv)
        + np.einsum("...lki,...lij,...lpj->...kp", jw, inertia_world, jw)
    )
    gravity = -GRAVITY_Z_M_S2 * np.einsum("l,...lk->...k", MASS, jv[..., 2])
    potential = -GRAVITY_Z_M_S2 * (centers[..., 2] @ MASS)
    return matrix, gravity, potential


def velocity_torque(q, dq):
    """Compute C(q,dq) dq from the centered derivatives of M(q)."""
    if not np.any(dq):
        return np.zeros_like(q, dtype=float)
    steps = 1e-5 * np.eye(len(q))
    matrices = mechanical_terms(q + np.concatenate((steps, -steps)))[0]
    forward, backward = np.split(matrices, 2)
    derivative = (forward - backward) / 2e-5
    return (np.einsum("kij,k,j->i", derivative, dq, dq)
            - 0.5 * np.einsum("ijk,j,k->i", derivative, dq, dq))


def simulate(pulse, max_step=0.01):
    initial_q = INITIAL[:ACTIVE_JOINTS]
    hold = mechanical_terms(initial_q)[1]
    state0 = np.r_[initial_q, np.zeros_like(initial_q)]
    state = np.empty((len(TIMES), 2 * len(initial_q)))
    phase_edges = [state0.copy()]
    for begin, end, torque in [(0, START, hold), (START, STOP, hold + pulse), (STOP, END, hold)]:
        def dynamics(_time, current):
            q, dq = np.split(current, 2)
            matrix, gravity, _ = mechanical_terms(q)
            ddq = np.linalg.solve(matrix, torque - gravity - velocity_torque(q, dq))
            return np.r_[dq, ddq]

        result = solve_ivp(dynamics, (begin, end), state0, method="DOP853",
                           rtol=1e-8, atol=1e-10, max_step=max_step, dense_output=True)
        if not result.success:
            raise RuntimeError(result.message)
        mask = (TIMES >= begin) & (TIMES <= end)
        state[mask] = result.sol(TIMES[mask]).T
        state0 = result.y[:, -1]
        phase_edges.append(state0.copy())

    for start, finish, torque in zip(phase_edges[:-1], phase_edges[1:], [hold, hold + pulse, hold]):
        work = torque @ (finish[:ACTIVE_JOINTS] - start[:ACTIVE_JOINTS])
        assert abs(energy(finish) - energy(start) - work) < 1e-5
    return state[:, :ACTIVE_JOINTS], state[:, ACTIVE_JOINTS:]


def energy(state):
    q, dq = np.split(state, 2)
    matrix, _, potential = mechanical_terms(q)
    return 0.5 * dq @ matrix @ dq + potential


def verify_model():
    q2 = INITIAL[:2] + [0.19, -0.16]
    old_m, old_g, old_u = two_joint_terms(q2)
    new_m, new_g, new_u = mechanical_terms(q2)
    np.testing.assert_allclose(new_m, old_m, atol=1e-10)
    np.testing.assert_allclose(new_g, old_g, atol=1e-10)
    np.testing.assert_allclose(new_u, old_u, atol=1e-10)
    np.testing.assert_allclose(velocity_torque(q2, [0.31, -0.18]),
                               two_joint_velocity_torque(q2, [0.31, -0.18]), atol=1e-9)
    q5 = INITIAL[:ACTIVE_JOINTS] + [0.25, 0.07, -0.12, 0.20, 0.12]
    matrix, gravity, _ = mechanical_terms(q5)
    np.testing.assert_allclose(matrix, matrix.T, atol=1e-11)
    assert np.linalg.eigvalsh(matrix).min() > 0
    numeric = [(mechanical_terms(q5 + step)[2] - mechanical_terms(q5 - step)[2]) / 2e-5
               for step in 1e-5 * np.eye(ACTIVE_JOINTS)]
    np.testing.assert_allclose(gravity, numeric, atol=1e-8)


def write_trajectories(cases, path):
    hold = mechanical_terms(INITIAL[:ACTIVE_JOINTS])[1]
    with path.open("w", newline="", encoding="utf-8") as stream:
        writer = csv.writer(stream)
        writer.writerow(["uji", "waktu_s", *[f"q{i}_rad" for i in range(1, 7)],
                         *[f"dq{i}_rad_s" for i in range(1, 6)],
                         *[f"tau{i}_Nm" for i in range(1, 6)],
                         "tcp_model_x_m", "tcp_model_y_m", "tcp_model_z_m"])
        for name, pulse, q_data, dq_data in cases:
            for time, q, dq in zip(TIMES, q_data, dq_data):
                tip = link_frames(q)[-1, :3, 3]
                tau = hold + pulse if START <= time < STOP else hold
                writer.writerow([name, time, *q, INITIAL[5], *dq, *tau, *tip])


def draw_results(cases, path):
    fig, (left, right) = plt.subplots(1, 2, figsize=(10.4, 4.2), layout="constrained",
                                      gridspec_kw={"width_ratios": [1, 1.25]})
    traces = np.asarray([np.rad2deg(q_data - INITIAL[:ACTIVE_JOINTS])
                         for _, _, q_data, _ in cases])
    peak = np.max(np.abs(traces[:ACTIVE_JOINTS]), axis=1).T
    heat = left.imshow(peak, cmap="Blues", vmin=0, aspect="equal")
    maximum = np.max(peak)
    names = [f"J{i}" for i in range(1, ACTIVE_JOINTS + 1)]
    left.set(xticks=range(ACTIVE_JOINTS), yticks=range(ACTIVE_JOINTS),
             xticklabels=names, yticklabels=names,
             xlabel="Sendi yang diberi pulsa", ylabel="Sendi yang diamati")
    left.set_title("Puncak perubahan sudut", loc="left")
    for (i, j), value in np.ndenumerate(peak):
        left.text(j, i, f"{value:.2f}°".replace(".", ","), ha="center", va="center",
                  color="white" if value > 0.61 * maximum else "#142b3b")
    fig.colorbar(heat, ax=left, shrink=.69, label="|Δ sudut| (°)", pad=.035)
    right.axvspan(START, STOP, color="#dbeaf5", zorder=0)
    for name, values in zip(names, traces[-1].T):
        right.plot(TIMES, values, label=name, lw=2)
    right.set(title="Lima pulsa diberikan bersama", xlabel="Waktu (s)", ylabel="Δ sudut (°)")
    right.legend(ncol=3, loc="upper left", frameon=False)
    right.grid(alpha=.22)
    fig.suptitle("Respons dinamika Avs pada lima sendi", fontsize=16, ha="left", x=.03)
    fig.savefig(path, dpi=180)
    plt.close(fig)
    return peak, traces[-1][-1]


def main():
    verify_model()
    pulses = np.vstack((np.diag(PULSE_NM), PULSE_NM))
    cases = [(name, pulse, *simulate(pulse))
             for name, pulse in zip(["J1", "J2", "J3", "J4", "J5", "Bersama"], pulses)]
    _, _, q, dq = cases[-1]
    q_fine, dq_fine = simulate(PULSE_NM, max_step=0.005)
    np.testing.assert_allclose(q, q_fine, atol=1e-7)
    np.testing.assert_allclose(dq, dq_fine, atol=1e-6)
    output = Path(__file__).resolve().parent
    write_trajectories(cases, output / "Trajektori_Avs_5_Sendi.csv")
    coupling, end = draw_results(cases, output / "Respons_Dinamika_Avs_5_Sendi.png")
    print("Pulse increments (Nm):", PULSE_NM)
    print("Hold torque (Nm):", mechanical_terms(INITIAL[:ACTIVE_JOINTS])[1].round(4))
    print("Peak angular change for each test (deg), rows=response, columns=input:")
    print(coupling.round(4))
    print("Final angular change with all inputs (deg):", end.round(4))
    print("Combined pose range (deg):", np.rad2deg(q).min(axis=0).round(3), np.rad2deg(q).max(axis=0).round(3))


if __name__ == "__main__":
    main()
