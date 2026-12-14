from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from scipy.integrate import cumulative_trapezoid, solve_ivp
from matplotlib.ticker import MaxNLocator


# Mechanical parameters from Robot.pdf, slides 7 and 12–30 (no extra payload).
A = np.array([0, .34913, 0, 0, 0, 0])
D = np.array([-.31263, 0, 0, -.34987, 0, .15282])
ALPHA = np.deg2rad([-90, 180, 90, -90, -90, 0])
OFFSET = np.deg2rad([0, 0, 0, 0, 90, 0])
MASS = np.array([2.98675048, 3.83328494, 2.22532214, 2.73177754, .39221495, .15072857])
COM = np.array([
    [.00001912, -.02313446, -.01519204], [-.12501885, .00019191, .14838596],
    [-.00088084, .00482453, -.03534683], [-.00013979, -.07356830, .08036655],
    [.00311875, -.01126058, -.01161600], [-.01139067, .00063664, -.12248724],
])
INERTIA_COMPONENTS = np.array([
    [.01111877, .00732111, .00916302, -.00017476, .00110774, .00011052],
    [.01268204, .10462067, .10037130, .00020384, .00003725, .00327479],
    [.00849295, .00654907, .00587530, -.00004529, -.00055019, -.00006716],
    [.02917618, .00990348, .02318318, -.00030253, -.00860280, -.00028387],
    [.00147388, .00146304, .00070364, -.00001395, .00005693, .00007786],
    [.00026268, .00024495, .00005553, -.00000147, -.00000636, .00000257],
])
INITIAL = np.deg2rad([0, 30, -30, 0, 0, 0])
# AVS DH frame (Robot.pdf, pp. 5–7): +Z0 points down.
GRAVITY_Z_M_S2 = 9.81
PULSE = np.array([3.0, 2.0])
START, STOP, DURATION = .12, .43, .88
TIMES = np.linspace(0, DURATION, 89)


def inertia_tensor(values):
    xx, yy, zz, xy, yz, xz = values
    return np.array([[xx, xy, xz], [xy, yy, yz], [xz, yz, zz]])


INERTIA = np.array([inertia_tensor(values) for values in INERTIA_COMPONENTS])


def dh_transform(theta, a, d, alpha):
    theta = np.asarray(theta)
    c, s = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    transform = np.empty(theta.shape + (4, 4))
    transform[..., 0, 0], transform[..., 0, 1] = c, -s * ca
    transform[..., 0, 2], transform[..., 0, 3] = s * sa, a * c
    transform[..., 1, 0], transform[..., 1, 1] = s, c * ca
    transform[..., 1, 2], transform[..., 1, 3] = -c * sa, a * s
    transform[..., 2, :] = (0, sa, ca, d)
    transform[..., 3, :] = (0, 0, 0, 1)
    return transform


def geometry(q_active):
    q = np.r_[q_active, INITIAL[2:]]
    frames = [np.eye(4)]
    joint_points = [frames[0][:3, 3]]
    for theta, a, d, alpha in zip(q + OFFSET, A, D, ALPHA):
        start = frames[-1]
        # Include the axial offset before the horizontal link segment.
        joint_points.append(start[:3, 3] + d * start[:3, 2])
        frames.append(start @ dh_transform(theta, a, d, alpha))
        joint_points.append(frames[-1][:3, 3])
    return frames, np.array(joint_points)


def mechanical_terms(q_active):
    frames, _ = geometry(q_active)
    matrix = np.zeros((2, 2))
    gravity_torque = np.zeros(2)
    potential = 0.0
    axes = np.column_stack([frame[:3, 2] for frame in frames[:2]])
    origins = [frame[:3, 3] for frame in frames[:2]]
    for index, (frame, mass, local_com, inertia) in enumerate(zip(frames[1:], MASS, COM, INERTIA)):
        rotation = frame[:3, :3]
        center = frame[:3, 3] + rotation @ local_com
        angular = axes.copy()
        if index == 0:
            angular[:, 1] = 0
        linear = np.column_stack([np.cross(angular[:, k], center - origins[k]) for k in range(2)])
        matrix += mass * linear.T @ linear + angular.T @ (rotation @ inertia @ rotation.T) @ angular
        gravity_torque -= mass * GRAVITY_Z_M_S2 * linear[2]
        potential -= mass * GRAVITY_Z_M_S2 * center[2]
    return matrix, gravity_torque, potential


def velocity_torque(q, speed):
    h = 1e-5
    gradient = np.array([(mechanical_terms(q + d)[0] - mechanical_terms(q - d)[0]) / (2 * h)
                         for d in np.eye(2) * h])
    # d(M dq)/dt minus the gradient of kinetic energy with respect to q.
    return (np.einsum('kij,k,j->i', gradient, speed, speed)
            - .5 * np.einsum('ijk,j,k->i', gradient, speed, speed))


HOLD = mechanical_terms(INITIAL[:2])[1]


def run(step):
    initial_state = np.r_[INITIAL[:2], 0.0, 0.0]
    output = np.empty((len(TIMES), 4))
    for start, stop, torque in [(0., START, HOLD), (START, STOP, HOLD + PULSE), (STOP, DURATION, HOLD)]:
        def dynamics(_time, state):
            q, speed = np.split(state, 2)
            matrix, gravity, _ = mechanical_terms(q)
            acceleration = np.linalg.solve(matrix, torque - gravity - velocity_torque(q, speed))
            return np.r_[speed, acceleration]

        result = solve_ivp(dynamics, (start, stop), initial_state, dense_output=True,
                           rtol=1e-9, atol=1e-11, max_step=step)
        if not result.success:
            raise RuntimeError(result.message)
        inside = (TIMES >= start) & (TIMES <= stop)
        output[inside] = result.sol(TIMES[inside]).T
        initial_state = result.y[:, -1]
    return output


def verify(state, command):
    assert all(np.linalg.eigvalsh(i).min() > 0 for i in INERTIA)
    q = INITIAL[:2] + [.3, .2]
    h = 1e-5
    gravity_numeric = [(mechanical_terms(q + d)[2] - mechanical_terms(q - d)[2]) / (2 * h)
                       for d in np.eye(2) * h]
    assert np.allclose(gravity_numeric, mechanical_terms(q)[1], atol=1e-8)
    assert np.allclose(state[TIMES <= START, :2], INITIAL[:2], atol=1e-10)
    refined = run(.0075)
    assert np.allclose(state, refined, atol=1e-8)
    energy = []
    for q, speed in zip(state[:, :2], state[:, 2:]):
        matrix, _, potential = mechanical_terms(q)
        assert np.linalg.eigvalsh(matrix).min() > 0
        energy.append(.5 * speed @ matrix @ speed + potential)
    work = np.zeros(len(TIMES))
    for begin, end, torque in [(0, START, HOLD), (START, STOP, HOLD + PULSE), (STOP, DURATION, HOLD)]:
        mask = (TIMES >= begin) & (TIMES <= end)
        work[mask] = work[np.flatnonzero(mask)[0]] + cumulative_trapezoid(state[mask, 2:] @ torque, TIMES[mask], initial=0)
    assert np.max(np.abs(energy - energy[0] - work)) < .005
    assert np.isfinite(command).all()


def render(state, input_torque, output_folder):
    output_folder.mkdir(exist_ok=True)
    joint_angles = np.rad2deg(state[:, :2])
    paths = 100 * np.array([geometry(q)[1] for q in state[:, :2]])
    gravity = np.array([mechanical_terms(q)[1] for q in state[:, :2]])
    navy, blue, orange, muted = '#182f3d', '#087388', '#a45125', '#6a7c86'
    fig = plt.figure(figsize=(10.8, 6.16), dpi=100, facecolor='#eef4f7')
    gs = fig.add_gridspec(3, 2, left=.045, right=.965, top=.79, bottom=.13,
                          wspace=.28, hspace=.63, width_ratios=(1.16, 1))
    arm = fig.add_subplot(gs[:, 0], projection='3d', proj_type='ortho')
    torque1 = fig.add_subplot(gs[0, 1])
    torque2 = fig.add_subplot(gs[1, 1], sharex=torque1)
    angles = fig.add_subplot(gs[2, 1], sharex=torque1)
    fig.text(.06, .915, 'Simulasi torsi lengan Avs', fontsize=24, color=navy, fontweight='bold')
    fig.text(.06, .867, 'Enam link dihitung · J1–J2 bergerak · J3–J6 ditahan', color=muted, fontsize=11)
    clock = fig.text(.967, .918, '', ha='right', color=navy, fontsize=14, fontweight='bold')
    fig.text(.06, .046, 'Torsi diberikan di sisi sendi · model benda kaku tanpa rugi penggerak · gerak diperlambat 4×',
             color=muted, fontsize=9)

    arm.set_title('Pose dan jejak ujung lengan', loc='left', color=navy, fontsize=13, fontweight='bold', pad=12)
    arm.set(xlabel='X (cm)', ylabel='Y (cm)', zlabel='Z (cm)')
    arm.set_box_aspect((1, 1, 1))
    low, high = paths.min(axis=(0, 1)), paths.max(axis=(0, 1))
    middle = (low + high) / 2
    radius = np.max(high - low) * .56
    arm.set(xlim=(middle[0] - radius, middle[0] + radius),
            ylim=(middle[1] - radius, middle[1] + radius),
            zlim=(middle[2] - radius, middle[2] + radius))
    arm.view_init(elev=23, azim=-57)
    for axis in (arm.xaxis, arm.yaxis, arm.zaxis):
        axis.set_major_locator(MaxNLocator(nbins=4))
    arm.tick_params(labelsize=7)
    arm.plot(*paths[0].T, color='#b2c1c8', linewidth=3.5, linestyle='--', label='Pose awal')
    skeleton, = arm.plot([], [], [], color=blue, lw=4, marker='o', markersize=4, label='Lengan')
    trail, = arm.plot([], [], [], color=orange, lw=1.6, linestyle=':', label='Jejak ujung')
    end, = arm.plot([], [], [], color=orange, marker='o', markersize=6)
    arm.legend(loc='upper left', fontsize=8, frameon=False, ncol=2)

    for panel, title, label in [(torque1, 'Torsi masuk J1', 'N·m'),
                                (torque2, 'Torsi masuk dan torsi penahan J2', 'N·m'),
                                (angles, 'Sudut dari hasil simulasi', 'derajat')]:
        panel.set_title(title, loc='left', color=navy, fontsize=12, fontweight='bold', pad=4)
        panel.set(xlim=(0, DURATION), ylabel=label)
        panel.set_facecolor('white')
        panel.axvspan(START, STOP, color='#e0eef3', zorder=0)
        panel.set_axisbelow(True)
        panel.grid(color='#dbe6ec', linewidth=.7)
        panel.spines[['top', 'right']].set_visible(False)
        panel.tick_params(labelsize=8, colors=navy)
    torque1.tick_params(labelbottom=False)
    torque2.tick_params(labelbottom=False)
    angles.set_xlabel('Waktu simulasi (s)', color=navy)
    torque1.set_ylim(-.24, (HOLD + PULSE)[0] + .42)
    torque2.set_ylim(min(input_torque[:, 1].min(), gravity[:, 1].min()) - 1,
                     max(input_torque[:, 1].max(), gravity[:, 1].max()) + 1.3)
    angles.set_ylim(joint_angles.min() - 4, joint_angles.max() + 6)

    yaw, = torque1.plot([], [], color=blue, lw=2.25)
    pitch, = torque2.plot([], [], color=orange, lw=2.25, label='Torsi masuk')
    g_plot, = torque2.plot([], [], '--', color=muted, lw=1.7, label='Penahan gravitasi')
    yaw_angle, = angles.plot([], [], color=blue, lw=2.2, label='J1')
    pitch_angle, = angles.plot([], [], color=orange, lw=2.2, label='J2')
    torque2.legend(loc='best', fontsize=8, frameon=False, ncol=2)
    angles.legend(loc='upper left', fontsize=8, frameon=False, ncol=2)
    guides = [panel.axvline(0, color='#81a0ad', lw=.9) for panel in (torque1, torque2, angles)]

    for k, time in enumerate(TIMES):
        skeleton.set_data_3d(*paths[k].T)
        trail.set_data_3d(*paths[:k + 1, -1].T)
        end.set_data_3d(*paths[k, -1:].T)
        clock.set_text(f't = {time:.2f} s')
        for guide in guides:
            guide.set_xdata([time, time])
        t = TIMES[:k + 1]
        yaw.set_data(t, input_torque[:k + 1, 0])
        pitch.set_data(t, input_torque[:k + 1, 1])
        g_plot.set_data(t, gravity[:k + 1, 1])
        yaw_angle.set_data(t, joint_angles[:k + 1, 0])
        pitch_angle.set_data(t, joint_angles[:k + 1, 1])
        fig.savefig(output_folder / f'{k:03d}.png', dpi=100)
    plt.close(fig)


if __name__ == '__main__':
    folder = Path(__file__).resolve().parent
    state = run(.015)
    input_torque = HOLD + ((TIMES >= START) & (TIMES < STOP))[:, None] * PULSE
    verify(state, input_torque)
    print('Static hold torque (Nm):', HOLD)
    for time in (0, STOP, DURATION):
        index = np.argmin(abs(TIMES - time))
        print(time, 'angle (deg)', np.rad2deg(state[index, :2]), 'speed (rad/s)', state[index, 2:])
    render(state, input_torque, folder / 'frames')
