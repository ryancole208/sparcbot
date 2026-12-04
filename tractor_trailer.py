import math
import sys
import time
import numpy as np

# The trailer: measured on the robot.
L = 0.081                               # L: hitch pivot to the centre of the trailer's axle [m]
a = 0.14                               # a: how far BEHIND the robot's axle centre the pivot is [m]

Q = 1.0                                 # cost on the trailer-angle error
R = 1.0                                 # cost on the steering correction

SPEED_LEVELS = [i / 10 for i in range(-4, 5)]    # [m/s]
TURN_LEVELS = [j / 10 for j in range(-5, 6)]     # [rad/s]

RATE_HZ = 50.0                  # control rate


def hitch_equilibrium_angle(v_eq, omega_eq):

    if v_eq == 0:
        return None

    if omega_eq !=0 and ((v_eq/omega_eq)**2 + a**2 - L**2) < 0:
        return None

    # phi_dot = 0  =>  v*sin(phi) + a*w*cos(phi) = -L*w
    #           =>  M*sin(phi + beta) = -L*w,  M = sqrt(v^2 + (a*w)^2), beta = atan2(a*w, v)
    M = math.hypot(v_eq, a * omega_eq)
    s = -L * omega_eq / M
    # if abs(s) > 1:          # circle too tight: no equilibrium exists
    #     return None

    beta = math.atan2(a * omega_eq, v_eq)
    wrap = lambda ang: (ang + math.pi) % (2 * math.pi) - math.pi
    candidates = [wrap(math.asin(s) - beta), wrap(math.pi - math.asin(s) - beta)]
    phi_eq = min(candidates, key=abs)    # the equilibrium closest to 0

    return phi_eq

def linearize(v_eq, omega_eq):

    phi_eq = hitch_equilibrium_angle(v_eq, omega_eq)
    if phi_eq is None:
        return None, None, None

    # f(phi, w) = -(v/L) sin(phi) - w (1 + (a/L) cos(phi))
    A = -(v_eq / L) * math.cos(phi_eq) + omega_eq * (a / L) * math.sin(phi_eq)   # df/dphi
    Bphi = -(1 + (a / L) * math.cos(phi_eq))                                     # df/dw
    
    return phi_eq, A, Bphi

def scalar_lqr(A, Bphi, Q, R):
    
    if A is None or Bphi is None: 
        return 0
    
    # By solving the scalar CARE, K = B P / R
    # the positive gain P is (A+sqrt(A^2 + B^2 Q/R)) / B^2, discard the negative root here
    K = (A + math.sqrt(A**2 + Bphi**2 * Q / R)) / Bphi

    return K

def build_table(Q, R):

    gain_table = np.zeros((len(SPEED_LEVELS), len(TURN_LEVELS)))
    for i, v_eq in enumerate(SPEED_LEVELS):
        for j, omega_eq in enumerate(TURN_LEVELS):
            gain_table[i,j] = scalar_lqr(*linearize(v_eq, omega_eq)[1:], Q, R) # TODO: Fill in the table with the optimal LQR gains for each (v_eq, omega_eq).
                
    return gain_table


def gain_scheduled_controller(gain_table, v_cmd, omega_cmd, phi_measured):

    i = SPEED_LEVELS.index(v_cmd)
    j = TURN_LEVELS.index(omega_cmd)
    phi_eq = hitch_equilibrium_angle(v_cmd, omega_cmd)
    if phi_eq is None: 
        return 0 
      
    # feedforward (omega_eq) + feedback u = w_eq - K (phi - phi_eq)
    u = omega_cmd - gain_table[i,j] * (phi_measured - phi_eq)

    return u



def run_tests():
    global L, a
    failures = []

    def check(name, got, expected, tol=5e-4):
        ok = got is not None and abs(got - expected) <= tol
        print("\t" f"{'PASS' if ok else 'FAIL'}  {name}: got {got if got is None else round(got, 4)}, "
            f"expected {expected}")
        if not ok:
            failures.append(name)

    def check_true(name, condition):
        print("\t" f"{'PASS' if condition else 'FAIL'}  {name}")
        if not condition:
            failures.append(name)

    print('TEST 1: hitch_equilibrium_angle()')
    for v, w, expected in [(0.2, 0.0, 0.0), (-0.2, 0.3, 18.69), (-0.1, -0.1, -12.57),
                        (0.2, -0.3, 18.69), (0.1, 0.3, -35.72)]:
        phi_eq = hitch_equilibrium_angle(v, w)
        check(f'v={v:+.2f} w={w:+.2f}', None if phi_eq is None else math.degrees(phi_eq), expected, 0.01)
    check_true('v = 0 has no circle', hitch_equilibrium_angle(0.0, 0.3) is None)
    L, a = 0.30, 0.10
    check_true('too tight of a circle has no angle (L=0.30, a=0.10, v=0.1, w=1.0)',
            hitch_equilibrium_angle(0.1, 1.0) is None)
    L, a = 0.081, 0.14
    print("\t---------------------------")

    print('\n\n\nTEST 2: linearize()')
    for v, w, phi_deg, A, Bphi in [
            (-0.20, 0.0, 0.0, 2.4691, -2.7284),
            (-0.20, 0.3, 18.69, 2.5051, -2.6373),
            (-0.15, 0.2, 16.67, 1.8732, -2.6558),
            (-0.10, -0.1, -12.57, 1.2426, -2.6870),
            (0.10, 0.0, 0.0, -1.2346, -2.7284),
            (0.20, -0.3, 18.69, -2.5051, -2.6373)]:
        out = linearize(v, w)
        tag = f'v={v:+.2f} w={w:+.2f}'
        check(tag + ' phi*', None if out[0] is None else math.degrees(out[0]), phi_deg, 0.01)
        check(tag + ' A', None if out[0] is None else out[1], A)
        check(tag + ' B', None if out[0] is None else out[2], Bphi)
    print("\t---------------------------")

    print('\n\n\nTEST 3: scalar_lqr()')
    Q = 1
    R = 1
    print("\n\tFor Q = 1, R = 1.")
    for v, w, phi_deg, A, Bphi, K in [
            (-0.20, 0.0, 0.0, 2.4691, -2.7284, -2.2537),
            (-0.20, 0.3, 18.69, 2.5051, -2.6373, -2.3291),
            (-0.15, 0.2, 16.67, 1.8732, -2.6558, -1.9290),
            (-0.10, -0.1, -12.57, 1.2426, -2.6870, -1.5642),
            (0.10, 0.0, 0.0, -1.2346, -2.7284, -0.6451),
            (0.20, -0.3, 18.69, -2.5051, -2.6373, -0.4293)]:
        K_test = scalar_lqr(A, Bphi, Q, R)
        tag = f'v={v:+.2f} w={w:+.2f}'
        check(tag + ' K', None if K_test is None else K_test, K)
    print("\t---------------------------")

    Q = 2
    R = 5
    print("\n\tFor Q = 2, R = 5.")
    for v, w, phi_deg, A, Bphi, K in [
            (-0.20, 0.0, 0.0, 2.4691, -2.7284, -2.009),
            (-0.20, 0.3, 18.69, 2.5051, -2.6373, -2.091),
            (-0.15, 0.2, 16.67, 1.8732, -2.6558, -1.6527),
            (-0.10, -0.1, -12.57, 1.2426, -2.6870, -1.2459),
            (0.10, 0.0, 0.0, -1.2346, -2.7284, -0.3252),
            (0.20, -0.3, 18.69, -2.5051, -2.6373, -0.1913)]:
        K_test = scalar_lqr(A, Bphi, Q, R)
        tag = f'v={v:+.2f} w={w:+.2f}'
        check(tag + ' K', None if K_test is None else K_test, K)
    print("\t---------------------------")


    print('\n\n\n TEST 4: build_table()')
    gain_table = build_table(1.0, 1.0)
    check('filled with values', np.count_nonzero(gain_table), (len(SPEED_LEVELS)-1)*len(TURN_LEVELS), 0)
    stable_linearizations = 0 
    for i, v_eq in enumerate(SPEED_LEVELS):
        for j, omega_eq in enumerate(TURN_LEVELS):
            phi_eq, A, Bphi = linearize(v_eq, omega_eq)
            if phi_eq is None:
                Acl = A
                stable_linearizations += 1
            else: 
                Acl = (A - Bphi * gain_table[i,j])
                if Acl < 0: 
                    stable_linearizations += 1
    check_true('Acl = (A - B*K < 0) when v_eq =/= 0', stable_linearizations == len(SPEED_LEVELS)*len(TURN_LEVELS))
    mirror = True
    for i, v_eq in enumerate(SPEED_LEVELS):
        for j, omega_eq in enumerate(TURN_LEVELS):
            if not np.isclose(gain_table[i,j], gain_table[i, len(TURN_LEVELS)-1-j]):
                mirror = False
    check_true('(v, omega) and (v, -omega) have the same K', mirror)
    print("\t---------------------------")

    print('\n\n\n TEST 5: gain_scheduled_controller()')
    for v, w, phi, expected in [(-0.2, 0.0, 0.10, 0.2254), (-0.2, 0.3, 0.40, 0.4719),
                                (-0.1, -0.1, -0.30, -0.2261), (0.2, 0.0, 0.10, 0.0444),
                                (0.2, -0.3, 0.0, -0.4400), 
                                (0.0, 0.0, 0.0, 0.0)]:
        u = gain_scheduled_controller(gain_table, v, w, phi)
        check(f'v={v:+.2f} w={w:+.2f} phi={phi:+.2f}', gain_scheduled_controller(gain_table, v, w, phi), expected)
    print("\t---------------------------")

    if failures:
        print("\n\n\n\t" +  f'{len(failures)} FAILED. Scroll up to see which tests were failed.' )
        print("\t---------------------------")
        return 1
    print("\n\n\t" + 'All tests passed. (Yay!)')
    print("\t---------------------------")
    return 0


def run_sim(closed_loop=True):
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation

    gain_table = build_table(Q, R)
    dt = 1 / RATE_HZ
    speeds = sorted(SPEED_LEVELS)
    turns = sorted(TURN_LEVELS)
    max_omega = 1.0
    jackknife_angle = np.radians(60)
    sensor_noise = np.radians(0.5)
    dynamics_noise = np.radians(1.0)

    robot = {}

    def reset():
        robot.update(x=0.0, y=0.0, theta=0.0, phi=0.0, path=[], jackknifed=False,
                     speed=speeds.index(min(speeds, key=abs)),
                     turn=turns.index(min(turns, key=abs)))

    def on_key(event):
        if event.key == "up":
            robot["speed"] = min(robot["speed"] + 1, len(speeds) - 1)
        if event.key == "down":
            robot["speed"] = max(robot["speed"] - 1, 0)
        if event.key == "left":
            robot["turn"] = min(robot["turn"] + 1, len(turns) - 1)
        if event.key == "right":
            robot["turn"] = max(robot["turn"] - 1, 0)
        if event.key == "r":
            reset()

    def dynamics(state, v, omega):
        x, y, theta, phi = state
        return np.array([v * np.cos(theta),
                         v * np.sin(theta),
                         omega,
                         -(v / L) * np.sin(phi) - omega * (1 + (a / L) * np.cos(phi))])

    def rk4(state, v, omega):
        k1 = dynamics(state, v, omega)
        k2 = dynamics(state + dt / 2 * k1, v, omega)
        k3 = dynamics(state + dt / 2 * k2, v, omega)
        k4 = dynamics(state + dt * k3, v, omega)
        return state + dt / 6 * (k1 + 2 * k2 + 2 * k3 + k4)

    def step():
        v = speeds[robot["speed"]]
        omega_cmd = turns[robot["turn"]]
        if robot["jackknifed"] or (v == 0 and omega_cmd == 0):
            return 0.0, 0.0, 0.0

        phi_measured = robot["phi"] + sensor_noise * np.random.randn()
        if closed_loop:
            omega = gain_scheduled_controller(gain_table, v, omega_cmd, phi_measured)
        else:
            omega = omega_cmd
        omega = np.clip(omega, -max_omega, max_omega)

        state = np.array([robot["x"], robot["y"], robot["theta"], robot["phi"]])
        robot["x"], robot["y"], robot["theta"], robot["phi"] = rk4(state, v, omega)
        robot["phi"] += dynamics_noise * np.sqrt(dt) * np.random.randn()
        robot["path"].append((robot["x"], robot["y"]))

        if abs(robot["phi"]) > jackknife_angle:
            robot["jackknifed"] = True
        return v, omega_cmd, omega

    def rectangle(x, y, heading, length, width):
        corners = np.array([[-1, -1], [1, -1], [1, 1], [-1, 1], [-1, -1]]) * [length / 2, width / 2]
        xs = x + corners[:, 0] * np.cos(heading) - corners[:, 1] * np.sin(heading)
        ys = y + corners[:, 0] * np.sin(heading) + corners[:, 1] * np.cos(heading)
        return xs, ys

    def draw(_):
        v, omega_cmd, omega = step()
        x, y, theta, phi = robot["x"], robot["y"], robot["theta"], robot["phi"]
        hitch_x, hitch_y = x - a * np.cos(theta), y - a * np.sin(theta)
        trailer_heading = theta + phi
        trailer_x = hitch_x - L * np.cos(trailer_heading)
        trailer_y = hitch_y - L * np.sin(trailer_heading)

        robot_body.set_data(*rectangle(x, y, theta, 0.20, 0.16))
        robot_front.set_data([x, x + 0.12 * np.cos(theta)], [y, y + 0.12 * np.sin(theta)])
        hitch.set_data([x, hitch_x, trailer_x], [y, hitch_y, trailer_y])
        trailer_body.set_data(*rectangle(trailer_x, trailer_y, trailer_heading, 0.10, 0.14))
        if robot["path"]:
            path.set_data(*zip(*robot["path"]))
        ax.set_xlim(x - 1, x + 1)
        ax.set_ylim(y - 1, y + 1)

        text = (f"v        {v:+.2f} m/s\n"
                f"omega    {omega_cmd:+.2f} rad/s (command)\n"
                f"omega    {omega:+.2f} rad/s (sent)\n"
                f"phi      {np.degrees(phi):+.1f} deg")
        if robot["jackknifed"]:
            text += "\n\nJackknife! Press r to reset."
        readout.set_text(text)

    reset()
    fig, ax = plt.subplots(figsize=(8, 8))
    ax.set_aspect("equal")
    ax.grid(alpha=0.3)
    ax.set_title(f"Lab 7: {'closed' if closed_loop else 'open'} loop   (arrow keys to drive, r to reset)")
    path, = ax.plot([], [], color="lightblue")
    hitch, = ax.plot([], [], color="black", lw=2)
    robot_body, = ax.plot([], [], color="black", lw=2.5)
    robot_front, = ax.plot([], [], color="red", lw=3)
    trailer_body, = ax.plot([], [], color="green", lw=2.5)
    readout = ax.text(0.02, 0.98, "", transform=ax.transAxes, va="top", family="monospace")

    fig.canvas.mpl_connect("key_press_event", on_key)
    animation = FuncAnimation(fig, draw, interval=1000 / RATE_HZ, cache_frame_data=False)
    plt.show()
    return animation


if __name__ == "__main__":
    if len(sys.argv)>1: 
        mode = sys.argv[1] 
    else:
         mode = None

    if mode == "closed":
        run_sim(closed_loop=True)
    elif mode == "open":
        run_sim(closed_loop=False)
    elif mode == "test": 
        run_tests()
    else: 
        run_tests()