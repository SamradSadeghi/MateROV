"""Visualize the app's six motor commands as forces on a simple 3D ROV."""

import json
import math
import signal
import subprocess
import sys
import threading
from pathlib import Path

import numpy as np
import pygame


# Coordinates use +X forward, +Y right, and +Z up.
MOTOR_NAMES = (
    "Front_Left",
    "Front_Right",
    "Rear_Left",
    "Rear_Right",
    "Vert_Left",
    "Vert_Right",
)

HULL_LENGTH = 1.6
HULL_WIDTH = 0.9
HULL_HEIGHT = 0.35
MASS_KG = 20.0
MAX_THRUST_NEWTONS = 15.0
LINEAR_DRAG = 1.5
ANGULAR_DRAG = 2.0

SIMULATION_HZ = 40
FIXED_DT = 1.0 / SIMULATION_HZ
WINDOW_SIZE = (1100, 760)
PIXELS_PER_METER = 130
SQRT_HALF = math.sqrt(0.5)

# Thruster mounting points are in the ROV's local body coordinates.
# The diagonal horizontal directions match the signs in motor_mixing.py.
THRUSTERS = {
    "Front_Left": (
        np.array((HULL_LENGTH / 2, -HULL_WIDTH / 2, 0.0)),
        np.array((SQRT_HALF, SQRT_HALF, 0.0)),
    ),
    "Front_Right": (
        np.array((HULL_LENGTH / 2, HULL_WIDTH / 2, 0.0)),
        np.array((SQRT_HALF, -SQRT_HALF, 0.0)),
    ),
    "Rear_Left": (
        np.array((-HULL_LENGTH / 2, -HULL_WIDTH / 2, 0.0)),
        np.array((-SQRT_HALF, SQRT_HALF, 0.0)),
    ),
    "Rear_Right": (
        np.array((-HULL_LENGTH / 2, HULL_WIDTH / 2, 0.0)),
        np.array((-SQRT_HALF, -SQRT_HALF, 0.0)),
    ),
    # These are on opposite ends of the top side and push upward.
    "Vert_Left": (
        np.array((0.0, -HULL_WIDTH / 2, HULL_HEIGHT / 2)),
        np.array((0.0, 0.0, 1.0)),
    ),
    "Vert_Right": (
        np.array((0.0, HULL_WIDTH / 2, HULL_HEIGHT / 2)),
        np.array((0.0, 0.0, 1.0)),
    ),
}


def zero_commands():
    """Return a zero value for each motor."""
    return {name: 0.0 for name in MOTOR_NAMES}


def quaternion_multiply(left, right):
    """Multiply two quaternions stored as (w, x, y, z)."""
    w1, x1, y1, z1 = left
    w2, x2, y2, z2 = right
    return np.array(
        (
            w1 * w2 - x1 * x2 - y1 * y2 - z1 * z2,
            w1 * x2 + x1 * w2 + y1 * z2 - z1 * y2,
            w1 * y2 - x1 * z2 + y1 * w2 + z1 * x2,
            w1 * z2 + x1 * y2 - y1 * x2 + z1 * w2,
        )
    )


def quaternion_matrix(quaternion):
    """Return a rotation matrix that transforms body vectors to world space."""
    w, x, y, z = quaternion
    return np.array(
        (
            (1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)),
            (2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)),
            (2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)),
        )
    )


def simulation_force_direction(force):
    """Apply the simulator's left/right convention to a body-frame force."""
    adjusted_force = force.copy()
    adjusted_force[1] *= -1
    return adjusted_force


def read_commands(stdin, shared_state, state_lock, input_finished):
    """Read JSON lines and keep the latest complete motor command."""
    expected_names = set(MOTOR_NAMES)

    try:
        for line in stdin:
            try:
                message = json.loads(line)
            except json.JSONDecodeError:
                continue

            # app.py's controller also prints four-axis JSON; ignore those lines.
            if not isinstance(message, dict) or set(message) != expected_names:
                continue

            try:
                commands = {name: float(message[name]) for name in MOTOR_NAMES}
            except (TypeError, ValueError):
                continue

            if not all(
                math.isfinite(value) and -1.0 <= value <= 1.0
                for value in commands.values()
            ):
                continue

            with state_lock:
                shared_state.update(commands)
    finally:
        input_finished.set()


def stop_app(app_process):
    """Ask the app to exit cleanly, then force-stop it only if necessary."""
    if app_process.poll() is not None:
        return

    try:
        app_process.send_signal(signal.CTRL_BREAK_EVENT)
        app_process.wait(timeout=3)
    except (OSError, subprocess.TimeoutExpired):
        app_process.terminate()
        try:
            app_process.wait(timeout=3)
        except subprocess.TimeoutExpired:
            app_process.kill()
            app_process.wait()


class ROVSimulation:
    """A simple, damped rigid-body model driven by the six motor outputs."""

    def __init__(self):
        self.inertia = np.array(
            (
                MASS_KG * (HULL_WIDTH**2 + HULL_HEIGHT**2) / 12,
                MASS_KG * (HULL_LENGTH**2 + HULL_HEIGHT**2) / 12,
                MASS_KG * (HULL_LENGTH**2 + HULL_WIDTH**2) / 12,
            )
        )
        self.reset()

    def reset(self):
        """Return the ROV to rest at the center of the view."""
        self.position = np.zeros(3)
        self.velocity = np.zeros(3)
        self.orientation = np.array((1.0, 0.0, 0.0, 0.0))
        self.angular_velocity = np.zeros(3)

    def body_wrench(self, commands):
        """Sum body-frame thrust forces and their torque around the hull center."""
        total_force = np.zeros(3)
        total_torque = np.zeros(3)

        for name, (mount, direction) in THRUSTERS.items():
            force = (
                MAX_THRUST_NEWTONS
                * commands.get(name, 0.0)
                * direction
            )
            total_force += simulation_force_direction(force)
            total_torque += np.cross(mount, force)

        # Match the controller's physical left/right and turn direction.
        total_torque[2] *= -1
        return total_force, total_torque

    def step(self, commands, dt):
        """Advance the neutral-buoyancy demonstration by one fixed time step."""
        force_body, torque_body = self.body_wrench(commands)
        rotation = quaternion_matrix(self.orientation)
        force_world = rotation @ force_body

        # Gravity and buoyancy cancel in this simple visual test.
        acceleration = force_world / MASS_KG - LINEAR_DRAG * self.velocity
        self.velocity += acceleration * dt
        self.position += self.velocity * dt

        # Use the cuboid's principal moments of inertia for rotation.
        angular_momentum = self.inertia * self.angular_velocity
        gyroscopic_term = np.cross(self.angular_velocity, angular_momentum)
        angular_acceleration = (
            (torque_body - gyroscopic_term) / self.inertia
            - ANGULAR_DRAG * self.angular_velocity
        )
        self.angular_velocity += angular_acceleration * dt

        angular_quaternion = np.array((0.0, *self.angular_velocity))
        self.orientation += (
            0.5
            * quaternion_multiply(self.orientation, angular_quaternion)
            * dt
        )
        self.orientation /= np.linalg.norm(self.orientation)


def project(point, camera_target):
    """Project a 3D world point onto the screen with an isometric view."""
    x, y, z = point - camera_target
    # Positive sway (+Y) must appear to the right on screen.
    screen_x = WINDOW_SIZE[0] / 2 + (x + y) * SQRT_HALF * PIXELS_PER_METER
    screen_y = (
        WINDOW_SIZE[1] / 2
        + (x - y) * 0.408 * PIXELS_PER_METER
        - z * 0.816 * PIXELS_PER_METER
    )
    return round(screen_x), round(screen_y)


def draw_grid(screen, camera_target):
    """Draw alternating colored tile rows on the floor."""
    floor_z = -1.2
    row_colors = ((39, 67, 79), (48, 79, 87))
    grid_color = (70, 105, 113)

    for row in range(-10, 10):
        for column in range(-10, 10):
            corners = (
                (column, row),
                (column + 1, row),
                (column + 1, row + 1),
                (column, row + 1),
            )
            points = [
                project(np.array((x, y, floor_z), dtype=float), camera_target)
                for x, y in corners
            ]
            pygame.draw.polygon(screen, row_colors[row % 2], points)
            pygame.draw.polygon(screen, grid_color, points, 1)


def draw_hull(screen, simulation):
    """Draw a box-shaped ROV and its local forward direction."""
    half_length = HULL_LENGTH / 2
    half_width = HULL_WIDTH / 2
    half_height = HULL_HEIGHT / 2
    local_corners = (
        (-half_length, -half_width, -half_height),
        (half_length, -half_width, -half_height),
        (half_length, half_width, -half_height),
        (-half_length, half_width, -half_height),
        (-half_length, -half_width, half_height),
        (half_length, -half_width, half_height),
        (half_length, half_width, half_height),
        (-half_length, half_width, half_height),
    )

    rotation = quaternion_matrix(simulation.orientation)
    world_corners = [
        simulation.position + rotation @ np.array(corner)
        for corner in local_corners
    ]
    points = [project(corner, simulation.position) for corner in world_corners]

    # Draw visible top and side faces before the hull outline.
    pygame.draw.polygon(screen, (47, 105, 117), [points[i] for i in (4, 5, 6, 7)])
    pygame.draw.polygon(screen, (38, 77, 89), [points[i] for i in (0, 1, 5, 4)])
    pygame.draw.polygon(screen, (53, 91, 101), [points[i] for i in (1, 2, 6, 5)])

    edges = (
        (0, 1), (1, 2), (2, 3), (3, 0),
        (4, 5), (5, 6), (6, 7), (7, 4),
        (0, 4), (1, 5), (2, 6), (3, 7),
    )
    for start, end in edges:
        pygame.draw.line(screen, (190, 219, 220), points[start], points[end], 2)

    # An orange mark points toward the ROV's front (+X).
    nose = simulation.position + rotation @ np.array((half_length, 0.0, 0.0))
    pygame.draw.line(
        screen,
        (255, 190, 72),
        project(simulation.position, simulation.position),
        project(nose, simulation.position),
        4,
    )


def draw_thrusters(screen, simulation, commands):
    """Draw a colored force arrow at each thruster mount."""
    rotation = quaternion_matrix(simulation.orientation)

    for name, (mount, direction) in THRUSTERS.items():
        value = commands.get(name, 0.0)
        start_world = simulation.position + rotation @ mount
        start = project(start_world, simulation.position)
        pygame.draw.circle(screen, (225, 225, 225), start, 4)

        if abs(value) < 0.01:
            continue

        # Green is positive output; orange is reverse thrust.
        color = (72, 230, 150) if value > 0 else (255, 133, 87)
        arrow_length = 0.9 * abs(value)
        signed_length = math.copysign(arrow_length, value)
        force_direction = simulation_force_direction(direction * signed_length)
        end_world = start_world + rotation @ force_direction
        end = project(end_world, simulation.position)
        pygame.draw.line(screen, color, start, end, 4)

        delta = np.array(end, dtype=float) - np.array(start, dtype=float)
        length = np.linalg.norm(delta)
        if length > 0:
            unit = delta / length
            perpendicular = np.array((-unit[1], unit[0]))
            head = np.array(end, dtype=float)
            wing_a = head - unit * 10 + perpendicular * 5
            wing_b = head - unit * 10 - perpendicular * 5
            pygame.draw.polygon(
                screen,
                color,
                (end, tuple(wing_a.astype(int)), tuple(wing_b.astype(int))),
            )


def heading_degrees(simulation):
    """Return the ROV's front direction as a heading from 0 to 360 degrees."""
    front_direction = quaternion_matrix(simulation.orientation)[:, 0]
    return math.degrees(
        math.atan2(front_direction[1], front_direction[0])
    ) % 360.0


def draw_heading_arrow(screen, center, simulation, color):
    """Draw an arrow that follows the ROV's projected front direction."""
    front_direction = quaternion_matrix(simulation.orientation)[:, 0]
    direction = np.array(
        (
            (front_direction[0] + front_direction[1]) * SQRT_HALF,
            (front_direction[0] - front_direction[1]) * 0.408,
        )
    )
    direction /= np.linalg.norm(direction)
    tip = np.array(center, dtype=float) + direction * 19
    base = np.array(center, dtype=float) + direction * 3
    perpendicular = np.array((-direction[1], direction[0]))
    wing_a = tip - direction * 8 + perpendicular * 5
    wing_b = tip - direction * 8 - perpendicular * 5

    pygame.draw.circle(screen, (170, 190, 197), center, 22, 1)
    pygame.draw.line(screen, color, tuple(base.astype(int)), tuple(tip.astype(int)), 3)
    pygame.draw.polygon(
        screen,
        color,
        (tuple(tip.astype(int)), tuple(wing_a.astype(int)), tuple(wing_b.astype(int))),
    )


def draw_axis_triad(screen, font):
    """Show the world X/surge, Y/sway, and Z/heave axes."""
    origin = np.zeros(3)
    center = (WINDOW_SIZE[0] - 115, WINDOW_SIZE[1] - 105)
    center_world = project(origin, origin)
    axes = (
        (np.array((1.0, 0.0, 0.0)), "X", (244, 112, 99)),
        (np.array((0.0, 1.0, 0.0)), "Y", (105, 222, 154)),
        (np.array((0.0, 0.0, 1.0)), "Z", (105, 173, 255)),
    )

    for vector, label, color in axes:
        projected = np.array(project(vector, origin)) - np.array(center_world)
        projected_length = np.linalg.norm(projected)
        direction = projected / projected_length
        end = np.array(center, dtype=float) + direction * 43
        end_point = tuple(end.astype(int))
        pygame.draw.line(screen, color, center, end_point, 3)
        pygame.draw.circle(screen, color, end_point, 4)
        screen.blit(font.render(label, True, color), end_point)


def draw_hud(screen, font, simulation, commands):
    """Show axis positions, front heading, force, and motor values."""
    force, torque = simulation.body_wrench(commands)
    heading = heading_degrees(simulation)

    legend = pygame.Surface((300, 158), pygame.SRCALPHA)
    legend.fill((9, 18, 26, 220))
    pygame.draw.rect(legend, (83, 117, 129), legend.get_rect(), 1, border_radius=8)
    screen.blit(legend, (14, 14))

    legend_lines = (
        ("POSITION / HEADING", (235, 242, 244)),
        ("X  SURGE   {:+.2f} m".format(simulation.position[0]), (244, 112, 99)),
        ("Y  SWAY    {:+.2f} m".format(simulation.position[1]), (105, 222, 154)),
        ("Z  HEAVE   {:+.2f} m".format(simulation.position[2]), (105, 173, 255)),
        ("FRONT     {:06.2f} deg".format(heading), (255, 190, 72)),
    )
    for index, (line, color) in enumerate(legend_lines):
        surface = font.render(line, True, color)
        screen.blit(surface, (25, 22 + index * 25))

    draw_heading_arrow(screen, (274, 135), simulation, (255, 190, 72))

    # Keep detailed motion and motor telemetry separate from the small legend.
    telemetry = pygame.Surface((800, 130), pygame.SRCALPHA)
    telemetry.fill((9, 18, 26, 210))
    pygame.draw.rect(
        telemetry, (83, 117, 129), telemetry.get_rect(), 1, border_radius=8
    )
    telemetry_top = WINDOW_SIZE[1] - 144
    screen.blit(telemetry, (14, telemetry_top))
    motor_values = [
        "{} {:+.2f}".format(name, commands.get(name, 0.0))
        for name in MOTOR_NAMES
    ]
    details = (
        "Speed (m/s): "
        + "  ".join("{:+.2f}".format(value) for value in simulation.velocity),
        "Force (N): "
        + "  ".join("{:+.1f}".format(value) for value in force)
        + "    Torque (N m): "
        + "  ".join("{:+.1f}".format(value) for value in torque),
        "Motors: " + "  ".join(motor_values[:3]),
        "         " + "  ".join(motor_values[3:]),
        "R reset | Esc or close window to stop",
    )
    for index, line in enumerate(details):
        screen.blit(
            font.render(line, True, (230, 239, 240)),
            (25, telemetry_top + 10 + index * 24),
        )


def main():
    """Launch the control app and display its motor commands."""
    pygame.init()
    screen = pygame.display.set_mode(WINDOW_SIZE)
    pygame.display.set_caption("MateROV motor-force simulator")
    font = pygame.font.Font(None, 23)
    clock = pygame.time.Clock()

    commands = zero_commands()
    shared_state = commands.copy()
    state_lock = threading.Lock()
    input_finished = threading.Event()
    app_process = None
    reader = None

    try:
        # simulator.py lives in simulation/, while app.py is at the repo root.
        app_path = Path(__file__).resolve().parent.parent / "app.py"
        app_process = subprocess.Popen(
            [sys.executable, str(app_path)],
            cwd=str(app_path.parent),
            stdout=subprocess.PIPE,
            creationflags=subprocess.CREATE_NEW_PROCESS_GROUP,
            text=True,
            bufsize=1,
        )
        if app_process.stdout is None:
            raise RuntimeError("Could not capture app.py output.")

        reader = threading.Thread(
            target=read_commands,
            args=(app_process.stdout, shared_state, state_lock, input_finished),
            daemon=True,
        )
        reader.start()

        simulation = ROVSimulation()
        accumulator = 0.0
        running = True

        while running and not input_finished.is_set():
            frame_dt = min(clock.tick(60) / 1000.0, 0.1)
            accumulator = min(accumulator + frame_dt, 0.25)

            for event in pygame.event.get():
                if event.type == pygame.QUIT:
                    running = False
                elif event.type == pygame.KEYDOWN:
                    if event.key == pygame.K_ESCAPE:
                        running = False
                    elif event.key == pygame.K_r:
                        simulation.reset()

            with state_lock:
                commands = shared_state.copy()

            while accumulator >= FIXED_DT:
                simulation.step(commands, FIXED_DT)
                accumulator -= FIXED_DT

            screen.fill((20, 29, 37))
            draw_grid(screen, simulation.position)
            draw_hull(screen, simulation)
            draw_thrusters(screen, simulation, commands)
            draw_axis_triad(screen, font)
            draw_hud(screen, font, simulation, commands)
            pygame.display.flip()
    finally:
        if app_process is not None:
            stop_app(app_process)
        if reader is not None:
            reader.join(timeout=1)
        pygame.quit()


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        pass
