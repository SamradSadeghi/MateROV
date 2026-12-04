"""Read a supported game controller and output normalized ROV controls as JSON."""

import json
import os
import sys
import time

# Keep Pygame's optional startup banner from mixing with the JSON output.
os.environ["PYGAME_HIDE_SUPPORT_PROMPT"] = "1"

import pygame
from pygame._sdl2 import controller as sdl_controller


# Ignore small joystick movements caused by stick drift.
JOYSTICK_DEADZONE = 0.08

# Rescan occasionally when no controller is currently connected.
RESCAN_INTERVAL_SECONDS = 1.0


def normalize_axis(value):
    """Convert an SDL axis value to the -1.0 to 1.0 range."""
    # SDL controller axes are signed 16-bit integers. Accept normalized
    # floats too, so this also works with Pygame versions returning floats.
    if isinstance(value, float) and -1.0 <= value <= 1.0:
        return float(value)
    if value < 0:
        return max(-1.0, value / 32768.0)
    return min(1.0, value / 32767.0)


def normalize_trigger(value):
    """Convert a trigger value to the 0.0 to 1.0 range."""
    # SDL trigger axes start at zero and reach 32767 at full press.
    if value <= 1.0:
        return max(0.0, float(value))
    return min(1.0, value / 32767.0)


def apply_deadzone(value):
    """Turn small joystick movement into zero."""
    if abs(value) <= JOYSTICK_DEADZONE:
        return 0.0
    return value


def is_supported_controller(name):
    """Recognize known Xbox and PS5 controller names without guessing."""
    normalized_name = name.casefold()
    return (
        "xbox" in normalized_name
        or "dualsense" in normalized_name
        or "dual sense" in normalized_name
        or "ps5" in normalized_name
        or "playstation 5" in normalized_name
    )


def discover_controller():
    """Print connected device names and return the first supported controller."""
    connected_names = []
    selected_controller = None

    # Use joystick names to report all connected devices, including devices
    # that Pygame cannot map to the standard controller layout.
    for device_index in range(pygame.joystick.get_count()):
        joystick = pygame.joystick.Joystick(device_index)
        name = joystick.get_name()
        connected_names.append(name)
        print("Controller detected: {}".format(name), file=sys.stderr)
        joystick.quit()

        # SDL's controller API provides consistent axis mappings. Do not use
        # raw joystick axes for devices without a standardized mapping.
        if (
            selected_controller is None
            and sdl_controller.is_controller(device_index)
            and is_supported_controller(name)
        ):
            selected_controller = sdl_controller.Controller(device_index)

    if selected_controller is None and connected_names:
        names = ", ".join(connected_names)
        raise RuntimeError(
            "No supported Xbox or PS5 (DualSense) controller found. "
            "Connected device(s): {}".format(names)
        )

    return selected_controller


def read_controls(game_controller):
    """Read the standardized axes and return the four requested controls."""
    sway = apply_deadzone(
        normalize_axis(
            game_controller.get_axis(pygame.CONTROLLER_AXIS_LEFTX)
        )
    )

    # SDL's left-stick Y axis is positive when pushed down, so reverse it.
    surge = apply_deadzone(
        -normalize_axis(
            game_controller.get_axis(pygame.CONTROLLER_AXIS_LEFTY)
        )
    )

    yaw = apply_deadzone(
        normalize_axis(
            game_controller.get_axis(pygame.CONTROLLER_AXIS_RIGHTX)
        )
    )

    left_trigger = normalize_trigger(
        game_controller.get_axis(pygame.CONTROLLER_AXIS_TRIGGERLEFT)
    )
    right_trigger = normalize_trigger(
        game_controller.get_axis(pygame.CONTROLLER_AXIS_TRIGGERRIGHT)
    )

    return {
        "surge": surge,
        "sway": sway,
        "yaw": yaw,
        "heave": right_trigger - left_trigger,
    }


def print_controls(controls):
    """Write exactly one compact JSON object on a line."""
    output = json.dumps(controls, separators=(",", ":"))
    print(output, flush=True)
    return output


def test():
    game_controller = None
    last_scan_time = 0.0
    controls = {"surge": 0.0, "sway": 0.0, "yaw": 0.0, "heave": 0.0}
    clock = pygame.time.Clock()

    try:
        # Initialize Pygame's input and event systems.
        pygame.init()
        pygame.joystick.init()
        sdl_controller.init()

        while True:
            # Keep Pygame's event queue current and allow a clean quit event.
            should_exit = any(
                event.type == pygame.QUIT for event in pygame.event.get()
            )
            if should_exit:
                break

            now = time.monotonic()

            # Find a controller at startup, or after a disconnect.
            if (
                game_controller is None
                and now - last_scan_time >= RESCAN_INTERVAL_SECONDS
            ):
                game_controller = discover_controller()
                last_scan_time = now

            if game_controller is not None and game_controller.attached:
                try:
                    controls = read_controls(game_controller)
                except pygame.error:
                    # A disconnect can happen between checking and reading.
                    if game_controller.attached:
                        raise
                    game_controller.quit()
                    game_controller = None
                    last_scan_time = 0.0
                    controls = {
                        "surge": 0.0,
                        "sway": 0.0,
                        "yaw": 0.0,
                        "heave": 0.0,
                    }
            else:
                if game_controller is not None:
                    game_controller.quit()
                    game_controller = None
                    last_scan_time = 0.0
                controls = {
                    "surge": 0.0,
                    "sway": 0.0,
                    "yaw": 0.0,
                    "heave": 0.0,
                }

            print_controls(controls)
            clock.tick(50)
            
    finally:
        # Always send a final all-stop value, including on Ctrl+C or errors.
        print_controls({"surge": 0.0, "sway": 0.0, "yaw": 0.0, "heave": 0.0})
        if game_controller is not None:
            game_controller.quit()
        pygame.quit()


def main():
    game_controller = None
    last_scan_time = 0.0
    controls = {"surge": 0.0, "sway": 0.0, "yaw": 0.0, "heave": 0.0}
    clock = pygame.time.Clock()

    try:
        # Initialize Pygame's input and event systems.
        pygame.init()
        pygame.joystick.init()
        sdl_controller.init()

        while True:
            # Keep Pygame's event queue current and allow a clean quit event.
            should_exit = any(
                event.type == pygame.QUIT for event in pygame.event.get()
            )
            if should_exit:
                break

            now = time.monotonic()

            # Find a controller at startup, or after a disconnect.
            if (
                game_controller is None
                and now - last_scan_time >= RESCAN_INTERVAL_SECONDS
            ):
                game_controller = discover_controller()
                last_scan_time = now

            if game_controller is not None and game_controller.attached:
                try:
                    controls = read_controls(game_controller)
                except pygame.error:
                    # A disconnect can happen between checking and reading.
                    if game_controller.attached:
                        raise
                    game_controller.quit()
                    game_controller = None
                    last_scan_time = 0.0
                    controls = {
                        "surge": 0.0,
                        "sway": 0.0,
                        "yaw": 0.0,
                        "heave": 0.0,
                    }
            else:
                if game_controller is not None:
                    game_controller.quit()
                    game_controller = None
                    last_scan_time = 0.0
                controls = {
                    "surge": 0.0,
                    "sway": 0.0,
                    "yaw": 0.0,
                    "heave": 0.0,
                }

            print_controls(controls)
            clock.tick(50)
            yield controls
            
    finally:
        # Always send a final all-stop value, including on Ctrl+C or errors.
        print_controls({"surge": 0.0, "sway": 0.0, "yaw": 0.0, "heave": 0.0})
        if game_controller is not None:
            game_controller.quit()
        pygame.quit()


if __name__ == "__main__":
    try:
        test()
    except RuntimeError as error:
        print("Controller error: {}".format(error), file=sys.stderr)
        sys.exit(1)
    except KeyboardInterrupt:
        # main() has already printed the final zero controls in its cleanup.
        pass