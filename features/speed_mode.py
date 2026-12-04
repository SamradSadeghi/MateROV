"""Read speed-mode changes from the keyboard."""

import threading

from pynput import keyboard


# The keys set these multipliers: precision, drive, and turbo.
MODES = {
    "q": 0.1,
    "w": 0.5,
    "e": 1.0,
}

multiplier = MODES["w"]
lock = threading.Lock()
listener = None


def start():
    """Start listening for mode keys without blocking the control loop."""
    global listener

    if listener is not None:
        raise RuntimeError("Speed mode listener has already been started.")

    listener = keyboard.Listener(on_press=on_press)
    listener.start()


def get_multiplier():
    """Return the latest speed multiplier safely across threads."""
    with lock:
        return multiplier


def stop():
    """Stop the keyboard listener when the app exits."""
    global listener

    if listener is not None:
        listener.stop()
        listener.join()


def on_press(key):
    """Update the multiplier when q, w, or e is pressed."""
    global multiplier

    char = getattr(key, "char", None)
    if char is None:
        return

    new_multiplier = MODES.get(char.lower())
    if new_multiplier is not None:
        with lock:
            multiplier = new_multiplier