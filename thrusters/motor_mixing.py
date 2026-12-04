"""Create motor mixing maxtrix for a standard 6 thruster ROV given JSON controll inputs"""

import numpy as np


# Verified maximum normalized output for each thruster.
THRUSTER_NAMES = [
    "Front_Left",
    "Front_Right",
    "Rear_Left",
    "Rear_Right",
    "Vert_Left",
    "Vert_Right",
]
SAFE_OUTPUT_LIMITS = {
    "Front_Left": 1.0,
    "Front_Right": 1.0,
    "Rear_Left": 1.0,
    "Rear_Right": 1.0,
    "Vert_Left": 1.0,
    "Vert_Right": 1.0,
}


class ROVMotorMixer:

  def __init__(self):
    # Thruster Allocation Matrix (TAM)
    # Rows: [Surge, Sway, Heave, Yaw]
    # Columns: [T1(Front-Left), T2(Front-Right), T3(Rear-Left), T4(Rear-Right), T5(Vert-Left), T6(Vert-Right)]

    s = np.sin(np.pi / 4)  # 0.7071 for 45-degree vectored thrusters

    # Note: Signs depend on propeller pitch and mounting orientation.
    # Standard convention: +Surge = Forward, +Sway = Right, +Heave = Up, +Yaw = Clockwise
    self.allocation_matrix = np.array([
        [s, s, -s, -s, 0.0, 0.0],  # Surge (X)
        [s, -s, s, -s, 0.0, 0.0],  # Sway  (Y)
        [0.0, 0.0, 0.0, 0.0, 1.0, 1.0],  # Heave (Z)
        [s, -s, -s, s, 0.0, 0.0],  # Yaw   (Rz)
    ])

    # Compute the Moore-Penrose pseudoinverse to map desired forces -> thruster outputs
    self.mixing_matrix = np.linalg.pinv(self.allocation_matrix)
    self.output_limits = np.array(
        [SAFE_OUTPUT_LIMITS[name] for name in THRUSTER_NAMES],
        dtype=float,
    )
    if np.any(self.output_limits <= 0.0) or np.any(self.output_limits > 1.0):
      raise ValueError("Thruster output limits must be greater than 0 and at most 1.")

    # Make full input on any single axis use that axis's available motor range.
    max_axis_output = np.max(
        np.abs(self.mixing_matrix) / self.output_limits[:, np.newaxis],
        axis=0,
    )
    self.axis_gains = 1.0 / max_axis_output

  def mix(self, controls: dict) -> dict:
    """Calculates normalized thruster outputs (-1.0 to 1.0) from pilot inputs (-1.0 to 1.0)."""

    # Assign controls dictionary values to motion variables
    surge = controls["surge"]
    sway = controls["sway"]
    heave = controls["heave"]
    yaw = controls["yaw"]

    # Input vector
    desired_motion = np.array([surge, sway, heave, yaw]) * self.axis_gains

    # Calculate raw motor outputs
    raw_outputs = self.mixing_matrix @ desired_motion

    # Scale combined commands uniformly if any thruster exceeds its safe limit.
    max_ratio = np.max(np.abs(raw_outputs) / self.output_limits)
    if max_ratio > 1.0:
      raw_outputs = raw_outputs / max_ratio

    return {
        name: round(float(val), 4)
        for name, val in zip(THRUSTER_NAMES, raw_outputs)
    }


# --- Example Usage ---
if __name__ == "__main__":
  mixer = ROVMotorMixer()

  # Command: Full forward (surge=1.0), half right (sway=0.5), slight dive (heave=-0.2), no turn (yaw=0.0)
  motor_commands = mixer.mix({"surge":1.0, "sway":0.5, "heave":-0.2, "yaw":0.0})

  for thruster, power in motor_commands.items():
    print(f"{thruster:12}: {power:+.4f}")
