import thrusters.controller as controller
import thrusters.motor_mixing as motor_mixing
import features.speed_mode as speed_mode
import json
import sys

def main():
    # Create the mixer and start listening for speed-mode changes.
    mixer = motor_mixing.ROVMotorMixer()
    speed_mode.start()

    try:
        # Read the latest speed mode on every controller update.
        for controls in controller.main():
            motor_command = mixer.mix(controls)
            multiplier = speed_mode.get_multiplier()

            for thruster, value in motor_command.items():
                motor_command[thruster] = value * multiplier

            try:
                # Send one JSON line for the separate simulator process.
                print(json.dumps(motor_command), flush=True)
            except BrokenPipeError:
                # The simulator closed its input, so stop the control loop.
                break
    finally:
        speed_mode.stop()

if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nProgram stopped by user.")
        sys.exit(0)  # Exit cleanly without an error code