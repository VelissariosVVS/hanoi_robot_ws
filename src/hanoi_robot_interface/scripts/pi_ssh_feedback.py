#!/usr/bin/env python3
"""Read myArm angles on demand over an SSH standard-I/O session."""

# Convert Python dictionaries into JSON messages.
import json

# Access the standard input stream for incoming SSH requests.
import sys

# Elephant Robotics SDK for communicating with the myArm.
from pymycobot.myarm import MyArm


def main():

    # Initialize the serial connection between the Raspberry Pi
    # and the physical robot controller.
    #
    # Serial device: /dev/ttyAMA0
    # Baud rate: 115200 bits per second.
    arm = MyArm("/dev/ttyAMA0", 115200)

    try:

        # Notify the laptop that the SDK object has been initialized.
        #
        # flush=True immediately sends the output.
        print("ready", flush=True)

        # Continuously wait for incoming requests through SSH.
        for request in sys.stdin:

            # Remove whitespace and newline characters.
            #
            # Only the "read" command is supported.
            # Any other command terminates the loop.
            if request.strip() != "read":
                break

            # Request the measured joint angles from the robot.
            #
            # The returned angles are expressed in degrees.
            payload = {
                "angles_deg": arm.get_angles(),

                # Placeholder for the measurement age.
                # Actual feedback latency is not measured here.
                "sample_age_sec": 0.0
            }

            # Convert the measurement into a JSON message.
            #
            # allow_nan=False rejects NaN and infinity.
            #
            # flush=True immediately sends the response
            # back to the laptop through SSH.
            print(
                json.dumps(payload, allow_nan=False),
                flush=True
            )

    finally:

        # Always close the serial connection when leaving
        # the try block, including when an exception occurs.
        arm.close()


# Execute main only when this script is run directly.
if __name__ == "__main__":
    main()