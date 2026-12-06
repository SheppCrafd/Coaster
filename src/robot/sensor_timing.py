"""
sensor_timing.py  --  how often, and how late, each sensor's readings arrive.

The robot and the simulation both read these numbers. That way the simulated
sensors deliver readings at the same speed, and with the same delay, as the real ones.

Ultrasonic sensor (HC-SR04). The sensor class has its own thread that does this
over and over:
  1. Read the angle of the turning head.
  2. Send out a ping, then wait for the echo.
  The echo signal lasts as long as the sound takes to go out and come back. If
  nothing answers, it lasts about SONAR_NO_ECHO_PULSE_S.
  3. Store the finished reading together with the angle from step 1.
The thread starts a new ping every SONAR_PING_PERIOD_S, or when the last echo signal
ends, whichever is later. The robot's 50-times-a-second loop reads the newest pair of
(angle, distance). So each distance always goes with the direction it was really
measured in.
The wait is shorter than the 60 ms that the gpiozero library uses. We ignore anything
farther than SONAR_MAX_DISTANCE_M, so the old echo has faded (23 ms for 4 m) before
the next ping goes out.

LiDAR (LD19). The head turns at LD19_SCAN_HZ, clockwise when seen from above. Each
reading is filed under its whole-degree direction, in the robot's own frame, and kept
for up to LD19_MAX_AGE_S. A request for a direction returns the nearest stored reading
within +/-LD19_WINDOW_DEG of it.
"""

SPEED_OF_SOUND_MPS = 343.26          # the speed of sound that gpiozero's DistanceSensor uses

# THE ULTRASONIC HEAD SWEEPS BACK AND FORTH (2026-12-06). A full turn made the extender bonk the
# AS5600 gantry behind the head, and there was no time to change the hardware (Micah). The head
# only ever used the shared field of view anyway (sensors.FOV_BLIND_*: readings from +98 round the
# back to -72 are thrown away), so it now sweeps exactly that arc and never goes round the back.
# A thread polls the head's angle every SONAR_SWEEP_POLL_S and reverses the continuous-turn servo
# once the head has passed an edge (sweep_direction). The servo takes a moment to stop and turn
# round, so the head overshoots a little into the blanked arc: still far (about 80 degrees) from
# the gantry. The simulation (sim/rl/world2d) uses this same rule and poll time.
SONAR_SWEEP_FROM_DEG = -72.0         # the clockwise edge: sensors.FOV_BLIND_TO_DEG - 360
SONAR_SWEEP_TO_DEG = 98.0            # the anticlockwise edge: sensors.FOV_BLIND_FROM_DEG
SONAR_SWEEP_POLL_S = 0.005           # how often the sweep thread reads the head's angle


def sweep_direction(angle_deg: float, direction: int) -> int:
    """Which way the head should turn next (+1 anticlockwise, -1 clockwise), given its angle in
    degrees (-180 to 180, anticlockwise from straight ahead) and the way it is turning now. Past
    the anticlockwise edge, anywhere up to straight behind, it turns back clockwise; past the
    clockwise edge it turns back anticlockwise. So from any start it heads into the field of view
    the short way, never through the back where the gantry is."""
    if angle_deg > SONAR_SWEEP_TO_DEG:
        return -1
    if angle_deg < SONAR_SWEEP_FROM_DEG:
        return 1
    return direction

SONAR_PING_PERIOD_S = 0.030          # shortest time from one ping to the next (a 4 m echo is back in 23 ms)
SONAR_MAX_DISTANCE_M = 4.0           # the farthest distance the ultrasonic sensor class reports
# Ultrasonic readings below this are the robot hearing ITSELF (its own body at the edge of the blind
# arc read 2 to 3.6 cm on the real robot, 2026-12-02) or the transducer still ringing just after a
# ping; nothing in the course can be that close to the transducer without already touching the
# robot. They count as no echo, on the robot and in the simulation.
SONAR_MIN_VALID_CM = 5.0
# The last-resort stop, on the robot AND in the simulation: any raw reading this close ends the run
# (policy_runner.run_policy, sim/rl/eval.py) as "sensor_too_close".
RAW_STOP_CM = 5.0                # the LiDAR (Micah's choice, 2026-12-02; was 9, then 7)
RAW_STOP_CM_ULTRASONIC = 2.0     # Micah's choice for the ultrasonic (2026-12-03; was 3); below SONAR_MIN_VALID_CM, so in
                                 # practice it never fires: an ultrasonic run ends on the video's collision call


RAW_STOP_COUNT = 3               # the close reading must persist this many readings in a row (~60 ms): a single
                                 # false-short reading (an LD19 bounce reads 10-60% of the true distance) does
                                 # not end a run; something really that close keeps reading close


class RawStop:
    """The last-resort stop, shared by policy_runner and sim/rl/eval.py: update() with each raw
    reading; it returns True once RAW_STOP_COUNT readings in a row are at or under the distance."""

    def __init__(self, sensor: str) -> None:
        self.cm = raw_stop_cm(sensor)
        self.run = 0

    def update(self, r_cm: float) -> bool:
        self.run = self.run + 1 if 0.0 < r_cm <= self.cm else 0
        return self.run >= RAW_STOP_COUNT


def raw_stop_cm(sensor: str) -> float:
    """The raw-reading stop distance for this sensor (the robot and the simulation use the same)."""
    return RAW_STOP_CM_ULTRASONIC if sensor in ("ultrasonic", "sonar") else RAW_STOP_CM
SONAR_NO_ECHO_PULSE_S = 0.038        # how long the HC-SR04's echo signal lasts when no echo returns
SONAR_TRIGGER_S = 0.0005             # the trigger pulse, plus the time for the echo line to go high

LD19_SCAN_HZ = 10.0                  # turns per second of the LD19 (typical value in its datasheet)
LD19_MAX_AGE_S = 0.3                 # the oldest reading lidar_ld19.LD19.sample will still return
LD19_WINDOW_DEG = 4                  # how far either side of a direction lidar_ld19.LD19.sample looks
