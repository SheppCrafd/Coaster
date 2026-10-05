"""
sensor_timing.py  --  when each sensor's data actually arrives on the robot.

The robot and the simulator both import these numbers, so the simulated sensors
deliver data at the same rate and with the same age as the real ones.

HC-SR04 (sensors.UltrasonicSensor's own ping thread, edge times from pigpio):
  every SONAR_PING_PERIOD_S (or when the previous echo pulse ends, if later) it reads
  the rotor angle, fires a ping and waits for the
  echo; the echo pulse lasts the sound's round trip, or about SONAR_NO_ECHO_PULSE_S
  when nothing answers. The finished echo is stored with the angle read at the moment
  of the ping, and the 50 Hz controller reads the latest (angle, range) pair, so a
  range is always paired with the bearing it was actually measured on.
  The period is shorter than gpiozero's 60 ms default: nothing past SONAR_MAX_DISTANCE_M
  is wanted, so the previous echo has died out (23 ms at 4 m) before the next ping.

LD19:
  the head turns at LD19_SCAN_HZ, clockwise seen from above. Each return is stored
  under its whole-degree robot-frame bearing and kept for up to LD19_MAX_AGE_S;
  a reading takes the nearest stored return within +/-LD19_WINDOW_DEG.
"""

SPEED_OF_SOUND_MPS = 343.26          # gpiozero DistanceSensor.speed_of_sound

SONAR_PING_PERIOD_S = 0.030          # minimum time from one ping to the next (a 4 m echo is back in 23 ms)
SONAR_MAX_DISTANCE_M = 4.0           # sensors.UltrasonicSensor max_distance
SONAR_NO_ECHO_PULSE_S = 0.038        # HC-SR04 echo pulse when no echo returns
SONAR_TRIGGER_S = 0.0005             # trigger pulse + time for the echo line to rise

LD19_SCAN_HZ = 10.0                  # LD19 rotation rate (datasheet typical)
LD19_MAX_AGE_S = 0.3                 # lidar_ld19.LD19.sample max_age_s
LD19_WINDOW_DEG = 4                  # lidar_ld19.LD19.sample window
