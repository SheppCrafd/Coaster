# Power smoke test

The robot has separate supplies: the USB-C bank powers the Pi, and the two-cell 18650 pack
powers the L298N and motors. The robot has no battery-voltage ADC, so use a multimeter for the
motor pack and `vcgencmd` for Pi undervoltage status.

## Pi and USB-C power bank

1. Boot the Pi from its USB-C bank and run:

   ```bash
   vcgencmd get_throttled
   ```

   `throttled=0x0` means the Pi has no current or recorded undervoltage/throttling flags since
   boot. To check under motor load, raise the drive wheels, run the short forward test in
   [motors.md](motors.md), then run the command again. The Pi should remain connected and
   report `0x0`.

2. The Pi must stay on the USB-C bank; do not power it from the L298N's 5 V output. If flags
   are non-zero, reboot to clear historical flags and repeat the check. A current undervoltage
   or a reboot under motor load means to check the bank, USB-C cable, and shared ground wiring.

## 18650 motor pack and kill switch

1. Raise the drive wheels and turn the kill switch off. Set the multimeter to **DC volts**
   (a range above 8 V). Measure across the L298N's motor-supply `+12V` and `GND` terminals.
   The switched side should read approximately 0 V.
2. Turn the kill switch on and measure the same terminals. Before a run, the motor pack must
   read **7.2–8.0 V**. Turn the switch off again after the check.
3. If the voltage is outside that band, do not run the experiment. Use a pack that measures
   within the allowed range; recharge a low pack as needed. Check that the switch interrupts the
   pack's positive wire.

Use the multimeter's voltage mode only. Do not put its current probes across the battery, short
the terminals, or charge cells while they are installed in the robot. The external 18650 charger
has no software interface; check its indicators according to its manual.
