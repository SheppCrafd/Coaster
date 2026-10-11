# Assembly check

Made by `python hardware/verify_assembly.py`. **PASS**: 12 of 12 checks.

| Result | Check | Detail |
|---|---|---|
| PASS | screwdriver reaches all 44 screws at the step where it is driven | clear |
| PASS | no screw runs into a part it is not meant to pass through | clear |
| PASS | ultrasonic module slides on from -Y along the rail (Pi (long side towards +Y)) | clear (the rail and shim are the guide, so they are not obstacles) |
| PASS | LiDAR module slides on from -Y along the rail (Pi (long side towards +Y)) | clear (the rail and shim are the guide, so they are not obstacles) |
| PASS | ultrasonic module slides on from -Y along the rail (Pi (long side towards -Y)) | clear (the rail and shim are the guide, so they are not obstacles) |
| PASS | LiDAR module slides on from -Y along the rail (Pi (long side towards -Y)) | clear (the rail and shim are the guide, so they are not obstacles) |
| PASS | wiring plug is pushed on in -X, before the motor driver is fitted (Pi (long side towards +Y)) | clear (a snap ridge of at most 5 mm^3 is allowed) |
| PASS | wiring plug is pushed on in -X, before the motor driver is fitted (Pi (long side towards -Y)) | clear (a snap ridge of at most 5 mm^3 is allowed) |
| PASS | battery holder slides into its cage from the rear | clear |
| PASS | power bank drops into its shelf from above | clear |
| PASS | turning head is lowered onto its journal (before the small gear is on) | clear |
| PASS | small gear drops onto the horn from above, once the head is turned out of the way | works with the head turned to 60 to 300 degrees (seen from above, from the forward direction) |
