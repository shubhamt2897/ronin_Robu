# Ronin v0.10 wiring

Lengths are estimates with slack for the joint movement. Measure on the printed parts before cutting.

**Never connect the two neck servos to the 12 V servo chain.** They take 4 to 7.4 V.

| From | To | Length (mm) | Plug |
|---|---|---|---|
| battery 3S | fuse on the back panel | 160 | XT30 |
| fuse | switch | 80 | spade |
| switch | 12 V converter in | 160 | XT30 |
| charge plug on the back panel | battery side of the switch | 120 | XT30 |
| 12 V converter out | bus hub power | 100 | XT30 |
| bus hub | Pi USB | 200 | USB-A to USB-C |
| 5 V 5 A step-down (not placed) | Pi power | 200 | USB-C |
| bus hub | lower lock, chest side | 220 | 5264 3-pin |
| 12 V converter out | lower lock, chest side | 220 | XT30 |
| lower lock, pelvis side | pelvis bus board | 130 | 5264 3-pin |
| lower lock, pelvis side | pelvis bus board | 130 | XT30 |
| bus hub | upper lock, chest side | 200 | 5264 3-pin |
| 12 V converter out | upper lock, chest side | 200 | XT30 |
| upper lock, collar side | ESP32 | 110 | 5264 3-pin |
| upper lock, collar side | ESP32 supply | 110 | XT30 |
| ESP32 | neck turning servo (SCS0009) | 100 | 3-pin bus, 6 V only |
| neck turning servo | head tilt servo (SCS0009), through the neck ball | 200 | 3-pin bus, 6 V only |
| 6 V supply (not placed) | ESP32 board, neck servo plug | 150 | 2-pin |
| ESP32 | round displays, through the neck ball | 320 | 8-pin 1.25 mm |
| Pi | head camera, through both locks | 500 | 22-pin flat cable |
| bus hub | right shoulder pan | 240 | 5264 3-pin |
| right shoulder pan | right shoulder lift | 150 | 5264 3-pin |
| right shoulder lift | right elbow, extension | 210 | 5264 3-pin |
| right elbow | right wrist flex, extension | 220 | 5264 3-pin |
| right wrist flex | right wrist roll | 150 | 5264 3-pin |
| right wrist roll | right grip | 150 | 5264 3-pin |
| pelvis bus board | right hip yaw | 150 | 5264 3-pin |
| right hip yaw | right hip roll | 150 | 5264 3-pin |
| right hip roll | right hip pitch, extension | 190 | 5264 3-pin |
| right hip pitch | right knee, extension | 210 | 5264 3-pin |
| right knee | right ankle A | 150 | 5264 3-pin |
| right ankle A | right ankle B | 150 | 5264 3-pin |
| bus hub | left shoulder pan | 240 | 5264 3-pin |
| left shoulder pan | left shoulder lift | 150 | 5264 3-pin |
| left shoulder lift | left elbow, extension | 210 | 5264 3-pin |
| left elbow | left wrist flex, extension | 220 | 5264 3-pin |
| left wrist flex | left wrist roll | 150 | 5264 3-pin |
| left wrist roll | left grip | 150 | 5264 3-pin |
| pelvis bus board | left hip yaw | 150 | 5264 3-pin |
| left hip yaw | left hip roll | 150 | 5264 3-pin |
| left hip roll | left hip pitch, extension | 190 | 5264 3-pin |
| left hip pitch | left knee, extension | 210 | 5264 3-pin |
| left knee | left ankle A | 150 | 5264 3-pin |
| left ankle A | left ankle B | 150 | 5264 3-pin |
| biped only: small 3S battery | upper lock, collar side | 120 | XT30 |
