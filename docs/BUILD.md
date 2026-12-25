# Build notes, Ronin v0.12.3

## Files

| What | What is in it |
|---|---|
| [Parts list (BOM)](bom/BOM_v0.12.3.md) | Printed and bought parts for each robot, with material and print settings ([spreadsheet](bom/BOM_v0.12.3.csv)) |
| [2D drawings](drawings/README.md) | 62 sheets with dimensions and hole tables, and a DXF of every printed part |
| [Print files](../ronin_stacks/v0.12.3/meshes) | One STL per part. They are in metres, so scale them by 1000 if your slicer expects millimetres |
| [Wiring](control_and_power.md) | Boards, fuses and power, with a [drawing to print](wiring_v0.12.3.pdf) |

## Servos of the humanoid

| Servo | Where | Supply | Torque | Number |
|---|---|---:|---:|---:|
| STS3215-C018 | arms and legs | 12 V | 30 kg cm | 22 |
| STS3250 | knees | 12 V | 50 kg cm | 2 |
| SCS0009 | neck | **6 V** | 2.3 kg cm | 2 |

**Never connect the neck servos to 12 V.** They have their own 6 V regulator in the chest.

Back to the [main page](../README.md).
