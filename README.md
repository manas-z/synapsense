# SynapSense

SynapSense is a classroom wrist-motion prototype for the Seeed Studio XIAO nRF52840 Sense. It flags sustained acceleration pulses for a convulsive-motion demonstration. Repetitive daily motion can also trigger it. It has not been validated for seizure detection.

## Build and run

1. Open this folder in VS Code with the PlatformIO extension installed.
2. Build and upload the `seeed_xiao_nrf52840_sense` environment.
3. Open the board's serial port at 115200 baud.

The board samples acceleration at 25 Hz in idle mode, then switches to six-axis sampling at 50 Hz when motion wakes the detector. On a confirmed demo event it lights the onboard LED, reports the event on serial, and saves the latest 2.5 seconds of IMU data in RAM.

| Serial key | Action |
| --- | --- |
| `m` | Show the current mode |
| `v` | Toggle window diagnostics |
| `s` | Print one live sample |
| `r` | Toggle trace recording |
| `d` | Print the latest saved event |

The firmware currently uses the onboard LED and USB serial for alerts.
