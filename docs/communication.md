# CyBot and Conductor Communication

## Overview

The CyBot scans the testing area and sends object data to the Conductor. The Conductor displays nearby objects on a map, provides manual driving controls, and confirms proposed moves during autonomous navigation. In autonomous mode, the CyBot looks for four small poles that mark the target and navigates to the center of the area they enclose.

## Proposed UART Protocol

Send one byte at a time. Each packet starts with `A5` (hex), then a 1-byte message ID, a 2-byte payload length, and the payload. The length counts only the payload. Send multibyte values least-significant byte first. A signed short uses 2 bytes and a float uses 4.

A pose is three floats in this order: X, Y, HEADING. X and Y are in millimeters. Heading is in degrees. Zero faces positive X, and positive turns are counterclockwise. The servo points straight ahead at 90°.

The receiver replies using the message ID plus `80` (hex). The reply starts with a status byte: 0 means success or approval, and 1 means failure or rejection. A status-only reply is 5 bytes including the header.

### Conductor → CyBot → Conductor

The Conductor sends the command and the CyBot replies. Sizes include the header and, for replies, the status byte. A failure reply carries only the status.

| ID (hex) | Command | Request data | Request bytes | Successful reply data after status | Reply bytes |
| --- | --- | --- | ---: | --- | ---: |
| 01 | Move Relative | Signed short in mm (positive moves forward) | 6 | Status only, after moving | 5 |
| 02 | Turn Relative | Signed short in degrees | 6 | Status only, after turning | 5 |
| 03 | Move To | Destination pose | 16 | Status only, after arriving | 5 |
| 04 | Return Home | None | 4 | Status only, after reaching (0, 0, 0) | 5 |
| 05 | Get Position | None | 4 | Current pose | 17 |
| 06 | Map | None | 4 | Status only, after mapping | 5 |
| 07 | Toggle Mode | None | 4 | One byte for the new mode (0 = manual, 1 = auto) | 6 |
| 08 | Get Objects | None | 4 | Object list | 7 + 44 × N |
| 09 | Get Distance in Front | None | 4 | Float ping distance from the front of the CyBot in cm, with the servo at 90° | 9 |

### CyBot → Conductor → CyBot

The CyBot sends the update and the Conductor sends a 5-byte status reply. For an Auto Move Update, the CyBot waits for approval before moving. The Conductor can reply to updates while waiting for a command to finish.

| ID (hex) | Update | Data | Update bytes |
| --- | --- | --- | ---: |
| 10 | Obstacle Encountered | One byte (1 = left bumper, 2 = right, 3 = both) | 5 |
| 11 | Auto Move Update | Proposed destination pose | 16 |
| 12 | Auto Scan Update | Same object list as Get Objects | 6 + 44 × N |

### Object List

Send a 2-byte unsigned count N, followed by N records from [ObjectInfo_t](../main/scan.h). Each record is 44 bytes. Send these fields in order.

- `num` as a signed 4-byte integer
- `mp` in degrees, then `s_dist`, `ir_dist`, and `len` in cm, each as a float
- `pos` and `scan_pos`, each as a pose (three floats)

## GUI and Navigation Reference

### Testing Area

The testing area measures 417 cm × 202 cm. Each grid cell measures 61 cm × 50.5 cm. Four poles, each 5 cm in diameter, mark the target cell. Each pole is centered on a grid intersection at one corner of that cell.

#### CyBot Orientation and Bumpers

The CyBot is 34 cm in diameter. Straight ahead is 0° relative to the CyBot and corresponds to a servo angle of 90°.

| Bumper reported | Angle relative to straight ahead |
| --- | --- |
| Left | −80° to −10° |
| Both | −10° to +10° |
| Right | +10° to +80° |

#### Map Display

Keep the CyBot marker at the center of the GUI map and scale it to represent its 34 cm footprint. As the CyBot moves, update the positions of surrounding objects relative to the marker. Use scan data and bumper reports to plot objects.

### Commands from the Conductor

#### Switch Between Manual and Autonomous Mode

Place a large mode toggle above the movement buttons. Use it to switch the CyBot between manual and autonomous operation.

#### Move Relative

Provide Forward and Backward buttons that move the CyBot in 20 mm increments. Send the requested displacement as a signed short in millimeters.

#### Turn Relative

Provide Left and Right buttons that turn the CyBot in place by 45° per press. Send the requested change in heading as a signed short in degrees.

#### Move To

Let the user enter an absolute destination and final heading for the CyBot to reach autonomously. Send three floats for x and y in millimeters and heading in degrees.

#### Return Home

Provide a button that sends the CyBot back to its starting pose (0, 0, 0).

#### Get Position

Provide a button to request the CyBot’s current pose. Return three floats containing x, y, and heading.

#### Map

Provide a button that manually runs the mapping function using the data collected so far.

#### Get Objects

Provide a button that requests all detected objects. Include every field defined in [ObjectInfo_t](../main/scan.h) in the returned table. Show each object’s width and map position in the GUI.

#### Get Distance in Front

Provide a button that requests the distance directly ahead. Point the servo to 90° and return the ping sensor reading.

### Updates from the CyBot

#### Obstacle Encountered

Report whether the left, right, or both bumpers triggered. Treat contact-only obstacles as 13 cm in diameter. In the GUI, represent the contact along the arc of the reported bumper sector. A right-bumper contact, for example, spans +10° to +80°.

To go around the obstacle, back up 18 cm and turn 90° toward the general direction of the planned route. Use the following maneuvers based on which bumper triggered, while avoiding other obstacles.

| Bumper hit | Initial turn | Forward travel | Turn back toward the route |
| --- | --- | --- | --- |
| Right | Left 90° | 20 cm | Right 90° |
| Right | Right 90° | 50 cm | Left 90° |
| Left | Right 90° | 20 cm | Left 90° |
| Left | Left 90° | 50 cm | Right 90° |

Resume the planned route after the maneuver.

#### Autonomous Move Update

Report the proposed autonomous move to the Conductor and wait for confirmation before proceeding.

#### Autonomous Scan Update

Report detected objects as they are found in autonomous mode. Use the same response format as Get Objects. Use the estimated width to classify objects detected by IR or ping as 5 cm, 11 cm, or 17 cm in diameter, then plot them at the matched size. Plot contact-only objects at 13 cm in diameter.

### Autonomous Target Recognition

Look for 5 cm poles. A pair spaced 61 cm or 50.5 cm apart indicates a candidate target edge. Find the four poles that form the target rectangle, use that rectangle to establish the map grid, and navigate to its center.
