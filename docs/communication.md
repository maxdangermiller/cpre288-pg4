# CyBot and Conductor Communication

## Overview

The Python Conductor connects to the CyBot over UART. Python keeps the map, plans the route, and sends one movement command at a time. The CyBot follows those commands and reports its position, scan results, and sensor events.

## Proposed UART Messages

Send the bytes in bracket order, one byte at a time. The first byte is the message ID. Each ID determines which fields follow. Send multibyte values least-significant byte first. A signed short is 2 bytes and a float is 4 bytes.

A pose is three floats in the order X, Y, HEADING. X and Y are in millimeters. Heading is in degrees. A heading of 0° faces positive X, and positive turns are counterclockwise.

### Conductor → CyBot → Conductor

The Conductor sends the command in the second column. The CyBot sends the reply in the fourth column. The byte count includes the message ID.

| Command | Conductor sends | Request bytes | CyBot sends |
| --- | --- | ---: | --- |
| Move Relative | `[0x01] [Distance in mm]` (signed short) | 3 | `[0x81] [Status]` |
| Turn Relative | `[0x02] [Turn in degrees]` (signed short) | 3 | `[0x82] [Status]` |
| Move To | `[0x03] [X] [Y] [HEADING]` | 13 | `[0x83] [Status]` |
| Return Home | `[0x04]` | 1 | `[0x84] [Status]` |
| Get Position | `[0x05]` | 1 | `[0x85] [Status] [X] [Y] [HEADING]` |
| Map (Scan) | `[0x06]` | 1 | `[0x86] [Status]` |
| Get Objects | `[0x08]` | 1 | `[0x88] [Status] [Object list]` |
| Get Distance in Front | `[0x09]` | 1 | `[0x89] [Status] [Distance in mm]` (float) |
| Send Arrived Message | `[0x67]` | 1 | `[0x96] [Status]` |

Status is one byte. The CyBot sends 0x00 when the command finishes and 0x01 if it fails. On failure, the reply ends after the status byte. Move To follows one leg of the route sent by Python. For Return Home, Python plans the route back and sends 0x04 for the final leg to (0, 0, 0). Map runs a fresh scan. Python then sends Get Objects and updates the GUI. Get Distance in Front takes a single ping with the servo at 90° and reports the distance from the front of the CyBot to the first object ahead.

For example, to move forward 20 mm, the Conductor sends `01 14 00`. The CyBot replies with `81 00` when the move finishes.

### CyBot → Conductor → CyBot

The CyBot sends the update first. The Conductor replies with the listed ID and a one-byte status. It continues to handle updates while waiting for a command reply.

| Update | CyBot sends | Conductor sends |
| --- | --- | --- |
| Obstacle Encountered | `[0x10] [Bumper] [X] [Y] [HEADING]` | `[0x90] [Status]` |
| Auto Move Update | `[0x11] [X] [Y] [HEADING]` | `[0x91] [Status]` |
| Auto Scan Update | `[0x12] [Object Count] [Object list]` | `[0x92] [Status]` |
| Border Detected | `[0x13] [Border Type] [Border X] [Border Y]` (two floats in mm) | `[0x93] [Status]` |
| String Message | `[0x14] [length (short)] [string]` | `[0x94] [Status]` |

**Data specs:**
- Bumper is one byte. Use 0x01 for left, 0x02 for right, and 0x03 for both. 
- X, Y, and Heading are all 4 bytes each representing a float
- Border Type is one byte. 0x01 for black, 0x02 for white

The pose is where the CyBot was when it hit the obstacle. Auto Move Update reports the current pose during a move. Python replies with 0x00 to confirm it received the update or 0x01 if it could not process it. Since Python picks each destination, the update reports progress and the next move comes from a new command. Auto Scan Update can arrive without a request whenever the CyBot has new scan results.

### Object List

Get Objects and Auto Scan Update use the same layout. Send a 2-byte unsigned count, followed by that many 44-byte records. Each record contains these fields from [ObjectInfo_t](../main/scan.h), in order.

- `num` as a signed 4-byte integer
- `mp` in degrees, then `s_dist`, `ir_dist`, and `len` in mm, each as a float
- `pos` and `scan_pos`, each as three floats in pose order

## GUI and Navigation Reference

### Map Display

The CyBot can start anywhere in the 417 cm × 202 cm testing area. Use its starting pose as the map's initial reference. Keep the map visible and its orientation fixed while the 34 cm CyBot marker moves and turns. Add objects as scans and bumper reports arrive. Draw no grid. Add a border to the map only after the border detector reports it.

The map can zoom in on the CyBot with the + and − buttons, the = and - keys, or the scroll wheel. Each step doubles or halves the zoom, up to 16×. While zoomed in, the map stays centered on the CyBot and fills the plot area.

Shade the parts of the map each Auto Scan Update has covered. Green means small and large objects are both reliable there, up to 60 cm from the sensor. Yellow means only large objects are reliable, from 60 cm to 1 m from the sensor. Leave the rest unshaded, including anything within 6 cm of the CyBot's edge, since the sensor can miss objects that close. The sensor can only see the first object in its beam, so leave the area behind each known object unshaded. A square stays at the best level any scan has given it.

When the Conductor refuses a move, briefly show the attempted path as a red dashed line, with a red ring around each obstacle it would hit.

### Manual and Autonomous Modes

Store the mode in the Python Conductor. Toggle Mode is a GUI action that updates the local state and displays the new mode. It sends no UART command. In manual mode, Forward and Backward send movement commands using the step size field (20 mm by default), Left and Right send 45° turn commands, and Scan requests a fresh scan. After Scan succeeds, request Get Objects to update the map. Ping Ahead sends Get Distance in Front and shows the distance in the status bar.

Before sending Forward, Backward, Go To, or Return Home, the Conductor checks the straight-line path against every known object and bump obstacle. It refuses the move if the CyBot's edge would come within 2 cm of an obstacle's edge. If the CyBot is already that close to an obstacle, moves that don't get any closer are still allowed. If every direction would get closer to one of these obstacles, they are ignored so the CyBot can always drive out, since drift can place a new object right next to it. In autonomous mode, Python picks the next destination from the map and sends Move To. It waits for the reply before sending the next move. When the operator switches to manual mode, Python stops sending new route commands and uses the GUI controls once the current command finishes.

### Driving Forward Only

The scanner, bumpers, and cliff sensors are all on the front, so the CyBot always drives forward to reach a new location. If the target is behind it, it turns to face the target first. A Backward command turns the CyBot around, drives forward, then turns back to its original heading. The CyBot only drives backward to fix a small overshoot of the target, or to back away from a bump or cliff.

### Bumper Contacts and Detours

Treat contact-only obstacles as 13 cm in diameter. Plot up to six obstacle markers along the triggered bumper's arc at the CyBot's contact pose. Bumper angles are relative to straight ahead, with negative angles to the left and positive angles to the right.

| Bumper hit | Contact arc |
| --- | --- |
| Left | −80° to −10° |
| Right | +10° to +80° |
| Both | −10° to +10° |

When a bumper triggers during a move, the CyBot stops, reports the hit, and replies to the move with failure. In autonomous mode, Python picks the detour from the table based on the direction of the planned path. It sends each backup, turn, and forward step as a separate command, then continues planning from the new position.

| Bumper hit | Desired path heads | Back up | Initial turn | Forward travel | Turn back toward the route |
| --- | --- | --- | --- | --- | --- |
| Right | Forward left | 18 cm | Left 90° | 20 cm | Right 90° |
| Right | Forward right | 18 cm | Right 90° | 50 cm | Left 90° |
| Left | Forward right | 18 cm | Right 90° | 20 cm | Left 90° |
| Left | Forward left | 18 cm | Left 90° | 50 cm | Right 90° |
| Both | Forward right | 5 cm | Right 90° | 30 cm | Left 90° |
| Both | Forward left | 5 cm | Left 90° | 30 cm | Right 90° |

### Target Detection

Use the measured width to match scanned objects to the closest nominal diameter of 5 cm, 11 cm, or 17 cm, with up to 5 cm of error. The target has four 5 cm poles in a rectangle measuring 61 cm by 50.5 cm, center to center. Allow up to 5 cm of error in each measured side. Python checks the map for four distinct poles that form the rectangle, then plans a route to its center. It treats other 5 cm poles as obstacles.
