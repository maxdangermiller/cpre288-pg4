# CyBot and Conductor Communication

## Overview

The CyBot scans the testing area and sends object data to the Conductor. The Conductor displays nearby objects on a map, provides manual driving controls, and confirms proposed moves during autonomous navigation. In autonomous mode, the CyBot looks for four small poles that mark the target and navigates to the center of the area they enclose.

## Testing Area

The testing area measures 417 cm × 202 cm. Each grid cell measures 61 cm × 50.5 cm. Four poles, each 5 cm in diameter, mark the target cell. Each pole is centered on a grid intersection at one corner of that cell.

### CyBot Orientation and Bumpers

The CyBot is 34 cm in diameter. Straight ahead is 0° relative to the CyBot and corresponds to a servo angle of 90°.

| Bumper reported | Angle relative to straight ahead |
| --- | --- |
| Left | −80° to −10° |
| Both | −10° to +10° |
| Right | +10° to +80° |

### Map Display

Keep the CyBot marker at the center of the GUI map and scale it to represent its 34 cm footprint. As the CyBot moves, update the positions of surrounding objects relative to the marker. Use scan data and bumper reports to plot objects.

## Commands from the Conductor

### Switch Between Manual and Autonomous Mode

Place a large mode toggle above the movement buttons. Use it to switch the CyBot between manual and autonomous operation.

### Move Relative

Provide Forward and Backward buttons that move the CyBot in 20 mm increments. Send the requested displacement as a signed short in millimeters.

### Turn Relative

Provide Left and Right buttons that turn the CyBot in place by 45° per press. Send the requested change in heading as a signed short in degrees.

### Move To

Let the user enter an absolute destination and final heading for the CyBot to reach autonomously. Send three floats for x and y in millimeters and heading in degrees.

### Return Home

Provide a button that sends the CyBot back to its starting pose (0, 0, 0).

### Get Position

Provide a button to request the CyBot’s current pose. Return three floats containing x, y, and heading.

### Map

Provide a button that manually runs the mapping function using the data collected so far.

### Get Objects

Provide a button that requests all detected objects. Include every field defined in [ObjectInfo_t](../main/scan.h) in the returned table. Show each object’s width and map position in the GUI.

### Get Distance in Front

Provide a button that requests the distance directly ahead. Point the servo to 90° and return the ping sensor reading.

## Updates from the CyBot

### Obstacle Encountered

Report whether the left, right, or both bumpers triggered. Treat contact-only obstacles as 13 cm in diameter. In the GUI, represent the contact along the arc of the reported bumper sector. A right-bumper contact, for example, spans +10° to +80°.

To go around the obstacle, back up 18 cm and turn 90° toward the general direction of the planned route. For a right-bumper contact, use the following maneuvers while avoiding other obstacles.

| Initial turn | Forward travel | Turn back toward the route |
| --- | --- | --- |
| Left 90° | 20 cm | Right 90° |
| Right 90° | 50 cm | Left 90° |

Resume the planned route after the maneuver.

### Autonomous Move Update

Report the proposed autonomous move to the Conductor and wait for confirmation before proceeding.

### Autonomous Scan Update

Report detected objects as they are found in autonomous mode. Use the same response format as Get Objects. Use the estimated width to classify objects detected by IR or ping as 5 cm, 11 cm, or 17 cm in diameter, then plot them at the matched size. Plot contact-only objects at 13 cm in diameter.

## Autonomous Target Recognition

Look for 5 cm poles. A pair spaced 61 cm or 50.5 cm apart indicates a candidate target edge. Find the four poles that form the target rectangle, use that rectangle to establish the map grid, and navigate to its center.

## Suggested Clarifications

### Coordinate System and Grid

Define the origin, axis directions, positive turn direction, and whether the GUI rotates the surroundings when the CyBot turns. Specify how the target-based grid relates to the starting pose. Explain how the 61 cm cells fit along the 417 cm dimension, including any partial cells or border space.

### Commands and Responses

Define message IDs, framing, field sizes, byte order, and units for each response, especially Get Position, Get Distance in Front, and object width. Clarify which commands are available in each mode and whether Map can trigger a fresh scan.

### Autonomous Move Confirmation

Specify who or what confirms a proposed move and what the CyBot should do if the Conductor rejects it or fails to respond. Define what happens to a pending or active move when the operator switches to manual mode.

### Obstacle Avoidance

Define maneuvers for left-bumper and simultaneous contacts. Specify how to estimate the location of a contact-only obstacle from a bumper sector and what to do when another object blocks the planned detour.

### Object Classification and Target Detection

Set tolerances for matching scan widths and pole spacing. Confirm that pole spacing is measured center to center and decide how to handle ambiguous readings, duplicate detections, or additional 5 cm objects near the target.
