map of where the objects:

417 centimeters x 202 centimeters
each square is 61 cm x 50.5 centimeters
the target will have small poles of around 5 cm in each corner of the targer square

should have a dot of the cybot's porportion wdith and depth to determine where it is on the map, should be the center of teh gui
the cybot shouldn't move 

it does a scan, to detect the obejcts around it, and plotting that on the map to where it shoudl be next to the cybot


### 🛠️ Steps to Complete
- [ ] **Determine command sequence for Conductor->CyBot->Conductor**
  - [ ] Move Relative - move forward or backward by an increment; where increment is a signed short in mm
  - [ ] Turn Relative - turn by an increment from the current angle; where increment is a signed short in degrees
  - [ ] Move To - move to an absolute position; must include three floats for x (mm), y (mm), and heading (degrees)
  - [ ] Return home - tells the bot to move back to (0,0,0)
  - [ ] Get Position - Returns three floats representing the current position of the CyBot
  - [ ] Map - Manually runs the mapping function
  - [ ] Toggle Mode - Toggles between manual and auto mode, and returns the state that it switched to
  - [ ] Get Objects - Returns a list of objects that have been detected or found. This table should include all information stored by ObjectInfo_t in [scan.h](https://github.com/maxdangermiller/cpre288-pg4/blob/main/main/scan.h).
  - [ ] Get Distance in front - returns ping distance with servo pointed at 90 degrees.

  
- [ ] **Determine command sequence for CyBot->Conductor->CyBot**
  - [ ] Obstacle Encountered - CyBot reports to Conductor when it has bumped into an object
  - [ ] Auto Move Update - CyBot reports where the auto mode would like to go, and waits for a confirmation from the conductor before continuing
  - [ ] Auto scan update - CyBot reports found objects unprompted while in auto mode (should be the same format as Get Object command)