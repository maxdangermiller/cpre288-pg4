map of where the objects:

417 centimeters x 202 centimeters
each square is 61 cm x 50.5 centimeters
the target will have small poles, which are always 5 cm in diameter, in each corner of the targer square, witht he poles being center of the intersection
the cybot is 34 centimeters in diamter. And say the top of the cybot is 0 degrees, that is where the servo reaches when it is at 90 degrees for the servo. the left bumper starts from -80 degrees to -10 degrees, and the right bumper starts from 80 degrees to 10 degrees, and when both bummpers it would be -10 degrees to 10 degrees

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
        all objects that are bumped in to have a diameter of 13 cm, but the object will say that it has hit its right or left or both bumpers. So if it is hit on the right sensor, just say the object is that whole sensor (10 degrres to 80 degrees) and it plots it like an object in that smae 10 degreesn to 80 degrees concave circle circumference, and that object is 13 cm wdit. then it should go around that object. So it goes backwards 8 centimeters, turn to the direction is path finded to go's general direction by 90 degrees (so like if it wanted to go right in the future, then the object turns turns right 90 degrees, and vice versa), then if the obejct was the right bumped and turns left, it should move forward 8 cm, git
  - [ ] Auto Move Update - CyBot reports where the auto mode would like to go, and waits for a confirmation from the conductor before continuing
  - [ ] Auto scan update - CyBot reports found objects unprompted while in auto mode (should be the same format as Get Object command)