map of where the objects are located:
417 centimeters x 202 centimeters // total area of the testing zone
each square is 61 cm x 50.5 centimeters 
the target will have small poles, which are always 5 cm in diameter, in each corner of the target square, with the poles being center of the intersection of square boarders
the cybot is 34 centimeters in diamter. And say the top of the cybot is 0 degrees, that is where the servo reaches when it is at 90 degrees for the servo. the left bumper starts from -80 degrees to -10 degrees, and the right bumper starts from 80 degrees to 10 degrees, and when both bummpers it would be -10 degrees to 10 degrees

The user interface should have a dot of the cybot's porportion wdith and depth to determine where it is on the map, should be the center of the gui map
the cybot shouldn't move on the map while it is navigating the testing zone. Only the objects surrounding it should move in relation to the cybot. 

the cybot does a scan to detect the obejcts around it. It then sends that information to the conductor to plot the map that shows the user where it it located and where the obkects are in relation to the cybot. 


🛠️ Steps to Complete
**Determine command sequence for Conductor->CyBot->Conductor**
  - [ ] Manual to Autonomous Mode - tells the bot to change between moving manually and moving autonomously. 
  There should be a large button on top of the movement buttons on the interface that allows the user to change the settings from autonomous mode to manual and vice versa.  
  - [ ] Move Relative - move forward or backward by an increment; where increment is a signed short in mm
  There should be two buttons on the user interface screen that allow the user to manually move the bot either forward or backward in 20 mm incraments. 
  - [ ] Turn Relative - turn by an increment from the current angle; where increment is a signed short in degrees
There should be two buttons on the user interface that allow the user to manually turn the bot by 45 degree increments in place. These buttons will correspond with the bot turing to the right or left.  
  - [ ] Move To - move to an absolute position; must include three floats for x (mm), y (mm), and heading (degrees)
  There should be an option on the user interface where the user can input coordinates and an angle that the cybot will face and the bot should use that information to autonomously move itself into that position. 
  - [ ] Return home - tells the bot to move back to (0,0,0)
  There should be a button on the user interface that allows the user to promt the bot to return back to its original location. 
  - [ ] Get Position - Returns three floats representing the current position of the CyBot
  There should be a button that allows the user to request the exact position (x and y coordinates and angle) of the bot. 
  - [ ] Map - Manually runs the mapping function
  There should be a button that allows the user to manually request a map to be generated out of the data that the bot has collected so far. 
  - [ ] Get Objects - Returns a list of objects that have been detected or found. This table should include all information stored by ObjectInfo_t in [scan.h](https://github.com/maxdangermiller/cpre288-pg4/blob/main/main/scan.h).
  There should be a button that allows the user to generate a list of all objects the cybot had detected as well as its width and exact position on the map. 
  - [ ] Get Distance in front - returns ping distance with servo pointed at 90 degrees.
  There should be a button that allows the user to detect any objects directly infront of the bot and determine its distance. 



**Determine command sequence for CyBot->Conductor->CyBot**
  - [ ] Obstacle Encountered - CyBot reports to Conductor when it has bumped into an object
        all objects that are bumped in to have a diameter of 13 cm, but the object will say that it has hit its right or left or both bumpers. So if it is hit on the right sensor, just say the object is that whole sensor (10 degrres to 80 degrees) and it plots it like an object in that smae 10 degreesn to 80 degrees concave circle circumference, and that object is 13 cm wdit. then it should go around that object. So it goes backwards 18 centimeters, turn to the direction is path finded to go's general direction by 90 degrees (so like if it wanted to go right in the future, then the object turns turns right 90 degrees, and vice versa), then if the obejct was the right bumped, moved back, and turned left, it should move forward 20 cm, turn right 90 degrees then continue on it desired path way. If the objec was right bumped, moved back, and turned right, it should move forward 50 cm, turn left 90 degrees, and continue on its desired path. obviously making sure it doesn't bump itno any obejcts on the way by avoiding it.
  - [ ] Auto Move Update - CyBot reports where the auto mode would like to go, and waits for a confirmation from the conductor before continuing
checking for if that signifier (the 4 corner object with 5 cm diameter), meaning that if it finds that object, and finds another one that is either 61 cm or 50.5 cm away from each other's snesor, it shows that that is the target area, and creates a graph with squares based on that target. Then it tries to go to that object and find the box that the 4 objects create and goes to its center. then it creates the graph based on that square.
  - [ ] Auto scan update - CyBot reports found objects unprompted while in auto mode (should be the same format as Get Object command)
adding those objects and its width, which would alays equal its diameter. There are 4 different type of obejcts, the unseen objects (the one to bump into) that are 13 centimeters in diameter, another object that will be seen with ir or ping that has 5 centimeters in diameter, another object that will be seen with ir or ping with 17 centimeters in diameter, and another object that will be seen with ir or ping 11 centimeters in diameter. once it detects taht object, it uses its predicted width, and find one of those seen obejcts iwth ir or ping and matches it to those distance, and then plots that on the gui (5, 11, or 17 cm)