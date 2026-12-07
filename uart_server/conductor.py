# conductor.py
# Name: Conductor UI
# Author: Max Miller

# Initially Designed using https://visualtkinter.com

from collections.abc import Callable
import math
import tkinter as tk
from matplotlib.patches import Circle
from matplotlib.colors import ListedColormap
from matplotlib.figure import Figure
from matplotlib.backend_bases import MouseEvent
from matplotlib.backends.backend_tkagg import FigureCanvasTkAgg
from cybot_uart import CybotUART
from comm_types import Pos
from comms import CyBotComms, STATUS_FAILED
from map_state import MapState, CYBOT_RADIUS_MM, SCAN_AREA_MIN_MM, SCAN_AREA_MAX_MM, NOT_SCANNED, FULLY_SCANNED

CYBOT_HOST, CYBOT_PORT = "192.168.1.1", 288		# Real CyBot
# CYBOT_HOST, CYBOT_PORT = "127.0.0.1", 2880			# fake_cybot.py

# The testing area is 417cm x 202cm, and the CyBot can start anywhere in it facing any direction
# These are in mm
MAP_X_MIN = -4200
MAP_X_MAX = 4200
MAP_Y_MIN = -4200
MAP_Y_MAX = 4200

# How far one manual button press moves (default, can be changed in the UI) or turns the CyBot
DEFAULT_MOVE_MM = 50
MANUAL_TURN_DEG = 45

# Limit for the rotation slider (degrees each way, counterclockwise is positive)
MAX_TURN_DEG = 180

# Limits for the step size field (moves are sent as a signed short, so they must stay under 32767)
MIN_MOVE_MM = 1
MAX_MOVE_MM = 4000

# Zoom levels for the map, each step doubles or halves how much it's zoomed in (1 shows the whole map)
MIN_ZOOM = 1
MAX_ZOOM = 16
ZOOM_STEP = 2

# How often to check for new messages from the CyBot
TICK_MS = 100

# How long a blocked path and what it would have hit stay on the map
COLLISION_DISPLAY_MS = 2000

# Scanned-area colors, in order NOT_SCANNED, LARGE_OBJECTS_ONLY, FULLY_SCANNED (not scanned is see-through)
SCANNED_AREA_COLORS = ListedColormap([
    (1.0, 1.0, 1.0, 0.0),		# Not scanned
    (1.0, 0.85, 0.3, 0.35),		# Large objects only (yellow)
    (0.3, 0.8, 0.4, 0.35)		# Fully scanned (green)
])

# Markers for something close in front from Ping Ahead (teal, to stand apart from the orange bump markers)
PING_COLOR = "#00A0C0"

# dictionary to load a color based on the type of border encountered
BORDER_TYPE_COLORS = {
    0x01: "#620000",    # Black
    0x02: "#FF6464"     # White
}


# Main class for The Conductor
# This contains the user interface
class ConductorUI:
    # Constructor requiring the TK root
    def __init__(self, root):
        # Keep the root so the setup helpers and handlers can use it
        self.root = root

        # Setup root config
        self.__setup_ui()
        
        # Create a reference the the map state
        self.state = MapState()

        # How far the map is zoomed in on the CyBot (1 shows the whole map)
        self.zoom = MIN_ZOOM

        # The last path that was blocked and the obstacles it would have hit, shown briefly on the map
        self.blocked_path: tuple[float, float, float, float] | None = None
        self.collisions: list[tuple[float, float, float]] = []
        self.collision_timer: str | None = None

        # Initialize communication with the cybot
        self.cybot = CybotUART(CYBOT_HOST, CYBOT_PORT)
        self.cybot.connect()

        # Setup UI elements
        self.__setup_labels()
        self.__setup_go_to_fields()
        self.__setup_turn_slider()

        # Configure plot
        self.dataPlot = FigureCanvasTkAgg(Figure(figsize=(6.50, 5.50), dpi=100, layout="constrained"), master=self.root)
        self.ax = self.dataPlot.figure.add_subplot(111)
        
        # Connect mouse events on the map to their respective handlers
        self.dataPlot.mpl_connect("button_press_event", self.on_mapClick)
        self.dataPlot.mpl_connect("scroll_event", self.on_mapScroll)
        self.dataPlot.mpl_connect("resize_event", self.on_mapResize)
        

        # Update the plot to make initial plotting happen
        self.__update_plot()
        
        # Fill the space right of and below the controls, keeping a 20px margin, and grow with the window
        # Relative sizing is defined using relwidth and relheight
        self.dataPlot.get_tk_widget().place(x=330, y=130, width=-350, height=-150, relwidth=1, relheight=1)

        # Call the button setup helper
        self.__setup_btns()
        
        # Bind all clicks to the handler
        self.root.bind_all("<Button-1>", self.handle_click)

        # Tell the UI to start the update tick
        self.root.after(TICK_MS, self.on_tick)


    # ---------------------- Init helpers ----------------------
    
    # Sets up the window geometry and sets the title
    def __setup_ui(self):
        # Configure UI Root
        self.root.title("Main")
        self.root.geometry("1000x700")
        # The controls are placed for a 1000x700 window, so don't let it get smaller than that
        self.root.minsize(1000, 700)
        self.root.update_idletasks()
        self.root.geometry(
            f"+{(self.root.winfo_screenwidth() - 1000) // 2}"
            f"+{(self.root.winfo_screenheight() - 700) // 2}"
        )

        # Set the title
        self.title = tk.Label(self.root,text="The Conductor", font=("Helvetica", 14, "bold"))
        self.title.place(x=300, y=10, width=400, height=30)

    # Creates, connects, and places UI buttons. Also binds the control keys
    def __setup_btns(self):
        # Mode button
        self.modeBtn = tk.Button(self.root, text="Toggle Mode", command=self.toggleMode)
        self.modeBtn.place(x=85, y=630, width=170, height=30)
        
        # Forward button / key binding
        self.forwardBtn = tk.Button(self.root, text="▲", command=self.on_forwardBtn)
        self.forwardBtn.place(x=140, y=180, width=60, height=60)

        # Left button / key binding
        self.leftBtn = tk.Button(self.root, text="◀", command=self.on_leftBtn)
        self.leftBtn.place(x=60, y=260, width=60, height=60)

        # Backward button / key binding
        self.backBtn = tk.Button(self.root, text="▼", command=self.on_backBtn)
        self.backBtn.place(x=140, y=340, width=60, height=60)
        
        # Right button / key binding
        self.rightBtn = tk.Button(self.root, text="▶", command=self.on_rightBtn)
        self.rightBtn.place(x=220, y=260, width=60, height=60)

        # Map button / key binding
        self.mapBtn = tk.Button(self.root, text="Map", command=self.on_mapBtn)
        self.mapBtn.place(x=35, y=430, width=110, height=40)

        # Get position button
        self.posBtn = tk.Button(self.root, text="Pos", command=self.on_posBtn)
        self.posBtn.place(x=140, y=260, width=60, height=60)

        # Return home button
        self.homeBtn = tk.Button(self.root, text="Return Home", command=self.on_homeBtn)
        self.homeBtn.place(x=195, y=430, width=110, height=40)

        # Move to object button
        self.pingBtn = tk.Button(self.root, text="Ping Ahead", command=self.on_pingBtn)
        self.pingBtn.place(x=115, y=490, width=110, height=40)

        # Zoom buttons, zooming in keeps the CyBot in the middle of the map
        self.zoomInBtn = tk.Button(self.root, text="+", command=self.on_zoomInBtn)
        self.zoomInBtn.place(x=900, y=80, width=35, height=30)

        self.zoomOutBtn = tk.Button(self.root, text="−", command=self.on_zoomOutBtn)
        self.zoomOutBtn.place(x=945, y=80, width=35, height=30)
        # Mark as arrived button 
        self.arrivedBtn = tk.Button(self.root, text="Mark as Arrived", command=self.on_arrivedBtn)
        self.arrivedBtn.place(x=85, y=730, width=170, height=30)
        
        # Bind control keys
        self.bind_key("w", self.on_forwardBtn)
        self.bind_key("a", self.on_leftBtn)
        self.bind_key("s", self.on_backBtn)
        self.bind_key("d", self.on_rightBtn)
        self.bind_key("m", self.on_mapBtn)
        
        # bind the +/- key to zooming
        self.bind_key("=", self.on_zoomInBtn)
        self.bind_key("-", self.on_zoomOutBtn)


    # Creates, connects, and places UI text labels
    def __setup_labels(self):
        # Create a variable text for the mode label
        self.modeState = tk.StringVar()
        self.modeState.set("Current Mode: MANUAL")

        # Mode label
        self.modeText = tk.Label(self.root, textvariable=self.modeState)
        self.modeText.place(x=90, y=600, width=160, height=30)

        # Shows what the CyBot last did, or why a button didn't do anything
        self.statusState = tk.StringVar()
        self.statusState.set("Connected")

        # Create status label
        self.statusText = tk.Label(self.root, textvariable=self.statusState, wraplength=270)
        self.statusText.place(x=35, y=545, width=270, height=40)

        # How far one forward/backward press moves the CyBot
        self.stepLabel = tk.Label(self.root, text="Step (mm):")
        self.stepLabel.place(x=60, y=130, width=80, height=30)

        self.stepState = tk.StringVar()
        self.stepState.set(str(DEFAULT_MOVE_MM))

        self.stepField = tk.Spinbox(self.root, from_=MIN_MOVE_MM, to=MAX_MOVE_MM, increment=10, textvariable=self.stepState)
        self.stepField.place(x=145, y=130, width=135, height=30)


    # Creates, connects, and places UI input fields for motion
    def __setup_go_to_fields(self):
        # X field
        self.xLabel = tk.Label(self.root, text="X (mm):")
        self.xLabel.place(x=330, y=80, width=60, height=30)

        self.xState = tk.StringVar()
        self.xField = tk.Entry(self.root, textvariable=self.xState)
        self.xField.place(x=390, y=80, width=80, height=30)
        self.xField.bind("<Return>", self.on_goBtn)

        # Y field
        self.yLabel = tk.Label(self.root, text="Y (mm):")
        self.yLabel.place(x=480, y=80, width=60, height=30)

        self.yState = tk.StringVar()
        self.yField = tk.Entry(self.root, textvariable=self.yState)
        self.yField.place(x=540, y=80, width=80, height=30)
        self.yField.bind("<Return>", self.on_goBtn)

        # Heading field (optional)
        self.headingLabel = tk.Label(self.root, text="Heading (°):")
        self.headingLabel.place(x=630, y=80, width=90, height=30)

        self.headingState = tk.StringVar()
        self.headingField = tk.Entry(self.root, textvariable=self.headingState)
        self.headingField.place(x=720, y=80, width=80, height=30)
        self.headingField.bind("<Return>", self.on_goBtn)

        # Go button
        self.goBtn = tk.Button(self.root, text="Go", command=self.on_goBtn)
        self.goBtn.place(x=810, y=80, width=80, height=30)

        self.headingHint = tk.Label(self.root, text="Leave heading blank to keep the current heading", fg="#808080")
        self.headingHint.place(x=630, y=110, width=350, height=20)

    # Setup UI slider field for turning
    def __setup_turn_slider(self):
        # Slider to turn the CyBot by an exact amount, dragging left turns left
        self.turnLeftLabel = tk.Label(self.root, text="L")
        self.turnLeftLabel.place(x=35, y=74, width=20, height=30)

        self.turnState = tk.IntVar()
        self.turnState.set(0)

        # from_ is the left end, so the positive (counterclockwise, left) turns are on the left side
        self.turnSlider = tk.Scale(self.root, from_=MAX_TURN_DEG, to=-MAX_TURN_DEG, orient=tk.HORIZONTAL, variable=self.turnState)
        self.turnSlider.place(x=55, y=60, width=170, height=50)

        self.turnRightLabel = tk.Label(self.root, text="R")
        self.turnRightLabel.place(x=225, y=74, width=20, height=30)

        # Turn button
        self.turnBtn = tk.Button(self.root, text="Turn", command=self.on_turnBtn)
        self.turnBtn.place(x=250, y=75, width=60, height=30)


    # ------------------ Button Press Handlers -----------------

    # Forward Button Handler
    def on_forwardBtn(self, *args):
        # Get user selected step size
        step_mm = self.get_step_mm()
        
        # If there isn't a step size then don't do anything
        if step_mm is None:
            return

        # If moving there would run us into a no-go region, then stop it here
        if not self.move_is_clear(step_mm):
            return

        # send command to UART
        self.send_manual(CyBotComms.encode_move_relative(step_mm))
    
    # Back Button Handler
    def on_backBtn(self, *args):
        # Get user selected step size
        step_mm = self.get_step_mm()
        
        # If there isn't a step size then don't do anything
        if step_mm is None:
            return

        # If moving there would run us into a no-go region, then stop it here
        if not self.move_is_clear(-step_mm):
            return

        # send command to UART
        self.send_manual(CyBotComms.encode_move_relative(-step_mm))

    # Left Button Handler
    def on_leftBtn(self, *args):
        # send command to UART
        # Counterclockwise is positive, so left is a positive turn
        self.send_manual(CyBotComms.encode_turn_relative(MANUAL_TURN_DEG))

    # Right Button Handler
    def on_rightBtn(self, *args):
        # send command to UART
        # Clockwise is negative, so right is a negative turn
        self.send_manual(CyBotComms.encode_turn_relative(-MANUAL_TURN_DEG))

    # Turn Button Handler
    def on_turnBtn(self):
        # Get the current heading of the cybot
        degrees = self.turnState.get()

        # A 0° turn wouldn't do anything
        if degrees == 0:
            self.statusState.set("Move the slider to pick a turn")
            return

        # send command to UART
        # Counterclockwise is positive, so the slider's value can be sent as-is
        if self.send_manual(CyBotComms.encode_turn_relative(degrees)):
            # if successful... Go back to 0 so pressing Turn again doesn't turn again by accident
            self.turnState.set(0)

    # Map button handler
    def on_mapBtn(self, *args):
        # send command to UART
        self.send_manual(CyBotComms.encode_scan())

    # Get position button handler
    def on_posBtn(self):
        # send command to UART
        self.send_manual(CyBotComms.encode_get_position())

    # Return home button handler
    def on_homeBtn(self):
        # TODO: Python should plan the route home and only send 0x04 for the final leg (needs pathfinding)
        
        # If moving home would run us into a no-go region, then stop it here
        if not self.path_is_clear(0, 0):
            return

        # send command to UART
        if self.send_manual(CyBotComms.encode_return_home()):
            # If successful then set the cybot destination to the origin
            self.state.destination = Pos(0, 0, 0)
            
            # Update the plot
            self.__update_plot()

    # Arrived button handler
    def on_arrivedBtn(self):
        # send command to UART
        self.send_manual(CyBotComms.encode_send_done())

    # Ping ahead button handler
    def on_pingBtn(self):
        # One ping straight ahead, the reply has the distance to the first object in front of the CyBot
        
        # send command to UART
        self.send_manual(CyBotComms.encode_get_distance())

    # Map zoom IN button handler
    def on_zoomInBtn(self, *args):
        # Set the map zoom to the current zoom multiplied by the step constant
        self.set_zoom(self.zoom * ZOOM_STEP)

    # Map zoom OUT button handler
    def on_zoomOutBtn(self, *args):
        # NOTE: '//' is integer division in python
        # Set the map zoom to the current zoom divided by the step constant
        self.set_zoom(self.zoom // ZOOM_STEP)
        return
    
    # Go to position button handler
    def on_goBtn(self, *args):
        x = self.read_number(self.xState, "X")
        if x is None:
            return

        y = self.read_number(self.yState, "Y")
        if y is None:
            return

        # Don't send the CyBot somewhere off the map
        if not (MAP_X_MIN <= x <= MAP_X_MAX and MAP_Y_MIN <= y <= MAP_Y_MAX):
            self.statusState.set("That point is off the map")
            return

        # A blank heading means keep the current heading
        heading = None
        if self.headingState.get().strip() != "":
            heading = self.read_number(self.headingState, "Heading")
            if heading is None:
                return

        self.go_to(x, y, heading)
        return
    
    # Toggle mode button handler
    def toggleMode(self):
        # The mode only lives in the Conductor, so nothing is sent to the CyBot
        self.state.auto_mode = not self.state.auto_mode

        if self.state.auto_mode:
            self.modeState.set("Current Mode: AUTO")
        else:
            self.modeState.set("Current Mode: MANUAL")
            
        return
    
    # ------------------- Map Event Handlers -------------------

    # Map mouse scroll handler (for zooming)
    def on_mapScroll(self, event:MouseEvent) -> None:
        # Scrolling up zooms in, scrolling down zooms out
        if event.button == "up":
            self.on_zoomInBtn()
        elif event.button == "down":
            self.on_zoomOutBtn()

    # Map resize handler (when window or plot is resized)
    def on_mapResize(self, *args) -> None:
        # A zoomed-in map has to be refit to the new plot area
        if self.zoom != MIN_ZOOM:
            self.__update_plot()

    # Map mouse click handler (for moving to a location and removing erogenous data)
    def on_mapClick(self, event:MouseEvent) -> None:
        # Only left clicks inside the map count
        if event.inaxes != self.ax or event.button != 1:
            return
        
        # Even though this shouldn't be possible, it makes pylance happy, so it's here
        if event.xdata is None or event.ydata is None:
            return

        # Attempt manual clear with click
        # If there isn't an object/bump/border at the location it returns false
        if self.state.attempt_man_clear(event.xdata, event.ydata):
            self.__update_plot()
            return
        
        # Otherwise attempt to move to the location where the user clicked
        # x=data and y-data are already in map units (mm)
        self.go_to(event.xdata, event.ydata)


    # ----------------------- Collisions -----------------------

    # Check if the path is clear from the current location to an end location
    def path_is_clear(self, end_x:float, end_y:float) -> bool:
        # The CyBot drives in a straight line from where it is now, so check that line against what we've found
        pose = self.state.pose
        
        # Use the map state to determine if there are any collisions
        collisions = self.state.find_path_collisions(pose.x, pose.y, end_x, end_y)

        # If the path would result in a collision, then show a status message and return False
        if len(collisions) > 0:
            self.statusState.set("That path would hit a known object")
            self.show_collisions((pose.x, pose.y, end_x, end_y), collisions)
            return False

        # Path is clear
        return True

    # Show Collisions on the plot, and start their timeout timer
    def show_collisions(self, path:tuple[float, float, float, float], collisions:list[tuple[float, float, float]]) -> None:
        # Get blocked paths and the collisions along those paths
        self.blocked_path = path
        self.collisions = collisions
        
        # Update plot
        self.__update_plot()

        # A new blocked path restarts the timer instead of being cleared early by the old one
        if self.collision_timer is not None:
            # Cancel the existing collision timer
            self.root.after_cancel(self.collision_timer)

        # Start a collision timer so the collisions disappear after COLLISION_DISPLAY_MS
        self.collision_timer = self.root.after(COLLISION_DISPLAY_MS, self.clear_collisions)
        
        return

    # Clear collisions - called by self.collision_timer timeout
    def clear_collisions(self) -> None:
        # reset the path, collisions, and timer.
        self.blocked_path = None
        self.collisions = []
        self.collision_timer = None
        
        # Update plot
        self.__update_plot()
        
        return

    # Check if a relative move path will result in a collision 
    def move_is_clear(self, distance_mm:int) -> bool:
        # A relative move goes straight along the current heading (negative distances back up)
        pose = self.state.pose
        heading = math.radians(pose.a)

        # Figure out where the end position will be
        end_x = pose.x + distance_mm * math.cos(heading)
        end_y = pose.y + distance_mm * math.sin(heading)

        return self.path_is_clear(end_x, end_y)

    
    # Read a number from a text field, or say why it can't be used
    def read_number(self, text_var:tk.StringVar, name:str) -> float | None:
        try:
            return float(text_var.get())
        except ValueError:
            self.statusState.set(f"{name} must be a number")
            return None

    
    # Go to a position
    def go_to(self, x:float, y:float, heading:float|None = None):
        # if there isn't a specified heading, then just use the current heading
        if heading is None:
            heading = self.state.pose.a
            
        # Keep headings between 0 and 360, like the CyBot reports them
        destination = Pos(x, y, heading % 360)

        # If the path is not clear, stop
        if not self.path_is_clear(x, y):
            return

        # TODO: Once pathfinding exists, plan a route here and send each leg as its own Move To
        # The pose isn't changed here, it comes from the CyBot's updates as it moves
        if self.send_manual(CyBotComms.encode_move_to(destination)):
            # If successful, write the destination
            self.state.destination = destination
            self.__update_plot()
            
        return


    # ---------------------- Tick Updates ----------------------

    # Update tick function recursively called by root timer
    def on_tick(self):
        # Update each type of message
        updates_changed = self.handle_updates()
        replies_changed = self.handle_replies()
        timeout_changed = self.handle_timeout()

        # Only redraw when something on the map changed
        if updates_changed or replies_changed or timeout_changed:
            self.__update_plot()

        self.root.after(TICK_MS, self.on_tick)

    # Handle messages from CyBot
    def handle_updates(self) -> bool:
        changed = False

        while not self.cybot.updates.empty():
            msg = self.cybot.updates.get()
            cmdId = msg[0]
            changed = True

            print(msg)

            # [0x10] [Bumper] [X] [Y] [HEADING]
            if cmdId == 0x10:
                _, bumper, x, y, a = msg
                self.state.pose = Pos(x, y, a)
                self.state.add_bump(bumper, self.state.pose)

            # [0x11] [X] [Y] [HEADING]
            elif cmdId == 0x11:
                _, x, y, a = msg
                self.state.pose = Pos(x, y, a)

            # [0x12] [Object Count] [Object list]
            elif cmdId == 0x12:
                _, count, objs = msg
                self.state.clear_objects_ahead(self.state.pose)
                self.state.add_objects(objs)

                # Every object knows where the sweep was done from, with none, the CyBot hasn't moved since
                if len(objs) > 0:
                    self.state.add_scan(objs[0].scan_pos)
                else:
                    self.state.add_scan(self.state.pose)

            # [0x13] [Border X] [Border Y]
            elif cmdId == 0x13:
                _, border_type, border_x, border_y = msg
                self.state.add_border(border_type, border_x, border_y)

            # [0x14] [Length] [String]
            elif cmdId == 0x14:
                _, string = msg
                self.statusState.set(f"CyBot: {string}")

        return changed

    # Handle acknowledgements from CyBot and message timeout messages
    def handle_replies(self) -> bool:
        # Store if anything changed
        changed = False

        # Go through each message
        while not self.cybot.replies.empty():
            msg = self.cybot.replies.get()
            cmdId = msg[0]
            status = msg[1]

            # Move To or Return Home finished (or failed), so there's no destination to show anymore
            if cmdId == 0x83 or cmdId == 0x84:
                self.state.destination = None
                changed = True

            # A failed reply has no data after the status byte
            if status == STATUS_FAILED:
                self.statusState.set(f"Command 0x{cmdId - 0x80:02X} failed")
                continue

            self.statusState.set("Done")

            # [0x85] [Status] [X] [Y] [HEADING]
            if cmdId == 0x85:
                self.state.pose = msg[2]
                changed = True

            # [0x86] [Status]
            elif cmdId == 0x86:
                # The scan finished, so ask for the objects to update the map
                self.cybot.send_command(CyBotComms.encode_get_objects())
                self.statusState.set("Scan done, getting objects...")

            # [0x88] [Status] [Object list]
            elif cmdId == 0x88:
                self.state.add_objects(msg[2])
                changed = True

            # [0x89] [Status] [Distance in mm]
            elif cmdId == 0x89:
                self.statusState.set(f"Distance in front: {msg[2]:.0f} mm")
                self.state.set_ping(msg[2], self.state.pose)
                changed = True
            # [0x96] 
            elif cmdId == 0x96:
                self.statusState.set("Food delivered successfully")
                changed = True

        return changed

    # Handle a timeout of a command
    def handle_timeout(self) -> bool:
        # Only does anything if the CyBot never answered the last command
        if not self.cybot.check_timeout():
            return False

        self.statusState.set("No reply from the CyBot, you can send commands again")

        # A Move To that never finished shouldn't keep showing its destination
        self.state.destination = None
        return True


    # -------------------------- Map ---------------------------

    # Main
    def __update_plot(self):
        self.ax.clear()

        # Where we've scanned, under everything else (origin='lower' puts row 0 at the bottom, like y)
        # Displays a heat map using a color-map
        self.ax.imshow(
            self.state.scanned_area,
            cmap=SCANNED_AREA_COLORS,
            vmin=NOT_SCANNED,
            vmax=FULLY_SCANNED,
            origin='lower',
            extent=(SCAN_AREA_MIN_MM, SCAN_AREA_MAX_MM, SCAN_AREA_MIN_MM, SCAN_AREA_MAX_MM),
            interpolation='nearest',
            zorder=0
        )

        # Plot border points
        for border_type, border_x, border_y in self.state.borders:
            self.ax.plot(border_x, border_y, marker='x', color=BORDER_TYPE_COLORS[border_type], markersize=8, zorder=5)

        # Plot scanned objects (length is the diameter, so the radius is half of it)
        for obj in self.state.objects:
            self.ax.add_patch(Circle((obj.pos.x, obj.pos.y), radius=obj.length / 2, color="#000000", fill=True, zorder=10))

        # Plot obstacles we only know about from bumping into them
        for bump in self.state.bump_obstacles:
            self.ax.add_patch(Circle((bump.x, bump.y), radius=bump.radius, color="#E08000", fill=True, zorder=10))

        # Something close in front from the latest Ping Ahead, mostly see-through since it's only a reading
        for marker in self.state.ping_markers:
            self.ax.add_patch(Circle((marker.x, marker.y), radius=marker.radius, color=PING_COLOR, alpha=0.25, fill=True, zorder=9))

        # Plot CyBot, with a line showing which way it's facing
        pose = self.state.pose
        heading = math.radians(pose.a)
        nose_x = pose.x + CYBOT_RADIUS_MM * math.cos(heading)
        nose_y = pose.y + CYBOT_RADIUS_MM * math.sin(heading)

        self.ax.add_patch(Circle((pose.x, pose.y), radius=CYBOT_RADIUS_MM, color='#3B0590', fill=True, linewidth=2, zorder=20))
        self.ax.plot([pose.x, nose_x], [pose.y, nose_y], color="#FFFFFF", linewidth=2, zorder=21)

        # Where a Move To is headed, and the straight line it will take
        if self.state.destination is not None:
            dest = self.state.destination
            self.ax.plot([pose.x, dest.x], [pose.y, dest.y], linestyle='--', color="#3B0590", linewidth=1, zorder=15)
            self.ax.plot(dest.x, dest.y, marker='*', color="#3B0590", markersize=12, zorder=15)

        # A path that was just blocked, and a ring around each obstacle it would have hit
        if self.blocked_path is not None:
            start_x, start_y, end_x, end_y = self.blocked_path
            self.ax.plot([start_x, end_x], [start_y, end_y], linestyle='--', color="#FF0000", linewidth=2, zorder=25)

            # Loop through all the obstacles in collisions
            for obstacle_x, obstacle_y, obstacle_radius in self.collisions:
                # The ring is where the CyBot's center can't go, so it's big enough to see when zoomed out
                ring_radius = obstacle_radius + CYBOT_RADIUS_MM
                self.ax.add_patch(Circle((obstacle_x, obstacle_y), radius=ring_radius, color="#FF0000", fill=False, linewidth=2, zorder=25))

        # Zoomed all the way out, show the whole map, don't allow a user to zoom out and see cords outside the field boundaries
        if self.zoom == MIN_ZOOM:
            self.ax.set_xlim(MAP_X_MIN, MAP_X_MAX)
            self.ax.set_ylim(MAP_Y_MIN, MAP_Y_MAX)

        # Zoomed in, keep the CyBot in the middle and fill the whole plot area
        else:
            # The zoom sets how much of the map fits across the shorter side
            half_side = (MAP_X_MAX - MAP_X_MIN) / 2 / self.zoom

            # Let the plot area take up all the space for now, then measure it
            self.ax.set_aspect('auto')
            self.ax.set_xlim(pose.x - half_side, pose.x + half_side)
            self.ax.set_ylim(pose.y - half_side, pose.y + half_side)

            self.dataPlot.figure.get_layout_engine().execute(self.dataPlot.figure) # type: ignore
            plot_area = self.ax.get_window_extent()

            # The longer side shows more of the map so it fills the space at the same scale
            shorter_side_px = min(plot_area.width, plot_area.height)
            half_width = half_side * plot_area.width / shorter_side_px
            half_height = half_side * plot_area.height / shorter_side_px

            # Set the limits
            self.ax.set_xlim(pose.x - half_width, pose.x + half_width)
            self.ax.set_ylim(pose.y - half_height, pose.y + half_height)

        # Keep the map's orientation fixed while the CyBot moves, and circles round
        self.ax.set_aspect('equal')

        # Draw onto the plot
        self.dataPlot.draw()
        
        return

    
    # ------------------------ Helpers -------------------------
    
    # Send manual command to CyBot. True if successful
    def send_manual(self, cmd:bytes) -> bool:
        # The manual controls only work in manual mode
        if self.state.auto_mode:
            self.statusState.set("Switch to MANUAL to use the controls")
            return False

        # If we can't send a command because we're already waiting on a acknowledgment from the cybot
        # Then show a busy message on the status line
        if not self.cybot.send_command(cmd):
            self.statusState.set("Busy, waiting on the last command")
            return False

        # Show message on the status line
        self.statusState.set("Waiting for the CyBot...")
        
        return True


    # Get a step size in mm from the step size field as an int
    # Shows a status message if the field is invalid and returns None
    def get_step_mm(self) -> int | None:
        # Read the step size field, or say why it can't be used
        try:
            step_mm = int(self.stepState.get())
        except ValueError:
            self.statusState.set("Step size must be a whole number of mm")
            return None

        if not MIN_MOVE_MM <= step_mm <= MAX_MOVE_MM:
            self.statusState.set(f"Step size must be between {MIN_MOVE_MM} and {MAX_MOVE_MM} mm")
            return None

        return step_mm
    
    # Set the current map zoom
    def set_zoom(self, zoom:int) -> None:
        # Stay between showing the whole map and the closest zoom
        self.zoom = max(MIN_ZOOM, min(MAX_ZOOM, zoom))
        self.__update_plot()

    # Bind key to a handler as long as it's not in a text entry or spinbox
    def bind_key(self, key:str, handler:Callable) -> None:
        # Key presses in a text field are typing, not driving
        def on_key(event):
            if isinstance(self.root.focus_get(), (tk.Entry, tk.Spinbox)):
                return

            handler()

        self.root.bind(key, on_key)
    
    # Handle click so that a user can click out of a text entry or spinbox (unfocus them)
    def handle_click(self, event:tk.Event):
        # Only shift focus away if the clicked widget is NOT an Entry or Spinbox
        # This makes sure that when you click out of a text field, the field gets unfocused
        if not isinstance(event.widget, (tk.Entry, tk.Spinbox)):
            self.root.focus_set()


# If this is the main file that's being executed, then create the window and start the main loop
if __name__ == "__main__":
    root = tk.Tk()
    app = ConductorUI(root)
    root.mainloop()
