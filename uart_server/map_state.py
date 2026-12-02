"""Everything the Conductor knows about the world, kept for drawing and future path finding"""
import math
from dataclasses import dataclass, field
import numpy as np
from comm_types import ObjectInfo, Pos

# The CyBot is 34cm across
CYBOT_RADIUS_MM = 170

# Obstacles only found by bumping into them are treated as 13cm across
BUMP_OBSTACLE_RADIUS_MM = 65

# How many obstacle markers to place along the triggered bumper's arc
BUMP_MARKERS = 6

# Bumper -> contact arc (degrees from straight ahead, negative is left)
BUMPER_ARCS = {
    0x01:	(-80, -10),		# Left
    0x02:	(10, 80),		# Right
    0x03:	(-10, 10)		# Both
}

# Ping Ahead only shows something on the map when it's this close to the CyBot's front
PING_SHOW_RANGE_MM = 200

# The ping points straight ahead, so its markers use the same narrow arc as a center bump
PING_ARC = BUMPER_ARCS[0x03]

# A scanned object this close to one we already know about is treated as the same object
SAME_OBJECT_DISTANCE_MM = 50

# Extra room to leave between the CyBot's edge and an obstacle's edge, since scans aren't exact
PATH_MARGIN_MM = 20

# How finely to look for a way out when the CyBot is surrounded by obstacles it's already too close to
ESCAPE_CHECK_STEP_DEG = 5

# Area covered by the scanned-area grid, the same as the Conductor's map limits
SCAN_AREA_MIN_MM = -4200
SCAN_AREA_MAX_MM = 4200

# Size of one square in the scanned-area grid
SCAN_CELL_MM = 50

# The scan sensor sits this far ahead of the CyBot's center (CYBOT_S_DELTA in scan.h)
SENSOR_OFFSET_MM = 100

# How far from the sensor a scan can be trusted
SENSOR_MIN_RANGE_MM = 60			# Anything closer than this to the CyBot's edge can be missed, so it isn't counted as scanned
SMALL_OBJECT_RANGE_MM = 600			# Small objects are only found this close
LARGE_OBJECT_RANGE_MM = 1000		# Large objects are only found this close

# The servo sweeps from 0 (right) to 180 (left) degrees, with 90 straight ahead
SCAN_MIN_ANGLE = 0
SCAN_MAX_ANGLE = 180

# The ping sensor's beam is this wide, so anything inside it blocks the view behind it (tune on the real CyBot)
SENSOR_BEAM_WIDTH_DEG = 10

# How finely to trace the sweep when marking the grid
SCAN_RAY_STEP_DEG = 1
SCAN_RAY_STEP_MM = SCAN_CELL_MM / 2

# How well each square of the grid has been scanned, a later scan can only raise this
NOT_SCANNED = 0
LARGE_OBJECTS_ONLY = 1
FULLY_SCANNED = 2


@dataclass
class BumpObstacle:
    x: float			# mm
    y: float			# mm
    radius: float = BUMP_OBSTACLE_RADIUS_MM


@dataclass
class MapState:
    pose: Pos = field(default_factory=lambda: Pos(0, 0, 0))
    auto_mode: bool = False

    objects: list[ObjectInfo] = field(default_factory=list)
    bump_obstacles: list[BumpObstacle] = field(default_factory=list)

    # Where the latest Ping Ahead found something close, only for showing on the map (empty when nothing was close)
    ping_markers: list[BumpObstacle] = field(default_factory=list)
    borders: list[tuple[int, float, float]] = field(default_factory=list)
    destination: Pos | None = None

    # One square per SCAN_CELL_MM, rows go up in y and columns go up in x, holding NOT_SCANNED, LARGE_OBJECTS_ONLY, or FULLY_SCANNED
    scanned_area: np.ndarray = field(default_factory=lambda: np.full(
        (
            int((SCAN_AREA_MAX_MM - SCAN_AREA_MIN_MM) / SCAN_CELL_MM),
            int((SCAN_AREA_MAX_MM - SCAN_AREA_MIN_MM) / SCAN_CELL_MM)
        ),
        NOT_SCANNED
    ))

    def clear_objects_ahead(self, bot) -> None:
        # Remove objects that would reliably be scanned by a new scan
        # This likely won't remove all objects in the scan path of the CyBot, but will remove the ones we can be reasonably certain it will scan again
        # Then the updated scan will give more accurate data on the objects
        for obj in self.objects:
            dist_bot_to_obj = math.hypot(bot.x - obj.pos.x, bot.y - obj.pos.y)
            angle = math.degrees(math.atan2(obj.pos.y - bot.y, obj.pos.x - bot.x))
            # if object is in the area
            if (dist_bot_to_obj < 700 and angle > (bot.a)-60 and angle < (bot.a)+60) or dist_bot_to_obj < 100:
                # remove obj print(f"{var}")
                # print("Removing object at " f"{obj.pos.x}" ", " f"{obj.pos.y}")
                self.objects.remove(obj)

    def attempt_man_clear(self, x: float, y: float) -> bool:
        for obj in reversed(self.objects):
            if abs(obj.pos.x - x) > obj.length:
                continue
            if abs(obj.pos.y - y) > obj.length:
                continue

            self.objects.remove(obj)
            return True
        
        for obj in reversed(self.bump_obstacles):
            if abs(obj.x - x) > obj.radius:
                continue
            if abs(obj.y - y) > obj.radius:
                continue

            self.bump_obstacles.remove(obj)
            return True
        
        return False

    def add_objects(self, new_objects:list[ObjectInfo]) -> None:
        for obj in new_objects:

            # Scanning the same area again shouldn't add the same object twice
            if self.__is_known_object(obj):
                continue

            self.objects.append(obj)

    def __is_known_object(self, obj:ObjectInfo) -> bool:
        for known in self.objects:
            distance = math.hypot(known.pos.x - obj.pos.x, known.pos.y - obj.pos.y)

            if distance < SAME_OBJECT_DISTANCE_MM:
                return True

        return False


    def add_bump(self, bumper:int, contact_pose:Pos) -> None:
        # Obstacle centers sit just outside the CyBot's edge
        reach = CYBOT_RADIUS_MM + BUMP_OBSTACLE_RADIUS_MM

        self.bump_obstacles.extend(self.__arc_markers(BUMPER_ARCS[bumper], reach, contact_pose))

    def set_ping(self, distance_mm:float, ping_pose:Pos) -> None:
        # Only the latest ping is shown, and only when something is close in front
        if distance_mm > PING_SHOW_RANGE_MM:
            self.ping_markers = []
            return

        # The ping measures from the CyBot's front, so the markers' near edges sit that far past it
        reach = CYBOT_RADIUS_MM + distance_mm + BUMP_OBSTACLE_RADIUS_MM

        self.ping_markers = self.__arc_markers(PING_ARC, reach, ping_pose)

    def __arc_markers(self, arc:tuple[int, int], reach:float, pose:Pos) -> list[BumpObstacle]:
        # Markers spread along an arc in front of the CyBot, with their centers reach away from its center
        start, end = arc
        markers = []

        for i in range(BUMP_MARKERS):
            # Spread the markers evenly from the start of the arc to the end
            bumper_angle = start + (end - start) * i / (BUMP_MARKERS - 1)

            # Bumper angles are negative to the left, but headings are positive counterclockwise (to the left)
            world_angle = math.radians(pose.a - bumper_angle)

            x = pose.x + reach * math.cos(world_angle)
            y = pose.y + reach * math.sin(world_angle)
            markers.append(BumpObstacle(x, y))

        return markers


    def add_border(self, border_type:int, x:float, y:float) -> None:
        self.borders.append((border_type, x, y))


    def all_obstacles(self) -> list[tuple[float, float, float]]:
        # Every obstacle we know about as (x, y, radius), scanned objects' length is their width
        obstacles = []

        for obj in self.objects:
            obstacles.append((obj.pos.x, obj.pos.y, obj.length / 2))

        for bump in self.bump_obstacles:
            obstacles.append((bump.x, bump.y, bump.radius))

        return obstacles

    def find_path_collisions(self, start_x:float, start_y:float, end_x:float, end_y:float) -> list[tuple[float, float, float]]:
        # Returns every obstacle the path would hit as (x, y, radius), an empty list means the path is clear
        collisions = []

        # Obstacles the CyBot is already too close to, like after a bump or when drift puts a new object right next to it
        close_obstacles = self.__close_obstacles(start_x, start_y)

        # If every way out gets closer to one of them, ignore them so the CyBot can still escape (the bumpers still catch real ones)
        trapped = self.__is_trapped(start_x, start_y, close_obstacles)

        for obstacle_x, obstacle_y, obstacle_radius in self.all_obstacles():
            # The CyBot's center has to stay this far from the obstacle's center
            clearance = CYBOT_RADIUS_MM + obstacle_radius + PATH_MARGIN_MM

            start_distance = math.hypot(obstacle_x - start_x, obstacle_y - start_y)
            closest_distance = self.__distance_to_path(obstacle_x, obstacle_y, start_x, start_y, end_x, end_y)

            if (obstacle_x, obstacle_y, obstacle_radius) in close_obstacles:
                # Trapped, so this one can't stop the CyBot from getting out
                if trapped:
                    continue

                # Already this close, so only stop moves that get any closer (backing away after a bump is fine)
                if closest_distance < start_distance:
                    collisions.append((obstacle_x, obstacle_y, obstacle_radius))

            elif closest_distance < clearance:
                collisions.append((obstacle_x, obstacle_y, obstacle_radius))

        return collisions

    def __close_obstacles(self, x:float, y:float) -> list[tuple[float, float, float]]:
        # Every obstacle the CyBot at (x, y) is already inside the clearance of
        close_obstacles = []

        for obstacle_x, obstacle_y, obstacle_radius in self.all_obstacles():
            clearance = CYBOT_RADIUS_MM + obstacle_radius + PATH_MARGIN_MM

            if math.hypot(obstacle_x - x, obstacle_y - y) < clearance:
                close_obstacles.append((obstacle_x, obstacle_y, obstacle_radius))

        return close_obstacles

    def __is_trapped(self, x:float, y:float, close_obstacles:list[tuple[float, float, float]]) -> bool:
        # Try every direction, the CyBot is trapped if each one heads closer to at least one close obstacle
        for direction_deg in range(0, 360, ESCAPE_CHECK_STEP_DEG):
            direction = math.radians(direction_deg)
            direction_x = math.cos(direction)
            direction_y = math.sin(direction)

            heads_closer = False
            for obstacle_x, obstacle_y, obstacle_radius in close_obstacles:
                # Moving along this direction gets closer if the obstacle is anywhere in front of it
                if (obstacle_x - x) * direction_x + (obstacle_y - y) * direction_y > 0:
                    heads_closer = True
                    break

            # Found a way out
            if not heads_closer:
                return False

        return True

    def __distance_to_path(self, x:float, y:float, start_x:float, start_y:float, end_x:float, end_y:float) -> float:
        path_x = end_x - start_x
        path_y = end_y - start_y
        path_length_squared = path_x ** 2 + path_y ** 2

        # A path that goes nowhere is just its starting point
        if path_length_squared == 0:
            return math.hypot(x - start_x, y - start_y)

        # How far along the path (0 is the start, 1 is the end) the closest point is
        along = ((x - start_x) * path_x + (y - start_y) * path_y) / path_length_squared
        along = max(0, min(1, along))

        closest_x = start_x + along * path_x
        closest_y = start_y + along * path_y

        return math.hypot(x - closest_x, y - closest_y)


    def add_scan(self, scan_pose:Pos) -> None:
        # Mark everything one sweep from scan_pose could see, call this after the sweep's objects are added
        heading = math.radians(scan_pose.a)
        sensor_x = scan_pose.x + SENSOR_OFFSET_MM * math.cos(heading)
        sensor_y = scan_pose.y + SENSOR_OFFSET_MM * math.sin(heading)

        obstacles = self.all_obstacles()
        beam_half_width = SENSOR_BEAM_WIDTH_DEG // 2

        # How far a thin ray at each sweep angle goes before it hits something, including the edges of the beam past each end of the sweep
        hit_distances = {}
        for sweep_angle in range(SCAN_MIN_ANGLE - beam_half_width, SCAN_MAX_ANGLE + beam_half_width + 1, SCAN_RAY_STEP_DEG):
            ray_x, ray_y = self.__ray_direction(heading, sweep_angle)
            hit_distances[sweep_angle] = self.__distance_to_first_obstacle(sensor_x, sensor_y, ray_x, ray_y, obstacles)

        for sweep_angle in range(SCAN_MIN_ANGLE, SCAN_MAX_ANGLE + 1, SCAN_RAY_STEP_DEG):
            ray_x, ray_y = self.__ray_direction(heading, sweep_angle)

            # The sensor can't see past the first thing anywhere in its beam
            beam_hit_distance = math.inf
            for beam_angle in range(sweep_angle - beam_half_width, sweep_angle + beam_half_width + 1, SCAN_RAY_STEP_DEG):
                beam_hit_distance = min(beam_hit_distance, hit_distances[beam_angle])

            ray_length = min(LARGE_OBJECT_RANGE_MM, beam_hit_distance)

            # Start at the sensor, squares too close to the CyBot are skipped when marking
            distance = 0
            while distance <= ray_length:
                if distance <= SMALL_OBJECT_RANGE_MM:
                    level = FULLY_SCANNED
                else:
                    level = LARGE_OBJECTS_ONLY

                self.__mark_scanned(sensor_x + distance * ray_x, sensor_y + distance * ray_y, level, scan_pose)
                distance += SCAN_RAY_STEP_MM

    def __ray_direction(self, heading:float, sweep_angle:int) -> tuple[float, float]:
        # 90 is straight ahead and counterclockwise is positive, so 0 points right and 180 points left
        ray_angle = heading + math.radians(sweep_angle - 90)
        return math.cos(ray_angle), math.sin(ray_angle)

    def __distance_to_first_obstacle(self, x:float, y:float, ray_x:float, ray_y:float, obstacles:list[tuple[float, float, float]]) -> float:
        # How far a ray from (x, y) pointing along (ray_x, ray_y) goes before it hits an obstacle's edge
        nearest = math.inf

        for obstacle_x, obstacle_y, obstacle_radius in obstacles:
            to_x = obstacle_x - x
            to_y = obstacle_y - y

            # How far along the ray the obstacle's center is, behind the sensor doesn't count
            along = to_x * ray_x + to_y * ray_y
            if along <= 0:
                continue

            # How far the obstacle's center is from the ray, too far means the ray misses it
            off_ray_squared = (to_x ** 2 + to_y ** 2) - along ** 2
            if off_ray_squared > obstacle_radius ** 2:
                continue

            # Step back from the center's spot on the ray to where the ray first touches the edge
            hit_distance = along - math.sqrt(obstacle_radius ** 2 - off_ray_squared)
            nearest = min(nearest, max(0, hit_distance))

        return nearest

    def __mark_scanned(self, x:float, y:float, level:int, scan_pose:Pos) -> None:
        column = int((x - SCAN_AREA_MIN_MM) // SCAN_CELL_MM)
        row = int((y - SCAN_AREA_MIN_MM) // SCAN_CELL_MM)

        # Points off the map aren't kept
        rows, columns = self.scanned_area.shape
        if not (0 <= row < rows and 0 <= column < columns):
            return

        # Any square that's even partly too close to the CyBot can't count as scanned
        if self.__square_too_close(row, column, scan_pose):
            return

        # A worse view of a square never undoes a better one
        self.scanned_area[row, column] = max(self.scanned_area[row, column], level)

    def __square_too_close(self, row:int, column:int, scan_pose:Pos) -> bool:
        # The square's edges in mm
        left = SCAN_AREA_MIN_MM + column * SCAN_CELL_MM
        bottom = SCAN_AREA_MIN_MM + row * SCAN_CELL_MM
        right = left + SCAN_CELL_MM
        top = bottom + SCAN_CELL_MM

        # The point in the square closest to the CyBot's center
        closest_x = max(left, min(scan_pose.x, right))
        closest_y = max(bottom, min(scan_pose.y, top))

        return math.hypot(closest_x - scan_pose.x, closest_y - scan_pose.y) < CYBOT_RADIUS_MM + SENSOR_MIN_RANGE_MM
