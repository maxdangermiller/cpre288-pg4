"""Everything the Conductor knows about the world, kept for drawing and future path finding"""
import math
from dataclasses import dataclass, field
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

# A scanned object this close to one we already know about is treated as the same object
SAME_OBJECT_DISTANCE_MM = 50

# Extra room to leave between the CyBot's edge and an obstacle's edge, since scans aren't exact
PATH_MARGIN_MM = 20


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
    borders: list[tuple[int, float, float]] = field(default_factory=list)
    destination: Pos | None = None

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
        start, end = BUMPER_ARCS[bumper]

        # Obstacle centers sit just outside the CyBot's edge
        reach = CYBOT_RADIUS_MM + BUMP_OBSTACLE_RADIUS_MM

        for i in range(BUMP_MARKERS):
            # Spread the markers evenly from the start of the arc to the end
            bumper_angle = start + (end - start) * i / (BUMP_MARKERS - 1)

            # Bumper angles are negative to the left, but headings are positive counterclockwise (to the left)
            world_angle = math.radians(contact_pose.a - bumper_angle)

            x = contact_pose.x + reach * math.cos(world_angle)
            y = contact_pose.y + reach * math.sin(world_angle)
            self.bump_obstacles.append(BumpObstacle(x, y))


    def add_border(self, border_type:int, x:float, y:float) -> None:
        self.borders.append((border_type, x, y))


    def find_path_collisions(self, start_x:float, start_y:float, end_x:float, end_y:float) -> list[tuple[float, float, float]]:
        # Returns every obstacle the path would hit as (x, y, radius), an empty list means the path is clear
        # Every obstacle we know about as (x, y, radius), scanned objects' length is their width
        obstacles = []

        for obj in self.objects:
            obstacles.append((obj.pos.x, obj.pos.y, obj.length / 2))

        for bump in self.bump_obstacles:
            obstacles.append((bump.x, bump.y, bump.radius))

        collisions = []

        for obstacle_x, obstacle_y, obstacle_radius in obstacles:
            # The CyBot's center has to stay this far from the obstacle's center
            clearance = CYBOT_RADIUS_MM + obstacle_radius + PATH_MARGIN_MM

            start_distance = math.hypot(obstacle_x - start_x, obstacle_y - start_y)
            closest_distance = self.__distance_to_path(obstacle_x, obstacle_y, start_x, start_y, end_x, end_y)

            # Too close, unless the CyBot is already that close and the move doesn't get any closer (like backing away after a bump)
            if closest_distance < clearance and closest_distance < start_distance:
                collisions.append((obstacle_x, obstacle_y, obstacle_radius))

        return collisions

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
