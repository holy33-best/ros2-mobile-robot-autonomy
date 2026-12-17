"""
Zone-Based Exploration Module (PLANNED).

This script will divide the provided occupancy map into seven logical zones and 
select safe viewpoints at entrances, corridors, corners and room interiors.

Planned responsibilities:
- Store viewpoint map poses (x, y, yaw) and intended scan sectors.
- Track visited viewpoints and scanned directions independently of zone entry.
- Choose reachable, informative viewpoints based on coverage and travel cost.
- Record unreachable waypoints and prevent unnecessary repeat visits.
- Request movement through navigation.py rather than publish /cmd_vel.

We have seen that the robot is too fat to go to zone 3 directly.
But here's an interestesting an idea. Since robot is too fat to go to zone 3, perhaps it could simply peer into the hole in the wall? 
- Cris
"""

import math
import numpy as np
from dataclasses import dataclass, field

@dataclass
class Viewpoint:
    id: str
    x: float
    y: float
    yaw: float = 0.0
    sweep_angle: float = 2 * math.pi    # 360 camera sweep angle
    
@dataclass
class Zone:
    id: int
    name: str
    viewpoints: list[Viewpoint] = field(default_factory=list)
    
@dataclass
class CoverageZone:
    id: int
    name: str
    x_min: float
    x_max: float
    y_min: float
    y_max: float

    free_cells: set = field(default_factory=set)
    observed_cells: set = field(default_factory=set)
    observation_counts: dict = field(default_factory=dict)
    
class Exploration_V2:
    """
    Unlike V1, this implementation does not use hardcoded viewpoints.
    Instead, it uses the map and live costmap to find suitable viewpoints
    within each zone.

    The robot keeps track of which areas it has seen and chooses its next
    viewpoint based on how much unexplored space it can see and how far
    it needs to travel.

    Once enough of the zone has been explored, or there are no useful
    viewpoints left, the robot moves on to the next zone.
    
    It seems to have worked well in simulation. But it still has trouble with going through Zone 3.
    I will need to adjust the 
    """
    def __init__(self):
        self.zones = [
            CoverageZone(1, "Starting Room", -0.55, 2.95, -0.60, 1.90),
            CoverageZone(2, "Middle Left", -0.55, 2.65, 1.90, 3.75),
            CoverageZone(3, "Upper Left", -0.55, 1.25, 3.75, 5.65),   # Fat robot will just peek through the hole now
            CoverageZone(4, "Upper Passage", 1.25, 2.65, 3.75, 5.65),
            CoverageZone(5, "Upper Right", 2.65, 6.50, 3.05, 5.65),
            CoverageZone(6, "Central Passage", 2.65, 6.50, 1.90, 3.05),
            CoverageZone(7, "Lower Right", 2.95, 6.50, -0.60, 1.90)
        ]

        # Exploration parameters
        self.cell_spacing = 0.25
        self.viewpoint_spacing = 0.50
        self.observation_range = 1.50
        self.camera_fov = math.radians(60.0)
        self.coverage_threshold = 0.70
        self.max_navigation_cost = 70
        self.distance_weight = 5.0
        self.minimum_gain = 3
        self.max_attempts_per_zone = 2
        
        # Boundary exploration parameters
        self.max_boundary_attempts = 1
        self.boundary_viewpoint_spacing = 0.25  # The new idea

        # Exploration memory
        self.visited = set()
        self.unreachable = set()
        self.active_viewpoint = None
        self.current_zone_index = 0
        self.zone_results = {}
        self.zone_attempts = 0
        
        self.boundary_mode = False
        self.boundary_attempts = 0
        self.minimum_opening_width = 0.10
        self.boundary_check_depth = 0.15
        self.boundary_min_distance = 0.25
        self.boundary_max_distance = 1.00
        self.boundary_lateral_range = 0.50
        self.boundary_sweep_angle = math.radians(70)

        # Map information
        self.static_map = None
        self.costmap = None
        self.costmap_info = None
        self.map_info = None
        
    def update_map(self, msg):
        """Store the static occupancy map and initialise the observation cells."""
        if self.static_map is not None:
            return

        self.map_info = msg.info
        self.static_map = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)
        self.initialise_zone_cells()
        
    def update_costmap(self, msg):
        """Update the live costmap with the latest navigation costs and obstacles."""
        self.costmap_info = msg.info
        self.costmap = np.array(msg.data, dtype=np.int16).reshape(msg.info.height, msg.info.width)

    def is_ready(self):
        """Check whether both the static map and live costmap are available."""
        return self.static_map is not None and self.costmap is not None
    
    def world_to_grid(self, x, y, info):
        """Convert map coordinates in metres into grid row and column indices."""
        col = math.floor((x - info.origin.position.x) / info.resolution)
        row = math.floor((y - info.origin.position.y) / info.resolution)

        return row, col

    def grid_to_world(self, row, col, info):
        """Convert grid row and column indices into map coordinates in metres."""
        x = info.origin.position.x + (col + 0.5) * info.resolution
        y = info.origin.position.y + (row + 0.5) * info.resolution

        return x, y
    
    def initialise_zone_cells(self):
        """Identify and store sampled free-space cells within each zone."""
        info = self.map_info
        step = max(1, round(self.cell_spacing / info.resolution))

        for zone in self.zones:
            zone.free_cells.clear()
            zone.observed_cells.clear()
            zone.observation_counts.clear()

            for row in range(0, info.height, step):
                for col in range(0, info.width, step):
                    if self.static_map[row, col] != 0:
                        continue
                    
                    x, y = self.grid_to_world(row, col, info)
                    
                    if zone.x_min <= x < zone.x_max and zone.y_min <= y < zone.y_max:
                        zone.free_cells.add((row, col))
                        
    def get_adjacent_zones(self, zone):
        """Identify neighbouring zones that share a geographical boundary."""
        adjacent = []
        tolerance = 1e-6

        for other in self.zones:
            if other.id == zone.id:
                continue

            overlap_x = min(zone.x_max, other.x_max) - max(zone.x_min, other.x_min)
            overlap_y = min(zone.y_max, other.y_max) - max(zone.y_min, other.y_min)

            vertical_touch = abs(zone.x_max - other.x_min) <= tolerance or abs(zone.x_min - other.x_max) <= tolerance
            horizontal_touch = abs(zone.y_max - other.y_min) <= tolerance or abs(zone.y_min - other.y_max) <= tolerance

            if (vertical_touch and overlap_y > tolerance) or (horizontal_touch and overlap_x > tolerance):
                adjacent.append(other)

        return adjacent
    
    def get_shared_boundary(self, zone, other):
        """Return the endpoints of the shared boundary between two zones."""
        tolerance = 1e-6

        y_min = max(zone.y_min, other.y_min)
        y_max = min(zone.y_max, other.y_max)
        x_min = max(zone.x_min, other.x_min)
        x_max = min(zone.x_max, other.x_max)

        # Vertical shared boundary
        if y_max - y_min > tolerance:
            if abs(zone.x_max - other.x_min) <= tolerance:
                return (zone.x_max, y_min), (zone.x_max, y_max)

            if abs(zone.x_min - other.x_max) <= tolerance:
                return (zone.x_min, y_min), (zone.x_min, y_max)

        # Horizontal shared boundary
        if x_max - x_min > tolerance:
            if abs(zone.y_max - other.y_min) <= tolerance:
                return (x_min, zone.y_max), (x_max, zone.y_max)

            if abs(zone.y_min - other.y_max) <= tolerance:
                return (x_min, zone.y_min), (x_max, zone.y_min)

        return None
    
    def is_static_free(self, x, y):
        """Check whether a position is free in the original occupancy map."""
        if self.static_map is None:
            return False

        row, col = self.world_to_grid(x, y, self.map_info)

        if not (0 <= row < self.map_info.height and 0 <= col < self.map_info.width):
            return False

        return self.static_map[row, col] == 0
    
    def detect_openings(self, zone, other):
        """Detect continuous free-space openings along a shared boundary."""
        if self.static_map is None:
            return []

        boundary = self.get_shared_boundary(zone, other)

        if boundary is None:
            return []

        (x1, y1), (x2, y2) = boundary

        resolution = self.map_info.resolution
        length = math.hypot(x2 - x1, y2 - y1)

        samples = max(1, math.ceil(length / resolution))
        spacing = length / samples

        # Normal vector perpendicular to the shared boundary
        nx = -(y2 - y1) / length
        ny = (x2 - x1) / length

        openings = []
        current_opening = []

        depth_samples = max(1, math.ceil(self.boundary_check_depth / (resolution / 2)))
        offsets = np.linspace(-self.boundary_check_depth, self.boundary_check_depth, 2 * depth_samples + 1)

        for i in range(samples):
            t = (i + 0.5) / samples

            x = x1 + t * (x2 - x1)
            y = y1 + t * (y2 - y1)

            free = all(self.is_static_free(x + nx * d, y + ny * d) for d in offsets)

            if free:
                current_opening.append((x, y))

            elif current_opening:
                openings.append(current_opening)
                current_opening = []

        if current_opening:
            openings.append(current_opening)

        results = []

        for opening in openings:
            width = len(opening) * spacing

            if width < self.minimum_opening_width:
                continue

            centre_x = sum(p[0] for p in opening) / len(opening)
            centre_y = sum(p[1] for p in opening) / len(opening)

            results.append({
                "zone_id": zone.id,
                "adjacent_zone_id": other.id,
                "x": centre_x,
                "y": centre_y,
                "width": width
            })

        return results
    
    def get_zone_openings(self, zone):
        """Find the potential openings between a target zone and its neighbours."""
        openings = []

        for other in self.get_adjacent_zones(zone):
            openings.extend(self.detect_openings(zone, other))

        return openings
    
    def get_boundary_normal(self, zone, other):
        """Return the direction from the target zone into the adjacent zone."""
        tolerance = 1e-6

        if abs(zone.x_max - other.x_min) <= tolerance:
            return 1.0, 0.0

        if abs(zone.x_min - other.x_max) <= tolerance:
            return -1.0, 0.0

        if abs(zone.y_max - other.y_min) <= tolerance:
            return 0.0, 1.0

        if abs(zone.y_min - other.y_max) <= tolerance:
            return 0.0, -1.0

        return None
                        
    def is_position_safe(self, x, y):
        """Check whether a position is free and within the acceptable navigation cost."""
        if not self.is_ready():
            return False

        row, col = self.world_to_grid(x, y, self.map_info)

        if not (0 <= row < self.map_info.height and 0 <= col < self.map_info.width):
            return False

        if self.static_map[row, col] != 0:
            return False

        row, col = self.world_to_grid(x, y, self.costmap_info)

        if not (0 <= row < self.costmap_info.height and 0 <= col < self.costmap_info.width):
            return False

        cost = self.costmap[row, col]

        return 0 <= cost <= self.max_navigation_cost
    
    def generate_viewpoints(self, zone):
        """Generate candidate viewpoints while excluding unsafe, visited and unreachable positions."""
        candidates = []

        info = self.map_info
        step = max(1, round(self.viewpoint_spacing / info.resolution))

        for row in range(0, info.height, step):
            for col in range(0, info.width, step):

                x, y = self.grid_to_world(row, col, info)

                if not (zone.x_min <= x < zone.x_max and zone.y_min <= y < zone.y_max):
                    continue

                viewpoint_id = f"Z{zone.id}_{row}_{col}"

                if viewpoint_id in self.visited or viewpoint_id in self.unreachable:
                    continue

                if not self.is_position_safe(x, y):
                    continue

                candidates.append(Viewpoint(viewpoint_id, x, y))

        return candidates
    
    def generate_boundary_viewpoints(self, zone):
        """Generate safe observation viewpoints outside the target zone."""
        if not self.is_ready():
            return []

        candidates = []
        generated = set()

        openings = self.get_zone_openings(zone)
        adjacent_zones = {other.id: other for other in self.get_adjacent_zones(zone)}

        spacing = self.boundary_viewpoint_spacing

        distances = np.arange(self.boundary_min_distance, self.boundary_max_distance + 1e-6, spacing)
        offsets = np.arange(-self.boundary_lateral_range, self.boundary_lateral_range + 1e-6, spacing)

        # Use the original occupancy grid for boundary visibility.
        blocked = self.get_obstacle_mask()

        for opening in openings:
            other = adjacent_zones[opening["adjacent_zone_id"]]
            normal = self.get_boundary_normal(zone, other)

            if normal is None:
                continue

            nx, ny = normal
            tx, ty = -ny, nx

            opening_x, opening_y = opening["x"], opening["y"]

            for distance in distances:
                for offset in offsets:
                    x = opening_x + nx * distance + tx * offset
                    y = opening_y + ny * distance + ty * offset

                    if not (other.x_min <= x < other.x_max and other.y_min <= y < other.y_max):
                        continue

                    if not self.is_position_safe(x, y):
                        continue

                    row, col = self.world_to_grid(x, y, self.map_info)

                    viewpoint_id = f"Z{zone.id}_B{other.id}_{row}_{col}"

                    if viewpoint_id in self.visited or viewpoint_id in self.unreachable or viewpoint_id in generated:
                        continue

                    # Centre the camera sweep on the opening.
                    bearing = math.atan2(opening_y - y, opening_x - x)
                    yaw = bearing - self.boundary_sweep_angle / 2.0

                    visible = self.get_visible_cells(x, y, zone, blocked, yaw, self.boundary_sweep_angle)

                    if not visible:
                        continue

                    candidates.append(Viewpoint(viewpoint_id, x, y, yaw, self.boundary_sweep_angle))
                    generated.add(viewpoint_id)

        return candidates
    
    def get_obstacle_mask(self):
        """Combine the static map and live costmap to identify obstacles blocking visibility."""
        blocked = self.static_map != 0

        rows, cols = np.indices(self.static_map.shape)

        x = self.map_info.origin.position.x + (cols + 0.5) * self.map_info.resolution
        y = self.map_info.origin.position.y + (rows + 0.5) * self.map_info.resolution

        cost_cols = np.floor((x - self.costmap_info.origin.position.x) / self.costmap_info.resolution).astype(int)

        cost_rows = np.floor((y - self.costmap_info.origin.position.y) / self.costmap_info.resolution).astype(int)

        valid = (
            (cost_rows >= 0) &
            (cost_rows < self.costmap_info.height) &
            (cost_cols >= 0) &
            (cost_cols < self.costmap_info.width)
        )

        live_costs = np.full(self.static_map.shape, -1, dtype=np.int16)
        live_costs[valid] = self.costmap[cost_rows[valid], cost_cols[valid]]

        return blocked | (live_costs == 100) | (live_costs == -1)
    
    def get_visible_cells(self, x, y, zone, blocked, start_yaw=None, scan_angle=None):
        """Estimate visible cells using ray casting on the static map (.yaml and .pgm) and LiDAR-informed costmap provided by Nav2."""
        start_row, start_col = self.world_to_grid(x, y, self.map_info)

        if not (0 <= start_row < self.map_info.height and 0 <= start_col < self.map_info.width):
            return set()

        if blocked[start_row, start_col]:
            return set()

        if not zone.free_cells:
            return set()

        cells = np.array(list(zone.free_cells), dtype=int)

        row_diff = cells[:, 0] - start_row
        col_diff = cells[:, 1] - start_col

        distances = np.hypot(row_diff, col_diff) * self.map_info.resolution

        cells = cells[distances <= self.observation_range]
        
        # Restrict coverage to the angular sector actually scanned.
        if start_yaw is not None and scan_angle is not None:

            if scan_angle <= 0.0:
                return set()

            angular_width = min(2.0 * math.pi, scan_angle + self.camera_fov)

            if angular_width < 2.0 * math.pi:
                cell_x = self.map_info.origin.position.x + (cells[:, 1] + 0.5) * self.map_info.resolution
                cell_y = self.map_info.origin.position.y + (cells[:, 0] + 0.5) * self.map_info.resolution

                bearings = np.arctan2(cell_y - y, cell_x - x)

                sector_start = start_yaw - self.camera_fov / 2.0

                relative_angles = (bearings - sector_start) % (2.0 * math.pi)

                cells = cells[relative_angles <= angular_width]

        if len(cells) == 0:
            return set()

        # Sample approximately every half map cell along each ray.
        steps = math.ceil(self.observation_range / self.map_info.resolution * 2)
        t = np.linspace(0, 1, steps + 1)

        ray_rows = np.rint(start_row + (cells[:, 0, None] - start_row) * t).astype(int)

        ray_cols = np.rint(start_col + (cells[:, 1, None] - start_col) * t).astype(int)

        visible = ~np.any(blocked[ray_rows, ray_cols], axis=1)

        return set(map(tuple, cells[visible]))
    
    def get_coverage(self, zone):
        """Calculate the proportion of sampled free cells that have been observed."""
        if not zone.free_cells:
            return 0.0

        return len(zone.observed_cells & zone.free_cells) / len(zone.free_cells)

    def is_zone_explored(self, zone):
        """Check whether the zone has reached the required coverage threshold."""
        return self.get_coverage(zone) >= self.coverage_threshold
    
    def advance_zone(self, reason):
        """Record the current zone's coverage and exit reason before advancing to the next zone."""
        zone = self.zones[self.current_zone_index]
        
        print(
            f"[ZONE EXIT] Zone {zone.id} - {zone.name} | "
            f"Final coverage: {self.get_coverage(zone) * 100:.1f}% | "
            f"Reason: {reason} | "
            f"Normal attempts: {self.zone_attempts} | "
            f"Boundary attempts: {self.boundary_attempts}"
        )

        self.zone_results[zone.id] = {
            "coverage": self.get_coverage(zone),
            "reason": reason
        }

        self.current_zone_index += 1
        self.zone_attempts = 0
        self.boundary_mode = False
        self.boundary_attempts = 0
        self.active_viewpoint = None
        
        if self.current_zone_index < len(self.zones):
            next_zone = self.zones[self.current_zone_index]

            print(f"[ZONE ENTRY] Zone {next_zone.id} - {next_zone.name}")
        else:
            print("[EXPLORATION COMPLETE] All zones processed.")
        
    def get_best_viewpoint(self, candidates, zone, robot_x, robot_y):
            """Rank candidate viewpoints by information gain and travel distance."""
            blocked = self.get_obstacle_mask()
    
            best_viewpoint = None
            best_score = -math.inf
    
            for viewpoint in candidates:
    
                if self.boundary_mode:
                    visible = self.get_visible_cells(viewpoint.x, viewpoint.y, zone, blocked, viewpoint.yaw, viewpoint.sweep_angle)
                else:
                    visible = self.get_visible_cells(viewpoint.x, viewpoint.y, zone, blocked)
    
                new_cells = visible - zone.observed_cells
                gain = len(new_cells)
    
                if gain < self.minimum_gain:
                    continue
    
                distance = math.hypot(viewpoint.x - robot_x, viewpoint.y - robot_y)
    
                score = gain - self.distance_weight * distance
    
                if score > best_score:
                    best_score = score
                    best_viewpoint = viewpoint
    
            return best_viewpoint
        
    def select_next(self, robot_x, robot_y):
        """Select normal NBV or fall back to boundary exploration."""
        if not self.is_ready():
            return None

        if self.active_viewpoint is not None:
            return self.active_viewpoint

        while self.current_zone_index < len(self.zones):

            zone = self.zones[self.current_zone_index]

            if self.is_zone_explored(zone):
                self.advance_zone("coverage_reached")
                continue

            # Normal NBV exploration
            if not self.boundary_mode:

                if self.zone_attempts < self.max_attempts_per_zone:

                    candidates = self.generate_viewpoints(zone)
                    best_viewpoint = self.get_best_viewpoint(candidates, zone, robot_x, robot_y)

                    if best_viewpoint is not None:
                        print(
                            f"[NORMAL EXPLORATION] Zone {zone.id} - {zone.name} | "
                            f"Attempt {self.zone_attempts + 1}/{self.max_attempts_per_zone} | "
                            f"Coverage: {self.get_coverage(zone) * 100:.1f}% | "
                            f"Viewpoint: {best_viewpoint.id}"
                        )

                        self.active_viewpoint = best_viewpoint
                        return self.active_viewpoint

                # Normal exploration exhausted
                self.boundary_mode = True
                self.boundary_attempts = 0

                print(f"Zone {zone.id}: Switching to boundary exploration.")

            # Boundary NBV exploration
            if self.boundary_mode:

                if self.boundary_attempts >= self.max_boundary_attempts:
                    self.advance_zone("boundary_attempt_limit")
                    continue

                candidates = self.generate_boundary_viewpoints(zone)
                print(f"Zone {zone.id}: Boundary candidates = {len(candidates)}") # DEBUG
                best_viewpoint = self.get_best_viewpoint(candidates, zone, robot_x, robot_y)

                if best_viewpoint is not None:
                    print(
                        f"[BOUNDARY EXPLORATION] Zone {zone.id} - {zone.name} | "
                        f"Attempt {self.boundary_attempts + 1}/{self.max_boundary_attempts} | "
                        f"Coverage: {self.get_coverage(zone) * 100:.1f}% | "
                        f"Viewpoint: {best_viewpoint.id}"
                    )

                    self.active_viewpoint = best_viewpoint
                    return self.active_viewpoint

                self.advance_zone("no_useful_boundary_candidates")

        return None
    
    def mark_visited(self, robot_x, robot_y, start_yaw=None, scan_angle=None):
        """Mark the active viewpoint as visited and update estimated coverage."""
        if self.active_viewpoint is None:
            return

        zone = self.zones[self.current_zone_index]

        blocked = self.get_obstacle_mask()

        visible = self.get_visible_cells(robot_x, robot_y, zone, blocked, start_yaw, scan_angle)

        zone.observed_cells.update(visible)
        
        # For evaluation: record repeated observations.
        for cell in visible:
            zone.observation_counts[cell] = zone.observation_counts.get(cell, 0) + 1

        self.visited.add(self.active_viewpoint.id)

        if self.boundary_mode:
            self.boundary_attempts += 1
        else:
            self.zone_attempts += 1

        self.active_viewpoint = None
        
    def mark_unreachable(self):
        """Record an unreachable viewpoint and increment the appropriate attempt counter."""
        if self.active_viewpoint is not None:

            self.unreachable.add(self.active_viewpoint.id)

            if self.boundary_mode:
                self.boundary_attempts += 1
            else:
                self.zone_attempts += 1

            self.active_viewpoint = None
            
    def release_active(self):
        self.active_viewpoint = None
        
    def is_finished(self):
        return self.current_zone_index >= len(self.zones)

    def get_progress(self):
        return {
            zone.id: self.get_coverage(zone) * 100
            for zone in self.zones
        }

    def reset(self):
        self.visited.clear()
        self.unreachable.clear()
        self.zone_results.clear()

        self.active_viewpoint = None
        self.current_zone_index = 0
        self.zone_attempts = 0
        self.boundary_mode = False
        self.boundary_attempts = 0

        for zone in self.zones:
            # DEBUG
            # adjacent = self.get_adjacent_zones(zone)
            # print(f"Zone {zone.id}: Adjacent zones = {[z.id for z in adjacent]}")   
            
            # DEBUG
            openings = self.get_zone_openings(zone)
            print(f"Zone {zone.id}: {len(openings)} openings detected")
            for opening in openings:
                print(f"  To Zone {opening['adjacent_zone_id']} | x={opening['x']:.2f}, y={opening['y']:.2f} | width={opening['width']:.2f} m")
                
            zone.observed_cells.clear()
            zone.observation_counts.clear()
    
class Exploration_V1:
    """
    This works and is easy to implemendt, but its fixed nature limits its coverage.
    During testing, I can see that it might not scan the treasure should the viewpoint be covered my an object. (Zone 7 Vision 2)
    - Cris
    """
    def __init__(self):
        self.zones = [
            Zone(1, "Starting Room", [
                Viewpoint("Z1_V1", 0.472, 0.185),
                Viewpoint("Z1_V2", 2.053, 1.488)
            ]),

            Zone(2, "Middle Left", [
                Viewpoint("Z2_V1", 1.481, 2.601),
                Viewpoint("Z2_V2", 0.929, 3.392)
            ]),

            Zone(3, "Upper Left", [
                Viewpoint("Z3_V1", -0.131, 4.033),
                Viewpoint("Z3_V2", 0.819, 5.204)
            ]),

            Zone(4, "Upper Passage", [
                Viewpoint("Z4_V1", 2.002, 4.493)
            ]),

            Zone(5, "Upper Right", [
                Viewpoint("Z5_V1", 3.354, 4.970),
                Viewpoint("Z5_V2", 5.856, 3.491)
            ]),

            Zone(6, "Central Passage", [
                Viewpoint("Z6_V1", 3.984, 2.412)
            ]),

            Zone(7, "Lower Right", [
                Viewpoint("Z7_V1", 5.987, 1.427),
                Viewpoint("Z7_V2", 3.497, -0.009)
            ])
        ]

        self.visited = set()
        self.unreachable = set()
        self.active_viewpoint = None
        
    def get_available_viewpoints(self):
        for zone in self.zones:
            candidates = []

            for viewpoint in zone.viewpoints:
                if viewpoint.id not in self.visited and viewpoint.id not in self.unreachable:
                    candidates.append(viewpoint)

            if candidates:
                return candidates

        return []
    
    def select_next(self, robot_x, robot_y):
        if self.active_viewpoint is not None:
            return self.active_viewpoint

        candidates = self.get_available_viewpoints()

        if not candidates:
            return None

        self.active_viewpoint = min(candidates, key=lambda v: math.hypot(v.x - robot_x, v.y - robot_y))
        return self.active_viewpoint
    
    def mark_visited(self):
        if self.active_viewpoint is not None:
            self.visited.add(self.active_viewpoint.id)
            self.active_viewpoint = None
            
    def mark_unreachable(self):
        if self.active_viewpoint is not None:
            self.unreachable.add(self.active_viewpoint.id)
            self.active_viewpoint = None
            
    def release_active(self):
        self.active_viewpoint = None
        
    def is_finished(self):
        return not self.get_available_viewpoints()

    def get_progress(self):
        total = sum(len(zone.viewpoints) for zone in self.zones)

        return len(self.visited), len(self.unreachable), total

    def reset(self):
        self.visited.clear()
        self.unreachable.clear()
        self.active_viewpoint = None