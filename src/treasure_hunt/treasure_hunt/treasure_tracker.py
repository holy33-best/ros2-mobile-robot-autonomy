"""
This script will maintain a record of discovered ArUco treasure markers (ID 10) using their estimated positions in the map coordinate frame.

Planned functionality:
- Receive treasure observations from image_node.py.
- Store unique treasure positions and detection timestamps.
- Identify repeated observations using spatial distance.
- Track treasure states: detected, approaching, completed
- Prevent repeated approaches to completed treasures.
- Update treasure coordinates using additional observations.
- Publish discovered treasure positions for RViz2 visualisation.

Treasure approach navigation is handled through navigation.py.
"""
import math

from visualization_msgs.msg import Marker

class TreasureTracker: # Confirm and deduplicate map-frame observations.
    
    def __init__(self,treasure_id = 10, same_distance=0.5, confirm_tick=5):
        self.treasures_id = treasure_id
        self.same_dist = same_distance
        self.confirm_ticks = confirm_tick
        self.treasures = []
        self._candidates = [] #Temporary observations
        self._tick = 0
        self.states = []
        self.approach_dist = 0.5
    
    def reset(self):
        # Reset pending confirmation, keeping discovered treasures.
        self._candidates = []
        self._tick = 0
        
    def is_new(self,x,y):
        # Check distance to saved treasures.
        return all(math.hypot(x - tx , y -ty) >= self.same_dist for tx, ty in self.treasures)
        
    def update(self,markers):
        #Confirm ID 10 over consecutive frames; return newly saved coordinates.
        self._tick += 1
        observations = [
            (float(x),float(y))
            for marker_id,x,y,_z in markers
            if marker_id == self.treasures_id
            and math.isfinite(x) and math.isfinite(y)
        ]
        
        new_treasures = []
        matched_candidates = set()
        
        for x,y in observations:
            if not self.is_new(x,y):
               continue ## Already stored.
           
            match_index = None
           
            for i, candidate in enumerate(self._candidates):
                if i in matched_candidates:
                    continue
                if (candidate['last_tick'] == self._tick - 1
                        and math.hypot(x - candidate['x'], y - candidate['y']) < self.same_dist):
                    match_index = i
                    break
                
            if match_index is None:
                self._candidates.append({
                    'x':x, 'y':y,'count':1,'last_tick':self._tick
                })
                matched_candidates.add(len(self._candidates) -1)
                candidate = self._candidates[-1]
            else:
                candidate = self._candidates[match_index]
                count = candidate['count'] + 1
                candidate['x'] += (x - candidate['x']) / count
                candidate['y'] += (y - candidate['y']) / count
                candidate['count'] = count
                candidate['last_tick'] = self._tick
                matched_candidates.add(match_index)
            
            # DEBUG
            print(f"Treasure confirmation: {candidate['count']}/{self.confirm_ticks}")
            
            if candidate['count'] >= self.confirm_ticks:
                tx, ty = candidate['x'], candidate['y']
                if self.is_new(tx,ty):
                    self.treasures.append((tx,ty))
                    self.states.append("detected")
                    new_treasures.append((tx,ty))
        
        # Expire candidates missed this frame
        self._candidates = [
            candidate for candidate in self._candidates
            if candidate['last_tick'] == self._tick
            and candidate['count'] < self.confirm_ticks
            and self.is_new(candidate['x'],candidate['y'])
        ]
        return new_treasures
    
    def position(self):
        #Return confirmed treasure coordinates.
        return list(self.treasures)
    
    def set_status(self,index,status):
        allowed = {'detected','approaching','completed', 'unreachable'}
        if status not in allowed:
            raise ValueError(f'Unknown treasure status: {status}')
        self.states[index] = status
        
    def next_to_approach(self):
    # Return the index of the next confirmed treasure awaiting approach.
        for index, status in enumerate(self.states):
            if status == 'detected':
                return index
            
        return None
        
    def approach_goal(self,index,robot_x,robot_y):
        #Choose a pose 0.5 m before the treasure, facing it.
        tx, ty = self.treasures[index]
        dx, dy = tx - robot_x, ty - robot_y
        distance = math.hypot(dx, dy)
        if distance < 1e-6:
            raise ValueError('Robot and treasure coordinates overlap')
        yaw = math.atan2(dy, dx)
        goal_x = tx - self.approach_dist * dx / distance
        goal_y = ty - self.approach_dist * dy / distance
        return goal_x , goal_y , yaw
    
    def markers(self, stamp):
        # Markers now have color codes
        result = []

        colours = {
            'detected': (1.0, 0.8, 0.0),
            'approaching': (0.0, 0.4, 1.0),
            'completed': (0.0, 1.0, 0.0),
            'unreachable': (1.0, 0.0, 0.0)
        }

        for i, (x, y) in enumerate(self.treasures):

            status = self.states[i]
            r, g, b = colours[status]

            # Sphere representing the estimated treasure location.
            m = Marker()
            m.header.frame_id = 'map'
            m.header.stamp = stamp
            m.ns = 'treasure'
            m.id = i
            m.type = Marker.SPHERE
            m.action = Marker.ADD

            m.pose.position.x = x
            m.pose.position.y = y
            m.pose.position.z = 0.2
            m.pose.orientation.w = 1.0

            m.scale.x = m.scale.y = m.scale.z = 0.3

            m.color.r = r
            m.color.g = g
            m.color.b = b
            m.color.a = 1.0

            result.append(m)

            # Text label above the treasure.
            label = Marker()
            label.header.frame_id = 'map'
            label.header.stamp = stamp
            label.ns = 'treasure_labels'
            label.id = i
            label.type = Marker.TEXT_VIEW_FACING
            label.action = Marker.ADD

            label.pose.position.x = x
            label.pose.position.y = y
            label.pose.position.z = 0.55
            label.pose.orientation.w = 1.0

            label.scale.z = 0.15

            label.color.r = 1.0
            label.color.g = 1.0
            label.color.b = 1.0
            label.color.a = 1.0

            label.text = f"T{i}: {status}\n({x:.2f}, {y:.2f})"

            result.append(label)

        return result
    
