# Scan at a reached goal; if a treasure is found, stop turning and go to it.
#
# This is the only piece the main controller needs to call:
#   hunt = ScanApproach(node, navigation, vision, sweep, tracker)
#   hunt.start()   once, when the robot has reached a goal and Nav2 is no longer driving
#   hunt.step()    every control tick while busy; it returns True when it is finished
#
# It uses Navigation only through is_available / send_goal / status / cancel_goal.
#
# - Myo

import math

# time limits in seconds, so that no step can wait forever
SWEEP_START_TIMEOUT = 5.0     # waiting for /odom before the sweep can start
SCAN_TIMEOUT = 20.0           # one full turn takes about 16 s at 0.4 rad/s
APPROACH_SEND_TIMEOUT = 5.0  # waiting to be able to send the goal to the treasure
APPROACH_TIMEOUT = 25.0       # one approach goal may run this long, then it is cancelled
# APPROACH_TOLERANCE = 0.20     # Tolerance for approaching.
MIN_APPROACH_DIST = 0.30
MAX_APPROACH_DIST = 1.00
VERIFICATION_WAIT = 3.0     # This is here so it gives time for TF2 to catch up.

class ScanApproach:

    def __init__(self, node, navigation, vision, sweep, tracker):
        self.node = node
        self.navigation = navigation
        self.vision = vision
        self.sweep = sweep
        self.tracker = tracker

        self.state = 'idle'            # idle -> scanning -> approaching -> verifying -> idle
        self.state_start = 0.0
        self.scan_started = False
        self.approach_index = None     # treasure currently being approached
        self.interrupted = False       # True if the last scan was cut short by a treasure
        self.interrupted_count = 0     # how many scans were cut short (for the report)
        self.last_cancel_try = 0.0
        
        self.scan_pose = None
        self.scan_angle = 0.0
        self.requested_sweep_angle = 2.0 * math.pi

    def busy(self):
        return self.state != 'idle'

    def now(self):
        return self.node.get_clock().now().nanoseconds / 1e9

    def enter(self, name):
        self.state = name
        self.state_start = self.now()

    def time_in_state(self):
        return self.now() - self.state_start

    def log(self, text):
        self.node.get_logger().info(text)

    def warn(self, text):
        self.node.get_logger().warn(text)

    def start(self, sweep_angle=2.0 * math.pi):
        self.tracker.reset()
        self.interrupted = False

        self.requested_sweep_angle = sweep_angle

        self.scan_pose = self.vision.robot_pose()
        self.scan_angle = 0.0

        self.scan_started = self.sweep.start(self.requested_sweep_angle)
        self.enter('scanning')

    def step(self):
        if self.state == 'scanning':
            self.scan()
        elif self.state == 'approaching':
            self.approach()
        elif self.state == 'verifying':
            self.verify()
        return self.state == 'idle'

    # scanning
    def scan(self):
        # A treasure that is waiting (found now, or earlier while driving): stop turning, go to it.
        if self.tracker.next_to_approach() is not None:
            self.interrupted = True
            self.interrupted_count += 1
            self.log(f"Scan stopped after {self.time_in_state():.1f} s: a treasure is waiting.")
            self.end_scan()
            return

        if not self.scan_started:
            # start() fails until the first /odom message has arrived: retry for a few seconds
            self.scan_started = self.sweep.start(self.requested_sweep_angle)
            if self.scan_started:
                self.scan_pose = self.vision.robot_pose()
            if not self.scan_started and self.time_in_state() > SWEEP_START_TIMEOUT:
                self.warn("Sweep could not start, skipping this scan.")
                self.end_scan()
                
        elif self.sweep.step():
            self.log(f"Scan finished in {self.time_in_state():.1f} s.")
            self.end_scan()
            
        elif self.time_in_state() > SCAN_TIMEOUT:
            self.warn("Scan timed out.")
            self.end_scan()

    def end_scan(self):
        self.scan_angle = self.sweep.turned if self.scan_started else 0.0

        self.node.telemetry.event(
            'scan_finished',
            duration=self.time_in_state(),
            requested_angle=math.degrees(self.requested_sweep_angle),
            actual_angle=math.degrees(self.scan_angle),
            interrupted=self.interrupted
        )
        
        if self.sweep.active:
            self.sweep.stop()

        if self.tracker.next_to_approach() is not None:
            self.enter('approaching')
        else:
            self.enter('idle')
            
    # approaching
    def approach(self):
        if self.approach_index is None:
            index = self.tracker.next_to_approach()
            if index is None:
                self.enter('idle')
                return

            pos = self.vision.robot_xy()

            if pos is not None:
                try:
                    x, y, yaw = self.tracker.approach_goal(index, pos[0], pos[1])

                except ValueError as e:
                    self.warn(f"Invalid approach goal for treasure {index}: {e}")
                    self.tracker.set_status(index, 'unreachable')
                    self.state_start = self.now()
                    return
                
                if self.navigation.send_goal(x, y, yaw):
                    self.tracker.set_status(index, 'approaching')
                    self.approach_index = index
                    self.state_start = self.now()      # now times this goal
                    self.log(f"Approaching treasure {index}: x={x:.2f}, y={y:.2f}")
                    
                    return

            # could not send yet (no localisation, or Nav2 busy): give up on it after a while
            if self.time_in_state() > APPROACH_SEND_TIMEOUT:
                self.warn(f"Could not send a goal to treasure {index}, giving up on it.")
                self.tracker.set_status(index, 'unreachable')
                self.state_start = self.now()
                
            return

        status = self.navigation.status

        if status == 'succeeded':
            self.sweep.stop()
            self.log("Approach completed. Waiting for localisation to update.")
            self.enter('verifying')

        elif status in ('failed', 'canceled'):
            self.warn("Could not reach the treasure.")
            self.tracker.set_status(self.approach_index, 'unreachable')
            
            self.node.telemetry.event(
                'approach_failed',
                treasure=int(self.approach_index),
                reason=status
            )
            
            self.approach_index = None
            self.state_start = self.now()

        elif self.time_in_state() > APPROACH_TIMEOUT and self.now() - self.last_cancel_try > 5.0:
            self.last_cancel_try = self.now()
            self.navigation.cancel_goal()

    # Verification
    def verify(self):
        if self.time_in_state() < VERIFICATION_WAIT:
            return

        pos = self.vision.robot_xy()

        if pos is not None:
            tx, ty = self.tracker.treasures[self.approach_index]
            final_distance = math.hypot(tx - pos[0], ty - pos[1])

            self.log(f"Final treasure distance: {final_distance:.2f} m")

            self.node.telemetry.event(
                'approach_distance',
                treasure=int(self.approach_index),
                distance=float(final_distance),
                target=self.tracker.approach_dist,
                minimum=MIN_APPROACH_DIST,
                maximum=MAX_APPROACH_DIST,
                accepted=MIN_APPROACH_DIST <= final_distance <= MAX_APPROACH_DIST
            )

            if MIN_APPROACH_DIST <= final_distance <= MAX_APPROACH_DIST:
                self.tracker.set_status(self.approach_index, 'completed')
                self.log("Treasure reached and verified.")

            else:
                self.tracker.set_status(self.approach_index, 'unreachable')
                self.warn("Treasure approach outside distance tolerance.")

        else:
            self.tracker.set_status(self.approach_index, 'unreachable')
            self.warn("Unable to verify final treasure distance.")

        self.approach_index = None
        self.enter('approaching')