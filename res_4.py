"""
Docstring for res_2

Command: python3 res_2.py --kml demo_survey_area_new.kml --speed 5.0


"""



import argparse
import xml.etree.ElementTree as ET
import logging
import random
import cv2  # Added for camera trigger
from pymavlink import mavutil
import time
import threading
import math
import sys
import os


class GridSurveyNode:

    def __init__(self):
        # super().__init__('grid_survey_node') # Removed ROS node init
        logging.info('Grid Survey Node Started')

        # mission parameters
        self.altitude = 20.0               # meters
        self.speed = 5.0                   # m/s
        self.wp1 = None
        self.wp2 = None

        # acceptance criteria
        self.accept_radius_m = 3.0         # meters to consider waypoint reached
        self.waypoint_timeout_s = 400       # seconds to wait for a waypoint

        # control flags
        self.stop_requested = False
        self.paused = False
        self.mission_thread = None

        # connect to vehicle
        self.master = mavutil.mavlink_connection('udp:127.0.0.1:14551')
        self.master.wait_heartbeat()
        logging.info("Connected to vehicle via MAVLink")

        # start keyboard watcher (q to stop)
        self.kb_thread = threading.Thread(target=self._keyboard_watcher, daemon=True)
        self.kb_thread.start()

        # start mission in background thread so rclpy.spin() isn't blocked
        self.mission_thread = threading.Thread(target=self.load_and_run_mission, daemon=True)
        # Thread will be started manually after configuration

    def start_mission(self):
        self.mission_thread.start()

    def set_waypoints(self, wp1, wp2):
        self.wp1 = wp1
        self.wp2 = wp2

    def wait_for_gps_lock(self):
        logging.info("Waiting for GPS lock (fix_type >= 3)...")
        while not self.stop_requested:
            msg = self.master.recv_match(type='GPS_RAW_INT', blocking=True, timeout=1.0)
            if msg:
                if msg.fix_type >= 3:
                     logging.info(f"GPS Lock acquired: Type {msg.fix_type}, Sats: {msg.satellites_visible}")
                     break
                else:
                    logging.debug(f"Waiting for GPS lock... Current: {msg.fix_type}")
            time.sleep(0.5)

    def mission_objective(self):
        logging.info("Starting mission objective: Hover and Camera Trigger")
        
        # Hover for 10 seconds
        logging.info("Hovering for 10 seconds...")
        time.sleep(10.0)
        
        # Trigger Camera (OpenCV)
        logging.info("Triggering camera for 10 seconds (Single shot with delay)...")
        try:
            cap = cv2.VideoCapture(0)
            if not cap.isOpened():
                logging.error("Could not open webcam")
            else:
                # Allow camera to warm up
                time.sleep(2)
                ret, frame = cap.read()
                if ret:
                    filename = f"capture_{int(time.time())}.jpg"
                    cv2.imwrite(filename, frame)
                    logging.info(f"Image saved: {filename}")
                else:
                    logging.error("Failed to capture frame")
                cap.release()
        except Exception as e:
            logging.error(f"Camera trigger failed: {e}")
            
        # Wait remainder of 10s if needed, logic says "trigger camera for 10 secs"
        # Assuming this means "spend 10s doing camera stuff" or "wait 10s after trigger"
        # User said: "trigger the camera for 10 secs once this is completed"
        # I'll add a sleep to represent the 'duration' of the camera action/pause
        time.sleep(8.0) 
        
        logging.info("Mission objective complete.")


    # ---------------------------
    # Utility: haversine distance (meters)
    # ---------------------------
    def haversine_m(self, lat1, lon1, lat2, lon2):
        # returns distance in meters between two lat/lon points
        R = 6371000.0  # Earth radius meters
        phi1 = math.radians(lat1)
        phi2 = math.radians(lat2)
        dphi = math.radians(lat2 - lat1)
        dlambda = math.radians(lon2 - lon1)
        a = math.sin(dphi/2.0)**2 + math.cos(phi1)*math.cos(phi2)*math.sin(dlambda/2.0)**2
        c = 2 * math.atan2(math.sqrt(a), math.sqrt(1-a))
        return R * c

    # ---------------------------
    # Read last known global position (non-blocking timeout)
    # ---------------------------
    def get_current_global_position(self, timeout=1.0):
        """
        Returns tuple (lat_deg, lon_deg, alt_m) or None on timeout.
        Uses GLOBAL_POSITION_INT messages (lat/lon in 1e7).
        """
        start = time.time()
        while time.time() - start < timeout:
            msg = self.master.recv_match(
                type='GLOBAL_POSITION_INT',
                blocking=True,
                timeout=0.5
            )
            if msg is None:
                continue
            try:
                lat = msg.lat / 1e7
                lon = msg.lon / 1e7
                alt = msg.relative_alt / 1000.0  # mm -> m
                return (lat, lon, alt)
            except Exception:
                continue
        return None

    # ---------------------------
    # Speed control
    # ---------------------------
    def set_speed(self, speed_m_s):
        """
        Sets the vehicle speed using WPNAV_SPEED parameter.
        WPNAV_SPEED is in cm/s.
        """
        try:
            # WPNAV_SPEED is in cm/s
            speed_cm_s = int(speed_m_s * 100)
            
            self.master.mav.param_set_send(
                self.master.target_system,
                self.master.target_component,
                b'WPNAV_SPEED',
                speed_cm_s,
                mavutil.mavlink.MAV_PARAM_TYPE_INT32
            )
            logging.info(f"WPNAV_SPEED set to {speed_cm_s} cm/s ({speed_m_s} m/s)")
        except Exception as e:
            logging.error(f"Failed to set speed: {e}")

    # ---------------------------
    # Send a guided set-position command (global)
    # ---------------------------
    def send_guided_position(self, lat, lon, alt):
        """
        Robust send using SET_POSITION_TARGET_GLOBAL_INT that tries signed first,
        then unsigned (two's-complement) if packing complains.
        Works for pymavlink variants that pack lat/lon as 'i' or 'I'.
        """
        # prepare representations
        signed_lat = int(round(lat * 1e7))
        signed_lon = int(round(lon * 1e7))
        unsigned_lat = signed_lat & 0xFFFFFFFF
        unsigned_lon = signed_lon & 0xFFFFFFFF

        # time_boot_ms as uint32
        # Use 0 as we don't track boot time, ensuring it's ignored/handled correctly
        time_ms = 0

        # frame: prefer integer frame if available
        if hasattr(mavutil.mavlink, 'MAV_FRAME_GLOBAL_RELATIVE_ALT_INT'):
            frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT_INT
        else:
            frame = mavutil.mavlink.MAV_FRAME_GLOBAL_RELATIVE_ALT

        # position-only type_mask
        type_mask = 0b0000111111111000

        # helper to call the pymavlink send and wrap errors
        def _call_setpos(lat_val, lon_val):
            self.master.mav.set_position_target_global_int_send(
                time_ms,
                self.master.target_system,
                self.master.target_component,
                frame,
                type_mask,
                lat_val,
                lon_val,
                float(alt),
                0, 0, 0,            # vx, vy, vz
                0, 0, 0,            # afx, afy, afz
                float('nan'),       # yaw (ignored by mask)
                0                   # yaw_rate
            )

        # attempt signed first (natural)
        try:
            _call_setpos(signed_lat, signed_lon)
            # Log reduced to debug to avoid spamming if frequent, but here it's per waypoint
            logging.debug(
                f"Sent guided position (signed int) -> {lat:.6f},{lon:.6f},{alt:.1f}"
            )
            return
        except Exception as e_signed:
            s_err = str(e_signed)
            # if error indicates unsigned packing required, try unsigned
            if "'I' format" in s_err or "unsigned" in s_err or "requires 0 <=" in s_err:
                try:
                    _call_setpos(unsigned_lat, unsigned_lon)
                    logging.debug(
                        f"Sent guided position (unsigned int fallback) -> {lat:.6f},{lon:.6f},{alt:.1f}"
                    )
                    return
                except Exception as e_unsigned:
                    logging.error(f"Unsigned fallback failed: {e_unsigned}")
                    return

        # If we reached here it means signed attempt failed but didn't indicate unsigned; try unsigned anyway
        try:
            _call_setpos(unsigned_lat, unsigned_lon)
            return
        except Exception as e_final:
            logging.error(f"Final unsigned retry failed: {e_final}")
            return

    # ---------------------------
    # Mode & arm helpers
    # ---------------------------
    def set_mode(self, mode):
        # uses mavutil.set_mode helper
        try:
            self.master.set_mode(mode)
            logging.info(f"Set mode to {mode}")
            time.sleep(1.0)
        except Exception as e:
            logging.error(f"Failed to set mode {mode}: {e}")

    def arm(self):
        try:
            self.master.arducopter_arm()
            logging.info("Arming command sent")
            # wait a bit; you can extend this to actually check ARMING state
            start = time.time()
            while time.time() - start < 8:
                state = self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=1)
                if state and getattr(state, 'base_mode', None) is not None:
                    # Could decode base_mode flags here if desired
                    break
                time.sleep(0.2)
        except Exception as e:
            logging.error(f"Failed to arm: {e}")

    def takeoff(self, target_alt_m):
        """
        Sends a NAV_TAKEOFF command in GUIDED to request takeoff.
        """
        try:
            self.master.mav.command_long_send(
                self.master.target_system,
                self.master.target_component,
                mavutil.mavlink.MAV_CMD_NAV_TAKEOFF,
                0,
                0, 0, 0, 0, 0, 0,
                float(target_alt_m)
            )
            logging.info(f"Takeoff command sent to {target_alt_m} m")
        except Exception as e:
            logging.error(f"Failed to send takeoff: {e}")

    def verify_mode(self, mode, timeout=10):
        """
        Verifies that the vehicle is in the specified mode.
        """
        start = time.time()
        while time.time() - start < timeout:
            # heartbeat forces update of master.flightmode
            self.master.recv_match(type='HEARTBEAT', blocking=True, timeout=0.5)
            if self.master.flightmode == mode:
                logging.info(f"Mode Verified: {mode}")
                return True
            self.set_mode(mode) # Retry set mode
        
        logging.error(f"Failed to verify mode {mode} after {timeout}s")
        return False

    # ---------------------------
    # Keyboard watcher
    # ---------------------------
    def _keyboard_watcher(self):
        """
        Simple keyboard watcher that blocks on input() and sets stop_requested when 'q' is typed.
        Note: user must press Enter after typing 'q'.
        """
        logging.info("Keyboard watcher started: type 'q' to PAUSE, 's' to RESUME, 'd' to DROP.")
        try:
            while True:
                line = sys.stdin.readline()
                if not line:
                    time.sleep(0.1)
                    continue
                line = line.strip().lower()
                if line == 'q':
                    if not self.paused:
                        logging.warning("Pause requested ('q'). Switching to LOITER and saving position.")
                        self.paused = True
                        
                        # Save current location
                        pos = self.get_current_global_position(timeout=2.0)
                        if pos:
                             self.resume_location = pos
                             logging.info(f"Position saved for resume: {pos}")
                        else:
                             logging.warning("Could not save position for resume! Drone will resume from wherever it is.")
                             
                        # Stay in GUIDED (or switch to it) and hover
                        try:
                            self.set_mode('GUIDED')
                            r_lat, r_lon, r_alt = self.resume_location
                            # Send current altitude command to hover
                            self.send_guided_position(r_lat, r_lon, r_alt)
                            logging.warning(f"Pause active: Hovering at {r_alt:.1f}m in GUIDED mode.")
                        except Exception as e:
                            logging.error(f"Failed to command hover: {e}")
                    else:
                        logging.info("Already paused.")

                elif line == 's':
                    if self.paused:
                        logging.warning("Resume requested ('s'). returning to saved position...")
                        self.paused = False
                        # The mission loop handles the fly-back logic when it wakes up from pause
                    else:
                        logging.info("Not paused. 's' ignored.")

                elif line == 'd':
                    if self.paused:
                        logging.warning("Drop requested ('d'). Starting random drop maneuver...")
                        self.paused = False
                        self.perform_drop = True
                    else:
                        logging.info("Drop ('d') only active in pause state.")

        except Exception as e:
            logging.error(f"Keyboard watcher exception: {e}")

    # ---------------------------
    # Mission runner (background)
    # ---------------------------
    def load_and_run_mission(self):
        """
        Wait for GPS -> Arm -> Takeoff -> WP1 -> Objective -> WP2 -> Objective -> RTL
        """
        
        goals = []
        if self.wp1: goals.append(self.wp1)
        if self.wp2: goals.append(self.wp2)
        
        if not goals:
            logging.error("No waypoints provided.")
            return

        logging.info(f"Mission loaded with {len(goals)} waypoints.")

        # Wait for GPS lock
        self.wait_for_gps_lock()

        # switch to GUIDED and VERIFY
        if not self.verify_mode("GUIDED"):
            logging.error("Could not enter GUIDED mode. Aborting.")
            return

        # arm
        self.arm()
        
        # Set speed
        self.set_speed(self.speed)


        # (Optional) read one position message before takeoff
        try:
            alt_msg = self.master.recv_match(
                type='GLOBAL_POSITION_INT',
                blocking=True,
                timeout=10
            )
            if alt_msg:
                init_alt = float(alt_msg.relative_alt) / 1000.0
                logging.info(f"Initial altitude before takeoff: {init_alt:.1f} m")
        except Exception as e:
            logging.warning(f"Failed to read initial altitude: {e}")

        # takeoff
        self.takeoff(self.altitude)

        # Wait until we are near the target altitude (within 1 m), up to some timeout
        logging.info("Waiting to reach takeoff altitude...")
        start = time.time()
        takeoff_success = False
        while time.time() - start < 60 and not self.stop_requested:
            pos = self.get_current_global_position(timeout=1.0)
            if pos is not None:
                _, _, cur_alt = pos
                logging.info(f"Current altitude: {cur_alt:.1f} m")
                if abs(cur_alt - self.altitude) <= 1.0:
                    logging.info("Reached takeoff altitude.")
                    takeoff_success = True
                    break
            else:
                logging.debug("No position while waiting for takeoff altitude.")
            time.sleep(0.02)

        if not takeoff_success and not self.stop_requested:
            logging.error("Takeoff timed out or failed to reach altitude. Aborting and Landing.")
            self.set_mode("LAND")
            return

        # iterate waypoints
        for idx, (lat, lon) in enumerate(goals):
            if self.stop_requested:
                logging.info("Stop requested; aborting mission.")
                return

            logging.info(
                f"Flying to Waypoint {idx+1}/{len(goals)} -> lat:{lat:.6f}, lon:{lon:.6f}"
            )
            
            # Simple Goto Loop with 1Hz timing
            reached = False
            # Loop to send position target
            while not self.stop_requested:
                 loop_start = time.time()
                 
                 self.send_guided_position(lat, lon, self.altitude)
                 
                 # Check distance
                 cur = self.get_current_global_position(timeout=0.5)
                 if cur:
                     d = self.haversine_m(cur[0], cur[1], lat, lon)
                     if d <= self.accept_radius_m:
                         logging.info(f"Waypoint {idx+1} reached.")
                         reached = True
                         break
                 
                 # Pause handling
                 if self.paused:
                      while self.paused and not self.stop_requested:
                           time.sleep(0.5)
                           
                 # Enforce 1Hz frequency (sleep remainder of 1.0s)
                 elapsed = time.time() - loop_start
                 if elapsed < 1.0:
                     time.sleep(1.0 - elapsed)
                 else:
                     logging.warning("Loop iteration took longer than 1.0s")

            if reached:
                 # Execute Mission Objective
                 self.mission_objective()

        logging.info("All waypoints completed. Triggering RTL.")
        self.set_mode("RTL")


def main(args=None):
    # Configure logging with FileHandler
    log_format = '%(asctime)s [%(levelname)s] %(message)s'
    
    # Setup root logger
    logger = logging.getLogger()
    logger.setLevel(logging.INFO)
    
    # Console Handler
    c_handler = logging.StreamHandler()
    c_handler.setFormatter(logging.Formatter(log_format))
    logger.addHandler(c_handler)
    
    # File Handler
    log_filename = f"mission_log_{int(time.time())}.txt"
    f_handler = logging.FileHandler(log_filename)
    f_handler.setFormatter(logging.Formatter(log_format))
    logger.addHandler(f_handler)
    
    logging.info(f"Logging started. File: {log_filename}")

    parser = argparse.ArgumentParser(description='Mission Node')
    parser.add_argument('--wp1', type=str, help='Waypoint 1 "lat,lon"')
    parser.add_argument('--wp2', type=str, help='Waypoint 2 "lat,lon"')
    parser.add_argument('--connect', type=str, default='udp:127.0.0.1:14551', help='MAVLink connection string')
    parser.add_argument('--speed', type=float, default=5.0, help='Drone speed in m/s')
    
    parsed = parser.parse_args()

    node = GridSurveyNode()
    
    # helper parse
    def parse_latlon(s):
        try:
            parts = s.split(',')
            return (float(parts[0]), float(parts[1]))
        except:
            return None

    if parsed.wp1:
        w1 = parse_latlon(parsed.wp1)
        if w1: node.wp1 = w1
    if parsed.wp2:
        w2 = parse_latlon(parsed.wp2)
        if w2: node.wp2 = w2

    node.speed = parsed.speed
    
    # Update connection if needed (currently hardcoded in init)
    # Re-connect logic would go here if we updated __init__
    
    
    logging.info(f"Target Speed: {node.speed} m/s")
    if node.wp1: logging.info(f"WP1: {node.wp1}")
    if node.wp2: logging.info(f"WP2: {node.wp2}")

    # Start mission
    node.start_mission()

    try:
        # Main loop to keep the script running
        while not node.stop_requested:
            time.sleep(1.0)
    except KeyboardInterrupt:
        logging.info("KeyboardInterrupt detected in main; exiting.")
    finally:
        # Simple cleanup if needed
        pass


if __name__ == '__main__':
    main()





'''
Bugs:

*1. No waypoint control speed is set; vehicle may move too fast or too slow between waypoints.
2. No handling of vehicle disconnection or loss of MAVLink link.
*3. No retries for failed MAVLink commands beyond basic error logging.
4. No logging of mission progress to file; all logs go to console only.
*5. Altitude during takeoff is not monitored beyond a simple wait loop.
*6. Time synchronization issues may arise if system time changes during mission.
7. No complex error recovery; mission aborts on first critical failure.

'''