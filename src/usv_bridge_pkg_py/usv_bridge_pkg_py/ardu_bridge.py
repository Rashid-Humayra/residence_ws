from __future__ import annotations  # needs to be first
import rclpy
from rclpy.node import Node
from pymavlink import mavutil
from geometry_msgs.msg import Twist
from std_msgs.msg import Float32, String
import time

from dataclasses import dataclass, field
from typing import Callable, Dict, Optional, Tuple
import threading


# basic idea: have a ros2 node that can interrupt the current waypoint mission by using a keyboard shortcut,
# after which keyboard controls can be used to control the USV.
# This can be used to circumvent obstacles or similar.
# Afterwards, the same keyboard shortcut resumes automatic mission following from the objective/waypoint closest afterwards (without going where the user just avoided to go)
# or let the remote operator select the next waypoint the mission should be resumed from
# could work by having a central "passing messages on to the ardurover system" node, that has different states based on the user input.

# -------------------------
# State cache (tiny & cheap)
# -------------------------

@dataclass
class MavState:
    last_heartbeat_s: float = 0.0
    connected: bool = False

    # Mode/arming
    base_mode: int = 0
    custom_mode: int = 0
    system_status: int = 0
    armed: bool = False

    # Attitude (rad)
    roll: float = 0.0
    pitch: float = 0.0
    yaw: float = 0.0
    rollspeed: float = 0.0
    pitchspeed: float = 0.0
    yawspeed: float = 0.0

    # Local position NED (m) and velocity NED (m/s)
    lpos_ned: Optional[Tuple[float, float, float]] = None
    lvel_ned: Optional[Tuple[float, float, float]] = None

    # Global position (deg, deg, m, m)
    lat_deg: Optional[float] = None
    lon_deg: Optional[float] = None
    alt_m_msl: Optional[float] = None
    rel_alt_m: Optional[float] = None
    hdg_deg: Optional[float] = None

    # Battery
    batt_v: Optional[float] = None
    batt_a: Optional[float] = None
    batt_remaining_pct: Optional[int] = None

    # Nav distance to waypoint/target (m)
    wp_dist_m: Optional[float] = None
    target_bearing_deg: Optional[float] = None
    nav_bearing_deg: Optional[float] = None

    # EKF status
    ekf_flags: Optional[int] = None
    ekf_pos_horiz_var: Optional[float] = None
    ekf_pos_vert_var: Optional[float] = None
    ekf_compass_var: Optional[float] = None
    ekf_terrain_alt_var: Optional[float] = None



########################################################################
#### HELPER FUNCTIONS

def clamp(v: float, lo: float, hi: float) -> float:
    return lo if v < lo else hi if v > hi else v

"""
Current state: sends RCOverride messages to actuate the thrusters. 
subscriber topics:
- mode
- manual control with modes (with parameter): "manual_control" (for blueboat), "rc_override" (for pamela), "inactive" (for ardupilot)
- ned control
- waypoint control
publisher topics:
- position
- velocity
- battery level
- distance to target
waypoint command
Where it should go: change into manual mode when receiving manual commands. If no heartbeat/"I got control now" from any node, go into station/stop. If receiving a waypoint command, switch into guided mode and go to waypoint (mission controller can monitor using msg.wp_dist). Additionally: Service to change mode. If inactive for more than n minutes, disarm/arm again to keep esc from beeping """

class BridgePrototype(Node):
    def __init__(self):

        super().__init__('bridge_prototype')
        self.get_logger().info("Started ardu* bridge node.")



        ########################################################################
        ### Node parameters

        self.declare_parameter("print_debug", False)

        self.print_debug = self.get_parameter("print_debug").value

        ########################################################################
        ### system parameters
        self.declare_parameter("vehicle_profile", "blueboat") # options: "pamela", "blueboat", eventually "uav"
        self.vehicle_profile = self.get_parameter("vehicle_profile").value
        mavutil.set_dialect("ardupilotmega")
        ########################################
        #### important objects and threads
        self.bridge = None # create bridge object
        self.state_container = MavState()
        self._state_lock = threading.Lock()
        self._mav_stop = threading.Event()
        self._mav_thread: Optional[threading.Thread] = None

        ####################
        ### telemetry
        self.wanted_msgs = {
            "HEARTBEAT", "ATTITUDE", "LOCAL_POSITION_NED", "GLOBAL_POSITION_INT",
            "SYS_STATUS", "EKF_STATUS_REPORT", "NAV_CONTROLLER_OUTPUT", "STATUSTEXT", "COMMAND_ACK"
            }
        self.msg_handlers: Dict[str, Callable[[MavState, object], None]] = {
            "HEARTBEAT": self.on_heartbeat,
            "ATTITUDE": self.on_attitude,
            "LOCAL_POSITION_NED": self.on_local_position_ned,
            "GLOBAL_POSITION_INT": self.on_global_position_int,
            "SYS_STATUS": self.on_sys_status,
            "NAV_CONTROLLER_OUTPUT": self.on_nav_controller_output,
            "EKF_STATUS_REPORT": self.on_ekf_status_report,
            "STATUSTEXT": self.on_statustext,
            "COMMAND_ACK": self.on_command_ack
        }
        self.desired_hz_mav = {
            # Low-rate link health / mode
            mavutil.mavlink.MAVLINK_MSG_ID_HEARTBEAT: 2,

            # Core motion state
            mavutil.mavlink.MAVLINK_MSG_ID_LOCAL_POSITION_NED: 20,
            mavutil.mavlink.MAVLINK_MSG_ID_ATTITUDE: 20,

            # Global position at moderate rate
            mavutil.mavlink.MAVLINK_MSG_ID_GLOBAL_POSITION_INT: 5,

            # System status / battery
            mavutil.mavlink.MAVLINK_MSG_ID_SYS_STATUS: 2,

            # ArduPilot nav controller output (wp_dist)
            mavutil.mavlink.MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT: 10,

            # EKF health
            mavutil.mavlink.MAVLINK_MSG_ID_EKF_STATUS_REPORT: 5,
        }
        

        self.desired_hz_publish = { # dictionary with desired publisher rates, using publisher functions as key
            self.publish_heartbeat: 1,
            self.publish_attitude: 20,
            self.publish_local_position_ned: 20,
            self.publish_global_position: 5,
            self.publish_sys_status: 2,
            self.publish_nav_controller_output: 10,
            self.publish_ekf_status: 5

        }

        
        self.ROVER_MODE_BLUEBOAT = {
            0: 'MANUAL',
            1: 'ACRO',
            3: 'STEERING',
            4: 'HOLD',
            5: 'LOITER',
            6: 'FOLLOW',
            7: 'SIMPLE',
            #15: "AUTO",
            11: 'RTL',
            #11: "SMART_RTL",
            15: 'GUIDED',
            16: 'INITIALISING',
        }

        self.ROVER_MODE_PAMELA = {
            0: 'MANUAL',
            1: 'ACRO',
            3: 'STEERING',
            4: 'HOLD',
            5: 'LOITER',
            6: 'FOLLOW',
            7: 'SIMPLE',
            #15: "AUTO",
            11: 'RTL',
            #11: "SMART_RTL",
            15: 'GUIDED',
            16: 'INITIALISING',
        }


        ### connection parameters
        self.declare_parameter("udp_string_pamela", "udpin:0.0.0.0:14550")
        self.declare_parameter("udp_string_blueboat", "udpin:0.0.0.0:14550")
        self.declare_parameter("auto_arm_on_connection", False) # !!! Leave at False !!! Should only be activated for rovers. Definition in vehicle profile step
        self.declare_parameter("arming_default_mode", "HOLD") # in which mode to arm
        self.declare_parameter("discover_rover_modes_on_boot", False) # iterates through all modes whether can be used

        self.udp_string_pamela = self.get_parameter("udp_string_pamela").value
        self.udp_string_blueboat = self.get_parameter("udp_string_blueboat").value
        self.auto_arm_on_connection = self.get_parameter("auto_arm_on_connection").value
        self.arming_default_mode = self.get_parameter("arming_default_mode").value
        self.discover_rover_modes_on_boot = self.get_parameter("discover_rover_modes_on_boot").value

        ### operator override parameters
        self.declare_parameter("operator_control_max_age", 0.05) # s, for how long a single command would be sent
        self.declare_parameter("operator_control_timeout", 0.5) # s, how long after last operator command the vehicle enters hold/loiter mode
        self.operator_control_timeout = self.get_parameter("operator_control_timeout").value
        self.operator_control_max_age = self.get_parameter("operator_control_max_age").value

        ### direct control parameters
        self.declare_parameter("direct_control_invert_reverse_turn", False) # inverts turning direction when reversing, more natural boating
        self.declare_parameter("rc_override_neutral", 1500)
        self.declare_parameter("rc_override_limit_forward", 1600)
        self.declare_parameter("rc_override_limit_reverse", 1400)
        self.declare_parameter("rc_override_limit_ccw", 1400)
        self.declare_parameter("rc_override_limit_cw", 1600)

        self.declare_parameter("manual_control_limit_x", 0.2) # m/s
        self.declare_parameter("manual_control_limit_y", 0.2) # m/s
        self.declare_parameter("manual_control_limit_z", 0.2) # m/s

        self.declare_parameter("manual_control_limit_rx", 0.2) # rad/s
        self.declare_parameter("manual_control_limit_ry", 0.2) # rad/s
        self.declare_parameter("manual_control_limit_rz", 0.2) # rad/s



        self.direct_control_invert_reverse_turn = self.get_parameter("direct_control_invert_reverse_turn").value
        self.rc_override_neutral = self.get_parameter("rc_override_neutral").value
        self.rc_override_limit_forward = self.get_parameter("rc_override_limit_forward").value
        self.rc_override_limit_reverse = self.get_parameter("rc_override_limit_reverse").value
        self.rc_override_limit_ccw = self.get_parameter("rc_override_limit_ccw").value
        self.rc_override_limit_cw = self.get_parameter("rc_override_limit_cw").value

        self.manual_control_limit_x = self.get_parameter("manual_control_limit_x").value
        self.manual_control_limit_y = self.get_parameter("manual_control_limit_y").value
        self.manual_control_limit_z = self.get_parameter("manual_control_limit_z").value

        self.manual_control_limit_rx = self.get_parameter("manual_control_limit_rx").value
        self.manual_control_limit_ry = self.get_parameter("manual_control_limit_ry").value
        self.manual_control_limit_rz = self.get_parameter("manual_control_limit_rz").value
        ########################################################################
        ## frequencies and intervals
        self.declare_parameter("main_loop_frequency", 100.0) # Hz
        self.declare_parameter("heartbeat_check_interval", 1.0) # s
        self.declare_parameter("heartbeat_missing_conn_retry_threshold", 4.0) # s
        self.declare_parameter("conn_retry_interval", 5.0) # s
        self.declare_parameter("manual_control_frequency", 70.0) # Hz
        self.declare_parameter("telemetry_frequency", 5) # Hz


        self.main_loop_frequency = self.get_parameter("main_loop_frequency").value
        self.heartbeat_check_interval = self.get_parameter("heartbeat_check_interval").value
        self.heartbeat_missing_conn_retry_threshold = self.get_parameter("heartbeat_missing_conn_retry_threshold").value
        self.conn_retry_interval = self.get_parameter("conn_retry_interval").value
        self.manual_control_frequency = self.get_parameter("manual_control_frequency").value
        self.telemetry_frequency = self.get_parameter("telemetry_frequency").value

        

        # timer variables
        self.last_heartbeat_ts = 0.0
        self.last_operator_control_update_ts = 0.0
        self.last_direct_control_update_ts = 0.0
        self.last_control_sent_ts = 0.0
        self.last_telemetry_check_ts = 0.0
        self.last_connection_retry_ts = 0.0
        self.last_mode_change_request_ts = 0.0


        self.last_publish_ts = {} # empty dictionary for the last_publish_ts for the individual publishers
        # automatically create timestamp objects for all publisher functions --> only add to desired_hz list
        for publisher_fkt, hz in self.desired_hz_publish.items():
            self.last_publish_ts[publisher_fkt] = 0.0 # initialize all publish_ts as 0.0



        ## manual backup for last_publish_ts
        # self.last_publish_ts = {
        #     self.publish_heartbeat: 0.0,
        #     self.publish_attitude: 0.0,
        #     self.publish_local_position_ned: 0.0,
        #     self.publish_global_position: 0.0,
        #     self.publish_sys_status: 0.0,
        #     self.publish_nav_controller_output: 0.0,
        #     self.publish_ekf_status: 0.0

        # }

        # state variables
        #### remote command container
        self.operator_control_cmd = Twist()
        self.direct_control_cmd = Twist()
        self.last_requested_mode_change = 'undefined'
        #### rc override buffer
        self.steer = 1500
        self.throttle = 1500

        self.discovered_rover_modes = False
        self.current_mode = 'MANUAL'
        self.connected = False
        self.heartbeat = False
        self.armed = False
        self.operator_control_lock = False # flag to keep track of whether vehicle can accept commands that are not direct user control
        self.operator_control_lock_mode_requested = False # flag to keep track whether the hold mode change has been requested

        ##############################################################################
        ### PUBLISHERS ###################

        self.attitude_publisher = self.create_publisher(Float32, "/yaw", 1)
        self.status_publisher = self.create_publisher(String, "/system_status", 1)


        ###############################################################################
        ### SUBSCRIBERS ##################

        self.operator_control_cmd_subscriber = self.create_subscription(Twist, "/cmd_vel", self.operator_control_command_cb, 1)

        ###############################################################################
        #### VEHICLE PROFILE #########
        # vehicle profile function variables
        self.send_direct_control = None
        self.mode_for_direct_control = None # which mode the vehicle has to be in to accept direct control
        self.mode_after_direct_control_timeout = None # which mode the vehicle will switch to in operator lock after direct control timeout

        # vehicle profile connection variables
        self.udp_string = None
        self.ROVER_MODE = {}
        self.ROVER_MODE_INDEX = {}

        self._ap_sysid: Optional[int] = None
        self._ap_compid: Optional[int] = None
        
        ### define vehicle profile
        if self.vehicle_profile not in ["blueboat", "pamela"]:
            self.get_logger().warn(f"Selected vehicle profile {self.vehicle_profile} invalid. Mind capital letters.")
        elif self.vehicle_profile == "blueboat":
            self.send_direct_control = self.send_rc_override_blueboat # function pointers. Alternatives: self.send_manual_control_blueboat, self.send_rc_override_blueboat
            self.ROVER_MODE = self.ROVER_MODE_BLUEBOAT
            self.udp_string = self.udp_string_blueboat
            self.mode_for_direct_control = 'MANUAL' # "GUIDED" or "MANUAL", "GUIDED" works sometimes
            self.mode_after_direct_control_timeout = 'HOLD' # "hold" for now, potentially loiter later
            self.auto_arm_on_connection = True # not too dangerous on a boat, dangerous on UAV

        elif self.vehicle_profile == "pamela":
            self.send_direct_control = self.send_rc_override_pamela # function pointers
            self.ROVER_MODE = self.ROVER_MODE_PAMELA
            self.mode_for_direct_control = 'MANUAL'
            self.mode_after_direct_control_timeout = 'MANUAL'
            self.udp_string = self.udp_string_pamela
            self.auto_arm_on_connection = True
            self.arming_default_mode = 'MANUAL' # override the arming_default_mode for Pamela


        ################################################################################
        #### CREATE INVERTED ROVER MODE LOOKUP TABLE for MODE --> INDEX
        for key, item in self.ROVER_MODE.items():
            self.ROVER_MODE_INDEX[item] = key

        ################################################################################
        #### initial connection ###########
        self.connect()


        ################################################################################
        ### start main loop ###########
        self.create_timer(1.0/self.main_loop_frequency, self.main_loop)

    ######################################################################################
    ### FUNCTION DEFINITION ###########

    ### helper functions ###
    def _hz_to_interval_us(self, hz: float) -> int:
        """MAV_CMD_SET_MESSAGE_INTERVAL uses microseconds. -1 disables streaming."""
        if hz <= 0:
            return -1
        return int(1_000_000 / hz)
    
    ###################################
    ### INITIAL CONNECTION
    def connect(self):
        if self.udp_string is not None:
            self.get_logger().info("Trying to connect to autopilot...")
            try:
                self.bridge = mavutil.mavlink_connection(self.udp_string, source_system=255, source_component=190, autoreconnect=True)  # Pamela: udpin:0.0.0.0:14552 source_system definition fakes to be a ground control station, that's why it works now
                
                # Wait for heartbeat once to validate link (blocking, but only during connect)
                hb = self.bridge.wait_heartbeat(timeout=5)
                if hb is None:
                    self.get_logger().warn("No heartbeat yet.")
                    return

                self.get_logger().info("Heartbeat received. Configuring stream rates...")
                self.connected = True
                self.configure_stream_rates(self.bridge)

                # Start RX thread if not running
                if self._mav_thread is None or not self._mav_thread.is_alive():
                    self._mav_stop.clear()
                    self._mav_thread = threading.Thread(target=self._mavlink_rx_loop, daemon=True)
                    self._mav_thread.start()
                    self.get_logger().info("Started MAVLink RX thread.")

                

                if not self.discovered_rover_modes and self.discover_rover_modes_on_boot:
                    self.discover_rover_modes()


                if self.auto_arm_on_connection: # TODO: bad idea? :P
                    self.arm_success = self.arm()
                    

                
                now = self.get_clock().now().nanoseconds / 1e9
                self.last_connection_retry_ts = now
            except Exception as e:
                self.get_logger().warn(f"Could not connect to autopilot instance: {e}")
                self.connected = False

    def discover_rover_modes(self):
        """Try setting common Rover modes while DISARMED and log resulting custom_mode."""
        if self.bridge is None:
            return


        disarm_success = self.disarm() # make sure vehicle is disarmed.


        modes_to_try = [
            "MANUAL", "ACRO", "STEERING", "HOLD", "LOITER",
            "GUIDED", "AUTO", "RTL", "SMART_RTL"
        ]

        self.get_logger().warn("Discovering mode IDs (disarmed). Watch HEARTBEAT.custom_mode...")

        for name in modes_to_try:
            try:
                self.bridge.set_mode_apm(name)
            except Exception as e:
                self.get_logger().warn(f"set_mode_apm({name}) failed: {e}")
                continue

            # wait a little for heartbeat update
            t0 = time.time()
            target_cm = None
            while time.time() - t0 < 4.0:
                with self._state_lock:
                    cm = self.state_container.custom_mode
                # Heuristic: if your mapping already knows the name, ignore; we just want the number.
                target_cm = cm
                time.sleep(0.2)

            self.get_logger().info(f"Requested {name:10s} -> custom_mode now {target_cm}")
            #time.sleep(0.5)


    def set_message_interval(self, master: mavutil.mavlink_connection, msg_id: int, hz: float, *, retries: int = 2, delay_s: float = 0.05,
    ) -> None:
        """
        Request ArduPilot to send a message at a given rate.
        This is a "best effort" command: some firmwares ignore some IDs or cap rates.
        """
        interval_us = self._hz_to_interval_us(hz)

        for _ in range(retries + 1):
            master.mav.command_long_send(
                master.target_system,
                master.target_component,
                mavutil.mavlink.MAV_CMD_SET_MESSAGE_INTERVAL,
                0,
                msg_id,
                float(interval_us),
                0, 0, 0, 0, 0,
            )
            time.sleep(delay_s)


    def configure_stream_rates(self, master: mavutil.mavlink_connection) -> None:
        """
        Sets the rates at which ardupilot is sending certain messages.
        """

        for msg_id, hz in self.desired_hz_mav.items():
            self.set_message_interval(master, msg_id, hz)

    # ### READ MAVLINK MESSAGES


    # def _mavlink_rx_loop(self):
    #     """
    #     Dedicated receiver thread.
    #     - Reads MAVLink messages
    #     - Filters wanted types
    #     - Dispatches to self.msg_handlers[type](state, msg)
    #     - Updates timestamps for heartbeat/connection logic
    #     """
    #     if self.bridge is None:
    #         return

    #     last_rx = time.time()

    #     while not self._mav_stop.is_set():
    #         try:
    #             msg = self.bridge.recv_match(blocking=True, timeout=0.2)
    #             now = time.time()

    #             if msg is None:
    #                 # If we've heard nothing for a while, mark disconnected
    #                 if now - last_rx > 2.0:
    #                     with self._state_lock:
    #                         self.state_container.connected = False
    #                 continue

    #             last_rx = now
    #             mtype = msg.get_type()

    #             if mtype not in self.wanted_msgs:
    #                 continue

    #             handler = self.msg_handlers.get(mtype)
    #             if handler:
    #                 with self._state_lock:
    #                     handler(self.state_container, msg)

    #                     # Keep these in sync with your main-loop connection checks
    #                     if mtype == "HEARTBEAT":
    #                         self.last_heartbeat_ts = self.get_clock().now().nanoseconds / 1e9
    #                         self.heartbeat = True
    #                         self.connected = True

    #         except Exception as e:
    #             # Most common during shutdown or link drop
    #             self.get_logger().debug(f"MAVLink RX loop exception: {e}")
    #             with self._state_lock:
    #                 self.state_container.connected = False
    #             time.sleep(0.2)

    #################################################################################################################
    #### MAVLINK RECEIVER THREAD #######################################

    def _mavlink_rx_loop(self):
        """
        Dedicated receiver thread.
        - locks onto actual autopilot (not router or GCS)
        - Reads MAVLink messages
        - Filters wanted types
        - Dispatches to self.msg_handlers[type](state, msg)
        - Updates timestamps for heartbeat/connection logic
        """

        if self.bridge is None:
            return

        last_rx = time.time()

        while not self._mav_stop.is_set():
            try:
                msg = self.bridge.recv_match(blocking=True, timeout=0.2)
                now = time.time()

                if msg is None:
                    if now - last_rx > 2.0:
                        with self._state_lock:
                            self.state_container.connected = False
                    continue

                last_rx = now
                mtype = msg.get_type()

                # --------------------------------------------------
                # Autopilot locking logic
                # --------------------------------------------------
                # Idea: there are multiple components publishing heartbeat messages in the network (router, gcs...) but only the actual autopilot will
                # send a mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA message. So the system sending that will be saved as the actual autopilot
                if mtype == "HEARTBEAT":

                    sysid = msg.get_srcSystem()
                    compid = msg.get_srcComponent()

                    # Lock onto autopilot once
                    if (
                        msg.autopilot == mavutil.mavlink.MAV_AUTOPILOT_ARDUPILOTMEGA
                    ):
                        if self._ap_sysid is None:
                            self._ap_sysid = sysid
                            self._ap_compid = compid
                            self.bridge.target_system = self._ap_sysid
                            self.bridge.target_component = self._ap_compid
                            self.get_logger().info(
                                f"Locked onto autopilot sys={sysid} comp={compid}"
                            )

                    # Ignore heartbeats not from locked autopilot
                    if (
                        self._ap_sysid is not None
                        and (sysid != self._ap_sysid or compid != self._ap_compid)
                    ):
                        continue

                # --------------------------------------------------
                # Filter everything else to autopilot only
                # --------------------------------------------------
                if self._ap_sysid is not None:
                    if (
                        msg.get_srcSystem() != self._ap_sysid
                        or msg.get_srcComponent() != self._ap_compid
                    ):
                        continue

                # --------------------------------------------------
                # Normal processing
                # --------------------------------------------------
                if mtype not in self.wanted_msgs:
                    continue

                handler = self.msg_handlers.get(mtype)
                if handler:
                    with self._state_lock:
                        handler(self.state_container, msg)

            except Exception as e:
                self.get_logger().debug(f"MAVLink RX loop exception: {e}")
                time.sleep(0.2)

    def on_heartbeat(self, state: MavState, msg) -> None:
        # debug part
        if self.print_debug:
            sysid = msg.get_srcSystem()
            compid = msg.get_srcComponent()
            self.get_logger().info(
                f"HB from sys={sysid} comp={compid} type={msg.type} autopilot={msg.autopilot} base_mode={msg.base_mode} custom_mode={msg.custom_mode}"
            )
        ################
        state.last_heartbeat_s = time.time()
        state.connected = True

        state.base_mode = int(msg.base_mode)
        state.custom_mode = int(msg.custom_mode)
        state.system_status = int(msg.system_status)

        # Armed flag lives in base_mode bitmask
        state.armed = bool(state.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)


    def on_attitude(self, state: MavState, msg) -> None:
        state.roll = float(msg.roll)
        state.pitch = float(msg.pitch)
        state.yaw = float(msg.yaw)
        state.rollspeed = float(msg.rollspeed)
        state.pitchspeed = float(msg.pitchspeed)
        state.yawspeed = float(msg.yawspeed)


    def on_local_position_ned(self, state: MavState, msg) -> None:
        state.lpos_ned = (float(msg.x), float(msg.y), float(msg.z))
        state.lvel_ned = (float(msg.vx), float(msg.vy), float(msg.vz))


    def on_global_position_int(self, state: MavState, msg) -> None:
        state.lat_deg = float(msg.lat) * 1e-7
        state.lon_deg = float(msg.lon) * 1e-7
        state.alt_m_msl = float(msg.alt) * 1e-3
        state.rel_alt_m = float(msg.relative_alt) * 1e-3

        # heading in cdeg; 65535 often means "unknown"
        hdg_cdeg = int(msg.hdg)
        state.hdg_deg = None if hdg_cdeg == 65535 else (hdg_cdeg * 0.01)


    def on_sys_status(self, state: MavState, msg) -> None:
        # voltage_battery in mV, current_battery in cA, remaining in %
        vbatt_mv = int(msg.voltage_battery)
        cbatt_ca = int(msg.current_battery)
        rem = int(msg.battery_remaining)

        state.batt_v = None if vbatt_mv < 0 else vbatt_mv / 1000.0
        state.batt_a = None if cbatt_ca == -1 else cbatt_ca / 100.0
        state.batt_remaining_pct = None if rem < 0 else rem


    def on_nav_controller_output(self, state: MavState, msg) -> None:
        state.wp_dist_m = float(msg.wp_dist)
        # ArduPilot uses degrees for bearings in this message
        state.target_bearing_deg = float(msg.target_bearing)
        state.nav_bearing_deg = float(msg.nav_bearing)


    def on_ekf_status_report(self, state: MavState, msg) -> None:
        state.ekf_flags = int(msg.flags)
        state.ekf_pos_horiz_var = float(msg.pos_horiz_variance)
        state.ekf_pos_vert_var = float(msg.pos_vert_variance)
        state.ekf_compass_var = float(msg.compass_variance)
        state.ekf_terrain_alt_var = float(msg.terrain_alt_variance)

    def on_statustext(self, state: MavState, msg) -> None:
        # msg.text is bytes or str depending on dialect
        text = msg.text.decode(errors="ignore") if isinstance(msg.text, (bytes, bytearray)) else str(msg.text)
        self.get_logger().warn(f"STATUSTEXT[{msg.severity}]: {text}")

    def on_command_ack(self, state: MavState, msg) -> None:
        # msg.command is the MAV_CMD id, msg.result is MAV_RESULT
        self.get_logger().info(f"COMMAND_ACK: cmd={msg.command} result={msg.result}")

    ##########################################################################################################
    ##########################################################################################################

    ### SEND MAVLINK MESSAGES

    
    def arm(self, arm_mode_name_override='HOLD') -> bool:
        self.get_logger().info(f"Arming requested.")
        if not self.set_mode_and_wait(arm_mode_name_override):
            self.get_logger().error(f"! Could not switch into safe arming mode {arm_mode_name_override} ! Arming not successful.")
            return False
        try:
            self.bridge.arducopter_arm()
        except Exception as e:
            self.get_logger().warn(f"Arming failed: {e}")
            return False

        # Wait for armed confirmation
        t0 = time.time()
        while time.time() - t0 < 3.0:
            with self._state_lock:
                armed = self.state_container.armed
            if armed:
                self.get_logger().warn("!!! Vehicle armed !!!")
                self.armed = True
                return True
            time.sleep(0.05)

        self.get_logger().warn("Arming timed out.")
        return False

    def disarm(self):
        #disarming message
        # self.bridge.mav.command_long_send(
        #     self.bridge.target_system,
        #     self.bridge.target_component,
        #     mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        #     0,
        #     0, # 0 for disarm, 1 for arm
        #     0, 0, 0, 0, 0, 0
        # )
        try:
            self.bridge.arducopter_disarm()
        except Exception as e:
            self.get_logger().warn(f"Disarming failed: {e}")
            return False

        # Wait for disarmed confirmation
        t0 = time.time()
        while time.time() - t0 < 3.0:
            with self._state_lock:
                armed = self.state_container.armed
            if armed == False:
                self.get_logger().warn("!! disarmed !!")
                self.armed = False
                return False
            time.sleep(0.05)

        self.get_logger().warn("Arming timed out.")
        return False

    def set_mode_by_id(self, mode_id: int):
        self.bridge.set_mode_apm(self.ROVER_MODE[mode_id])

    def set_mode_by_name(self, mode_name: str):
        if self.last_requested_mode_change != mode_name:
            self.get_logger().info(f"Requesting mode {mode_name}")
            now = self.get_clock().now().nanoseconds / 1e9
            self.bridge.set_mode_apm(mode_name)
            self.last_requested_mode_change = mode_name
            self.last_mode_change_request_ts = now


    def set_mode_and_wait(self, mode_name: str, timeout_s: float = 3.0) -> bool:
        
        if self.last_requested_mode_change == mode_name: # already requested mode change
            return True
        if self.bridge is None:
            return False

        self.get_logger().info(f"Requesting mode {mode_name}")
        now = self.get_clock().now().nanoseconds / 1e9
        self.last_mode_change_request_ts = now
        self.last_requested_mode_change = mode_name
        try:
            self.bridge.set_mode_apm(mode_name)
        except Exception as e:
            self.get_logger().warn(f"Failed to request mode {mode_name}: {e}")
            return False

        t0 = time.time()
        while time.time() - t0 < timeout_s:
            with self._state_lock:
                current_mode = self.state_container.custom_mode

            expected_id = None
            for k, v in self.ROVER_MODE.items():
                if v == mode_name:
                    expected_id = k
                    break

            if expected_id is not None and current_mode == expected_id:
                
                return True

            time.sleep(0.05)

        self.get_logger().warn(f"Mode switch to {mode_name} timed out.")
        return False

    #### OPERATOR CONTROL OVERRIDE
    def deactivate_operator_control_lock(self):
        self.get_logger().warn("Operator control lock deactivate.")
        self.operator_control_lock = False

    def send_manual_control_blueboat(self, twist=None):
        if self.bridge is None or not self.connected:
            return
        if twist is not None:
            if self.state_container.custom_mode != self.ROVER_MODE_INDEX[self.mode_for_direct_control] and self.mode_for_direct_control is not None:
                mode_set = self.set_mode_and_wait(self.mode_for_direct_control)

                # self.get_logger().info(f"Attempt changing to {self.mode_for_direct_control} to send manual control commands.")
            elif self.state_container.custom_mode == self.ROVER_MODE_INDEX[self.mode_for_direct_control] and self.mode_for_direct_control is not None:
                x = clamp(twist.linear.x / self.manual_control_limit_x, -1.0, 1.0)
                r = clamp(twist.angular.z / self.manual_control_limit_rz, -1.0, 1.0)

                x_i = int(round(x * 1000.0))
                r_i = int(round(r * 1000.0))

                # Boat-like behavior: invert turning when reversing
                if self.direct_control_invert_reverse_turn and x_i < 0:
                    r_i = -r_i

                # Lateral/throttle axes unused for Rover; keep 0
                y_i = 0
                z_i = 0
                
                
                # Send MANUAL_CONTROL
                try:
                    self.bridge.mav.manual_control_send(
                        self.bridge.target_system,
                        x_i,   # forward/back
                        y_i,   # lateral
                        z_i,   # throttle (unused here)
                        r_i,   # yaw
                        0      # buttons
                    )
                except Exception as e:
                    self.get_logger().warn(f"Could not send manual command: {e}")
    
    def send(self):
        self.send_rc_override(self.steer, self.throttle)
    #### Blueboat ########

    def send_rc_override_blueboat(self, twist):
        #self.get_logger().info(f"Preparing RC override, current mode: {self.state_container.custom_mode}, direct control mode: {self.mode_for_direct_control}")
        if self.state_container.custom_mode != self.ROVER_MODE_INDEX[self.mode_for_direct_control] and self.mode_for_direct_control is not None:
                #self.get_logger().info("Setting right mode for RC override")
                mode_set = self.set_mode_and_wait(self.mode_for_direct_control)

                # self.get_logger().info(f"Attempt changing to {self.mode_for_direct_control} to send manual control commands.")
        elif self.state_container.custom_mode == self.ROVER_MODE_INDEX[self.mode_for_direct_control] and self.mode_for_direct_control is not None:
            #self.get_logger().info("Calculating RC override")
            x = clamp(twist.linear.x / self.manual_control_limit_x, -1.0, 1.0)
            r = clamp(twist.angular.z / self.manual_control_limit_rz, -1.0, 1.0)

            x_pw = int(x * abs(self.rc_override_limit_forward - self.rc_override_neutral) + self.rc_override_neutral)
            r_pw = int(-1* (r * abs(self.rc_override_limit_cw - self.rc_override_neutral)) + self.rc_override_neutral) # inverted to match pamela


            
            # Send MANUAL_CONTROL
            try:
                self.rc_override_pamela(r_pw, x_pw)
            except Exception as e:
                self.get_logger().warn(f"Could not send manual command: {e}")



    def rc_override_blueboat(self,steer=None, throttle=None):
        #self.get_logger().info("Sending RC override")
        channels = [65535]*18
        if steer is not None:
            channels[0] = steer
        if throttle is not None:
            channels[2] = throttle
        self.bridge.mav.rc_channels_override_send(
            self.bridge.target_system, 
            self.bridge.target_component, 
            *channels
        )


    #### Pamela #####
    def send_rc_override_pamela(self, twist):
        #self.get_logger().info(f"Preparing RC override, current mode: {self.state_container.custom_mode}, direct control mode: {self.mode_for_direct_control}")
        if self.state_container.custom_mode != self.ROVER_MODE_INDEX[self.mode_for_direct_control] and self.mode_for_direct_control is not None:
                #self.get_logger().info("Setting right mode for RC override")
                mode_set = self.set_mode_and_wait(self.mode_for_direct_control)

                # self.get_logger().info(f"Attempt changing to {self.mode_for_direct_control} to send manual control commands.")
        elif self.state_container.custom_mode == self.ROVER_MODE_INDEX[self.mode_for_direct_control] and self.mode_for_direct_control is not None:
            #self.get_logger().info("Calculating RC override")
            x = clamp(twist.linear.x / self.manual_control_limit_x, -1.0, 1.0)
            r = clamp(twist.angular.z / self.manual_control_limit_rz, -1.0, 1.0)

            x_pw = int(x * abs(self.rc_override_limit_forward - self.rc_override_neutral) + self.rc_override_neutral)
            r_pw = int(-1* (r * abs(self.rc_override_limit_cw - self.rc_override_neutral)) + self.rc_override_neutral) # inverted to match pamela


            
            # Send MANUAL_CONTROL
            try:
                self.rc_override_pamela(r_pw, x_pw)
            except Exception as e:
                self.get_logger().warn(f"Could not send manual command: {e}")



    def rc_override_pamela(self,steer=None, throttle=None):
        #self.get_logger().info("Sending RC override")
        channels = [65535]*18
        if steer is not None:
            channels[0] = steer
        if throttle is not None:
            channels[2] = throttle
        self.bridge.mav.rc_channels_override_send(
            self.bridge.target_system, 
            self.bridge.target_component, 
            *channels
        )

    

    ################################################
    ### PUBLISH

    def publish_heartbeat(self):
        return
    def publish_attitude(self):
        self.attitude_publisher.publish(Float32(data=self.state_container.yaw))
    def publish_local_position_ned(self):
        return
    def publish_global_position(self):
        return
    def publish_sys_status(self):
        self.status_publisher.publish(String(data=f"Armed: {self.state_container.armed}, current mode: {self.ROVER_MODE[self.state_container.custom_mode]}"))
    def publish_nav_controller_output(self):
        return
    def publish_ekf_status(self):
        return

    ################################################
    ### CALLBACKS
    
    def operator_control_command_cb(self, msg):
        now = self.get_clock().now().nanoseconds / 1e9
        if self.print_debug:
            self.get_logger().info("Operator command received")
        if not self.operator_control_lock:
            self.operator_control_lock = True
            self.get_logger().warn("Operator control lock engaged, discarding automatic commands.")
        self.operator_control_cmd = msg
        self.last_operator_control_update_ts = now


    def send_heartbeat_callback(self):
        self.bridge.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0, 0
        )

    def mode_change_callback(self):
        return

    
    #################################################################
        

    def main_loop(self):
        now = self.get_clock().now().nanoseconds / 1e9

        ################################################
        ### heartbeat and connection checks

        ### read heartbeat data
        with self._state_lock:
            self.last_heartbeat_ts = self.state_container.last_heartbeat_s
            self.connected = self.state_container.connected
            self.armed = self.state_container.armed

        if now - self.last_heartbeat_ts >= self.heartbeat_check_interval:
            self.heartbeat = False
        else:
            self.heartbeat = True

        if not self.connected and now - self.last_connection_retry_ts >= self.conn_retry_interval:
            self.connect() # try to connect

        

        
        #################################################
        ### active heartbeat and connection
        if self.heartbeat:
            ################################################
            # LOGIC: operator command > manual control command from companion computer > waypoint command. Additionally, waypoints are switched to
            # "inactive" if manual control from either operator or companion computer has been sent while waypoint was active
            #################################################
            ### FLAGS
            followed_operator_command = False
            followed_manual_onboard_command = False
            followed_waypoint_command = False

            ### Direct operator override #######
            if self.operator_control_lock: # recent operator direct command
                command_age_s = now - self.last_operator_control_update_ts
                if command_age_s <= self.operator_control_max_age: # command is recent enough
                    self.send_direct_control(self.operator_control_cmd)
                elif self.operator_control_max_age < command_age_s <= self.operator_control_timeout:
                    self.send_direct_control(Twist()) # send empty Twist message to stop vehicle
                elif command_age_s > self.operator_control_timeout:
                    if self.ROVER_MODE[self.state_container.custom_mode] != self.mode_after_direct_control_timeout: # check whether already in safe mode
                        mode_set = self.set_mode_and_wait(self.mode_after_direct_control_timeout)
                        self.get_logger().info(f"Operator control timeout, engaged {self.mode_after_direct_control_timeout} mode.")
                followed_operator_command = True

            ### Onboard computer command

            if not followed_operator_command:
                print("Getting ready to follow onboard computer command")

                followed_manual_onboard_command = True

            if not followed_manual_onboard_command:
                print("Getting ready to follow waypoint command")

            ##################################################
            ### telemetry publishing ########
            for telem_publish, freq in self.desired_hz_publish.items(): # get publisher functions with their desired rates
                if now - self.last_publish_ts[telem_publish] >= 1/freq: # look up publishing frequencies with publisher function as key
                    telem_publish()
                    self.last_publish_ts[telem_publish] = now

    #################################################################
    ### Node shutdown

    def destroy_node(self):
        self.get_logger().info("Shutting down: Disarming and stopping MAVLink RX thread...")
        self.disarm_success = self.disarm()
        try:
            self._mav_stop.set()
            if self.bridge is not None:
                try:
                    self.bridge.close()  # helps unblock recv_match()
                except Exception:
                    pass
            if self._mav_thread is not None and self._mav_thread.is_alive():
                self._mav_thread.join(timeout=2.0)
        finally:
            super().destroy_node()

def main(args=None):
    rclpy.init(args=args)
    bridge_prototype = BridgePrototype()
    rclpy.spin(bridge_prototype)

    bridge_prototype.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    






