import rclpy
from rclpy.node import Node
from pynput import keyboard
from pymavlink import mavutil
from geometry_msgs.msg import Twist
import time


# basic idea: have a ros2 node that can interrupt the current waypoint mission by using a keyboard shortcut,
# after which keyboard controls can be used to control the USV.
# This can be used to circumvent obstacles or similar.
# Afterwards, the same keyboard shortcut resumes automatic mission following from the objective/waypoint closest afterwards (without going where the user just avoided to go)
# or let the remote operator select the next waypoint the mission should be resumed from
# could work by having a central "passing messages on to the ardurover system" node, that has different states based on the user input.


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
        self.get_logger().info("Started Pamela USV bridge prototype node.")

        mavutil.set_dialect("ardupilotmega")
        
        self.bridge = mavutil.mavlink_connection('udpin:0.0.0.0:14550', source_system=255, source_component=190)  # Pamela: udpin:0.0.0.0:14552 source_system definition fakes to be a ground control station, that's why it works now
        
        self.bridge.wait_heartbeat()

        self.bridge.wait

        #self.bridge = mavutil.mavlink_connection('udpin:0.0.0.0:14550')

        mavlink = mavutil.mavlink
        self.get_logger().info("Connected to Pamela.")

        #self.bridge.set_mode_apm('MANUAL')
        # 

        #arming message
        self.bridge.mav.command_long_send(
            self.bridge.target_system,
            self.bridge.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
            0,
            1,
            0, 0, 0, 0, 0, 0
        )

        # state variables
        self.last_heartbeat_ts = 0.0
        self.last_control_sent_ts = 0.0
        self.last_telemetry_check_ts = 0.0

        self.steer = 1500
        self.throttle = 1500

        self.current_mode = 'MANUAL'

        listener = keyboard.Listener(
            on_press=self.on_press,
            on_release=self.on_release)
        listener.start()

        self.main_loop_frequency = 100 # Hz
        self.heartbeat_interval = 0.9 # s
        self.manual_control_frequency = 70 # Hz
        self.telemetry_frequency = 5 # Hz

        self.create_timer(1.0/self.main_loop_frequency, self.main_loop)

        
        

    def rc_override(self,steer=None, throttle=None):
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

    
    
    def telemetry_callback(self):
        msg = self.bridge.recv_match(blocking=False)
        if msg:
            #if msg.get_type() == "MANUAL_CONTROL":
            self.get_logger().info(str(msg))

    def heartbeat_callback(self):
        self.bridge.mav.heartbeat_send(
            mavutil.mavlink.MAV_TYPE_GCS,
            mavutil.mavlink.MAV_AUTOPILOT_INVALID,
            0, 0, 0, 0
        )

    def mode_change_callback(self):
        if self.current_mode == 'MANUAL':
            self.bridge.set_mode_apm('ACRO')
            self.current_mode = 'ACRO'
        elif self.current_mode == 'ACRO':
            self.bridge.set_mode_apm('MANUAL')
            self.current_mode = 'MANUAL'

    def send(self):
        self.rc_override(self.steer, self.throttle)

    def on_press(self, key):
        try:
            if key.char == 'w':
                self.throttle = 1600 # 1700 quite a lot
            elif key.char == 's':
                self.throttle = 1400 # 1300 quite a lot
            elif key.char == 'a':
                self.steer = 1400 # 1300 quite a lot
            elif key.char == 'd':
                self.steer = 1600 # 1700 quite a lot
        except:
            pass
        

    def on_release(self, key):
        self.steer = 1500
        self.throttle = 1500

    def main_loop(self):
        now = self.get_clock().now().nanoseconds / 1e9

        if now - self.last_telemetry_check_ts >= 1.0/self.telemetry_frequency:
            self.telemetry_callback()
            self.last_telemetry_check_ts = now

        if now - self.last_control_sent_ts >= 1.0/self.manual_control_frequency:
            self.send()
            self.last_control_sent_ts = now

def main(args=None):
    rclpy.init(args=args)
    bridge_prototype = BridgePrototype()
    rclpy.spin(bridge_prototype)

    bridge_prototype.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
    






