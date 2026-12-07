import time
from .dynamixel import *

"""HOME_POSITION_CONFIG = {
    0: 2048,  # Shoulder (vert) joint
    1: 1023,  # Shoulder (hor) joint
    2: 1023,  # Elbow joint
    3: 3073,  # Wrist joint 1
    4: 2048,  # Wrist joint 2
    5: 1023   # Gripper
}"""

HOME_POSITION_CONFIG = {
    1: 0.0,           # Shoulder (vert) joint
    2: 1.57,        # Shoulder (hor) joint
    3: 0.0,        # Elbow joint
    4: 0.0,         # Wrist joint 1
    5: 0.0,          # Wrist joint 2
    6: 0.0          # Gripper
}

# -pi = 0
# -pi/2 = 1023
# 0 = 2048
# pi/2 = 3073
# pi = 4095

JOINT_LIMITS = {
    1: (-1.57, 1.57),    # Shoulder (vert) joint
    2: (0.784, 2.36),    # Shoulder (hor) joint
    3: (-0.786, 1.58),    # Elbow joint
    4: (-1.58, 1.58),    # Wrist joint 1
    5: (-3.14, 3.14),    # Wrist joint 2
    6: (0, 1.58)     # Gripper
}

class Robot:
    def __init__(self, port="COM4", mode=OperatingMode.POSITION, baudrate=57600, servo_ids=None, go_home_on_init=True, reboot_on_init=True):
        if servo_ids is None:
            print("No servo IDs provided, defaulting to [0, 1, 2, 3, 4, 5]")
            servo_ids = [0, 1, 2, 3, 4, 5]

        # Set up the configuration and connect to the Dynamixel servos
        self.config = Dynamixel.Config()
        self.config.baudrate = baudrate
        self.config.device_name = port
        self.dynamixel = Dynamixel(self.config)  # Dynamixel.__init__ opens the port
        print("Robot initialized on port", self.dynamixel.config.device_name, "with baudrate", self.dynamixel.config.baudrate)
        self.servo_ids = servo_ids

        self.last_sent_cmds = {id: (None, None) for id in self.servo_ids}

        # Initialize GroupSyncWrite for position control
        self.pos_writer = GroupSyncWrite(
            self.dynamixel.portHandler,
            self.dynamixel.packetHandler,
            self.dynamixel.ADDR_GOAL_POSITION,
            self.dynamixel.LEN_GOAL_POSITION
        )

        self.vel_writer = GroupSyncWrite(
            self.dynamixel.portHandler,
            self.dynamixel.packetHandler,
            self.dynamixel.ADDR_GOAL_VELOCITY,
            self.dynamixel.LEN_GOAL_VELOCITY
        )

        self.vel_profile_writer = GroupSyncWrite(
            self.dynamixel.portHandler,
            self.dynamixel.packetHandler,
            self.dynamixel.ADDR_PROFILE_VELOCITY,
            self.dynamixel.LEN_PROFILE_VELOCITY
        )
        # Initialize GroupSyncWrite for position and velocity control
        # Profile velocity and goal position are adjacent in the control table (vel first)
        # So set address to profile velocity and length to vel+pos
        self.pos_vel_writer = GroupSyncWrite(
            self.dynamixel.portHandler,
            self.dynamixel.packetHandler,
            self.dynamixel.ADDR_PROFILE_VELOCITY,
            self.dynamixel.LEN_VEL_AND_POS
        )

        self.vel_accel_writer = GroupSyncWrite(
            self.dynamixel.portHandler,
            self.dynamixel.packetHandler,
            self.dynamixel.ADDR_PROFILE_ACCELERATION,
            self.dynamixel.LEN_ACC_AND_VEL
        )

        self.pos_reader = GroupSyncRead(
            self.dynamixel.portHandler,
            self.dynamixel.packetHandler,
            self.dynamixel.ADDR_PRESENT_POSITION,
            self.dynamixel.LEN_PRESENT_POSITION
        )
        # Register the motors we want to read from
        for id in self.servo_ids:
            self.pos_reader.addParam(id)

        # Present velocity and present position are adjacent in the control table,
        # so one sync read returns both for every servo
        self.state_reader = GroupSyncRead(
            self.dynamixel.portHandler,
            self.dynamixel.packetHandler,
            self.dynamixel.ADDR_PRESENT_VELOCITY,
            self.dynamixel.LEN_VEL_AND_POS_PRESENT
        )
        for id in self.servo_ids:
            self.state_reader.addParam(id)

        # Add servo IDs to pos_writer
        for id in self.servo_ids:
            self.pos_writer.addParam(id, [DXL_LOBYTE(DXL_LOWORD(2048)),
                                          DXL_HIBYTE(DXL_LOWORD(2048)),
                                          DXL_LOBYTE(DXL_HIWORD(2048)),
                                          DXL_HIBYTE(DXL_HIWORD(2048))])
            # Add servo IDs to vel_writer
            self.vel_writer.addParam(id, [DXL_LOBYTE(DXL_LOWORD(0)),
                                          DXL_HIBYTE(DXL_LOWORD(0)),
                                          DXL_LOBYTE(DXL_HIWORD(0)),
                                          DXL_HIBYTE(DXL_HIWORD(0))])
            # Add servo IDs to vel_profile_writer
            self.vel_profile_writer.addParam(id, [DXL_LOBYTE(DXL_LOWORD(0)),
                                                  DXL_HIBYTE(DXL_LOWORD(0)),
                                                  DXL_LOBYTE(DXL_HIWORD(0)),
                                                  DXL_HIBYTE(DXL_HIWORD(0))])
            # Add servo IDs to pos_vel_writer
            self.pos_vel_writer.addParam(id, [DXL_LOBYTE(DXL_LOWORD(0)),
                                              DXL_HIBYTE(DXL_LOWORD(0)),
                                              DXL_LOBYTE(DXL_HIWORD(0)),
                                              DXL_HIBYTE(DXL_HIWORD(0))])

        print("Initializing servos...")
        for i in servo_ids:
            if reboot_on_init:
                print(f"Rebooting {i}...")
                self.dynamixel.reboot(i)
                time.sleep(1)
            self.dynamixel._disable_torque(i)
            self.dynamixel.set_operating_mode(i, mode)
            self.dynamixel._enable_torque(i)
            self.dynamixel.set_profile_velocity(i, 200)

        # Move all servos to home position
        if go_home_on_init:
            print("Moving all servos to home position...")
            self.go_home()

    def set_mode(self, mode=OperatingMode.POSITION):
        """Sets all servos to the specified operating mode."""
        for i in range(0, 6):
            self.dynamixel._disable_torque(i)
            self.dynamixel.set_operating_mode(i, mode)
            self.dynamixel._enable_torque(i)

    def go_home(self):
        self.set_goal_position_all(HOME_POSITION_CONFIG.values())

    def disable_torque_all(self):
        for i in self.servo_ids:
            self.dynamixel._disable_torque(i)

    def set_goal_position_one(self, id, pos):
        pos_ticks = radians_to_ticks(pos)
        print("Setting position of servo ", id, " to ", pos, " radians (", pos_ticks, " ticks)")
        param_goal_position = [DXL_LOBYTE(DXL_LOWORD(pos_ticks)),
                                DXL_HIBYTE(DXL_LOWORD(pos_ticks)),
                                DXL_LOBYTE(DXL_HIWORD(pos_ticks)),
                                DXL_HIBYTE(DXL_HIWORD(pos_ticks))]
        self.pos_writer.changeParam(id, param_goal_position)
        self.pos_writer.txPacket()

    def set_goal_position_all(self, pos, vel=None, verbose=True):
        """
        Send goal positions [rad] to all servos, optionally with a profile
        velocity [rad/s] each (sent as a magnitude). Returns the raw values
        actually written: (position ticks, profile velocity units or None).
        """
        if verbose:
            print("Setting positions of all servos to ", pos)
            print("with velocities ", vel)
        # Validate positions against joint limits before sending commands
        pos_list = list(pos)
        vel_list = list(vel) if vel else None
        if len(pos_list) != len(self.servo_ids):
            raise ValueError(f"Expected {len(self.servo_ids)} positions, got {len(pos_list)}")

        violations = []
        for id, p in zip(self.servo_ids, pos_list):
            # Only check limits if defined for this joint
            if id in JOINT_LIMITS:
                lo, hi = JOINT_LIMITS[id]
                if not (lo <= p <= hi):
                    print(f"Position {p} for servo {id} is outside limits {lo} to {hi}")
                    violations.append((id, p, lo, hi))

        if violations:
            msgs = [f"id {id} -> {p} (limit {lo}-{hi})" for id, p, lo, hi in violations]
            raise ValueError("Joint limit violation(s): " + ", ".join(msgs))

        #print("pos: ", pos)
        #print("current pos: ", self.read_position_all(unit="ticks"))
        #print("zip: ", zip(self.servo_ids, pos))
        pos_ticks = [radians_to_ticks(p) for p in pos_list]
        # Profile velocity is a speed limit, so the servo only takes a magnitude
        vel_ticks = [abs(radians_per_sec_to_motor_units_unsigned(v)) for v in vel_list] if vel else None
        
        
        # Below can show visual proof that velocity profile is being incorporated
        #vel_ticks = [10] * len(pos_list) # Force tiny velocity#print("pos_ticks: ", pos_ticks)

        # Use clear+add over change to flush previous params
        self.pos_vel_writer.clearParam()
        self.pos_writer.clearParam()

        # Loop over all motors
        for (id,p,v) in zip(self.servo_ids, pos_ticks, vel_ticks if vel_ticks else [None]*len(pos_ticks)):
            if verbose:
                print(f"Motor ID {id} -> pos: {p} ticks, vel: {v} ticks/s")
            
            param_goal_position = [DXL_LOBYTE(DXL_LOWORD(p)),
                                   DXL_HIBYTE(DXL_LOWORD(p)),
                                   DXL_LOBYTE(DXL_HIWORD(p)),
                                   DXL_HIBYTE(DXL_HIWORD(p))]
            
            param_velocity = [DXL_LOBYTE(DXL_LOWORD(v)),
                              DXL_HIBYTE(DXL_LOWORD(v)),
                              DXL_LOBYTE(DXL_HIWORD(v)),
                              DXL_HIBYTE(DXL_HIWORD(v))] if v is not None else None
            
            if param_velocity is None:
                self.pos_writer.addParam(id, param_goal_position)
            else:
                param_data = param_velocity + param_goal_position if param_velocity else param_goal_position
                self.pos_vel_writer.addParam(id, param_data)
        
        if vel is None:
            self.pos_writer.txPacket()
        else:
            self.pos_vel_writer.txPacket()

        return pos_ticks, vel_ticks

    def set_goal_velocity_one(self, id, vel_rads, acc_rads=None):
        print("Setting velocity of servo ", id, " to ", vel_rads)
        vel_ticks = radians_per_sec_to_motor_units_unsigned(vel_rads)
        acc_units = rad_per_sec_sq_to_accel_units(acc_rads) if acc_rads is not None else None
        #vel_ticks = 100
        print("vel_ticks: ", vel_ticks)
        print("acc_units: ", acc_units)
        #self.dynamixel._disable_torque(id)
        #self.dynamixel.set_operating_mode(id, OperatingMode.VELOCITY)
        #self.dynamixel._enable_torque(id)
        self.vel_writer.clearParam()
        self.vel_accel_writer.clearParam()
        param_goal_velocity = [DXL_LOBYTE(DXL_LOWORD(vel_ticks)),
                               DXL_HIBYTE(DXL_LOWORD(vel_ticks)),
                               DXL_LOBYTE(DXL_HIWORD(vel_ticks)),
                               DXL_HIBYTE(DXL_HIWORD(vel_ticks))]
        param_acceleration = [DXL_LOBYTE(DXL_LOWORD(acc_units)),
                                DXL_HIBYTE(DXL_LOWORD(acc_units)),
                                DXL_LOBYTE(DXL_HIWORD(acc_units)),
                                DXL_HIBYTE(DXL_HIWORD(acc_units))] if acc_units is not None else None
        
        if param_acceleration is not None:
            print("Using acceleration profile...")
            self.vel_accel_writer.addParam(id, param_acceleration)
            self.vel_accel_writer.txPacket()
        else:
            print("Not using acceleration profile...")
            self.vel_writer.addParam(id, param_goal_velocity)
            self.vel_writer.txPacket()
            

    def set_goal_velocity_all(self, vel_rads):
        print("Setting velocities of all servos to ", vel_rads)
        vel_ticks = [radians_per_sec_to_motor_units_unsigned(v) for v in vel_rads]
        print("vel_ticks: ", vel_ticks)
        # Use clear+add over change to flush previous params
        self.vel_writer.clearParam()
        for (id,v) in zip(self.servo_ids, vel_ticks):
            param_goal_velocity = [DXL_LOBYTE(DXL_LOWORD(v)),
                                   DXL_HIBYTE(DXL_LOWORD(v)),
                                   DXL_LOBYTE(DXL_HIWORD(v)),
                                   DXL_HIBYTE(DXL_HIWORD(v))]
            self.vel_writer.addParam(id, param_goal_velocity)
        self.vel_writer.txPacket()
        
    def read_position_one(self, id):
        return self.dynamixel.read_position_radians(id)
    
    def read_position_all(self, unit="rad"):
        # 1. Send the command to read all positions at once
        # This clears the cache and fetches new data from motors
        comm_result = self.pos_reader.txRxPacket()
        
        if comm_result != COMM_SUCCESS:
            print(f"SyncRead Error: {self.dynamixel.packetHandler.getTxRxResult(comm_result)}")

        positions = {}
        for id in self.servo_ids:
            # 2. Check if data is available for this specific motor
            if self.pos_reader.isAvailable(id, self.dynamixel.ADDR_PRESENT_POSITION, self.dynamixel.LEN_PRESENT_POSITION):
                # 3. Get the data
                pos_ticks = self.pos_reader.getData(id, self.dynamixel.ADDR_PRESENT_POSITION, self.dynamixel.LEN_PRESENT_POSITION)
                
                # Handle 32-bit signed integer conversion (for negative positions)
                # getData returns unsigned, so we must convert manually if needed
                # (Though standard SDK often handles 2's complement depending on version, 
                #  it's safer to treat the raw ticks carefully or use the helper utility).
                # The Python SDK's getData usually returns the raw unsigned int.
                
                # Manual 2's complement for 32-bit if tick > 2,147,483,647
                if pos_ticks > 0x7FFFFFFF:
                    pos_ticks -= 4294967296

                if unit == "rad":
                    print(f"Motor ID {id} position in ticks: {pos_ticks}")
                    positions[id] = ticks_to_radians(pos_ticks) # You need to define/import this inverse function
                    print(f"Motor ID {id} position in ticks: {pos_ticks} rads: {positions[id]}")
                elif unit == "deg":
                    positions[id] = ticks_to_degrees(pos_ticks)
                else:
                    positions[id] = pos_ticks
            else:
                # If a motor didn't reply, we might want to return None or the last known value
                # print(f"No data for ID {id}")
                positions[id] = None 

        return positions

    def read_state_all(self):
        """
        Read present position [rad] and present velocity [rad/s] from every
        servo in one sync read. Returns {id: (position, velocity)}, with
        (None, None) for any servo that did not reply. Prints nothing, so it
        is safe to call inside a control loop.
        """
        self.state_reader.txRxPacket()

        states = {}
        for id in self.servo_ids:
            if not self.state_reader.isAvailable(id, self.dynamixel.ADDR_PRESENT_VELOCITY,
                                                 self.dynamixel.LEN_VEL_AND_POS_PRESENT):
                states[id] = (None, None)
                continue
            vel = self.state_reader.getData(id, self.dynamixel.ADDR_PRESENT_VELOCITY, 4)
            pos = self.state_reader.getData(id, self.dynamixel.ADDR_PRESENT_POSITION, 4)
            # getData returns unsigned values; both registers are signed 32-bit
            if vel > 0x7FFFFFFF:
                vel -= 4294967296
            if pos > 0x7FFFFFFF:
                pos -= 4294967296
            states[id] = (ticks_to_radians(pos), vel * VEL_UNIT_TO_RAD_PER_SEC)
        return states

    def _find_motors(self):
        """
        Moves each motor in the servo_ids list one by one
        so you can physically identify them.
        """
        # First, get the current position of all motors
        initial_positions = []
        for motor_id in self.servo_ids:
            # Assuming you have a function to read position
            pos = self.dynamixel.read_position(motor_id) 
            initial_positions.append(pos)
            print(f"Motor {motor_id} is at initial position {pos}")
        
        time.sleep(1)

        # Now, wiggle each motor
        for i, motor_id in enumerate(self.servo_ids):
            print(f"\nNOW WIGGLING MOTOR WITH ID: {motor_id}. Press Enter to continue...")
            input() # Pauses the script until you press Enter

            # Move it slightly
            self.set_goal_position_one(motor_id, initial_positions[i] + 50)
            time.sleep(0.5)
            # Move it back
            self.set_goal_position_one(motor_id, initial_positions[i])
            time.sleep(0.5)

def main():

    """config = Dynamixel.Config()
    config.baudrate = 57600
    config.device_name = "COM4"
    dynamixel = Dynamixel(config)"""

    robot = Robot(servo_ids=[0, 1, 2, 3, 4, 5])
    time.sleep(3)


    #robot._find_motors()

    print("Setting all servos to position 800")
    #robot.set_goal_position_one(1, 2000)

    """
    for i in range(0, 5):
        print(f"Rebooting {i+1}...")
        dynamixel.reboot(i+1)
    time.sleep(2)
    dynamixel.set_operating_mode(3, OperatingMode.POSITION)
    dynamixel._enable_torque(3)
    dynamixel.set_goal_position(3, 4095)
    """

    robot.dynamixel.disconnect()
    
if __name__ == "__main__":
    main()

