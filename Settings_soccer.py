import math

# ==========================================
# BASE CLASS
# ==========================================
class RobotP3DX:
    def __init__(self, sim, robot_name):
        self.sim = sim
        self.name = robot_name
        
        # Dapatkan handle untuk base robot dan motor
        self.base_handle = self.sim.getObject(f'/{self.name}')
        self.left_motor = self.sim.getObject(f'/{self.name}/leftMotor')
        self.right_motor = self.sim.getObject(f'/{self.name}/rightMotor')

    def get_position(self):
        return self.sim.getObjectPosition(self.base_handle, self.sim.handle_world)

    def get_yaw(self):
        orientation = self.sim.getObjectOrientation(self.base_handle, self.sim.handle_world)
        return orientation[2]  # Rotasi Z-axis

    def set_velocities(self, v_left, v_right):
        self.sim.setJointTargetVelocity(self.left_motor, v_left)
        self.sim.setJointTargetVelocity(self.right_motor, v_right)

    def step(self):
        pass


# ==========================================
# NAVIGATION MIXIN (Logika Pergerakan)
# ==========================================
class NavigationMixin:
    def navigate_to_point(self, target_pos, stop_distance=0.2, speed_factor=1.0):
        pos = self.get_position()
        yaw = self.get_yaw()
        
        # Hitung jarak dan arah ke target
        dx = target_pos[0] - pos[0]
        dy = target_pos[1] - pos[1]
        distance = math.hypot(dx, dy)

        if distance < stop_distance:
            return 0.0, 0.0, True

        target_angle = math.atan2(dy, dx)
        angle_error = target_angle - yaw
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))

        base_speed = 3.0 * speed_factor
        turn_factor = 4.0

        if abs(angle_error) > math.pi / 4:
            base_speed *= 0.3
        elif abs(angle_error) > math.pi / 8:
            base_speed *= 0.6

        v_left = base_speed - (turn_factor * angle_error)
        v_right = base_speed + (turn_factor * angle_error)
        
        max_speed = 8.0
        v_left = max(min(v_left, max_speed), -max_speed)
        v_right = max(min(v_right, max_speed), -max_speed)
        
        return v_left, v_right, False

    def turn_to_point(self, target_pos, angle_tolerance=0.1):
        pos = self.get_position()
        yaw = self.get_yaw()
        
        dx = target_pos[0] - pos[0]
        dy = target_pos[1] - pos[1]
        
        target_angle = math.atan2(dy, dx)
        angle_error = target_angle - yaw
        angle_error = math.atan2(math.sin(angle_error), math.cos(angle_error))
        
        if abs(angle_error) < angle_tolerance:
            return 0.0, 0.0, True
            
        turn_speed = 3.5
        v_left = -turn_speed * angle_error
        v_right = turn_speed * angle_error
        
        return v_left, v_right, False



# ROLE 1: GOALKEEPER 
class GoalkeeperRobot(RobotP3DX, NavigationMixin):
    def __init__(self, sim, robot_name, goal_name, ball_name):
        super().__init__(sim, robot_name)
        self.goal_handle = self.sim.getObject(f'/{goal_name}')
        self.ball_handle = self.sim.getObject(f'/{ball_name}')
        
        # --- PARAMETER BATASAN AREA KIPER ---
        self.patrol_range = 1.2        
        self.defense_distance = 0.8    
        self.max_forward = 1.6        
        self.min_distance = 0.3        
        
    def step(self):
        goal_pos = self.sim.getObjectPosition(self.goal_handle, self.sim.handle_world)
        ball_pos = self.sim.getObjectPosition(self.ball_handle, self.sim.handle_world)
        
        ball_to_goal_distance = math.hypot(ball_pos[0] - goal_pos[0], ball_pos[1] - goal_pos[1])
        
        batas_y = max(min(ball_pos[1], goal_pos[1] + self.patrol_range), goal_pos[1] - self.patrol_range)
        
        if ball_to_goal_distance < 2.5:

            target_x = max(ball_pos[0], goal_pos[0] - self.max_forward)

            target_x = min(target_x, goal_pos[0] - self.min_distance)
            
            v_left, v_right, _ = self.navigate_to_point([target_x, batas_y], stop_distance=0.2, speed_factor=1.5)
        else:
            target_x = goal_pos[0] - self.defense_distance
            
            v_left, v_right, _ = self.navigate_to_point([target_x, batas_y], stop_distance=0.15)
        
        self.set_velocities(v_left, v_right)


# ROLE 2: KICKER 
class KickerRobot(RobotP3DX, NavigationMixin):
    def __init__(self, sim, robot_name, ball_name, target_goal_name):
        super().__init__(sim, robot_name)
        self.ball_handle = self.sim.getObject(f'/{ball_name}')
        self.goal_handle = self.sim.getObject(f'/{target_goal_name}')
        self.state = "APPROACH_BALL"
        self.kick_executed = False
        self.kick_time = 0.0
        self.home_pos = [0.0, -2.5] 
        
    def step(self):
        ball_pos = self.sim.getObjectPosition(self.ball_handle, self.sim.handle_world)
        goal_pos = self.sim.getObjectPosition(self.goal_handle, self.sim.handle_world)
        robot_pos = self.get_position()
        
        if self.state == "APPROACH_BALL":
            dx = ball_pos[0] - goal_pos[0]
            dy = ball_pos[1] - goal_pos[1]
            distance = math.hypot(dx, dy)
            
            if distance > 0.1:
                approach_x = ball_pos[0] + (dx / distance) * 0.8
                approach_y = ball_pos[1] + (dy / distance) * 0.8
                
                v_left, v_right, reached = self.navigate_to_point([approach_x, approach_y], stop_distance=0.25)
                self.set_velocities(v_left, v_right)
                
                if reached:
                    self.state = "ALIGN"
            else:
                self.state = "ALIGN"
                
        elif self.state == "ALIGN":
            v_left, v_right, aligned = self.turn_to_point(goal_pos, angle_tolerance=0.15)
            self.set_velocities(v_left, v_right)
            if aligned:
                self.state = "KICK"
                
        elif self.state == "KICK":
            distance_to_ball = math.hypot(robot_pos[0] - ball_pos[0], robot_pos[1] - ball_pos[1])
            
            if not self.kick_executed:
                if distance_to_ball < 0.6:
                    self.kick_executed = True
                    self.kick_time = self.sim.getSimulationTime()
                else:
                    v_left, v_right, _ = self.navigate_to_point(ball_pos, stop_distance=0.0)
                    self.set_velocities(v_left, v_right)
            else:
                elapsed = self.sim.getSimulationTime() - self.kick_time
                if elapsed < 0.8:
                    v_left, v_right, _ = self.navigate_to_point(goal_pos, stop_distance=0.0, speed_factor=4.0)
                    v_left = min(v_left * 2.5, 20.0)
                    v_right = min(v_right * 2.5, 20.0)
                    self.set_velocities(v_left, v_right)
                else:
                    self.set_velocities(0, 0)
                    if distance_to_ball > 1.2 or elapsed > 2.0:
                        self.state = "WAITING_RESET"
                        
        elif self.state == "WAITING_RESET":
            self.set_velocities(0, 0)


        elif self.state == "RETURN_HOME":
            v_left, v_right, reached = self.navigate_to_point(self.home_pos, stop_distance=0.4, speed_factor=1.2)
            self.set_velocities(v_left, v_right)
            if reached:
                self.state = "READY_TO_STRIKE" 
                
        elif self.state == "READY_TO_STRIKE":
            self.set_velocities(0, 0)


# ROLE 3: Ball boy
class ParticipantRobot(RobotP3DX, NavigationMixin):
    def __init__(self, sim, robot_name, ball_name):
        super().__init__(sim, robot_name)
        self.ball_handle = self.sim.getObject(f'/{ball_name}')
        self.mode = "CHASE" 
        

        self.safe_zone = [-2.0, 2.0] 

        self.last_check_time = 0.0
        self.last_pos = [0.0, 0.0]
        self.is_stuck = False
        self.unstuck_start_time = 0.0
        
    def step(self):
        current_time = self.sim.getSimulationTime()
        robot_pos = self.get_position()

        # LOGIKA 1: DIAM MEMATUNG (WAIT)
        if self.mode == "WAIT":
            self.set_velocities(0, 0)
            self.last_check_time = current_time
            self.last_pos = robot_pos
            self.is_stuck = False 
            return


        if self.mode == "RETREAT":
            v_left, v_right, reached = self.navigate_to_point(self.safe_zone, stop_distance=0.4, speed_factor=1.2)
            self.set_velocities(v_left, v_right)

            if reached:
                self.mode = "WAIT"
                
            self.last_check_time = current_time
            self.last_pos = robot_pos
            self.is_stuck = False
            return

        ball_pos = self.sim.getObjectPosition(self.ball_handle, self.sim.handle_world)

        if not self.is_stuck and (current_time - self.last_check_time > 1.5):
            dist_moved = math.hypot(robot_pos[0] - self.last_pos[0], robot_pos[1] - self.last_pos[1])
            if dist_moved < 0.1 and current_time > 2.0: 
                self.is_stuck = True
                self.unstuck_start_time = current_time
            self.last_pos = robot_pos
            self.last_check_time = current_time

        if self.is_stuck:
            if current_time - self.unstuck_start_time < 2.0:
                self.set_velocities(-5.0, -1.5) 
            else:
                self.is_stuck = False
                self.last_check_time = current_time
                self.last_pos = robot_pos
        else:
            v_left, v_right, _ = self.navigate_to_point(ball_pos, stop_distance=0.0, speed_factor=0.6)
            self.set_velocities(v_left, v_right)