import numpy as np


# Mecanum wheel kinematics
#
# The full robot model (wheel positions, roller orientations, chassis) is in
# final_project_handout.pdf, section "The robot".
#
class mecanum_kinematics:


    def __init__(self, wheel_radius=0.05, lx=0.10, ly=0.10, max_wheel_speed=12.0):

        # TODO Part 1: Complete the missing parts
        self.r=wheel_radius
        self.lx=lx
        self.ly=ly
        self.max_wheel_speed=max_wheel_speed


    # body twist (vx, vy, w) -> wheel angular speeds [rad/s], numpy array (fl, fr, rl, rr)
    def inverse_kinematics(self, vx, vy, w):
        theta=0
        
        # wheel positions relative to the robot center (x forward, y left)
        wheel_positions = [
            ( self.lx,  self.ly),  # FL
            ( self.lx, -self.ly),  # FR
            (-self.lx,  self.ly),  # RL
            (-self.lx, -self.ly),  # RR
        ]

        cos_theta = np.cos(theta)
        sin_theta = np.sin(theta)

        # matrix for each wheel, mapping body twist to wheel speed
        g_i = []
        for x_i, y_i in wheel_positions:
            wheel_matrix = np.array([
                [ cos_theta, sin_theta, -y_i],
                [-sin_theta, cos_theta,  x_i],
            ])
            g_i.append(wheel_matrix)

        g_fl, g_fr, g_rl, g_rr = g_i

        # wheel velocity calculation using the wheel matrices and body twist
        qdot = np.array([vx, vy, w])
        ω_fl = np.array([1, np.tan(-45 * np.pi / 180)]) @ g_fl @ qdot / self.r
        ω_fr = np.array([1, np.tan(45 * np.pi / 180)]) @ g_fr @ qdot / self.r
        ω_rl = np.array([1, np.tan(45 * np.pi / 180)]) @ g_rl @ qdot / self.r
        ω_rr = np.array([1, np.tan(-45 * np.pi / 180)]) @ g_rr @ qdot / self.r

        wheel_speeds = np.array([ω_fl, ω_fr, ω_rl, ω_rr])

        # saturate speeds (likely used elsewhere but added here for completeness)
        satured_wheel_speeds = self.saturate(wheel_speeds)

        return satured_wheel_speeds


    # Scale ALL the wheels by the same factor so that the fastest one respects
    # max_wheel_speed. Clipping each wheel on its own would change the ratios between
    # the wheels, and the robot would move in another direction than the one commanded.
    def saturate(self, wheel_speeds):
        wheel_speeds=np.asarray(wheel_speeds, dtype=float)
        peak=np.max(np.abs(wheel_speeds))
        if peak > self.max_wheel_speed:
            wheel_speeds=wheel_speeds * (self.max_wheel_speed / peak)
        return wheel_speeds


    # True when Part 1 is done: lx and ly are set and inverse_kinematics() returns 4 numbers
    def is_implemented(self):
        if self.lx is Ellipsis or self.ly is Ellipsis:
            return False
        out=self.inverse_kinematics(0.0, 0.0, 0.0)
        return out is not None and out is not Ellipsis and np.size(out) == 4


if __name__=="__main__":
    # self-test: the wheel speeds for a few body twists. Check them against the robot model
    # (handout), then drive with teleop_wheels.py: 'w' forward, 'a' strafe LEFT, 'q' turn CCW.
    kin=mecanum_kinematics()

    if not kin.is_implemented():
        print("TODO Part 1: complete mecanum_kinematics in kinematics.py (lx, ly, inverse_kinematics())")
    else:
        for name, twist in [("forward", (0.3, 0, 0)), ("strafe left", (0, 0.3, 0)),
                            ("turn CCW", (0, 0, 1.0)), ("combined", (0.2, -0.1, 0.5))]:
            wheels=kin.inverse_kinematics(*twist)
            print(f"{name:12s} twist (vx, vy, w) = {twist} -> wheels [fl, fr, rl, rr] (rad/s) = {np.round(wheels, 3)}")
