from TM_kinematics.RobotSerial import *
import numpy as np
from math import pi
import time
from cga_ik import CGAIK_CONFIG, CGAIK_ALL, CGAIK_BEST, down, DHParamsandCGAOffsets
from cga_fk import CGAFK
from tmr_utils import TMRUtils

tmr = TMRUtils()

## Unit translform
r2d = 180 / pi
d2r = 1 / r2d
mm2m = 10 ** (-3) # [mm] to [m]
m2mm = 1 / mm2m

def solve_ik(target_pose_ik, degrees, config_params):
    alpha0, a0, d1, \
    alpha1, a1, d2, \
    alpha2, a2, d3, \
    alpha3, a3, d4, \
    alpha4, a4, d5, \
    alpha5, a5, d6, \
    cga_offset1, cga_offset2, cga_offset3, cga_offset4, cga_offset5, cga_offset6 = DHParamsandCGAOffsets()

    
    kud, klr, kfn, PPcd, PP4d, PP3d, PP2d, reachable, X0, X1, X2, X3, X4, X5, X6, joints_config = CGAIK_CONFIG(target_pose_ik, degrees, config_params)
    # print(f"\nRobot configuration = [{kud}, {klr}, {kfn}]")
    # print(f"\nPoint pair distances = [{PPcd}, {PP4d}, {PP3d}, {PP2d}]")
    # print(f"\nReachable or not: {reachable}")
    # print(f"\nFrame origins [m] (IK):\nX0 = {down(X0)},\nX1 = {down(X1)},\nX2 = {down(X2)},\nX3 = {down(X3)},\nX4 = {down(X4)},\nX5 = {down(X5)},\nX6 = {down(X6)},")
    print(f"\njoints_config [deg] = {joints_config}")



    # joints_all, sol_num = CGAIK_ALL(target_pose_ik, degrees)
    # for i in range(len(joints_all)):
    #     print(f"\njoints[{i}] [deg] = {joints_all[i]}")
    # print(f"\nnumber of solutions = {sol_num}")


    # # joints_previous = np.array([0, 0, 0, 0, 0, 0]) # zero-configuration
    # joints_previous = np.array([0, 0, 90, 0, 90, -90]) # IK starting pose
    # joints_best, sol_num = CGAIK_BEST(target_pose_ik, joints_previous, degrees)
    # print(f"\njoints_best [deg] = {joints_best}")
    # print(f"\nnumber of solutions = {sol_num}")


    '''
    Verify IK by FK
    '''
    orgi, resulting_pose_fk = CGAFK(joints_config, degrees)
    # print(f"\nFrame origins [m] (FK):\norg0 = {down(orgi[0])},\norg1 = {down(orgi[1])},\norg2 = {down(orgi[2])},\norg3 = {down(orgi[3])},\norg4 = {down(orgi[4])},\norg5 = {down(orgi[5])},\norg6 = {down(orgi[6])},")
    print(f"\nresulting_pose_fk [m, deg] = {resulting_pose_fk}")
    print(f"\ntarget_pose_ik [m, deg] = {target_pose_ik}")
    
    # Relative pose error between FK and IK
    r6_pose_error = tmr.R6Poses2RelativeR6pose(target_pose_ik, resulting_pose_fk)
    pos_so3_error = tmr.R6Pose2pso3(r6_pose_error)
    print(f"\nRelative pose error [m, rad]: {r6_pose_error}")
    
    return joints_config



def main():
    np.set_printoptions(precision=3, suppress=True)
    # Define Craig version of D-H parameters
    # Reference robot: TM5-700, unit: [mm]
    # alpha{i-1}, a_{i-1}, d{i}, theta_offset{i}
    alpha0 =       0; a0 =            0; d1 =  145.2 * mm2m; theta_offset1 = 0
    alpha1 = -pi / 2; a1 =            0; d2 =             0; theta_offset2 = 0 - pi / 2 
    alpha2 =       0; a2 = 329.0 * mm2m; d3 =             0; theta_offset3 = 0
    alpha3 =       0; a3 = 311.5 * mm2m; d4 = -122.3 * mm2m; theta_offset4 = 0 - pi / 2 
    alpha4 = -pi / 2; a4 =            0; d5 =    106 * mm2m; theta_offset5 = 0
    alpha5 = -pi / 2; a5 =            0; d6 = 113.15 * mm2m; theta_offset6 = 0 + pi
    alpha6 =       0; a6 =            0

    # Adapt into the D-H parameters in this package
    dh_params = np.array([[d1, a1, alpha1, theta_offset1],  
                          [d2, a2, alpha2, theta_offset2],  
                          [d3, a3, alpha3, theta_offset3],  
                          [d4, a4, alpha4, theta_offset4],  
                          [d5, a5, alpha5, theta_offset5],  
                          [d6, a6, alpha6, theta_offset6]]) 
    
    robot = RobotSerial(dh_params, dh_type = "normal")
    
    
    # =====================================
    # Inverse kinematics
    # =====================================
    target_pose_ik = [a3 + d5, d4, d1 + a2 - d6, 180.0, 45.0, 180.0] # [x, y, z, Rx, Ry, Rz] [m, deg]
    pose_dev = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -90.0]) # [m, deg]
    target_pose_ik = tmr.TransformR6Pose(np.array(target_pose_ik), pose_dev).tolist() # [m, deg]
    
    print(f"\ntarget_pose_ik [m, deg]: {target_pose_ik}")
    
    config_params = [1, 1, 1]
    degrees = True
    
    joints_config = solve_ik(target_pose_ik, degrees, config_params)
    theta = np.array(joints_config) * d2r # [deg] to [rad]

    # =====================================
    # Forward kinematics
    # =====================================
    f = robot.forward(theta)

    print("\n-------forward-------")
    print("end frame t_4_4 [m]:")
    print(f.t_4_4)
    print("end frame xyz [mm]:")
    print(f.t_3_1.reshape([3, ]) * m2mm)
    print("end frame euler_zyx [deg]:")
    print(f.euler_3 * r2d)
    print("end frame rotational matrix:")
    print(f.r_3_3)
    print("end frame quaternion:")
    print(f.q_4)
    print("end frame angle-axis:")
    print(f.r_3)

    robot.show(True,False)
    # robot.show(True,True)
    
    
    
    
    
    
    # # =====================================
    # # Inverse kinematics
    # # =====================================
    # target_pose_ik = [a3 + d5, d4, d1 + a2 - d6, 180.0, 45.0, 180.0] # [x, y, z, Rx, Ry, Rz] [m, deg]
    # pose_dev = np.array([0.0, 0.0, 0.0, 0.0, 0.0, -90.0]) # [m, deg]
    # target_pose_ik = tmr.TransformR6Pose(np.array(target_pose_ik), pose_dev).tolist() # [m, deg]
    # print(f"\ntarget_pose_ik [m, deg]: {target_pose_ik}")
    
    # config_params = [1, 1, 1]
    # degrees = True
    
    
    # print("Running real-time IK loop at 5 Hz...")
    # t_start = time.time()
    # try:
    #     while True:
    #         t_now = time.time() - t_start
    #         target_pose_ik = [a3 + d5, d4, d1 + a2 - d6, 180.0, 45.0, 180.0] # [x, y, z, Rx, Ry, Rz] [m, deg]
            
    #         pose_dev = np.array([0.05 * np.sin(2 * pi * 0.1 * t_now),
    #                              0.02 * np.cos(2 * pi * 0.2 * t_now),
    #                              0.03 * np.sin(2 * pi * 0.15 * t_now),
    #                              0.0,
    #                              0.0,
    #                              -90.0])  # [m, deg]
    #         # pose_dev = np.zeros(6)  # [m, deg]
            
    #         target_pose_ik = tmr.TransformR6Pose(np.array(target_pose_ik), pose_dev).tolist()
    #         print(f"\ntarget_pose_ik [m, deg]: {target_pose_ik}")

    #         joints_config = solve_ik(target_pose_ik, degrees, config_params)
    #         theta = np.array(joints_config) * d2r

    #         f = robot.forward(theta)

    #         print("end frame xyz [mm]:", f.t_3_1.reshape([3, ]) * m2mm)
    #         print("end frame euler_zyx [deg]:", f.euler_3 * r2d)

    #         robot.show(True, False)

            
    #         # Real-time matplotlib update
    #         plt.pause(0.001)  # small pause to update the plot

    #         time.sleep(0.2)  # maintain 5 Hz loop

    # except KeyboardInterrupt:
    #     print("Real-time IK loop stopped.")
    
    


if __name__ == "__main__":
    main()
