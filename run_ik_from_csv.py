import sys
from math import pi
import numpy as np
import pandas as pd
from TM_kinematics.RobotSerial import *


# 加入你的 cga_ik.py 路徑，請自行修改
sys.path.append(r"C:\Users\auror\Downloads\TM_kine_py")

from cga_ik import CGAIK_CONFIG, RobotConfig

def main():
    # 讀取原始 CSV，請自行調整路徑和檔名
    input_csv = r"C:\Users\auror\OneDrive\桌面\TM5-700 Data.csv"
    df = pd.read_csv(input_csv)

    degrees = True
    config_params = [1, 1, 1]  # 依需求調整

    joint_angles_list = []
    
    r2d = 180 / pi
    d2r = 1 / r2d
    mm2m = 10 ** (-3) # [mm] to [m]
    m2mm = 1 / mm2m
    
    
    alpha0 =       0; a0 =            0; d1 =  145.2 * mm2m; theta_offset1 = 0# frame {0} -> {1}
    alpha1 = -pi / 2; a1 =            0; d2 =             0; theta_offset2 = 0 - pi / 2 # frame {1} -> {2}
    alpha2 =       0; a2 = 329.0 * mm2m; d3 =             0; theta_offset3 = 0# frame {2} -> {3}
    alpha3 =       0; a3 = 311.5 * mm2m; d4 = -122.3 * mm2m; theta_offset4 = 0 - pi / 2# frame {3} -> {4}
    alpha4 = -pi / 2; a4 =            0; d5 =    106 * mm2m; theta_offset5 = 0# frame {4} -> {5}
    alpha5 = -pi / 2; a5 =            0; d6 = 113.15 * mm2m; theta_offset6 = 0 + pi# frame {5} -> {6}
    alpha6 =       0; a6 =            0

    # Adapt into the D-H parameters in this package
    dh_params = np.array([[d1, a1, alpha1, theta_offset1],  
                          [d2, a2, alpha2, theta_offset2],  
                          [d3, a3, alpha3, theta_offset3],  
                          [d4, a4, alpha4, theta_offset4],  
                          [d5, a5, alpha5, theta_offset5],  
                          [d6, a6, alpha6, theta_offset6]]) 
    
    robot = RobotSerial(dh_params, dh_type = "normal")
    
    
    
    for idx, row in df.iterrows():
    
        R6vec = [row['x']/1000, row['y']/1000, row['z']/1000, row['a']*r2d, row['b']*r2d, row['r']*r2d] # [m] [deg]
        #print(R6vec)
        # R6vec = [-176.09/1000, -547.24/1000, 243.85/1000,  134.38, -82.17,-57.62] # 簡單例子

        #result = CGAIK_CONFIG(R6vec, degrees, config_params)
        kud, klr, kfn, PPcd, PP4d, PP3d, PP2d, reachable, X0, X1, X2, X3, X4, X5, X6, joints_config = CGAIK_CONFIG(R6vec, degrees, config_params)
        # 判斷是否含有 unreachable 或 unsolvable 字串
        if any(isinstance(item, str) and ('unreachable' in item or 'unsolvable' in item) for item in joints_config):
            print(f"第{idx}筆資料無解")
            joint_angles_list.append([None]*6)
            continue

        # 解析前6個角度，只取數值，忽略 CGA 物件
        angles = []
        count = 0
        for item in joints_config:
            if count >= 6:
                break
            if hasattr(item, 'to_list'):
                vals = item.to_list()
                if isinstance(vals, (list, tuple)):
                    angles.extend(vals)
                    count += len(vals)
                else:
                    angles.append(vals)
                    count += 1
            elif isinstance(item, (float, int)):
                angles.append(item)
                count += 1
            else:
                continue

        angles = angles[:6]
        joint_angles_list.append(angles)
        print(f"第{idx}筆關節角度:", angles)
        
        
        theta = np.array(joints_config) * d2r # [deg] to [rad]
        #theta=[-93.47* d2r,43.87* d2r,94.45* d2r,-132.85* d2r,79.61* d2r,85.46* d2r]
        
        f = robot.forward(theta)
        print("end frame xyz [mm]:")
        print(f.t_3_1.reshape([3, ]) * m2mm)
        print("end frame euler_zyx [deg]:")
        print(f.euler_3 * r2d)
        robot.show(True,False)

    # 將關節角度存成 DataFrame
    joint_angles_df = pd.DataFrame(joint_angles_list, columns=[f'joint_{i+1}' for i in range(6)])

    # 合併原始資料與角度
    result_df = pd.concat([df, joint_angles_df], axis=1)

    # 用 utf-8-sig 編碼輸出，避免 Excel 亂碼
    output_csv = r"C:\Users\auror\OneDrive\桌面\TM5-700_JointAngles.csv"
    result_df.to_csv(output_csv, encoding='utf-8-sig', index=False)

    print(f"已完成輸出關節角度至：{output_csv}")
    
    

    
    

if __name__ == "__main__":
    main()
