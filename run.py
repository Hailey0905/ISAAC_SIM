# 啟動 Isaac Sim(Standalone 模式)
from omni.isaac.kit import SimulationApp
simulation_app = SimulationApp({"headless": False})
print("Simulation started")

# 匯入必要模組
from omni.isaac.core import World
from omni.importer.urdf._urdf import acquire_urdf_interface, ImportConfig
from omni.isaac.core.articulations import Articulation
from omni.isaac.core.utils.stage import update_stage_async
from omni.isaac.core.utils.types import ArticulationAction
import omni.kit.commands
import omni.usd
import os
import asyncio
import numpy as np
import time
import pandas as pd

# 設定 ROS_PACKAGE_PATH，讓 Omniverse 解析 package://
os.environ["ROS_PACKAGE_PATH"] = r"C:\Users\auror\Downloads\tmr_ros2-humble (1)\tmr_ros2-humble\tm_description"
print(f"ROS_PACKAGE_PATH set to: {os.environ['ROS_PACKAGE_PATH']}")

# 創建世界
world = World()
world.scene.add_default_ground_plane()
world.reset()

# 設定 URDF 檔案的完整路徑
urdf_path = r"C:\Users\auror\Downloads\tmr_ros2-humble (1)\tmr_ros2-humble\tm_description\urdf\tm5-900.urdf"
urdf_dir = os.path.dirname(urdf_path)
urdf_filename = os.path.basename(urdf_path)

# 獲取 URDF 解析接口
urdf_interface = acquire_urdf_interface()

# 設定 ImportConfig (依據官方 Importer 設定 )
import_config = ImportConfig()
import_config.set_merge_fixed_joints(False)
import_config.set_replace_cylinders_with_capsules(False)
import_config.set_convex_decomp(False)
import_config.set_fix_base(True)
import_config.set_import_inertia_tensor(False)
import_config.set_distance_scale(1.0)
import_config.set_density(0.0)
import_config.set_default_drive_type(1)
import_config.set_default_drive_strength(1e7)
import_config.set_default_position_drive_damping(1e5)
import_config.set_self_collision(False)
import_config.set_up_vector(0, 0, 1)
import_config.set_make_default_prim(True)
import_config.set_parse_mimic(True)
import_config.set_create_physics_scene(True)
import_config.set_collision_from_visuals(False)

# 解析 URDF 並匯入
robot = urdf_interface.parse_urdf(urdf_dir, urdf_filename, import_config)
if robot:
    urdf_interface.import_robot(urdf_dir, urdf_filename, robot, import_config)
    print("URDF successfully imported.")
else:
    print("URDF import failed.")

# **等待物理模擬場景建立**
world.reset()
time.sleep(3)

# **初始化機器人關節**
robot_articulation = Articulation("/tm5_900")
world.scene.add(robot_articulation)
robot_articulation.initialize()
print("Robot articulation initialized.")

# **讀取 CSV 並解析時間間隔與關節角度**
csv_path = r"C:\Users\auror\OneDrive\桌面\test_fake1.csv"
import os
print(os.path.exists(csv_path))  # 是否為 True

df = pd.read_csv(csv_path, header=None)

time_intervals = df.iloc[1:, 0].astype(float).diff().fillna(0).tolist()  # 計算時間間隔
target_movements = df.iloc[1:, 1:].astype(float).values.tolist()        # 解析關節角度

print("Parsed target movements with time intervals:")
for i, (interval, movement) in enumerate(zip(time_intervals, target_movements)):
    print(f"Step {i+1}: Delay {interval:.2f}s, Joint Angles: {movement}")

# **控制機器人關節移動**
async def control_robot():
    for movement_index, (interval, target_positions) in enumerate(zip(time_intervals, target_movements)):
        print(f"Moving to position {movement_index + 1}...")

        # 創建 ArticulationAction 來設定關節角度
        action = ArticulationAction(
            joint_positions=np.array(target_positions),
            joint_velocities=np.zeros(len(target_positions)),  # 速度為 0，純位置控制
            joint_indices=np.arange(len(target_positions)),
        )

        # 套用動作到機器人
        robot_articulation.apply_action(action)

        # 確保更新場景
        await update_stage_async()
        print(f"Joint positions updated to: {target_positions}")

        # **依據 CSV 設定的時間間隔等待**
        #await asyncio.sleep(interval)
        await asyncio.sleep(0.001)

# **啟動機器人關節控制**
asyncio.ensure_future(control_robot())

# **確保渲染執行**
while simulation_app.is_running():
    world.step(render=True)
