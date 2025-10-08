# 啟動 Isaac Sim(Standalone 模式)
from omni.isaac.kit import SimulationApp
simulation_app = SimulationApp({"headless": False})
print("Simulation started")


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

# **確保渲染執行**
while simulation_app.is_running():
    world.step(render=True)
