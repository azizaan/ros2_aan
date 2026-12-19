"""Entry point wrapper untuk script aktif di folder scripts/.

Script dipertahankan di scripts/ agar generator root (buat_br_mec.py,
buat_misi_video.py) tetap kompatibel. Node dijalankan lewat `ros2 run
robot_bridge <nama>` yang memanggil fungsi di bawah ini.
"""
import runpy
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


def _run(filename):
    script = Path(get_package_share_directory("robot_bridge")) / "scripts" / filename
    runpy.run_path(str(script), run_name="__main__")


def sim_driver():
    _run("br_sim_driver.py")


def mission_mec():
    _run("br_mission_mec.py")


def pad():
    _run("br_pad.py")


def arm_teleop():
    _run("arm_teleop.py")


def tr_controller():
    _run("tr_controller.py")


def cam_view():
    _run("cam_view.py")


def usb_camera():
    _run("camera_node.py")
