#!/usr/bin/env python3
"""Q100 描述包静态测试：xacro 展开 / URDF 有效性 / STL 格式 / 装配完整性。"""
import shutil
import struct
import subprocess
import xml.etree.ElementTree as ET
from pathlib import Path

import pytest

PKG = Path(__file__).resolve().parents[1]
URDF = PKG / "urdf" / "quadruped.urdf.xacro"
MESH_DIR = PKG / "meshes"

LEGS = ("front_left", "front_right", "rear_left", "rear_right")
PARTS = ("hip", "thigh", "calf")


def run_xacro(*args):
    out = subprocess.run(["xacro", str(URDF), *args],
                         capture_output=True, text=True, check=True)
    return out.stdout


@pytest.fixture(scope="module")
def default_urdf():
    return run_xacro()


@pytest.fixture(scope="module")
def default_root(default_urdf):
    return ET.fromstring(default_urdf)


# ---------------------------------------------------------------- 装配

def test_robot_name(default_root):
    assert default_root.get("name") == "q100"


def test_12_revolute_joints(default_root):
    joints = [j for j in default_root.iter("joint") if j.get("type") == "revolute"]
    names = {j.get("name") for j in joints}
    expect = {f"{leg}_{part}_joint" for leg in LEGS for part in PARTS}
    assert names == expect, f"期望 12 个腿关节, 实际 {sorted(names)}"


def test_all_links_present(default_root):
    links = {l.get("name") for l in default_root.iter("link")}
    for need in ["base_link", "head_link", *(f"{l}_{p}_link"
                for l in LEGS for p in PARTS)]:
        assert need in links, f"缺少 link: {need}"


def test_position_command_interfaces(default_urdf):
    assert default_urdf.count('<command_interface name="position"/>') == 12


def test_gazebo_hardware_plugin(default_urdf):
    assert "gz_ros2_control/GazeboSimSystem" in default_urdf


def test_mock_hardware_variant():
    xml = run_xacro("sim_gazebo:=false")
    assert "<plugin>mock_components/GenericSystem</plugin>" in xml
    assert "<plugin>gz_ros2_control/GazeboSimSystem</plugin>" not in xml


# ---------------------------------------------------------------- 传感器

@pytest.mark.parametrize("token", ["gpu_lidar", "rgbd_camera", 'type="imu"'])
def test_sensors_present_by_default(default_urdf, token):
    assert token in default_urdf, f"缺少传感器: {token}"


def test_sensors_disabled_variant():
    xml = run_xacro("sensors:=false")
    assert "gpu_lidar" not in xml
    assert "rgbd_camera" not in xml
    assert 'type="imu"' not in xml
    # 腿和控制器不受影响
    assert xml.count('<command_interface name="position"/>') == 12


# ---------------------------------------------------------------- 关节限位

def test_joint_limits_sane(default_root):
    for j in default_root.iter("joint"):
        if j.get("type") != "revolute":
            continue
        lim = j.find("limit")
        assert float(lim.get("effort")) > 0
        assert float(lim.get("velocity")) > 0
        assert float(lim.get("lower")) < float(lim.get("upper"))
    hip = [j for j in default_root.iter("joint")
           if j.get("type") == "revolute"
           and j.get("name", "").endswith("_hip_joint")]
    for j in hip:
        lim = j.find("limit")
        # properties.xacro: hip_limit = 1.50 rad（≈86°，放宽后躺倒可侧向撑地）
        assert float(lim.get("upper")) == pytest.approx(1.50)
        assert float(lim.get("lower")) == pytest.approx(-1.50)


# ---------------------------------------------------------------- check_urdf

@pytest.mark.skipif(shutil.which("check_urdf") is None,
                    reason="liburdfdom-tools 未安装")
def test_check_urdf_accepts(default_urdf, tmp_path):
    """check_urdf 只接受文件路径，不能从 stdin 读（会报 Error document empty）。"""
    urdf_file = tmp_path / "q100.urdf"
    urdf_file.write_text(default_urdf, encoding="utf-8")
    out = subprocess.run(["check_urdf", str(urdf_file)],
                         capture_output=True, text=True)
    assert out.returncode == 0, out.stderr
    assert "root Link: base_link" in out.stdout


# ---------------------------------------------------------------- 网格

def test_meshes_exist():
    for name in ("body.stl", "head.stl", "thigh.stl", "calf.stl", "lidar.stl"):
        assert (MESH_DIR / name).is_file(), f"缺少网格 {name}"


@pytest.mark.parametrize("name", ["body.stl", "head.stl", "thigh.stl",
                                  "calf.stl", "lidar.stl"])
def test_stl_standard_binary_format(name):
    """标准二进制 STL: 84B 头 + n×50B（12 float32 + 2B 属性位）。
    非标准 48B 三角形会让 Assimp(Gazebo/RViz) 加载失败。"""
    data = (MESH_DIR / name).read_bytes()
    assert len(data) >= 84
    n = struct.unpack_from("<I", data, 80)[0]
    assert len(data) == 84 + n * 50, f"{name}: {len(data)} != 84 + {n}*50"


def test_every_mesh_reference_resolves(default_urdf):
    root = ET.fromstring(default_urdf)
    for mesh in root.iter("mesh"):
        fn = mesh.get("filename", "")
        assert fn.startswith("package://quadruped_description/meshes/")
        assert (MESH_DIR / Path(fn).name).is_file(), f"网格缺失: {fn}"
