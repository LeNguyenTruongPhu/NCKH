"""Spawn N gates aligned along NED north (gz +Y) with random east offsets.

gz dùng ENU, PX4 dùng NED:
  gz_x (east)  <-> NED east
  gz_y (north) <-> NED north
  gz_z (up)    <-> NED -down

Gates được sinh deterministic bằng seed -> mpc_node dùng cùng seed sẽ ra
cùng vị trí, không cần truyền qua topic.
"""

from __future__ import annotations

import os
import random
import subprocess

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory


def merge_stacked_waypoints(gates, n_threshold: float = 2.0, e_threshold: float = 1.5):
    """Bỏ bớt waypoint trong cặp stacked (drone chỉ navigate 1 hole của structure đôi).

    2 gate liền kề có Δnorth < n_threshold và Δeast < e_threshold được coi là
    cặp stacked -> giữ lại gate đầu tiên cho MPC navigate, bỏ gate thứ 2.
    Spawner vẫn dùng FULL list (cả 2 gate) để render structure 2 hole.
    """
    if not gates:
        return gates
    result = [gates[0]]
    for g in gates[1:]:
        last = result[-1]
        if abs(g[0] - last[0]) < n_threshold and abs(g[1] - last[1]) < e_threshold:
            continue  # drop, MPC dùng gate trước làm nav target cho cả structure đôi
        result.append(g)
    return result


def load_gate_positions_yaml(yaml_path: str):
    """Load gate positions từ file YAML do user tự định nghĩa.

    Format YAML:
        gates:
          - {north: 10.0, east: 0.0, up: 2.0}
          - [25.0, 3.0, 2.5]   # cũng chấp nhận list 3 phần tử

    Trả về list (north, east, up) đã sort theo north để visit order ổn định.
    Trả về None nếu file không tồn tại hoặc đọc lỗi.
    """
    if not yaml_path or not os.path.isfile(yaml_path):
        return None
    try:
        import yaml
    except ImportError:
        return None
    try:
        with open(yaml_path, 'r') as f:
            data = yaml.safe_load(f)
    except Exception:
        return None
    raw = data.get('gates', []) if isinstance(data, dict) else []
    gates = []
    for g in raw:
        if isinstance(g, dict):
            gates.append((float(g['north']), float(g['east']), float(g['up'])))
        elif isinstance(g, (list, tuple)) and len(g) >= 3:
            gates.append((float(g[0]), float(g[1]), float(g[2])))
    # KHÔNG sort theo north -> giữ thứ tự YAML (cần cho duplicate/loop pattern).
    return gates if gates else None


def make_gate_positions_ned(num_gates: int, north_min: float, north_max: float,
                             east_max: float, height_min: float, height_max: float,
                             seed: int, min_gap: float = 2.5):
    """Sinh N gate ngẫu nhiên trong vùng 3D (sorted theo north để visit order ổn định).

    north  ~ Uniform(north_min, north_max)  rồi sort ascending
    east   ~ Uniform(-east_max, east_max)
    up     ~ Uniform(height_min, height_max)

    min_gap đảm bảo 2 gate liền nhau cách nhau >= min_gap (tránh va vào nhau và
    để drone có thời gian xoay sau khi qua gate trước).
    """
    rng = random.Random(seed)

    # Rejection sampling: sinh north sorted, lặp đến khi thoả gap.
    norths = []
    attempts = 0
    while len(norths) < num_gates and attempts < 5000:
        attempts += 1
        cand = rng.uniform(north_min, north_max)
        if all(abs(cand - n) >= min_gap for n in norths):
            norths.append(cand)
    norths.sort()
    if len(norths) < num_gates:
        # Fallback: chia đều khi không sample đủ
        step = (north_max - north_min) / max(num_gates, 1)
        norths = [north_min + (i + 0.5) * step for i in range(num_gates)]

    return [
        (n,
         rng.uniform(-east_max, east_max),
         rng.uniform(height_min, height_max))
        for n in norths
    ]


class GateSpawner(Node):
    def __init__(self) -> None:
        super().__init__('gate_spawner')

        self.declare_parameter('world_name', 'default')
        self.declare_parameter('entity_prefix', 'gate')
        self.declare_parameter('force_gz_version', '')
        # Nếu gates_yaml được set -> dùng vị trí cố định từ YAML, bỏ qua random params.
        self.declare_parameter('gates_yaml', '')
        self.declare_parameter('num_gates', 20)
        self.declare_parameter('north_min', 8.0)       # vùng north chứa gate (m)
        self.declare_parameter('north_max', 320.0)
        self.declare_parameter('east_max', 5.0)        # offset trái/phải tối đa (m)
        self.declare_parameter('height_min', 1.8)      # độ cao gate min (m)
        self.declare_parameter('height_max', 3.5)      # độ cao gate max (m)
        self.declare_parameter('min_gap', 14.0)        # khoảng cách north tối thiểu giữa 2 gate
        self.declare_parameter('seed', 42)

        world_name = str(self.get_parameter('world_name').value)
        prefix = str(self.get_parameter('entity_prefix').value)
        force_version = str(self.get_parameter('force_gz_version').value)
        num_gates = int(self.get_parameter('num_gates').value)
        north_min = float(self.get_parameter('north_min').value)
        north_max = float(self.get_parameter('north_max').value)
        east_max = float(self.get_parameter('east_max').value)
        height_min = float(self.get_parameter('height_min').value)
        height_max = float(self.get_parameter('height_max').value)
        min_gap = float(self.get_parameter('min_gap').value)
        seed = int(self.get_parameter('seed').value)
        gates_yaml = str(self.get_parameter('gates_yaml').value)

        # Ưu tiên YAML manual, fallback về random
        gates_ned = load_gate_positions_yaml(gates_yaml) if gates_yaml else None
        if gates_ned:
            self.get_logger().info(
                f"Loaded {len(gates_ned)} gates từ YAML: {gates_yaml}"
            )
        else:
            if gates_yaml:
                self.get_logger().warn(
                    f"YAML không đọc được ({gates_yaml}), fallback sang random."
                )
            gates_ned = make_gate_positions_ned(
                num_gates, north_min, north_max, east_max,
                height_min, height_max, seed, min_gap=min_gap,
            )
        self.get_logger().info(
            f"Spawning {len(gates_ned)} gates (NED north, east, up): {gates_ned}"
        )

        pkg_share = get_package_share_directory('mpc_drone')
        gate_model_path = os.path.join(pkg_share, 'models', 'gate', 'model.sdf')
        tls_texture = os.path.join(
            pkg_share, 'models', 'gate', 'materials', 'textures', 'tls.png'
        )
        # Substitute __TLS_TEXTURE__ trong model.sdf -> tạo file tạm cho mỗi spawn
        try:
            with open(gate_model_path, 'r') as f:
                sdf_template = f.read()
        except OSError:
            sdf_template = None
        if sdf_template and os.path.exists(tls_texture):
            tmp_sdf = '/tmp/gate_with_tls.sdf'
            with open(tmp_sdf, 'w') as f:
                f.write(sdf_template.replace('__TLS_TEXTURE__', tls_texture))
            spawn_path = tmp_sdf
        else:
            self.get_logger().warn(
                "Không tạo được TLS overlay; spawn gate không có chữ TLS."
            )
            spawn_path = gate_model_path

        # Group: gate liền kề có (Δnorth < 2m, Δeast < 1.5m) -> structure stacked
        groups = self._group_stacked_gates(gates_ned, n_threshold=2.0, e_threshold=1.5)
        gate_idx = 0
        for group in groups:
            # Lấy unique heights (drone có thể visit cùng hole nhiều lần)
            unique_ups = sorted(set(round(g[2], 2) for g in group))
            if len(group) >= 2 and len(unique_ups) == 2:
                # Double gate: 2 hole stacked, drone có thể visit nhiều lần (loop)
                low_up, high_up = unique_ups
                e_avg = sum(g[1] for g in group) / len(group)
                n_avg = sum(g[0] for g in group) / len(group)
                tmp_dbl = f'/tmp/gate_double_{gate_idx}.sdf'
                with open(tmp_dbl, 'w') as f:
                    f.write(self._build_double_gate_sdf(
                        low_up, high_up,
                        tls_texture if os.path.exists(tls_texture) else None,
                    ))
                self._spawn_one(
                    world_name, force_version, tmp_dbl,
                    name=f"{prefix}_{gate_idx}_dbl",
                    gz_x=e_avg, gz_y=n_avg, gz_z=0.0,
                )
                self.get_logger().info(
                    f"Spawned DOUBLE gate at (north={n_avg:.1f}, east={e_avg:.1f}) "
                    f"holes z=[{low_up}, {high_up}], drone visit {len(group)} lần"
                )
                gate_idx += len(group)
                continue
            # Single hoặc các trường hợp khác -> spawn gate đơn (mỗi gate có chân riêng theo up)
            for north, east, up in group:
                tmp_single = f'/tmp/gate_single_{gate_idx}.sdf'
                with open(tmp_single, 'w') as f:
                    f.write(self._build_single_gate_sdf(
                        up, tls_texture if os.path.exists(tls_texture) else None,
                    ))
                self._spawn_one(
                    world_name, force_version, tmp_single,
                    name=f"{prefix}_{gate_idx}",
                    gz_x=east, gz_y=north, gz_z=up,
                )
                gate_idx += 1

    def _spawn_one(self, world_name, force_version, model_path,
                   name, gz_x, gz_y, gz_z):
        # Gate model.sdf đã thiết kế khung trong mặt phẳng X-Z, lỗ hướng
        # trục Y. Drone bay dọc gz +Y nên không cần xoay thêm.
        req = (
            f'sdf_filename: "{model_path}", name: "{name}", '
            f'pose: {{ position: {{ x: {gz_x} y: {gz_y} z: {gz_z} }} }}'
        )
        cmd = ['gz', 'service']
        if force_version:
            cmd += ['--force-version', force_version]
        cmd += [
            '-s', f'/world/{world_name}/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '5000',
            '--req', req,
        ]
        try:
            res = subprocess.run(cmd, capture_output=True, text=True, check=False)
        except FileNotFoundError:
            self.get_logger().error("Cannot find 'gz' in PATH. Is Gazebo installed?")
            return
        if res.returncode == 0:
            self.get_logger().info(
                f"Spawned {name} at gz=({gz_x:.2f},{gz_y:.2f},{gz_z:.2f})"
            )
        else:
            self.get_logger().warn(
                f"Spawn {name} failed (rc={res.returncode}): "
                f"{(res.stderr or '').strip()}"
            )

    @staticmethod
    def _group_stacked_gates(gates, n_threshold=2.0, e_threshold=1.5):
        """Group consecutive gates close in (north, east) into stacks.

        Trả về list of groups; mỗi group là list các gate (n,e,u). Group có
        >=2 phần tử coi là 'stacked' và sẽ spawn double_gate model."""
        groups = []
        if not gates:
            return groups
        current = [gates[0]]
        for g in gates[1:]:
            last = current[-1]
            if abs(g[0] - last[0]) < n_threshold and abs(g[1] - last[1]) < e_threshold:
                current.append(g)
            else:
                groups.append(current)
                current = [g]
        groups.append(current)
        return groups

    @staticmethod
    def _build_single_gate_sdf(up, tls_texture):
        """SDF cho gate đơn + 2 chân + đế bê tông xuống đất.

        Spawn tại gz_z = up. Local frame: gate center, bars tại z=±1.1.
        Chân từ z=-1.1 (đáy bar) xuống z=-up (mặt đất world).
        """
        leg_length = max(up - 1.1, 0.05)
        leg_center = -1.1 - leg_length / 2.0   # local
        base_z = -up + 0.075                    # local, ngay trên ground

        amb = "0.08 0.10 0.55 1"
        dif = "0.12 0.20 0.78 1"
        leg_amb = "0.30 0.30 0.32 1"
        leg_dif = "0.45 0.45 0.48 1"
        base_amb = "0.40 0.40 0.40 1"
        base_dif = "0.55 0.55 0.55 1"

        def tls_plate(name, z, y, yaw):
            if not tls_texture:
                return ""
            return f'''
      <visual name="{name}">
        <pose>0 {y} {z:.3f} 0 0 {yaw}</pose>
        <geometry><box><size>1.0 0.005 0.16</size></box></geometry>
        <material>
          <pbr><metal><albedo_map>{tls_texture}</albedo_map></metal></pbr>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
        </material>
      </visual>'''

        plates = (
            tls_plate("top_tls_f",  1.1,  0.105, 0.0) +
            tls_plate("top_tls_b",  1.1, -0.105, 3.14159) +
            tls_plate("bot_tls_f", -1.1,  0.105, 0.0) +
            tls_plate("bot_tls_b", -1.1, -0.105, 3.14159)
        )

        legs = ""
        if leg_length > 0.1:
            for label, x in [("l", -1.1), ("r", 1.1)]:
                legs += f'''
      <visual name="leg_{label}">
        <pose>{x} 0 {leg_center:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.08</radius><length>{leg_length:.3f}</length></cylinder></geometry>
        <material><ambient>{leg_amb}</ambient><diffuse>{leg_dif}</diffuse></material>
      </visual>
      <visual name="base_{label}">
        <pose>{x} 0 {base_z:.3f} 0 0 0</pose>
        <geometry><box><size>0.5 0.5 0.15</size></box></geometry>
        <material><ambient>{base_amb}</ambient><diffuse>{base_dif}</diffuse></material>
      </visual>'''

        return f'''<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="gate">
    <static>true</static>
    <link name="gate_link">
      <visual name="top">
        <pose>0 0 1.1 0 0 0</pose>
        <geometry><box><size>2.4 0.2 0.2</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>
      <visual name="bottom">
        <pose>0 0 -1.1 0 0 0</pose>
        <geometry><box><size>2.4 0.2 0.2</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>
      <visual name="x_neg">
        <pose>-1.1 0 0 0 0 0</pose>
        <geometry><box><size>0.2 0.2 2.4</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>
      <visual name="x_pos">
        <pose>1.1 0 0 0 0 0</pose>
        <geometry><box><size>0.2 0.2 2.4</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>{plates}{legs}
    </link>
  </model>
</sdf>'''

    @staticmethod
    def _build_double_gate_sdf(low_up, high_up, tls_texture):
        """SDF cho gate đôi: 3 thanh ngang (đáy/giữa/đỉnh) + 2 cột đứng.

        Hai hole stacked (chia sẻ middle bar). Mỗi hole 2.0×2.0m.
        low_up : tâm hole dưới (m, world z)
        high_up: tâm hole trên (m, world z)
        Để 2 hole touching: (high_up - low_up) ~ 2.0
        """
        bottom_z = low_up - 1.0
        middle_z = (low_up + high_up) / 2.0
        top_z = high_up + 1.0
        side_h = top_z - bottom_z
        side_z = (bottom_z + top_z) / 2.0

        amb = "0.08 0.10 0.55 1"
        dif = "0.12 0.20 0.78 1"

        def tls_plate(name, z, y, yaw):
            if not tls_texture:
                return ""
            return f'''
      <visual name="{name}">
        <pose>0 {y} {z:.3f} 0 0 {yaw}</pose>
        <geometry><box><size>1.0 0.005 0.16</size></box></geometry>
        <material>
          <pbr><metal><albedo_map>{tls_texture}</albedo_map></metal></pbr>
          <ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse>
        </material>
      </visual>'''

        plates = ""
        for label, z in [("top", top_z), ("mid", middle_z), ("bot", bottom_z)]:
            plates += tls_plate(f"{label}_tls_f", z,  0.105, 0.0)
            plates += tls_plate(f"{label}_tls_b", z, -0.105, 3.14159)

        return f'''<?xml version="1.0" ?>
<sdf version="1.8">
  <model name="gate_double">
    <static>true</static>
    <link name="gate_link">
      <visual name="bar_bottom">
        <pose>0 0 {bottom_z:.3f} 0 0 0</pose>
        <geometry><box><size>2.4 0.2 0.2</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>
      <visual name="bar_middle">
        <pose>0 0 {middle_z:.3f} 0 0 0</pose>
        <geometry><box><size>2.4 0.2 0.2</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>
      <visual name="bar_top">
        <pose>0 0 {top_z:.3f} 0 0 0</pose>
        <geometry><box><size>2.4 0.2 0.2</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>
      <visual name="side_l">
        <pose>-1.1 0 {side_z:.3f} 0 0 0</pose>
        <geometry><box><size>0.2 0.2 {side_h:.3f}</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>
      <visual name="side_r">
        <pose>1.1 0 {side_z:.3f} 0 0 0</pose>
        <geometry><box><size>0.2 0.2 {side_h:.3f}</size></box></geometry>
        <material><ambient>{amb}</ambient><diffuse>{dif}</diffuse></material>
      </visual>
      <!-- Chân + đế xuống đất (spawn z=0 -> local = world) -->
      <visual name="leg_l">
        <pose>-1.1 0 {bottom_z/2.0:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.08</radius><length>{bottom_z:.3f}</length></cylinder></geometry>
        <material><ambient>0.30 0.30 0.32 1</ambient><diffuse>0.45 0.45 0.48 1</diffuse></material>
      </visual>
      <visual name="leg_r">
        <pose>1.1 0 {bottom_z/2.0:.3f} 0 0 0</pose>
        <geometry><cylinder><radius>0.08</radius><length>{bottom_z:.3f}</length></cylinder></geometry>
        <material><ambient>0.30 0.30 0.32 1</ambient><diffuse>0.45 0.45 0.48 1</diffuse></material>
      </visual>
      <visual name="base_l">
        <pose>-1.1 0 0.075 0 0 0</pose>
        <geometry><box><size>0.5 0.5 0.15</size></box></geometry>
        <material><ambient>0.40 0.40 0.40 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse></material>
      </visual>
      <visual name="base_r">
        <pose>1.1 0 0.075 0 0 0</pose>
        <geometry><box><size>0.5 0.5 0.15</size></box></geometry>
        <material><ambient>0.40 0.40 0.40 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse></material>
      </visual>{plates}
    </link>
  </model>
</sdf>'''


def main(args=None) -> None:
    rclpy.init(args=args)
    node = GateSpawner()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
