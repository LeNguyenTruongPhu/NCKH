"""Rải cây, đá, bụi cỏ quanh khu bay để Gazebo nhìn như thật.

Cây có 2 nguồn:
  - Fuel models (real 3D photogrammetry, đẹp nhất): Pine Tree + Oak tree từ OpenRobotics
  - Local SDF (procedural cluster sphere, fallback offline)
Đặt use_fuel_trees=true để dùng Fuel; lần đầu tiên Gazebo sẽ tự download (~vài MB/tree).

Tránh hành lang bay (|east| < corridor_half) để không che gate hoặc đụng drone.
gz dùng ENU: gz_x=east, gz_y=north, gz_z=up.
"""

from __future__ import annotations

import math
import os
import random
import subprocess

import rclpy
from rclpy.node import Node
from ament_index_python.packages import get_package_share_directory

from mpc_drone.gate_spawner import (
    make_gate_positions_ned,
    load_gate_positions_yaml,
    merge_stacked_waypoints,
)


class ScenerySpawner(Node):
    def __init__(self) -> None:
        super().__init__('scenery_spawner')

        # Vùng rải scenery (NED north, east). Mặc định ôm trọn khu gate.
        self.declare_parameter('world_name', 'default')
        self.declare_parameter('north_min', -5.0)
        self.declare_parameter('north_max', 330.0)
        self.declare_parameter('east_min', -40.0)
        self.declare_parameter('east_max', 40.0)
        self.declare_parameter('corridor_half', 9.0)   # |east| < corridor_half -> không spawn (vùng bay)
        self.declare_parameter('num_trees', 80)
        self.declare_parameter('num_rocks', 40)
        self.declare_parameter('num_grass', 120)
        self.declare_parameter('seed', 7)
        self.declare_parameter('use_fuel_trees', True)  # True: dùng Fuel (đẹp); False: dùng local SDF
        # Scenery xen kẽ giữa các gate (trong hành lang) — đá thấp + bụi nhỏ
        self.declare_parameter('num_corridor_rocks', 70)
        self.declare_parameter('num_corridor_grass', 100)
        self.declare_parameter('num_corridor_bushes', 25)
        self.declare_parameter('gate_clear_radius', 3.5)  # khoảng cách an toàn quanh gate
        # YAML manual cho gate (ưu tiên hơn random)
        self.declare_parameter('gates_yaml', '')
        # Params để regen gate positions random (fallback nếu YAML rỗng)
        self.declare_parameter('gate_seed', 42)
        self.declare_parameter('gate_num', 20)
        self.declare_parameter('gate_east_max', 5.0)
        self.declare_parameter('gate_height_min', 1.8)
        self.declare_parameter('gate_height_max', 3.5)
        self.declare_parameter('gate_min_gap', 14.0)

        self.world_name = str(self.get_parameter('world_name').value)
        nmin = float(self.get_parameter('north_min').value)
        nmax = float(self.get_parameter('north_max').value)
        emin = float(self.get_parameter('east_min').value)
        emax = float(self.get_parameter('east_max').value)
        corr = float(self.get_parameter('corridor_half').value)
        n_trees = int(self.get_parameter('num_trees').value)
        n_rocks = int(self.get_parameter('num_rocks').value)
        n_grass = int(self.get_parameter('num_grass').value)
        seed = int(self.get_parameter('seed').value)
        use_fuel = bool(self.get_parameter('use_fuel_trees').value)
        n_cor_rocks = int(self.get_parameter('num_corridor_rocks').value)
        n_cor_grass = int(self.get_parameter('num_corridor_grass').value)
        n_cor_bushes = int(self.get_parameter('num_corridor_bushes').value)
        gate_clear = float(self.get_parameter('gate_clear_radius').value)

        # Ưu tiên YAML manual; fallback sang random với cùng seed/params như gate_spawner
        gates_yaml_path = str(self.get_parameter('gates_yaml').value)
        gate_positions = (
            load_gate_positions_yaml(gates_yaml_path) if gates_yaml_path else None
        )
        if not gate_positions:
            gate_positions = make_gate_positions_ned(
                num_gates=int(self.get_parameter('gate_num').value),
                north_min=nmin if nmin > 0 else 8.0,  # chỉ vùng có gate
                north_max=nmax,
                east_max=float(self.get_parameter('gate_east_max').value),
                height_min=float(self.get_parameter('gate_height_min').value),
                height_max=float(self.get_parameter('gate_height_max').value),
                seed=int(self.get_parameter('gate_seed').value),
                min_gap=float(self.get_parameter('gate_min_gap').value),
            )
        self.get_logger().info(
            f"Using {len(gate_positions)} gate positions "
            f"({'YAML: ' + gates_yaml_path if gates_yaml_path else 'random'})"
        )

        rng = random.Random(seed)
        pkg_share = get_package_share_directory('mpc_drone')
        tree_oak_sdf = os.path.join(pkg_share, 'models', 'tree', 'model.sdf')
        tree_pine_sdf = os.path.join(pkg_share, 'models', 'tree_pine', 'model.sdf')
        tree_bush_sdf = os.path.join(pkg_share, 'models', 'tree_bush', 'model.sdf')
        rock_sdf = os.path.join(pkg_share, 'models', 'rock', 'model.sdf')
        grass_sdf = os.path.join(pkg_share, 'models', 'grass_patch', 'model.sdf')
        ground_sdf = os.path.join(pkg_share, 'models', 'ground', 'model.sdf')

        # Fuel URLs (cây 3D photogrammetry chất lượng cao từ OpenRobotics).
        # Lần đầu Gazebo sẽ tự download (~vài MB) -> cache vào ~/.gz/fuel/
        fuel_oak = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Oak tree'
        fuel_pine = 'https://fuel.gazebosim.org/1.0/OpenRobotics/models/Pine Tree'

        # Phủ một lớp đất/đá tối lên ground mặc định
        center_n = (nmin + nmax) / 2.0
        self._spawn(ground_sdf, 'ground_overlay', 0.0, center_n, 0.0, 0.0)

        # ==== DHTL Sign (logo + chữ) — rải dọc đường bay đến đích đáp ====
        sign_dir = os.path.join(pkg_share, 'models', 'dhtl_sign', 'materials', 'textures')
        logo_path = os.path.join(sign_dir, 'dhtl_logo.png')
        text_path = os.path.join(sign_dir, 'dhtl_text.png')
        if os.path.exists(logo_path):
            self._ensure_text_image(text_path, 'Đại học Thuỷ Lợi - Phân Hiệu')

            # Vị trí north của các banner: từ start (10m) đến gần landing (nmax-5m)
            n_banners = 7
            banner_norths = [
                10.0 + i * (nmax - 15.0 - 10.0) / (n_banners - 1)
                for i in range(n_banners)
            ]
            # 2 bên hành lang
            sides = [(-11.0, 'left',  math.pi / 2),
                     ( 11.0, 'right', -math.pi / 2)]
            for k, n in enumerate(banner_norths):
                for east, side_name, yaw in sides:
                    name = f'dhtl_sign_{side_name}_{k}'
                    tmp_sdf = f'/tmp/{name}.sdf'
                    with open(tmp_sdf, 'w') as f:
                        f.write(self._build_sign_sdf(logo_path, text_path, model_name=name))
                    self._spawn(tmp_sdf, name, gz_x=east, gz_y=n, gz_z=0.0, yaw=yaw)
            self.get_logger().info(
                f"Spawned {n_banners * 2} DHTL banners along corridor "
                f"(north {banner_norths[0]:.0f} → {banner_norths[-1]:.0f}m)."
            )
        else:
            self.get_logger().warn(
                f"Không tìm thấy logo tại {logo_path} - bỏ qua DHTL sign."
            )

        # Phân bố loại cây: 50% oak, 30% pine, 20% bush.
        # Bush luôn dùng local SDF (Fuel không có bush phù hợp).
        if use_fuel:
            self.get_logger().info(
                "Dùng Fuel trees (Pine Tree + Oak tree). Lần đầu sẽ download từ Fuel."
            )
            oak_src = fuel_oak
            pine_src = fuel_pine
        else:
            self.get_logger().info("Dùng local procedural trees (offline).")
            oak_src = tree_oak_sdf
            pine_src = tree_pine_sdf

        tree_models = [
            (oak_src, 'oak'),
            (oak_src, 'oak'),
            (oak_src, 'oak'),
            (oak_src, 'oak'),
            (oak_src, 'oak'),
            (pine_src, 'pine'),
            (pine_src, 'pine'),
            (pine_src, 'pine'),
            (tree_bush_sdf, 'bush'),
            (tree_bush_sdf, 'bush'),
        ]

        spawned = 0
        # Trees: rải sát hành lang (corr nhỏ) -> trông gần gate
        # Density bias: nhiều cây hơn ở gần hành lang, ít hơn ở xa
        for i in range(n_trees):
            sdf, kind = rng.choice(tree_models)
            # 65% spawn ở vùng "gần" (corr..corr+10m), 35% ở "xa"
            if rng.random() < 0.65:
                e = rng.choice([-1, 1]) * rng.uniform(corr, corr + 10.0)
                n = rng.uniform(nmin, nmax)
            else:
                n, e = self._sample_outside_corridor(rng, nmin, nmax, emin, emax, corr + 10.0)
            yaw = rng.uniform(-math.pi, math.pi)
            self._spawn(sdf, f'{kind}_{i}', e, n, 0.0, yaw)
            spawned += 1

        # Rocks: rải khắp, có thể vào sát hành lang hơn
        rcorr = max(corr - 1.5, 4.5)
        for i in range(n_rocks):
            n, e = self._sample_outside_corridor(rng, nmin, nmax, emin, emax, rcorr)
            yaw = rng.uniform(-math.pi, math.pi)
            self._spawn(rock_sdf, f'rock_{i}', e, n, 0.0, yaw)
            spawned += 1

        # Grass patches: rất sát hành lang (chỉ chừa 4m vì nó thấp)
        gcorr = max(corr - 3.5, 4.0)
        for i in range(n_grass):
            n, e = self._sample_outside_corridor(rng, nmin, nmax, emin, emax, gcorr)
            yaw = rng.uniform(-math.pi, math.pi)
            self._spawn(grass_sdf, f'grass_{i}', e, n, 0.0, yaw)
            spawned += 1

        # ==== XEN KẼ trong hành lang (giữa các gate) ====
        # Đá (cao max ~0.75m) và cỏ (cao max ~0.36m) đặt ở bất kỳ đâu trong corridor
        # vì drone bay >= 1.8m. Chỉ tránh đặt RẤT GẦN tâm gate (gate_clear_radius).
        # Bụi (~1.5m) chỉ xen kẽ ở giữa các cặp gate, cách xa gate.
        cor_e = corr - 0.5  # phạm vi east trong corridor để rải scenery thấp
        for i in range(n_cor_rocks):
            n, e = self._sample_in_corridor_avoiding_gates(
                rng, nmin, nmax, cor_e, gate_positions, gate_clear,
            )
            yaw = rng.uniform(-math.pi, math.pi)
            self._spawn(rock_sdf, f'cor_rock_{i}', e, n, 0.0, yaw)
            spawned += 1
        for i in range(n_cor_grass):
            n, e = self._sample_in_corridor_avoiding_gates(
                rng, nmin, nmax, cor_e, gate_positions, gate_clear,
            )
            yaw = rng.uniform(-math.pi, math.pi)
            self._spawn(grass_sdf, f'cor_grass_{i}', e, n, 0.0, yaw)
            spawned += 1
        # Bushes: chỉ đặt ở ĐOẠN GIỮA cặp gate liền kề (tránh tâm gate xa hơn).
        bush_clear = max(gate_clear, 4.5)
        for i in range(n_cor_bushes):
            n, e = self._sample_between_gates(
                rng, nmin, nmax, cor_e, gate_positions, bush_clear,
            )
            yaw = rng.uniform(-math.pi, math.pi)
            self._spawn(tree_bush_sdf, f'cor_bush_{i}', e, n, 0.0, yaw)
            spawned += 1

        self.get_logger().info(
            f"Spawned {spawned} scenery items "
            f"(oak/pine/bush + rocks + grass + corridor scatter)."
        )

    @staticmethod
    def _sample_outside_corridor(rng, nmin, nmax, emin, emax, corr):
        """Lấy mẫu (north, east) sao cho |east| >= corr (ngoài hành lang bay)."""
        for _ in range(100):
            n = rng.uniform(nmin, nmax)
            e = rng.uniform(emin, emax)
            if abs(e) >= corr:
                return n, e
        # fallback
        return rng.uniform(nmin, nmax), rng.choice([-corr - 1, corr + 1])

    @staticmethod
    def _sample_in_corridor_avoiding_gates(rng, nmin, nmax, e_max, gates, clear_r):
        """Lấy mẫu trong corridor (|east| <= e_max), cách mọi gate >= clear_r."""
        for _ in range(200):
            n = rng.uniform(nmin, nmax)
            e = rng.uniform(-e_max, e_max)
            if all(math.hypot(n - g[0], e - g[1]) >= clear_r for g in gates):
                return n, e
        return rng.uniform(nmin, nmax), rng.uniform(-e_max, e_max)

    @staticmethod
    def _sample_between_gates(rng, nmin, nmax, e_max, gates, clear_r):
        """Lấy mẫu ở ĐOẠN GIỮA 2 gate liền kề trong corridor.

        Chọn ngẫu nhiên 1 cặp gate (i, i+1), pick north ở khoảng giữa hai gate
        (chừa clear_r ở mỗi đầu), east tự do trong corridor.
        """
        if len(gates) < 2:
            return rng.uniform(nmin, nmax), rng.uniform(-e_max, e_max)
        for _ in range(100):
            i = rng.randrange(len(gates) - 1)
            g0, g1 = gates[i], gates[i + 1]
            n_lo = g0[0] + clear_r
            n_hi = g1[0] - clear_r
            if n_hi <= n_lo:
                continue
            n = rng.uniform(n_lo, n_hi)
            e = rng.uniform(-e_max, e_max)
            # đảm bảo cũng cách xa cả 2 gate (kiểm tra 3D-ish)
            if (math.hypot(n - g0[0], e - g0[1]) >= clear_r and
                math.hypot(n - g1[0], e - g1[1]) >= clear_r):
                return n, e
        return rng.uniform(nmin, nmax), rng.uniform(-e_max, e_max)

    def _ensure_text_image(self, out_path: str, text: str) -> bool:
        """Render Vietnamese text thành PNG. Cần Pillow + font Unicode (DejaVu/Noto)."""
        if os.path.exists(out_path):
            return True
        try:
            from PIL import Image, ImageDraw, ImageFont
        except ImportError:
            self.get_logger().warn(
                "Pillow chưa cài (pip install Pillow). Bỏ qua text plate, chỉ hiện logo."
            )
            return False

        # Aspect ~6.67:1 khớp plate 8m × 1.2m
        W, H = 3000, 450
        img = Image.new('RGB', (W, H), color=(255, 255, 255))
        draw = ImageDraw.Draw(img)

        # Tìm font hỗ trợ Unicode tiếng Việt
        candidates = [
            '/usr/share/fonts/truetype/dejavu/DejaVuSans-Bold.ttf',
            '/usr/share/fonts/truetype/liberation/LiberationSans-Bold.ttf',
            '/usr/share/fonts/truetype/noto/NotoSans-Bold.ttf',
            '/usr/share/fonts/truetype/freefont/FreeSansBold.ttf',
        ]
        font = None
        for f in candidates:
            if os.path.exists(f):
                try:
                    font = ImageFont.truetype(f, 180)
                    break
                except Exception:
                    pass
        if font is None:
            font = ImageFont.load_default()
            self.get_logger().warn("Không tìm thấy TTF font, dùng default (chữ nhỏ).")

        # Stripes xanh trên / dưới + viền 2 bên (giống màu DHTL)
        blue = (20, 60, 140)
        draw.rectangle([(0, 0), (W, 60)], fill=blue)
        draw.rectangle([(0, H - 60), (W, H)], fill=blue)
        draw.rectangle([(0, 0), (40, H)], fill=blue)
        draw.rectangle([(W - 40, 0), (W, H)], fill=blue)

        # Center text (offset bbox để chính giữa thật)
        bbox = draw.textbbox((0, 0), text, font=font)
        tw = bbox[2] - bbox[0]
        th = bbox[3] - bbox[1]
        x = (W - tw) // 2 - bbox[0]
        y = (H - th) // 2 - bbox[1]
        draw.text((x, y), text, fill=blue, font=font)

        img.save(out_path, 'PNG', optimize=True)
        self.get_logger().info(f"Đã tạo text image: {out_path}")
        return True

    @staticmethod
    def _build_sign_sdf(logo_path: str, text_path: str, model_name: str = "dhtl_sign") -> str:
        """Build SDF banner: 2 cọc cao 5m + logo plate 3×3 (đỉnh) + text plate 8×1.2 (giữa)."""
        has_text = bool(text_path) and os.path.exists(text_path)
        text_visual = ""
        if has_text:
            text_visual = f'''
      <visual name="text">
        <pose>0 0 2.0 0 0 0</pose>
        <geometry><box><size>8.0 0.05 1.2</size></box></geometry>
        <material>
          <pbr>
            <metal>
              <albedo_map>{text_path}</albedo_map>
            </metal>
          </pbr>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
        </material>
      </visual>'''

        return f'''<?xml version="1.0"?>
<sdf version="1.8">
  <model name="{model_name}">
    <static>true</static>
    <link name="sign_link">
      <!-- Logo plate 3×3 ở đỉnh, từ z=4.0 đến z=7.0 -->
      <visual name="logo">
        <pose>0 0 5.5 0 0 0</pose>
        <geometry><box><size>3.0 0.05 3.0</size></box></geometry>
        <material>
          <pbr>
            <metal>
              <albedo_map>{logo_path}</albedo_map>
            </metal>
          </pbr>
          <ambient>1 1 1 1</ambient>
          <diffuse>1 1 1 1</diffuse>
        </material>
      </visual>
      {text_visual}
      <!-- Cọc trái: từ ground z=0 đến z=7.0 (đỡ cả logo + text) -->
      <visual name="pole_l">
        <pose>-4.2 0 3.5 0 0 0</pose>
        <geometry><cylinder><radius>0.12</radius><length>7.0</length></cylinder></geometry>
        <material><ambient>0.30 0.30 0.32 1</ambient><diffuse>0.45 0.45 0.48 1</diffuse></material>
      </visual>
      <!-- Cọc phải -->
      <visual name="pole_r">
        <pose>4.2 0 3.5 0 0 0</pose>
        <geometry><cylinder><radius>0.12</radius><length>7.0</length></cylinder></geometry>
        <material><ambient>0.30 0.30 0.32 1</ambient><diffuse>0.45 0.45 0.48 1</diffuse></material>
      </visual>
      <!-- Đế bê tông 2 bên -->
      <visual name="base_l">
        <pose>-4.2 0 0.15 0 0 0</pose>
        <geometry><box><size>0.6 0.6 0.3</size></box></geometry>
        <material><ambient>0.40 0.40 0.40 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse></material>
      </visual>
      <visual name="base_r">
        <pose>4.2 0 0.15 0 0 0</pose>
        <geometry><box><size>0.6 0.6 0.3</size></box></geometry>
        <material><ambient>0.40 0.40 0.40 1</ambient><diffuse>0.55 0.55 0.55 1</diffuse></material>
      </visual>
    </link>
  </model>
</sdf>'''

    def _spawn(self, sdf_path, name, gz_x, gz_y, gz_z, yaw):
        # Quaternion cho yaw quanh trục Z: (w, 0, 0, sin(yaw/2)) -> qw, qz
        qw = math.cos(yaw / 2)
        qz = math.sin(yaw / 2)
        req = (
            f'sdf_filename: "{sdf_path}", name: "{name}", '
            f'pose: {{ position: {{ x: {gz_x:.3f} y: {gz_y:.3f} z: {gz_z:.3f} }}, '
            f'orientation: {{ w: {qw:.4f} x: 0 y: 0 z: {qz:.4f} }} }}'
        )
        cmd = [
            'gz', 'service',
            '-s', f'/world/{self.world_name}/create',
            '--reqtype', 'gz.msgs.EntityFactory',
            '--reptype', 'gz.msgs.Boolean',
            '--timeout', '3000',
            '--req', req,
        ]
        try:
            subprocess.run(cmd, capture_output=True, text=True, check=False)
        except FileNotFoundError:
            self.get_logger().error("Cannot find 'gz' in PATH.")


def main(args=None) -> None:
    rclpy.init(args=args)
    node = ScenerySpawner()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
