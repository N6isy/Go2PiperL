# Copyright (c) 2024-2026 Ziqi Fan
# SPDX-License-Identifier: Apache-2.0

import numpy as np
import torch
import trimesh

import isaaclab.sim as sim_utils
import isaaclab.terrains as terrain_gen
from isaaclab.terrains import SubTerrainBaseCfg, TerrainGenerator, TerrainGeneratorCfg, TerrainImporter
from isaaclab.terrains import TerrainImporterCfg
from isaaclab.terrains.trimesh.utils import make_border
from isaaclab.utils import configclass
from isaaclab.utils.assets import ISAACLAB_NUCLEUS_DIR
from isaaclab.utils.warp import convert_to_warp_mesh, raycast_mesh


@configclass
class SequenceTerrainGeneratorCfg(TerrainGeneratorCfg):
    terrain_sequence: list[str] | None = None
    physical_layout: str = "default"


class SequenceTerrainGenerator(TerrainGenerator):
    def __init__(self, cfg: SequenceTerrainGeneratorCfg, device: str = "cpu"):
        self.sub_terrain_types = []
        self._cell_counter = 0
        super().__init__(cfg, device)

    def _get_terrain_mesh(self, difficulty: float, cfg: SubTerrainBaseCfg) -> tuple[trimesh.Trimesh, np.ndarray]:
        seq = getattr(self.cfg, "terrain_sequence", None)
        if seq is not None:
            key = seq[self._cell_counter % len(seq)]
            if key not in self.cfg.sub_terrains:
                raise KeyError(f"terrain_sequence key '{key}' not in sub_terrains: {list(self.cfg.sub_terrains)}")
            cfg = self.cfg.sub_terrains[key]

        self._cell_counter += 1
        return super()._get_terrain_mesh(difficulty, cfg)

    def _add_sub_terrain(
        self, mesh: trimesh.Trimesh, origin: np.ndarray, row: int, col: int, sub_terrain_cfg: SubTerrainBaseCfg
    ):
        """Optionally place logical terrain levels in one physical row along the tile's short edge."""
        super()._add_sub_terrain(mesh, origin, row, col, sub_terrain_cfg)
        if getattr(self.cfg, "physical_layout", "default") != "short_edge_row":
            return

        size_x, size_y = (float(value) for value in self.cfg.size)
        num_rows = int(self.cfg.num_rows)
        num_cols = int(self.cfg.num_cols)
        num_cells = num_rows * num_cols
        cell_index = row * num_cols + col

        current_center = np.array(
            [
                (row + 0.5) * size_x - num_rows * size_x * 0.5,
                (col + 0.5) * size_y - num_cols * size_y * 0.5,
                0.0,
            ]
        )
        target_center = np.array(
            [
                0.0,
                (cell_index + 0.5) * size_y - num_cells * size_y * 0.5,
                0.0,
            ]
        )
        translation = target_center - current_center
        self.terrain_meshes[-1].apply_translation(translation)
        self.terrain_origins[row, col] += translation

    def _add_terrain_border(self):
        if getattr(self.cfg, "physical_layout", "default") != "short_edge_row":
            return super()._add_terrain_border()

        size_x, size_y = (float(value) for value in self.cfg.size)
        num_cells = int(self.cfg.num_rows) * int(self.cfg.num_cols)
        inner_size = (size_x, num_cells * size_y)
        border_size = (
            inner_size[0] + 2 * float(self.cfg.border_width),
            inner_size[1] + 2 * float(self.cfg.border_width),
        )
        # TerrainGenerator applies its normal logical-grid centering transform
        # after generation, so place this compact border around that center now.
        border_center = (
            int(self.cfg.num_rows) * size_x * 0.5,
            int(self.cfg.num_cols) * size_y * 0.5,
            -self.cfg.border_height / 2,
        )
        border_meshes = make_border(
            border_size,
            inner_size,
            height=abs(self.cfg.border_height),
            position=border_center,
        )
        border = trimesh.util.concatenate(border_meshes)
        selector = ~(np.asarray(border.triangles)[:, :, 2] < -0.1).any(1)
        border.update_faces(selector)
        self.terrain_meshes.append(border)


class AtecTerrainImporter(TerrainImporter):
    """Terrain importer that keeps a raycastable mesh for spawn-height queries."""

    def import_mesh(self, name: str, mesh: trimesh.Trimesh):
        self._terrain_mesh_bounds = mesh.bounds
        self._terrain_wp_mesh = convert_to_warp_mesh(mesh.vertices, mesh.faces, device=self.device)
        super().import_mesh(name, mesh)

    def height_at_xy(self, xy: torch.Tensor) -> torch.Tensor:
        if not hasattr(self, "_terrain_wp_mesh"):
            return torch.full((xy.shape[0],), float("inf"), device=xy.device, dtype=xy.dtype)

        ray_starts = torch.zeros((xy.shape[0], 3), device=xy.device, dtype=xy.dtype)
        ray_starts[:, :2] = xy
        ray_starts[:, 2] = float(self._terrain_mesh_bounds[1, 2]) + 10.0
        ray_dirs = torch.zeros_like(ray_starts)
        ray_dirs[:, 2] = -1.0
        ray_hits = raycast_mesh(ray_starts, ray_dirs, self._terrain_wp_mesh)[0]
        return ray_hits[:, 2]


ATEC_TASK_A_TERRAIN_CFG = TerrainImporterCfg(
    class_type=AtecTerrainImporter,
    prim_path="/World/ground",
    terrain_type="generator",
    terrain_generator=SequenceTerrainGeneratorCfg(
        class_type=SequenceTerrainGenerator,
        seed=0,
        size=(20.0, 20.0),
        border_width=0.0,
        num_rows=15,
        num_cols=1,
        horizontal_scale=0.1,
        vertical_scale=0.005,
        slope_threshold=0.75,
        use_cache=False,
        terrain_sequence=[
            "flat",
            "flat",
            "random_rough",
            "random_rough",
            "random_rough",
            "random_rough",
            "hf_pyramid_slope",
            "hf_pyramid_slope_inv",
            "hf_pyramid_slope",
            "hf_pyramid_slope_inv",
            "pyramid_stairs",
            "pyramid_stairs_inv",
            "pyramid_stairs",
            "pyramid_stairs_inv",
            "flat",
        ],
        sub_terrains={
            "flat": terrain_gen.MeshPlaneTerrainCfg(proportion=0.1),
            "random_rough": terrain_gen.HfRandomUniformTerrainCfg(
                proportion=0.1, noise_range=(0.02, 0.10), noise_step=0.02, border_width=0.25
            ),
            "hf_pyramid_slope": terrain_gen.HfPyramidSlopedTerrainCfg(
                proportion=0.2, slope_range=(0.39, 0.40), platform_width=2.5, border_width=0.25
            ),
            "hf_pyramid_slope_inv": terrain_gen.HfInvertedPyramidSlopedTerrainCfg(
                proportion=0.2, slope_range=(0.39, 0.40), platform_width=2.5, border_width=0.25
            ),
            "pyramid_stairs": terrain_gen.MeshPyramidStairsTerrainCfg(
                proportion=0.2,
                step_height_range=(0.05, 0.20),
                step_width=0.3,
                platform_width=3.0,
                border_width=1.0,
                holes=False,
            ),
            "pyramid_stairs_inv": terrain_gen.MeshInvertedPyramidStairsTerrainCfg(
                proportion=0.2,
                step_height_range=(0.05, 0.20),
                step_width=0.3,
                platform_width=3.0,
                border_width=1.0,
                holes=False,
            ),
        },
    ),
    max_init_terrain_level=0,
    collision_group=-1,
    physics_material=sim_utils.RigidBodyMaterialCfg(
        friction_combine_mode="multiply",
        restitution_combine_mode="multiply",
        static_friction=1.0,
        dynamic_friction=1.0,
        restitution=1.0,
    ),
    visual_material=sim_utils.MdlFileCfg(
        mdl_path=f"{ISAACLAB_NUCLEUS_DIR}/Materials/TilesMarbleSpiderWhiteBrickBondHoned/TilesMarbleSpiderWhiteBrickBondHoned.mdl",
        project_uvw=True,
        texture_scale=(0.25, 0.25),
    ),
    debug_vis=False,
)


def pit_and_platform_terrain(difficulty: float, cfg: "PitAndPlatformTerrainCfg") -> tuple[list[trimesh.Trimesh], np.ndarray]:
    mesh_list = []
    pit_depth = cfg.pit_depth
    pit_width = cfg.pit_width_range[0] + difficulty * (cfg.pit_width_range[1] - cfg.pit_width_range[0])
    origin = np.array([cfg.size[0] * 0.15, cfg.size[1] / 2, 0.0])
    if pit_width <= 1.0e-4:
        ground = trimesh.creation.box(
            extents=(cfg.size[0], cfg.size[1], 0.02),
            transform=trimesh.transformations.translation_matrix((cfg.size[0] / 2, cfg.size[1] / 2, -0.01)),
        )
        return [ground], origin

    platform_width = pit_width
    platform_height = cfg.platform_height_range[0] + difficulty * (
        cfg.platform_height_range[1] - cfg.platform_height_range[0]
    )
    mesh_list.extend(
        make_border(
            size=(cfg.size[0], cfg.size[1] - cfg.border_width),
            inner_size=(pit_width, cfg.size[1] - cfg.border_width - 0.2),
            height=pit_depth,
            position=(cfg.size[0] / 2, cfg.size[1] / 2, -pit_depth / 2),
        )
    )
    pit_bottom_thickness = 0.2
    pit_bottom = trimesh.creation.box(
        extents=(pit_width, cfg.size[1] - cfg.border_width, pit_bottom_thickness),
        transform=trimesh.transformations.translation_matrix(
            (cfg.size[0] / 2, cfg.size[1] / 2, -pit_depth - pit_bottom_thickness / 2)
        ),
    )
    left_or_right = 0.75
    platform = trimesh.creation.box(
        extents=(platform_width, cfg.size[1] / 2 - cfg.border_width, platform_height),
        transform=trimesh.transformations.translation_matrix(
            (cfg.size[0] / 2, cfg.size[1] * left_or_right, platform_height / 2)
        ),
    )
    mesh_list.append(pit_bottom)
    mesh_list.append(platform)
    return mesh_list, origin


@configclass
class PitAndPlatformTerrainCfg(SubTerrainBaseCfg):
    function = pit_and_platform_terrain
    border_width: float = 1.0
    pit_depth: float = 1.0
    pit_width_range: tuple[float, float] = (1.6, 1.7)
    platform_height_range: tuple[float, float] = (1.4, 1.5)


ATEC_TASK_D_TERRAIN_CFG = TerrainImporterCfg(
    class_type=AtecTerrainImporter,
    prim_path="/World/ground",
    terrain_type="generator",
    terrain_generator=SequenceTerrainGeneratorCfg(
        class_type=SequenceTerrainGenerator,
        seed=0,
        size=(12.0, 8.0),
        border_width=0.0,
        num_rows=1,
        num_cols=1,
        physical_layout="short_edge_row",
        horizontal_scale=0.1,
        vertical_scale=0.005,
        slope_threshold=0.75,
        use_cache=False,
        sub_terrains={
            "pit_and_platform": PitAndPlatformTerrainCfg(proportion=1.0),
        },
    ),
    max_init_terrain_level=0,
    collision_group=-1,
    physics_material=sim_utils.RigidBodyMaterialCfg(
        friction_combine_mode="multiply",
        restitution_combine_mode="multiply",
        static_friction=1.0,
        dynamic_friction=1.0,
        restitution=1.0,
    ),
    visual_material=sim_utils.MdlFileCfg(
        mdl_path=f"{ISAACLAB_NUCLEUS_DIR}/Materials/TilesMarbleSpiderWhiteBrickBondHoned/TilesMarbleSpiderWhiteBrickBondHoned.mdl",
        project_uvw=True,
        texture_scale=(0.25, 0.25),
    ),
    debug_vis=False,
)
