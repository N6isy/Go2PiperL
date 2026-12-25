#!/usr/bin/env python3
"""交互式地图障碍精修与巡检区域绘制工具（适配 lab_full_v1.pgm + real_mission.local.yaml）。

功能：
1. 加载 Nav2 静态栅格地图（PGM + YAML），自动叠加当前起点、黄色篮子位置和 1m 坐标网格；
2. 鼠标左键涂黑（像素=0，致命障碍）或擦白（像素=254，可通行）精修地图，支持多步撤销；
3. 切换“画巡检区域”模式，依次点击多边形角点，保存为 frontier_explorer 标准 JSON；
4. 一键保存时：
   - 首次自动备份原图为 ``<map>.pgm.orig_backup``（不覆盖已有备份）；
   - 不触碰 SLAM 激光定位用的 ``.posegraph`` / ``.data`` 文件；
   - 自动更新 ``real_mission.local.yaml`` 中的 ``occupancy_image_sha256`` 与 ``patrol.boundary_file``。
"""

from __future__ import annotations

import argparse
import hashlib
import json
import math
from pathlib import Path
import re
import shutil
import sys
from typing import Any

import numpy as np
import yaml


SCRIPT_DIR = Path(__file__).resolve().parent
DEFAULT_MISSION_YAML = SCRIPT_DIR / "config" / "real_mission.local.yaml"
DEFAULT_BOUNDARY_JSON = SCRIPT_DIR / "config" / "lab_full_v1_patrol_boundary.json"


def sha256_file(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()


def read_pgm_p5(path: Path) -> np.ndarray:
    """读取标准 P5/P2 PGM 灰度图并返回 uint8 二维数组 (H, W)。"""
    raw = path.read_bytes()
    idx = 0
    n = len(raw)

    def _next_token() -> bytes:
        nonlocal idx
        while idx < n:
            if raw[idx] == ord("#"):
                while idx < n and raw[idx] != ord("\n"):
                    idx += 1
            elif raw[idx] in (9, 10, 13, 32):
                idx += 1
            else:
                break
        start = idx
        while idx < n and raw[idx] not in (9, 10, 13, 32, ord("#")):
            idx += 1
        return raw[start:idx]

    magic = _next_token()
    if magic not in (b"P5", b"P2"):
        raise ValueError(f"不支持的 PGM 格式: {magic!r}")
    width = int(_next_token())
    height = int(_next_token())
    maxval = int(_next_token())
    if maxval != 255:
        raise ValueError(f"仅支持 8-bit PGM (maxval=255)，收到 {maxval}")

    if magic == b"P5":
        # P5 头部最后一个空白符后紧跟二进制像素数据
        if idx < n and raw[idx] in (9, 10, 13, 32):
            idx += 1
        data = np.frombuffer(raw, dtype=np.uint8, count=width * height, offset=idx)
        return data.reshape((height, width)).copy()

    vals = [int(_next_token()) for _ in range(width * height)]
    return np.asarray(vals, dtype=np.uint8).reshape((height, width))


def write_pgm_p5(path: Path, img: np.ndarray) -> None:
    """将 uint8 二维灰度数组原子写回标准二进制 P5 PGM 文件。"""
    arr = np.asarray(img, dtype=np.uint8)
    if arr.ndim != 2:
        raise ValueError(f"PGM 必须是二维灰度图，收到 shape={arr.shape}")
    h, w = arr.shape
    header = f"P5\n{w} {h}\n255\n".encode("ascii")
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_bytes(header + arr.tobytes())
    tmp.replace(path)


def load_map_yaml(yaml_path: Path) -> dict[str, Any]:
    doc = yaml.safe_load(yaml_path.read_text(encoding="utf-8"))
    image_rel = Path(doc["image"])
    image_path = image_rel if image_rel.is_absolute() else (yaml_path.parent / image_rel)
    return {
        "yaml_path": yaml_path,
        "image_path": image_path.resolve(),
        "resolution": float(doc["resolution"]),
        "origin_x": float(doc["origin"][0]),
        "origin_y": float(doc["origin"][1]),
    }


def world_to_pixel(
    x_m: float,
    y_m: float,
    *,
    origin_x: float,
    origin_y: float,
    resolution: float,
    height: int,
) -> tuple[float, float]:
    """将 ROS map 坐标 (x_m, y_m) 转为图像像素 (col, row)，row=0 在顶部。"""
    col = (x_m - origin_x) / resolution
    row = (height - 1) - (y_m - origin_y) / resolution
    return col, row


def pixel_to_world(
    col: float,
    row: float,
    *,
    origin_x: float,
    origin_y: float,
    resolution: float,
    height: int,
) -> tuple[float, float]:
    """将图像像素 (col, row) 转为 ROS map 坐标 (x_m, y_m)。"""
    x_m = origin_x + col * resolution
    y_m = origin_y + ((height - 1) - row) * resolution
    return x_m, y_m


def polygon_area_m2(points: list[tuple[float, float]]) -> float:
    if len(points) < 3:
        return 0.0
    area2 = 0.0
    for i in range(len(points)):
        x1, y1 = points[i]
        x2, y2 = points[(i + 1) % len(points)]
        area2 += x1 * y2 - x2 * y1
    return abs(area2) * 0.5


def save_patrol_boundary(
    boundary_path: Path,
    points_world: list[tuple[float, float]],
) -> dict[str, Any]:
    """保存标准 frontier_explorer 巡检多边形 JSON。"""
    if len(points_world) < 3:
        raise ValueError("巡检多边形至少需要 3 个角点")
    payload = {
        "frame_id": "map",
        "points": [[round(float(x), 3), round(float(y), 3)] for x, y in points_world],
    }
    boundary_path.parent.mkdir(parents=True, exist_ok=True)
    tmp = boundary_path.with_suffix(boundary_path.suffix + ".tmp")
    tmp.write_text(json.dumps(payload, indent=2) + "\n", encoding="utf-8")
    tmp.replace(boundary_path)
    return payload


def update_mission_yaml_hashes_and_boundary(
    mission_yaml: Path,
    *,
    pgm_sha256: str,
    boundary_path: Path | None = None,
    boundary_points: list[tuple[float, float]] | None = None,
) -> None:
    """保留原有注释，精准更新 real_mission.local.yaml 的地图哈希与巡检边界。"""
    text = mission_yaml.read_text(encoding="utf-8")
    text, count = re.subn(
        r"(?m)^(\s*occupancy_image_sha256:\s*).*$",
        rf"\g<1>{pgm_sha256}",
        text,
        count=1,
    )
    if count != 1:
        raise ValueError(f"在 {mission_yaml} 中未找到 occupancy_image_sha256 字段")

    if boundary_path is not None and boundary_points and len(boundary_points) >= 3:
        b_sha = sha256_file(boundary_path)
        area = round(polygon_area_m2(boundary_points), 3)
        text = re.sub(
            r"(?m)^(\s*boundary_file:\s*).*$",
            rf"\g<1>{boundary_path.resolve()}",
            text,
            count=1,
        )
        text = re.sub(
            r"(?m)^(\s*boundary_sha256:\s*).*$",
            rf"\g<1>{b_sha}",
            text,
            count=1,
        )
        text = re.sub(
            r"(?m)^(\s*boundary_area_m2:\s*).*$",
            rf"\g<1>{area}",
            text,
            count=1,
        )
        pts_lines = "\n".join(
            f"      - [{round(float(x), 3)}, {round(float(y), 3)}]"
            for x, y in boundary_points
        )
        text = re.sub(
            r"(?ms)^(\s*pickup_region:\n\s*frame_id:\s*map\n\s*validation:\s*).*?\n(\s*points:)(?:\s*\[\]|(?:\n\s*-\s*\[[^\]]+\])+)",
            rf"\g<1>operator_drawn_patrol_polygon\n\g<2>\n{pts_lines}",
            text,
            count=1,
        )

    tmp = mission_yaml.with_suffix(mission_yaml.suffix + ".tmp")
    tmp.write_text(text, encoding="utf-8")
    tmp.replace(mission_yaml)


def apply_brush_circle(
    img: np.ndarray,
    col: int,
    row: int,
    radius_px: int,
    value: int,
) -> None:
    """在灰度图 (row, col) 处绘制实心圆笔触。"""
    h, w = img.shape
    r = max(1, int(radius_px))
    r0 = max(0, row - r)
    r1 = min(h, row + r + 1)
    c0 = max(0, col - r)
    c1 = min(w, col + r + 1)
    yy, xx = np.ogrid[r0:r1, c0:c1]
    mask = (yy - row) ** 2 + (xx - col) ** 2 <= r * r
    img[r0:r1, c0:c1][mask] = int(value)


def launch_gui(
    mission_yaml: Path,
    boundary_json: Path,
    scale: int,
) -> int:
    import tkinter as tk
    from tkinter import messagebox
    from PIL import Image, ImageTk

    mission_doc = yaml.safe_load(mission_yaml.read_text(encoding="utf-8"))
    occ_yaml = Path(mission_doc["map"]["occupancy_yaml"])
    map_info = load_map_yaml(occ_yaml)
    pgm_path: Path = map_info["image_path"]
    res: float = map_info["resolution"]
    ox: float = map_info["origin_x"]
    oy: float = map_info["origin_y"]

    img = read_pgm_p5(pgm_path)
    h, w = img.shape
    undo_stack: list[np.ndarray] = []

    # 已有起点与篮心标注
    entry_pose = mission_doc.get("patrol", {}).get("entry_pose", {})
    basket_center = mission_doc.get("drop_zone", {}).get("basket_center", {})
    entry_xy = (float(entry_pose.get("x_m", 0.0)), float(entry_pose.get("y_m", 0.0)))
    basket_xy = (float(basket_center.get("x_m", 1.849)), float(basket_center.get("y_m", -0.216)))

    # 若已有巡检多边形则预加载
    patrol_pts: list[tuple[float, float]] = []
    if boundary_json.is_file():
        try:
            bdoc = json.loads(boundary_json.read_text(encoding="utf-8"))
            patrol_pts = [(float(p[0]), float(p[1])) for p in bdoc.get("points", [])]
        except Exception:
            patrol_pts = []

    root = tk.Tk()
    root.title(f"lab_full_v1 地图障碍精修 & 巡检区绘制 ({pgm_path.name})")

    mode_var = tk.StringVar(value="black")  # black | white | patrol
    brush_var = tk.IntVar(value=3)
    status_var = tk.StringVar(
        value="左键涂黑加障碍 | 切换按钮可擦白或点画巡检多边形 | 完成后点右侧“一键保存”"
    )

    toolbar = tk.Frame(root, padx=8, pady=6)
    toolbar.pack(side=tk.TOP, fill=tk.X)

    tk.Radiobutton(toolbar, text="黑笔(加障碍)", variable=mode_var, value="black", indicatoron=False, padx=8, pady=4, bg="#222", fg="white", selectcolor="#c0392b").pack(side=tk.LEFT, padx=3)
    tk.Radiobutton(toolbar, text="白笔(恢复通行)", variable=mode_var, value="white", indicatoron=False, padx=8, pady=4, bg="#ecf0f1", selectcolor="#27ae60").pack(side=tk.LEFT, padx=3)
    tk.Radiobutton(toolbar, text="画巡检区域(点选多边形)", variable=mode_var, value="patrol", indicatoron=False, padx=8, pady=4, bg="#d6eaf8", selectcolor="#2980b9").pack(side=tk.LEFT, padx=3)

    tk.Label(toolbar, text="  笔刷半径(格):").pack(side=tk.LEFT)
    tk.Scale(toolbar, from_=1, to=12, orient=tk.HORIZONTAL, variable=brush_var, length=120).pack(side=tk.LEFT, padx=4)

    canvas_w, canvas_h = w * scale, h * scale
    frame_c = tk.Frame(root)
    frame_c.pack(side=tk.TOP, fill=tk.BOTH, expand=True)

    hbar = tk.Scrollbar(frame_c, orient=tk.HORIZONTAL)
    vbar = tk.Scrollbar(frame_c, orient=tk.VERTICAL)
    canvas = tk.Canvas(
        frame_c,
        width=min(canvas_w, 1280),
        height=min(canvas_h, 820),
        scrollregion=(0, 0, canvas_w, canvas_h),
        xscrollcommand=hbar.set,
        yscrollcommand=vbar.set,
        bg="#666666",
        cursor="crosshair",
    )
    hbar.config(command=canvas.xview)
    vbar.config(command=canvas.yview)
    hbar.pack(side=tk.BOTTOM, fill=tk.X)
    vbar.pack(side=tk.RIGHT, fill=tk.Y)
    canvas.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

    tk_img_holder: dict[str, Any] = {"photo": None, "img_id": None}

    nearest_filter = getattr(getattr(Image, "Resampling", Image), "NEAREST")

    def render_all() -> None:
        pil = Image.fromarray(img, mode="L").resize((canvas_w, canvas_h), nearest_filter)
        photo = ImageTk.PhotoImage(pil)
        tk_img_holder["photo"] = photo
        canvas.delete("all")
        tk_img_holder["img_id"] = canvas.create_image(0, 0, anchor=tk.NW, image=photo)

        # 1m 辅助网格
        x_min = math.ceil(ox)
        x_max = math.floor(ox + w * res)
        y_min = math.ceil(oy)
        y_max = math.floor(oy + h * res)
        for gx in range(x_min, x_max + 1):
            c_px, _ = world_to_pixel(gx, oy, origin_x=ox, origin_y=oy, resolution=res, height=h)
            x_c = c_px * scale
            canvas.create_line(x_c, 0, x_c, canvas_h, fill="#4477aa", dash=(2, 4))
            canvas.create_text(x_c + 4, 12, text=f"x={gx}m", anchor=tk.NW, fill="#2980b9", font=("Sans", 8))
        for gy in range(y_min, y_max + 1):
            _, r_px = world_to_pixel(ox, gy, origin_x=ox, origin_y=oy, resolution=res, height=h)
            y_c = r_px * scale
            canvas.create_line(0, y_c, canvas_w, y_c, fill="#4477aa", dash=(2, 4))
            canvas.create_text(4, y_c + 2, text=f"y={gy}m", anchor=tk.NW, fill="#2980b9", font=("Sans", 8))

        # 起点标注
        ec, er = world_to_pixel(entry_xy[0], entry_xy[1], origin_x=ox, origin_y=oy, resolution=res, height=h)
        canvas.create_oval(ec * scale - 7, er * scale - 7, ec * scale + 7, er * scale + 7, fill="#2ecc71", outline="#145a32", width=2)
        canvas.create_text(ec * scale + 10, er * scale - 8, text=f"起点({entry_xy[0]:.2f},{entry_xy[1]:.2f})", anchor=tk.NW, fill="#145a32", font=("Sans", 9, "bold"))

        # 黄色篮子标注
        bc, br = world_to_pixel(basket_xy[0], basket_xy[1], origin_x=ox, origin_y=oy, resolution=res, height=h)
        canvas.create_rectangle(bc * scale - 8, br * scale - 8, bc * scale + 8, br * scale + 8, fill="#f1c40f", outline="#b7950b", width=2)
        canvas.create_text(bc * scale + 10, br * scale - 8, text=f"黄篮({basket_xy[0]:.2f},{basket_xy[1]:.2f})", anchor=tk.NW, fill="#7d6608", font=("Sans", 9, "bold"))

        # 巡检多边形标注
        if patrol_pts:
            screen_pts = []
            for idx_p, (px, py) in enumerate(patrol_pts):
                pc, pr = world_to_pixel(px, py, origin_x=ox, origin_y=oy, resolution=res, height=h)
                sx, sy = pc * scale, pr * scale
                screen_pts.extend([sx, sy])
                canvas.create_oval(sx - 5, sy - 5, sx + 5, sy + 5, fill="#00bcd4", outline="#006064", width=2)
                canvas.create_text(sx + 7, sy - 7, text=f"P{idx_p + 1}", anchor=tk.NW, fill="#006064", font=("Sans", 9, "bold"))
            if len(patrol_pts) >= 2:
                canvas.create_line(*screen_pts, fill="#0097a7", width=2)
            if len(patrol_pts) >= 3:
                canvas.create_polygon(*screen_pts, outline="#00838f", fill="", width=2, dash=(6, 3))

    def canvas_event_to_rc(event) -> tuple[int, int]:
        cx = canvas.canvasx(event.x)
        cy = canvas.canvasy(event.y)
        col = int(round(cx / scale))
        row = int(round(cy / scale))
        col = max(0, min(w - 1, col))
        row = max(0, min(h - 1, row))
        return col, row

    def on_press(event) -> None:
        col, row = canvas_event_to_rc(event)
        mode = mode_var.get()
        if mode == "patrol":
            wx, wy = pixel_to_world(col, row, origin_x=ox, origin_y=oy, resolution=res, height=h)
            patrol_pts.append((wx, wy))
            status_var.set(f"已添加巡检角点 P{len(patrol_pts)} = ({wx:.2f}, {wy:.2f}) m；面积={polygon_area_m2(patrol_pts):.2f} m²")
            render_all()
            return
        undo_stack.append(img.copy())
        if len(undo_stack) > 30:
            undo_stack.pop(0)
        val = 0 if mode == "black" else 254
        apply_brush_circle(img, col, row, brush_var.get(), val)
        render_all()

    def on_drag(event) -> None:
        mode = mode_var.get()
        if mode == "patrol":
            return
        col, row = canvas_event_to_rc(event)
        val = 0 if mode == "black" else 254
        apply_brush_circle(img, col, row, brush_var.get(), val)
        render_all()

    def on_motion(event) -> None:
        col, row = canvas_event_to_rc(event)
        wx, wy = pixel_to_world(col, row, origin_x=ox, origin_y=oy, resolution=res, height=h)
        status_var.set(
            f"鼠标位置: map=({wx:+.2f}m, {wy:+.2f}m) | 像素=({col},{row}) 灰度={int(img[row, col])} | 巡检角点={len(patrol_pts)}个"
        )

    def do_undo() -> None:
        nonlocal img
        if mode_var.get() == "patrol" and patrol_pts:
            patrol_pts.pop()
            render_all()
            return
        if undo_stack:
            img = undo_stack.pop()
            render_all()

    def clear_patrol() -> None:
        patrol_pts.clear()
        render_all()
        status_var.set("已清空巡检多边形角点")

    def do_save() -> None:
        backup = pgm_path.with_name(pgm_path.name + ".orig_backup")
        if not backup.exists():
            shutil.copy2(pgm_path, backup)
        write_pgm_p5(pgm_path, img)
        new_sha = sha256_file(pgm_path)
        saved_boundary: Path | None = None
        if len(patrol_pts) >= 3:
            save_patrol_boundary(boundary_json, patrol_pts)
            saved_boundary = boundary_json
        update_mission_yaml_hashes_and_boundary(
            mission_yaml,
            pgm_sha256=new_sha,
            boundary_path=saved_boundary,
            boundary_points=patrol_pts if saved_boundary else None,
        )
        msg = (
            f"保存成功！\n"
            f"- 精修地图已写回: {pgm_path}\n"
            f"- 原始备份保留在: {backup}\n"
            f"- 新 SHA256 已自动同步到: {mission_yaml.name}\n"
        )
        if saved_boundary:
            msg += f"- 巡检多边形({len(patrol_pts)}点, {polygon_area_m2(patrol_pts):.2f}m²) 已保存到: {saved_boundary.name}\n"
        else:
            msg += "- 未绘制>=3点巡检多边形（巡检边界保持原配置）\n"
        msg += "\n提示：如 RViz/纯定位正开着，下次发车 Nav2 会自动加载最新精修地图。"
        messagebox.showinfo("保存完成", msg)
        status_var.set("已保存地图与巡检配置！")

    tk.Button(toolbar, text="撤销(Ctrl+Z)", command=do_undo, padx=8, pady=4).pack(side=tk.LEFT, padx=4)
    tk.Button(toolbar, text="清空巡检框", command=clear_patrol, padx=8, pady=4).pack(side=tk.LEFT, padx=4)
    tk.Button(toolbar, text="一键保存地图与巡检区", command=do_save, padx=12, pady=4, bg="#27ae60", fg="white", font=("Sans", 10, "bold")).pack(side=tk.RIGHT, padx=6)

    status_bar = tk.Label(root, textvariable=status_var, anchor=tk.W, padx=8, pady=4, relief=tk.SUNKEN)
    status_bar.pack(side=tk.BOTTOM, fill=tk.X)

    canvas.bind("<Button-1>", on_press)
    canvas.bind("<B1-Motion>", on_drag)
    canvas.bind("<Motion>", on_motion)
    root.bind("<Control-z>", lambda _e: do_undo())

    render_all()
    # 自动居中滚动到起点附近
    ec, er = world_to_pixel(entry_xy[0], entry_xy[1], origin_x=ox, origin_y=oy, resolution=res, height=h)
    canvas.xview_moveto(max(0.0, (ec * scale - 450) / max(1, canvas_w)))
    canvas.yview_moveto(max(0.0, (er * scale - 350) / max(1, canvas_h)))
    root.mainloop()
    return 0


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--mission-yaml", type=Path, default=DEFAULT_MISSION_YAML)
    parser.add_argument("--boundary-json", type=Path, default=DEFAULT_BOUNDARY_JSON)
    parser.add_argument("--scale", type=int, default=4, help="像素放大倍数（默认 4x）")
    parser.add_argument("--check-only", action="store_true", help="只读验证地图与配置可读性，不弹窗")
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    mission_doc = yaml.safe_load(args.mission_yaml.read_text(encoding="utf-8"))
    occ_yaml = Path(mission_doc["map"]["occupancy_yaml"])
    map_info = load_map_yaml(occ_yaml)
    img = read_pgm_p5(map_info["image_path"])
    if args.check_only:
        print(
            f"MAP EDITOR CHECK OK: {map_info['image_path']} shape={img.shape} "
            f"res={map_info['resolution']} origin=({map_info['origin_x']},{map_info['origin_y']}) "
            f"sha256={sha256_file(map_info['image_path'])[:12]}",
            flush=True,
        )
        return 0
    return launch_gui(args.mission_yaml, args.boundary_json, max(2, int(args.scale)))


if __name__ == "__main__":
    raise SystemExit(main())
