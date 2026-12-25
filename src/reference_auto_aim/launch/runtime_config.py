"""Build the reference algorithm's runtime files from the original project.

The conversion changes only file formats. Camera intrinsics, distortion,
installation rotation and camera/muzzle translations remain sourced from the
original bringup/calib.yaml on every launch.
"""

from __future__ import annotations

import datetime as _datetime
import math
from pathlib import Path

import yaml


def _matrix(values, rows, cols):
    flat = ", ".join(f"{float(value):.12g}" for value in values)
    return (
        "!!opencv-matrix\n"
        f"  rows: {rows}\n"
        f"  cols: {cols}\n"
        "  dt: d\n"
        f"  data: [ {flat} ]"
    )


def _rotation(roll, pitch, yaw):
    cr, sr = math.cos(roll), math.sin(roll)
    cp, sp = math.cos(pitch), math.sin(pitch)
    cy, sy = math.cos(yaw), math.sin(yaw)
    rx = ((1.0, 0.0, 0.0), (0.0, cr, -sr), (0.0, sr, cr))
    ry = ((cp, 0.0, sp), (0.0, 1.0, 0.0), (-sp, 0.0, cp))
    rz = ((cy, -sy, 0.0), (sy, cy, 0.0), (0.0, 0.0, 1.0))

    def multiply(left, right):
        return tuple(
            tuple(sum(left[row][k] * right[k][column] for k in range(3))
                  for column in range(3))
            for row in range(3)
        )

    return multiply(rz, multiply(ry, rx))


def _flatten(matrix):
    return tuple(value for row in matrix for value in row)


def convert_calibration(calibration_file: Path, output_file: Path) -> None:
    raw = yaml.safe_load(calibration_file.read_text(encoding="utf-8"))
    pnp = raw["pnp_solver"]["ros__parameters"]
    camera_info = pnp["camera_info"]
    publish_tf = raw["publish_tf"]["ros__parameters"]
    muzzle = raw["aim_command"]["ros__parameters"]

    # The original project defines the camera optical axes relative to the
    # gimbal as (right, down, forward) -> (forward, left, up).
    camera_to_gun_axes = (
        (0.0, 0.0, 1.0),
        (-1.0, 0.0, 0.0),
        (0.0, -1.0, 0.0),
    )
    installation = _rotation(
        float(publish_tf["camera_roll_offset"]),
        float(publish_tf["camera_pitch_offset"]),
        float(publish_tf["camera_yaw_offset"]),
    )
    rotation = tuple(
        tuple(sum(installation[row][k] * camera_to_gun_axes[k][column]
                  for k in range(3))
              for column in range(3))
        for row in range(3)
    )

    # Both points are expressed in the same original gimbal frame. The
    # reference algorithm uses the muzzle as its local origin.
    translation = (
        float(publish_tf["camera_x"]) - float(muzzle["muzzle_x"]),
        float(publish_tf["camera_y"]) - float(muzzle["muzzle_y"]),
        float(publish_tf["camera_z"]) - float(muzzle["muzzle_z"]),
    )

    armor = pnp.get("armor", {})
    text = "\n".join(
        [
            "%YAML:1.0",
            "---",
            "# Generated from the original project's bringup/calib.yaml.",
            f"# Source: {calibration_file}",
            "coordinate_convention: original_calibration",
            "K: " + _matrix(camera_info["k"], 3, 3),
            "D: " + _matrix(camera_info["d"], 1, len(camera_info["d"])),
            "R_c2i: " + _matrix(_flatten(rotation), 3, 3),
            "T_c2i: " + _matrix(translation, 3, 1),
            "# Original armor geometry (the reference CoordTransformer uses "
            "its own fixed PnP geometry).",
            f"armor_small_width: {float(armor.get('small_width', 0.135)):.12g}",
            f"armor_large_width: {float(armor.get('large_width', 0.228)):.12g}",
            f"armor_height: {float(armor.get('height', 0.056)):.12g}",
            "",
        ]
    )
    output_file.write_text(text, encoding="utf-8")


def _replace_config_values(base: str, replacements: dict[str, str]) -> str:
    pending = dict(replacements)
    result = []
    for line in base.splitlines():
        stripped = line.strip()
        if stripped and not stripped.startswith("#") and "=" in stripped:
            key = stripped.split("=", 1)[0].strip()
            if key in pending:
                result.append(f"{key}={pending.pop(key)}")
                continue
        result.append(line)
    result.extend(f"{key}={value}" for key, value in pending.items())
    return "\n".join(result) + "\n"


def prepare_runtime(
    calibration_file: Path,
    detector_file: Path,
    reference_root: Path,
    source: str,
    run_root: Path,
    debug: bool,
) -> tuple[Path, Path]:
    stamp = _datetime.datetime.now(_datetime.timezone.utc).strftime(
        "%Y%m%d_%H%M%S_%f")
    run_dir = run_root / f"run_{stamp}"
    run_dir.mkdir(parents=True, exist_ok=False)

    camera_file = run_dir / "original_calibration.yml"
    convert_calibration(calibration_file, camera_file)

    detector_raw = yaml.safe_load(detector_file.read_text(encoding="utf-8"))
    detector = detector_raw["armor_detector"]["ros__parameters"]
    camera = detector["camera"]

    model = reference_root / "asset/models/SZU0526_orin_fp16.engine"
    planner = reference_root / "asset/plannerParam/planner_param_shaobing.yml"
    base = (reference_root / "config/vision.cfg").read_text(encoding="utf-8")
    replacements = {
        "source": source,
        "port": "ROS2",
        "camera_width": str(int(camera["width"])),
        "camera_height": str(int(camera["height"])),
        "camera_offset_x": "0",
        "camera_offset_y": "0",
        "camera_exposure_time_us": str(float(camera["exposure_time"])),
        "camera_gain_db": str(float(camera["gain"])),
        "camera_frame_rate": str(float(camera["frame_rate"])),
        "camera_buffer_count": str(int(camera["buffer_count"])),
        "camera_bayer_quality": str(int(camera["bayer_quality"])),
        "camera_grab_timeout_ms": str(int(camera["grab_timeout_ms"])),
        "model": str(model),
        "camera_para": str(camera_file),
        "planner_para": str(planner),
        "sensor_show_image": "false",
        "detect_show_image": "false",
        "corner_refine_show_image": "false",
        "planner_show_image": "true" if debug else "false",
        "world_xyz_plot_show_image": "false",
        "angle_plot_show_image": "false",
    }
    vision_file = run_dir / "vision.cfg"
    vision_file.write_text(_replace_config_values(base, replacements), encoding="utf-8")
    return vision_file, camera_file
