#!/usr/bin/env bash
set -euo pipefail
# ---- User-editable settings: pinned official revision ----
MODEL_COMMIT="680fa925cd00db7e2628563d2edc5540963045de"
ROS_COMMIT="cf618ec0978d4e410728c2bdaf9ecf3b2e5e0252"
# ---- Downloads only; no package installation or service commands ----
SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MODEL_URL="https://raw.githubusercontent.com/agilexrobotics/agx_arm_urdf/$MODEL_COMMIT"
FILES=(piper_l/meshes/base_link.stl piper_l/meshes/link1.stl piper_l/meshes/link2.stl
       piper_l/meshes/link3.stl piper_l/meshes/link4.stl piper_l/meshes/link5.stl
       piper_l/meshes/link6.stl piper_l/meshes/flange.stl
       agx_gripper/meshes/gripper_base.stl agx_gripper/meshes/gripper_link1.stl
       agx_gripper/meshes/gripper_link2.stl)
for asset in "${FILES[@]}"; do
  destination="$SCRIPT_DIR/vendor/assets/$asset"
  mkdir -p "$(dirname "$destination")"
  curl --fail --silent --show-error --location --max-time 60 "$MODEL_URL/$asset" --output "$destination"
done
curl --fail --silent --show-error --location --max-time 30 \
  "$MODEL_URL/piper_l/urdf/piper_l_with_gripper_description.xacro" \
  --output "$SCRIPT_DIR/vendor/piper_l_with_gripper_description.xacro"
curl --fail --silent --show-error --location --max-time 30 \
  "https://raw.githubusercontent.com/agilexrobotics/agx_arm_ros/$ROS_COMMIT/src/agx_arm_moveit/config/agx_arm.srdf.xacro" \
  --output "$SCRIPT_DIR/vendor/agx_arm.srdf.xacro"
curl --fail --silent --show-error --location --max-time 30 \
  "https://raw.githubusercontent.com/agilexrobotics/agx_arm_ros/$ROS_COMMIT/LICENSE" \
  --output "$SCRIPT_DIR/vendor/LICENSE.agx_arm_ros"
echo "Official collision meshes/assembly/SRDF downloaded. No hardware connected."
