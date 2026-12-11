#!/usr/bin/env bash
# Record the topics needed to replay one grasp experiment.
#
# Usage:
#   sim/scripts/tools/record_bag.sh [output_dir]
#   sim/scripts/tools/record_bag.sh [output_dir] [topic ...]
#
# Default output: bags/grasp_<timestamp>
# Stop with Ctrl-C; rosbag2 closes the bag cleanly.

set -euo pipefail

repoRoot="$(cd "$(dirname "${BASH_SOURCE[0]}")/../../.." && pwd)"
output="${1:-${repoRoot}/bags/grasp_$(date +%Y%m%d_%H%M%S)}"
if [[ -d "${output}" ]]; then
    echo "output already exists: ${output}" >&2
    exit 1
fi

defaultTopics=(
    /odom_world
    /joint_states
    /grasp/state
    /grasp/ee_pose
    /grasp/tip_pose
    /grasp/command
    /control/uam_cmd
    /control/attitude_cmd
    /perception/object_pose
    /tracking/output
    /pose_estimation/output
    /tf
    /tf_static
)

shift || true
if [[ $# -gt 0 ]]; then
    topics=("$@")
else
    topics=("${defaultTopics[@]}")
fi

mkdir -p "$(dirname "${output}")"
echo "recording to ${output}"
echo "topics: ${topics[*]}"
exec ros2 bag record -o "${output}" "${topics[@]}"