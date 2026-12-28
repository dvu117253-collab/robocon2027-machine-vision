#!/usr/bin/env bash
# Collect the hand-in folder. Usage: package.sh Team20_Phantom MISSION_RUN MATCH_RUN [PYTHON_WITH_DOCX]
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"; team="$1"; run="$2"; match="$3"; py="${4:-python3}"; out="$root/../submission/$team"
[[ ! -e "$out" ]] || { echo "$out exists; move it away first" >&2; exit 2; }
"$py" "$root/report/build_report.py"
mkdir -p "$out/code/robocon_slam_nav"
encode(){
gst-launch-1.0 -q filesrc location="$1" ! decodebin ! videoconvert ! x264enc bitrate=3500 speed-preset=medium ! video/x-h264,profile=high ! h264parse ! mp4mux faststart=true ! filesink location="$2"; rm -f "$1"
}
a="$(mktemp --suffix=.mp4)"; b="$(mktemp --suffix=.mp4)"
python3 "$root/report/make_video.py" "$run" "$a"; python3 "$root/report/make_match_video.py" "$match" "$b"
encode "$a" "$out/mission_video.mp4" & p1=$!; encode "$b" "$out/match_video.mp4" & p2=$!; wait $p1; wait $p2
cp "$root/report/BaoCao_FinalProject.docx" "$out/"
cd "$root"; cp -r *.py *.md run.sh config launch sim match tests results report "$out/code/robocon_slam_nav/"
find "$out" -name __pycache__ -prune -exec rm -r {} +; rm -f "$out/code/robocon_slam_nav/report/BaoCao_FinalProject.docx"
du -sh "$out"; ls "$out"
