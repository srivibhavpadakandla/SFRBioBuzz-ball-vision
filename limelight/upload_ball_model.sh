#!/bin/bash
# Puts the ball detector on the Limelight as pipeline 1. Pipeline 0 (hive tags) is not touched.
# Plug the Limelight into this computer, wait about 20 seconds for the green light, then run:
#   limelight/upload_ball_model.sh [model folder] [limelight address]
set -euo pipefail

HERE="$(cd "$(dirname "$0")" && pwd)"
MODEL_DIR="${1:-$HERE/../TeamCode/src/main/assets/ball_model}"
API="http://${2:-limelight.local}:5807"
INDEX=1

shopt -s nullglob
MODELS=("$MODEL_DIR"/*.tflite)
if [[ ${#MODELS[@]} -ne 1 || ! -f "$MODEL_DIR/labels.txt" ]]; then
  echo "Need exactly one .tflite file and a labels.txt in $MODEL_DIR" >&2
  exit 1
fi

if ! curl -fsS -m 5 "$API/status" >/dev/null; then
  echo "Can't reach the Limelight at $API. Is it plugged in with the green light on?" >&2
  exit 1
fi

BACKUP="$HERE/backup_pipeline${INDEX}_$(date +%Y%m%d_%H%M%S).json"
curl -fsS -m 10 "$API/pipeline-atindex?index=$INDEX" -o "$BACKUP"
echo "Saved the old pipeline $INDEX settings to $BACKUP"

send() { # url, content type, file
  curl -fsS -m 60 -X POST -H "Content-Type: $2" --data-binary "@$3" "$1" >/dev/null
}
send "$API/upload-pipeline?index=$INDEX" application/json "$HERE/pipeline1_biobuzz_balls.json"
send "$API/upload-nn?type=detector&format=tflite&index=$INDEX" application/octet-stream "${MODELS[0]}"
send "$API/upload-nnlabels?type=detector&index=$INDEX" text/plain "$MODEL_DIR/labels.txt"
curl -fsS -m 10 -X POST "$API/pipeline-switch?index=$INDEX" >/dev/null
curl -fsS -m 10 -X POST "$API/reload-pipeline" >/dev/null

echo "Uploaded. Open http://${2:-limelight.local}:5801, pick pipeline $INDEX and hold a ball in view to check it."
