#!/usr/bin/env bash
set -euo pipefail

cd "$(dirname "${BASH_SOURCE[0]}")/.."

RIDES="${RIDES:-40}"
DAGGER_RIDES="${DAGGER_RIDES:-20}"
DAGGER_ROUNDS="${DAGGER_ROUNDS:-2}"
EPOCHS="${EPOCHS:-40}"
DATA_DIR="data/training"
MODEL="public/models/driving-policy.json"
PYTHON=".venv/bin/python"

step() {
  echo "[$(date '+%H:%M:%S')] $*"
}

train() {
  "$PYTHON" training/train.py --data "$DATA_DIR" --out "$MODEL" --epochs "$EPOCHS"
}

mkdir -p "$DATA_DIR" "$(dirname "$MODEL")"

step "ensure python environment"
if [ ! -x "$PYTHON" ] || ! "$PYTHON" -c "import torch, numpy" >/dev/null 2>&1; then
  step "creating .venv and installing training/requirements.txt"
  python3 -m venv .venv
  .venv/bin/pip install -r training/requirements.txt
fi

step "round 0: record expert rides ($RIDES)"
npx tsx scripts/record-driving.ts --round 0 --rides "$RIDES"

step "train on round 0"
train

round=1
while [ "$round" -le "$DAGGER_ROUNDS" ]; do
  step "DAgger round $round: record rides ($DAGGER_RIDES) with current model"
  npx tsx scripts/record-driving.ts --round "$round" --model "$MODEL" --rides "$DAGGER_RIDES"
  step "train on rounds 0..$round"
  train
  round=$((round + 1))
done

step "evaluate policy"
npx tsx scripts/eval-policy.ts --model "$MODEL" --out docs/ai-driver-results.md

step "done: model at $MODEL, results at docs/ai-driver-results.md"
