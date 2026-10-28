import argparse
import glob
import json
import math
import os
import random
import time
from datetime import datetime, timezone

import numpy as np
import torch
from torch import nn

OUTPUT_NAMES = ["steeringAngle", "acceleration"]
STEERING_LOSS_WEIGHT = 3.0
STD_FLOOR = 1e-6
BATCH_SIZE = 512
VAL_FRACTION = 0.1


def parse_args():
    parser = argparse.ArgumentParser(description="Train the Veylo MLP driving policy")
    parser.add_argument("--data", default="data/training")
    parser.add_argument("--out", default="public/models/driving-policy.json")
    parser.add_argument("--epochs", type=int, default=40)
    parser.add_argument("--hidden", type=int, default=96)
    parser.add_argument("--layers", type=int, default=3)
    parser.add_argument("--seed", type=int, default=7)
    parser.add_argument("--max-minutes", type=float, default=4.0)
    parser.add_argument("--lr", type=float, default=1e-3)
    parser.add_argument("--device", default="cpu", choices=["cpu", "mps"])
    return parser.parse_args()


def load_manifest(data_dir):
    path = os.path.join(data_dir, "manifest.json")
    with open(path) as handle:
        return json.load(handle)


def resolve_round_files(data_dir, manifest):
    names = manifest.get("rounds") or []
    files = []
    for name in names:
        candidate = name if os.path.isabs(name) else os.path.join(data_dir, name)
        if not os.path.exists(candidate) and not name.endswith(".jsonl"):
            candidate += ".jsonl"
        if os.path.exists(candidate):
            files.append(candidate)
    if not files:
        files = sorted(glob.glob(os.path.join(data_dir, "round-*.jsonl")))
    if not files:
        raise SystemExit(f"no round-*.jsonl files found in {data_dir}")
    return files


def load_samples(files, feature_count):
    features = []
    targets = []
    dropped = 0
    for path in files:
        with open(path) as handle:
            for line in handle:
                line = line.strip()
                if not line:
                    continue
                try:
                    row = json.loads(line)
                    values = row["features"]
                    steering = row["steeringAngle"]
                    acceleration = row["acceleration"]
                except (ValueError, KeyError, TypeError):
                    dropped += 1
                    continue
                if len(values) != feature_count:
                    dropped += 1
                    continue
                combined = list(values) + [steering, acceleration]
                if not all(isinstance(v, (int, float)) and math.isfinite(v) for v in combined):
                    dropped += 1
                    continue
                features.append(values)
                targets.append([steering, acceleration])
    if not features:
        raise SystemExit("no valid training samples")
    return (
        np.asarray(features, dtype=np.float64),
        np.asarray(targets, dtype=np.float64),
        dropped,
    )


def standardize(values):
    mean = values.mean(axis=0)
    std = np.maximum(values.std(axis=0), STD_FLOOR)
    return mean, std


def build_model(input_size, hidden, layers):
    modules = []
    size = input_size
    for _ in range(layers):
        modules.append(nn.Linear(size, hidden))
        modules.append(nn.Tanh())
        size = hidden
    modules.append(nn.Linear(size, 2))
    return nn.Sequential(*modules)


def weighted_mse(prediction, target, weights):
    return (((prediction - target) ** 2) * weights).mean()


def significant(value):
    return float(f"{value:.6g}")


def round_nested(array):
    return np.vectorize(significant)(array).tolist()


def export_model(model, feature_names, in_mean, in_std, out_mean, out_std, sample_count, path):
    linears = [m for m in model if isinstance(m, nn.Linear)]
    layers = []
    for index, linear in enumerate(linears):
        is_last = index == len(linears) - 1
        layers.append(
            {
                "weights": round_nested(linear.weight.detach().cpu().numpy()),
                "biases": round_nested(linear.bias.detach().cpu().numpy()),
                "activation": "linear" if is_last else "tanh",
            }
        )
    payload = {
        "version": 1,
        "featureNames": feature_names,
        "inputNormalization": {"mean": round_nested(in_mean), "std": round_nested(in_std)},
        "outputNames": OUTPUT_NAMES,
        "outputNormalization": {"mean": round_nested(out_mean), "std": round_nested(out_std)},
        "layers": layers,
        "trainedAt": datetime.now(timezone.utc).isoformat(timespec="seconds"),
        "trainingSampleCount": sample_count,
    }
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    with open(path, "w") as handle:
        json.dump(payload, handle, separators=(",", ":"))
        handle.write("\n")
    return os.path.getsize(path)


def main():
    args = parse_args()
    started = time.time()

    random.seed(args.seed)
    np.random.seed(args.seed)
    torch.manual_seed(args.seed)
    torch.set_num_threads(max(1, min(4, os.cpu_count() or 1)))

    manifest = load_manifest(args.data)
    feature_names = manifest["featureNames"]
    files = resolve_round_files(args.data, manifest)
    inputs, targets, dropped = load_samples(files, len(feature_names))
    sample_count = len(inputs)
    print(f"loaded {sample_count} samples from {len(files)} files, dropped {dropped} invalid rows")

    in_mean, in_std = standardize(inputs)
    out_mean, out_std = standardize(targets)
    x_all = ((inputs - in_mean) / in_std).astype(np.float32)
    y_all = ((targets - out_mean) / out_std).astype(np.float32)

    permutation = np.random.RandomState(args.seed).permutation(sample_count)
    val_count = max(1, int(sample_count * VAL_FRACTION)) if sample_count > 1 else 0
    val_index = permutation[:val_count]
    train_index = permutation[val_count:]
    if len(train_index) == 0:
        train_index = val_index

    device = torch.device(args.device)
    x_train = torch.from_numpy(x_all[train_index]).to(device)
    y_train = torch.from_numpy(y_all[train_index]).to(device)
    x_val = torch.from_numpy(x_all[val_index]).to(device)
    y_val = torch.from_numpy(y_all[val_index]).to(device)

    model = build_model(len(feature_names), args.hidden, args.layers).to(device)
    parameter_count = sum(p.numel() for p in model.parameters())
    optimizer = torch.optim.Adam(model.parameters(), lr=args.lr)
    scheduler = torch.optim.lr_scheduler.CosineAnnealingLR(optimizer, T_max=max(1, args.epochs))
    weights = torch.tensor([STEERING_LOSS_WEIGHT, 1.0], device=device)
    generator = torch.Generator().manual_seed(args.seed)

    print(f"model: {args.layers}x{args.hidden} tanh, {parameter_count} parameters, device {args.device}")
    deadline = started + args.max_minutes * 60.0
    report_every = max(1, args.epochs // 10)

    for epoch in range(1, args.epochs + 1):
        model.train()
        order = torch.randperm(len(x_train), generator=generator).to(device)
        total = 0.0
        batches = 0
        for start in range(0, len(order), BATCH_SIZE):
            batch = order[start : start + BATCH_SIZE]
            optimizer.zero_grad()
            loss = weighted_mse(model(x_train[batch]), y_train[batch], weights)
            loss.backward()
            optimizer.step()
            total += loss.item()
            batches += 1
        scheduler.step()

        timed_out = time.time() >= deadline
        if epoch % report_every == 0 or epoch == args.epochs or timed_out:
            model.eval()
            with torch.no_grad():
                val_loss = weighted_mse(model(x_val), y_val, weights).item()
            print(f"epoch {epoch:3d}/{args.epochs}  train {total / batches:.5f}  val {val_loss:.5f}")
        if timed_out:
            print(f"stopped early at epoch {epoch}: reached --max-minutes {args.max_minutes}")
            break

    model.eval()
    with torch.no_grad():
        val_prediction = model(x_val).cpu().numpy().astype(np.float64)
    val_target = y_val.cpu().numpy().astype(np.float64)
    rmse = np.sqrt(((val_prediction - val_target) ** 2).mean(axis=0)) * out_std
    print(f"val RMSE: steering {math.degrees(rmse[0]):.3f} deg ({rmse[0]:.5f} rad), acceleration {rmse[1]:.4f} m/s^2")
    print(f"output std: steering {math.degrees(out_std[0]):.3f} deg, acceleration {out_std[1]:.4f} m/s^2")

    model.cpu()
    size = export_model(model, feature_names, in_mean, in_std, out_mean, out_std, sample_count, args.out)
    print(f"parameters: {parameter_count}")
    print(f"wrote {args.out} ({size / 1024:.1f} KB) in {time.time() - started:.1f}s")


if __name__ == "__main__":
    main()
