# Learned driver training

Imitation learning of the classical Veylo controller into a small tanh MLP (steering angle, acceleration).

```bash
npm run train-driver
```

- Round 0 records the expert with noise, then `train.py` fits the MLP.
- DAgger rounds 1 and 2 re-record rides with the current model, relabel with the expert, and retrain on all rounds.
- Data lands in `data/training/` (gitignored); the model lands in `public/models/driving-policy.json`.
- `scripts/eval-policy.ts` writes the comparison to `docs/ai-driver-results.md`.
- Env overrides: `RIDES`, `DAGGER_RIDES`, `DAGGER_ROUNDS`, `EPOCHS`. Python deps live in `.venv` (`training/requirements.txt`).
