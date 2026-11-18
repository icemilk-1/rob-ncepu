"""Run staged PPO training with independent evaluation gates and immutable outputs."""

import argparse
import csv
import hashlib
import json
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from lite2_sim.rl.curriculum import STAGE_ORDER, STAGE_GATES, passes_gate


RL_CLI = ROOT / "lite2_sim/tools/navigation_rl.py"
DEFAULT_BASE = ROOT / "lite2_sim/runs/rl_20261113/tracking_refined_45/policy.zip"


def sha256(path):
    digest = hashlib.sha256()
    with Path(path).open("rb") as stream:
        for chunk in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(chunk)
    return digest.hexdigest()


class Runner:
    def __init__(self, args):
        self.args = args
        self.out = args.out.resolve()
        self.out.mkdir(parents=True, exist_ok=True)
        self.commands_path = self.out / "commands.jsonl"
        self.command_records = []

    def call(self, argv):
        command = [sys.executable, str(RL_CLI)] + [str(item) for item in argv]
        started = time.perf_counter()
        result = subprocess.run(command, cwd=str(ROOT), text=True,
                                stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
        record = {"argv": command, "returncode": result.returncode,
                  "wall_s": time.perf_counter() - started,
                  "stdout_tail": result.stdout[-6000:]}
        self.command_records.append(record)
        with self.commands_path.open("a", encoding="utf-8") as stream:
            stream.write(json.dumps(record, ensure_ascii=False) + "\n")
        if result.returncode:
            raise RuntimeError("Command failed (%d): %s\n%s" %
                               (result.returncode, " ".join(command), result.stdout[-6000:]))
        return result.stdout

    def evaluate(self, stage, model, output, seed):
        argv = ["evaluate", "--task", "curriculum", "--curriculum-stage", stage,
                "--out", output, "--seed", seed, "--episodes", self.args.gate_episodes,
                "--jobs", 1]
        if model is not None:
            argv.extend(["--model", model])
        self.call(argv)
        return json.loads((Path(output) / "evaluation.json").read_text(encoding="utf-8"))

    def run(self):
        base = self.args.base_model.resolve()
        if not base.is_file():
            raise FileNotFoundError("Base checkpoint not found: " + str(base))
        record = {
            "schema_version": 1, "task": "P3.2 curriculum training",
            "base_model": str(base), "base_model_sha256": sha256(base),
            "stages_requested": self.args.stages, "steps_per_round": self.args.steps_per_stage,
            "rounds_per_stage_max": self.args.rounds_per_stage,
            "gate_episodes": self.args.gate_episodes,
            "training_seed_base": self.args.training_seed,
            "validation_seed_base": self.args.validation_seed,
            "gate_specs": {name: STAGE_GATES[name] for name in self.args.stages},
            "stages": [], "promotion_source": "held-out evaluation only; training reward is not a gate",
        }
        (self.out / "curriculum_manifest.json").write_text(
            json.dumps(record, indent=2), encoding="utf-8")
        current_model = base
        metrics_rows = []
        halted = False
        for stage_index, stage in enumerate(self.args.stages):
            stage_dir = self.out / ("stage_" + stage)
            stage_dir.mkdir(exist_ok=True)
            validation_seed = self.args.validation_seed + stage_index * 1000
            baseline_eval = self.evaluate(stage, current_model,
                                          stage_dir / "baseline_validation", validation_seed)
            stage_record = {"stage": stage, "initial_model": str(current_model),
                            "initial_validation": baseline_eval["aggregate"], "rounds": []}
            passed = False
            for round_index in range(self.args.rounds_per_stage):
                round_dir = stage_dir / ("round_%02d" % (round_index + 1))
                round_dir.mkdir(exist_ok=True)
                model_path = round_dir / "policy.zip"
                train_argv = ["train", "--task", "curriculum", "--curriculum-stage", stage,
                              "--out", round_dir, "--steps", self.args.steps_per_stage,
                              "--jobs", self.args.jobs,
                              "--seed", self.args.training_seed + stage_index * 1000 + round_index]
                if current_model is not None:
                    train_argv.extend(["--model", current_model])
                self.call(train_argv)
                candidate = self.evaluate(stage, model_path,
                                          round_dir / "validation", validation_seed)
                passed, reasons = passes_gate(stage, candidate["aggregate"])
                round_record = {"round": round_index + 1,
                                "requested_timesteps": self.args.steps_per_stage,
                                "training_manifest": str(round_dir / "training_manifest.json"),
                                "model": str(model_path), "model_sha256": sha256(model_path),
                                "validation": candidate["aggregate"],
                                "gate_passed": passed, "gate_failure_reasons": reasons}
                stage_record["rounds"].append(round_record)
                with (round_dir / "training_metrics.csv").open(newline="", encoding="utf-8") as stream:
                    metrics_rows.extend(csv.DictReader(stream))
                if passed:
                    current_model = model_path
                    stage_record["promoted_model"] = str(model_path)
                    break
                current_model = model_path
            stage_record["stage_passed"] = passed
            record["stages"].append(stage_record)
            (self.out / "curriculum_manifest.json").write_text(
                json.dumps(record, indent=2), encoding="utf-8")
            if not passed:
                record["halted_after_stage"] = stage
                record["halt_reason"] = "independent stage validation did not pass; later stages were not promoted"
                halted = True
                break
        final_dir = self.out / "evaluation"
        final_dir.mkdir(exist_ok=True)
        final_eval = self.evaluate("S3", current_model, final_dir / "heldout_S3",
                                   self.args.heldout_seed) if not halted and "S3" in self.args.stages else None
        record["final_model"] = str(current_model)
        record["final_model_sha256"] = sha256(current_model)
        record["final_heldout_S3"] = None if final_eval is None else final_eval["aggregate"]
        record["completed_all_requested_stages"] = not halted and len(record["stages"]) == len(self.args.stages)
        with (self.out / "training_metrics.csv").open("w", newline="", encoding="utf-8") as stream:
            if metrics_rows:
                writer = csv.DictWriter(stream, fieldnames=list(metrics_rows[0]))
                writer.writeheader()
                writer.writerows(metrics_rows)
            else:
                stream.write("timesteps,stage,env_index,sim_time_s,reward\n")
        (self.out / "curriculum_manifest.json").write_text(
            json.dumps(record, indent=2), encoding="utf-8")
        print(json.dumps({"final_model": str(current_model),
                          "all_stages_passed": record["completed_all_requested_stages"],
                          "halted_after_stage": record.get("halted_after_stage"),
                          "final_heldout_S3": record["final_heldout_S3"]}, indent=2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--out", type=Path, default=ROOT / "navigation_benchmark/results/p3_2_ppo_training")
    parser.add_argument("--base-model", type=Path, default=DEFAULT_BASE)
    parser.add_argument("--stages", nargs="+", choices=STAGE_ORDER, default=list(STAGE_ORDER))
    parser.add_argument("--steps-per-stage", type=int, default=16384)
    parser.add_argument("--rounds-per-stage", type=int, default=2)
    parser.add_argument("--gate-episodes", type=int, default=5)
    parser.add_argument("--jobs", type=int, default=2)
    parser.add_argument("--training-seed", type=int, default=20270)
    parser.add_argument("--validation-seed", type=int, default=40270)
    parser.add_argument("--heldout-seed", type=int, default=60270)
    args = parser.parse_args()
    if min(args.steps_per_stage, args.rounds_per_stage, args.gate_episodes, args.jobs) < 1:
        parser.error("step, round, episode and job counts must be positive")
    if len(set(args.stages)) != len(args.stages):
        parser.error("curriculum stages must not repeat")
    if args.stages != sorted(args.stages, key=STAGE_ORDER.index):
        parser.error("curriculum stages must follow S0 -> S4 order")
    Runner(args).run()


if __name__ == "__main__":
    main()
