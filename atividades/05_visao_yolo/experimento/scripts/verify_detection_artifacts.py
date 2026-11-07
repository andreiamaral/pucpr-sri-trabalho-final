#!/usr/bin/env python3
"""Final, standard-library provenance checks; never loads models or private media.

Reads only this experiment root. Writes resultados/provenance_checks.json and
returns 1 when required final evidence is missing or inconsistent. RGB duplicate
checks use frozen inventory hashes; this script does not decode JPEG/PNG pixels.
The independent audit is responsible for recomputing those RGB hashes.
"""
import argparse
from collections import Counter, defaultdict
import datetime as dt
import hashlib
import json
import math
import os
from pathlib import Path, PurePosixPath
import sys


ROOT_DEFAULT = Path(__file__).resolve().parents[1]
RUNTIME = "/home/andre/puc_simulators/a06_yolo_runtime_20261018/venv"
CLASSES = ["helmet", "gloves", "vest", "boots", "goggles", "none", "Person",
           "no_helmet", "no_goggle", "no_gloves", "no_boots"]
EXCLUDED_DIRECTORY_NAMES = {"__pycache__", "venv", ".venv", "pip_cache", "cache", ".cache", "ultralytics_config"}


def no_constant(value):
    raise ValueError("Nonfinite JSON constant: " + value)


def parse_json(text):
    return json.loads(text, parse_constant=no_constant)


def utc(value):
    result = dt.datetime.fromisoformat(value.replace("Z", "+00:00"))
    if result.tzinfo is None:
        raise ValueError("Timestamp must include its time zone")
    return result


def number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value)


def ratio(numerator, denominator):
    return numerator / denominator if denominator else None


def equal_number(left, right):
    if left is None or right is None:
        return left is right
    return number(left) and number(right) and math.isclose(left, right, rel_tol=1e-10, abs_tol=1e-12)


class Verifier:
    def __init__(self, root):
        self.root = root.resolve(strict=True)
        self.checks = []
        self.hashes = {}
        self.notes = []
        self.attempts = {}
        self.excluded_raw_paths = []

    def check(self, name, passed, detail=None):
        row = {"name": name, "passed": bool(passed)}
        if detail is not None:
            row["detail"] = detail
        self.checks.append(row)
        return bool(passed)

    def path(self, relative):
        if not isinstance(relative, str) or not relative or "\\" in relative:
            raise ValueError("Expected a nonempty POSIX relative artifact path")
        posix = PurePosixPath(relative)
        if posix.is_absolute() or ".." in posix.parts or ":" in relative:
            raise ValueError("Artifact path must stay inside the experiment: " + relative)
        path = self.root.joinpath(*posix.parts)
        if not path.resolve().is_relative_to(self.root):
            raise ValueError("Artifact resolves outside the experiment: " + relative)
        return path

    def hash_file(self, relative, role="critical", expected=None):
        path = self.path(relative)
        if relative not in self.hashes:
            before = path.stat()
            if not path.is_file():
                raise ValueError("Not a regular file: " + relative)
            digest = hashlib.sha256()
            with path.open("rb") as stream:
                for chunk in iter(lambda: stream.read(1024 * 1024), b""):
                    digest.update(chunk)
            after = path.stat()
            if (before.st_size, before.st_mtime_ns) != (after.st_size, after.st_mtime_ns):
                raise ValueError("File changed while hashing: " + relative)
            self.hashes[relative] = {"path": relative, "sha256": digest.hexdigest(), "size_bytes": after.st_size,
                                     "roles": []}
        entry = self.hashes[relative]
        if role not in entry["roles"]:
            entry["roles"].append(role)
        if expected is not None and entry["sha256"] != expected:
            raise ValueError("SHA-256 mismatch: " + relative)
        return entry["sha256"]

    def read(self, relative):
        self.hash_file(relative)
        return parse_json(self.path(relative).read_text(encoding="utf-8-sig"))

    def lines(self, relative):
        self.hash_file(relative)
        return [parse_json(line) for line in self.path(relative).read_text(encoding="utf-8-sig").splitlines() if line.strip()]

    def stage(self, name, function):
        try:
            function()
        except (OSError, ValueError, TypeError, KeyError, IndexError, AttributeError, ZeroDivisionError) as exc:
            self.check(name + ": evidence available and readable", False, f"{type(exc).__name__}: {exc}")

    def dataset(self):
        self.manifest = self.read("resultados/dataset_manifest_selected.json")
        self.original = self.read("resultados/dataset_inventory_original.json")
        self.protocol = self.read("resultados/predeclared_protocol.json")
        exclusions = self.read("resultados/dataset_exclusions.json")
        rows, original_rows = self.manifest["images"], self.original["images"]
        keys, original_keys = [row["image_path"] for row in rows], [row["image_path"] for row in original_rows]
        self.check("dataset classes preserve the eleven official IDs", self.manifest["classes"] == self.original["classes"] == CLASSES)
        self.check("unique selected and original image paths", len(keys) == len(set(keys)) and len(original_keys) == len(set(original_keys)))
        excluded = [row["image_path"] for row in exclusions["excluded_images"]]
        selected_excluded = [row["image_path"] for row in self.manifest["excluded_images"]]
        original_lookup = {row["image_path"]: row for row in original_rows}
        self.check("seven exclusions match selected manifest", len(excluded) == len(set(excluded)) == 7 and excluded == selected_excluded)
        self.check("exclusions are original training images, not selected", all(key in original_lookup and original_lookup[key]["split"] == "train" and key not in keys for key in excluded))
        expected = [row for row in original_rows if row["image_path"] not in set(excluded)]
        self.check("selected rows equal original rows minus reviewed exclusions", rows == expected)
        self.check("original and selected split counts", Counter(row["split"] for row in original_rows) == {"train": 1132, "val": 143, "test": 141}
                   and Counter(row["split"] for row in rows) == {"train": 1125, "val": 143, "test": 141})
        self.check("selected inventory SHA-256", self.manifest["source_inventory_sha256"] == self.hash_file("resultados/dataset_inventory_original.json"))
        self.check("selected manifest SHA-256 frozen in protocol", self.protocol["dataset_manifest_sha256"] == self.hash_file("resultados/dataset_manifest_selected.json"))
        errors = []
        for row in rows:
            for key, digest_key, role in (("image_path", "image_sha256", "selected_image"), ("label_path", "label_sha256", "selected_label")):
                try:
                    self.hash_file(row[key], role, row[digest_key])
                except (OSError, ValueError) as exc:
                    errors.append(str(exc))
        self.check("all selected image and label bytes match manifest", not errors, {"images": len(rows), "labels": len(rows), "errors": errors})
        preserved_errors = []
        for key in excluded:
            row = original_lookup[key]
            for path_key, hash_key in (("image_path", "image_sha256"), ("label_path", "label_sha256")):
                try:
                    self.hash_file(row[path_key], "excluded_but_preserved_original", row[hash_key])
                except (OSError, ValueError) as exc:
                    preserved_errors.append(str(exc))
        self.check("all seven excluded images and labels remain unchanged in originals", not preserved_errors, preserved_errors)
        for field in ("image_sha256", "rgb_sha256"):
            groups = defaultdict(list)
            for row in rows:
                digest = row[field]
                if not isinstance(digest, str) or len(digest) != 64 or any(c not in "0123456789abcdef" for c in digest):
                    raise ValueError("Invalid " + field + " for " + row["image_path"])
                groups[digest].append({"image_path": row["image_path"], "split": row["split"]})
            duplicates = [{"sha256": digest, "members": members} for digest, members in groups.items() if len(members) > 1]
            self.check("no selected duplicates or split overlap: " + field, not duplicates, duplicates)
        self.notes.append("RGB duplicate absence uses frozen RGB hashes tied to byte-verified image files and the source inventory; no RGB pixels are decoded by this stdlib verifier.")
        data = self.read("datasets/selected.yaml")  # Producer writes JSON, valid YAML.
        self.check("dataset configuration class IDs", data["names"] == CLASSES)
        for split in ("train", "val", "test"):
            relative = "datasets/" + split + ".txt"
            self.hash_file(relative)
            actual = self.path(relative).read_text(encoding="utf-8-sig").splitlines()
            expected_lines = ["./" + row["image_path"].removeprefix("datasets/") for row in rows if row["split"] == split]
            self.check("dataset list preserves frozen " + split + " membership", data[split] == split + ".txt" and actual == expected_lines)
        self.dataset_config = data

    def history_and_downloads(self):
        previous = self.read("resultados/protocol_history/v1_predeclared_protocol.json")
        old_manifest = self.read("resultados/protocol_history/v1_dataset_manifest_selected.json")
        self.hash_file("resultados/protocol_history/v1_selected.yaml")
        for split in ("train", "val", "test"):
            self.hash_file("resultados/protocol_history/v1_" + split + ".txt")
        self.check("protocol v2 links to preserved v1", self.protocol["revision"] == self.manifest["revision"] == 2
                   and self.protocol["previous_protocol_sha256"] == self.hash_file("resultados/protocol_history/v1_predeclared_protocol.json")
                   and previous["dataset_manifest_sha256"] == self.hash_file("resultados/protocol_history/v1_dataset_manifest_selected.json"))
        unchanged = ("train", "inference", "evaluation", "model", "model_sha256", "seed", "checkpoint_selection")
        self.check("protocol revision changed no model or training/evaluation settings", all(previous[key] == self.protocol[key] for key in unchanged))
        self.check("v1 manifest retained the original images", old_manifest["images"] == self.original["images"])
        self.check("dataset revision precedes protocol freeze", utc(self.manifest["selected_utc"]) <= utc(self.protocol["declared_utc"]))
        downloads = self.read("resultados/download_manifest.json")
        models = [row for row in downloads if row["kind"] == "pretrained_model"]
        archives = [row for row in downloads if row["kind"] == "dataset"]
        self.check("unique official original model and dataset entries", len(models) == len(archives) == 1
                   and models[0]["source_url"] == "https://github.com/ultralytics/assets/releases/download/v8.3.0/yolo12n.pt"
                   and archives[0]["source_url"] == "https://github.com/ultralytics/assets/releases/download/v0.0.0/construction-ppe.zip")
        for record in downloads:
            relative = record["path"]
            if relative.lower().endswith(".zip") and not self.path(relative).exists():
                self.notes.append("Original ZIP absent in this inspected copy; its bytes were not reverified. Portable copies may omit datasets/construction-ppe.zip.")
                self.check("archive SHA-256 if present: " + relative, True, {"present": False, "verified": False})
                continue
            actual = self.hash_file(relative, "downloaded_source", record["sha256"])
            self.check("downloaded source hash and size: " + relative, actual == record["sha256"] and self.hashes[relative]["size_bytes"] == record["size_bytes"])
        self.check("original model hash matches protocol and download manifest", self.protocol["model_sha256"] == models[0]["sha256"] == self.hash_file("models/yolo12n.pt"))
        archive = self.read("resultados/archive_location.json")
        self.check("archive preservation record identifies original ZIP", archive["original_download_path"] == "datasets/construction-ppe.zip"
                   and archive["sha256"] == archives[0]["sha256"] and archive["exclude_from_portable_copy"] == ["datasets/construction-ppe.zip"])

    def runtime(self):
        from urllib.parse import unquote, urlsplit

        self.environment = self.read("resultados/environment_ready.json")
        gpu_setup = self.read("resultados/setup_offline_gpu/execution.json")
        finish = self.read("resultados/setup_finish/execution.json")
        gpu_report = self.read("resultados/setup_offline_gpu/install_report.json")
        finish_report = self.read("resultados/setup_finish/offline_install_report.json")
        dependencies = self.read("resultados/runtime_dependency_validation.json")
        self.read("resultados/offline_wheels_manifest.json")
        self.hash_file("resultados/offline_wheels_python.json", "runtime_preparation_history")
        self.hash_file("resultados/font_provenance.json", "runtime_preparation_history")
        self.hash_file("resultados/runtime_requirements_lock.txt")
        # Retain evidence of unsuccessful downloads and retries; their success is
        # not a prerequisite once the final offline installation is demonstrated.
        for directory in sorted(self.path("resultados").glob("setup*")):
            if not directory.is_dir() or directory.is_symlink():
                continue
            for base, dirnames, filenames in os.walk(directory, followlinks=False):
                dirnames[:] = sorted(name for name in dirnames if name not in EXCLUDED_DIRECTORY_NAMES
                                      and not (Path(base) / name).is_symlink())
                for name in sorted(filenames):
                    path = Path(base) / name
                    if path.suffix.lower() not in {".whl", ".zip", ".part", ".pyc"}:
                        self.hash_file(path.relative_to(self.root).as_posix(), "runtime_preparation_history")
        for pattern in ("nccl_official*.json", "remaining_wheels_official*.json", "opencv_official*.json", "wheelhouse_preservation.json"):
            for path in sorted(self.path("resultados").glob(pattern)):
                self.hash_file(path.relative_to(self.root).as_posix(), "runtime_preparation_history")
        versions = {"torch": "2.9.1", "torchvision": "0.24.1", "ultralytics": "8.3.221", "numpy": "1.26.4", "opencv-python": "4.11.0.86"}
        commands = finish["commands"]
        self.check("isolated external runtime executable", self.environment["executable"] == RUNTIME + "/bin/python"
                   and gpu_setup["command"][0] == RUNTIME + "/bin/python"
                   and all(row["command"][0] == RUNTIME + "/bin/python" for row in commands))
        self.check("pinned runtime package versions", all(str(self.environment["packages"].get(key, "")).split("+")[0] == version for key, version in versions.items()), self.environment["packages"])
        self.check("offline GPU installation completed with eleven NVIDIA packages", gpu_setup["returncode"] == 0
                   and "--no-index" in gpu_setup["command"] and len(gpu_report["install"]) == len(gpu_setup["wheels"]) == 11
                   and all(row["metadata"]["name"].startswith("nvidia-") for row in gpu_report["install"]))
        self.check("final offline installation and CUDA probe completed", len(commands) == 3
                   and commands[0]["returncode"] == commands[1]["returncode"] == 0
                   and "--no-index" in commands[0]["command"] and len(finish_report["install"]) == len(finish["wheels"]) == 16
                   and any(str(argument).endswith("/scripts/probe_runtime.py") for argument in commands[1]["command"]))
        for label, report, wheels, path_key in (("GPU", gpu_report, gpu_setup["wheels"], "path"),
                                                 ("final", finish_report, finish["wheels"], "local")):
            expected_hashes = {row[path_key]: row["sha256"] for row in wheels}
            observed_hashes = {}
            valid = True
            for row in report["install"]:
                download = row["download_info"]
                location = urlsplit(download["url"])
                local_path = unquote(location.path)
                valid = valid and location.scheme == "file" and not location.netloc
                valid = valid and local_path.startswith(RUNTIME.removesuffix("/venv") + "/wheelhouse/")
                if local_path in observed_hashes:
                    valid = False
                observed_hashes[local_path] = download["archive_info"]["hashes"]["sha256"]
            self.check(label + " install report hashes match recorded offline wheels", valid and observed_hashes == expected_hashes)
        roots = ["torch", "torchvision", "ultralytics", "numpy", "opencv-python"]
        visited = dependencies["visited_packages"]
        edges = dependencies["dependency_checks"]
        self.check("runtime dependency scope passes all recorded requirements", dependencies["roots"] == roots
                   and len(visited) == len(set(visited)) == 38 and set(roots).issubset(visited)
                   and len(edges) == 55 and dependencies["core_dependencies_pass"] is True and dependencies["errors"] == []
                   and all(row["passed"] is True and row["parent"] in visited and isinstance(row["installed"], str)
                           and bool(row["installed"]) and isinstance(row["requirement"], str) and bool(row["requirement"]) for row in edges),
                   {"visited_packages": len(visited), "dependency_edges": len(edges), "errors": dependencies["errors"]})
        baseline, venv_check = dependencies["system_pip_check"], dependencies["venv_pip_check"]
        self.hash_file("resultados/setup_finish/step_03.log", "inherited_pip_check_failure")
        raw_messages = [line.strip() for line in self.path("resultados/setup_finish/step_03.log").read_text(encoding="utf-8-sig").splitlines() if line.strip()]
        actual_new_messages = sorted(set(venv_check["stdout_lines"]) - set(baseline["stdout_lines"]))
        self.check("failed global pip check is preserved and matches system baseline", commands[2]["command"][-3:] == ["-m", "pip", "check"]
                   and commands[2]["returncode"] == venv_check["returncode"] == baseline["returncode"] == 1
                   and len(baseline["stdout_lines"]) == len(venv_check["stdout_lines"]) == 11
                   and Counter(raw_messages) == Counter(venv_check["stdout_lines"]) == Counter(baseline["stdout_lines"])
                   and venv_check["stderr"] == baseline["stderr"] == ""
                   and actual_new_messages == dependencies["new_pip_check_messages"] == [],
                   {"pip_check_returncode": commands[2]["returncode"], "inherited_warning_count": len(baseline["stdout_lines"]),
                    "new_messages": actual_new_messages, "raw_log": "resultados/setup_finish/step_03.log"})
        torch = self.environment["torch"]
        devices = torch["devices"]
        self.check("CUDA 12.8 runtime and RTX 5080 device", torch["cuda_available"] is True and torch["cuda_build"] == "12.8"
                   and bool(devices) and "RTX 5080" in devices[0]["name"] and devices[0]["compute_capability"] == [12, 0])
        smoke = torch["cuda_smoke"]
        self.check("finite CUDA tensor operation in runtime probe", smoke["device"] == "cuda:0" and smoke["finite"] is True
                   and smoke["allocated_bytes"] > 0 and number(smoke["elapsed_s"]) and smoke["elapsed_s"] > 0)
        self.notes.append("Runtime package metadata is read from recorded evidence; the external venv/cache is neither imported nor scanned.")
        self.notes.append("Final setup step 3 (global pip check) returned 1 with eleven warnings also present in the system-Python baseline. The scoped dependency validation passes 55 requirements across 38 packages with no new pip-check messages; this does not claim a globally clean system environment. Earlier download/install failures and all retry logs remain preserved and hashed.")

    def raw_attempt_files(self):
        attempts_path = self.path("attempts")
        if not attempts_path.is_dir():
            raise FileNotFoundError("Missing final attempts directory")
        directories = []
        for directory in sorted(attempts_path.iterdir()):
            if not directory.is_dir():
                continue
            if directory.is_symlink():
                self.check("no symlinked attempt directory: " + directory.name, False)
                continue
            directories.append(directory)
            for base, dirnames, filenames in os.walk(directory, followlinks=False):
                kept = []
                for name in sorted(dirnames):
                    child = Path(base) / name
                    if name in EXCLUDED_DIRECTORY_NAMES or child.is_symlink():
                        self.excluded_raw_paths.append(child.relative_to(self.root).as_posix() + "/")
                    else:
                        kept.append(name)
                dirnames[:] = kept
                for name in sorted(filenames):
                    path = Path(base) / name
                    relative = path.relative_to(self.root).as_posix()
                    if path.suffix.lower() == ".zip":
                        self.excluded_raw_paths.append(relative)
                        continue
                    try:
                        self.hash_file(relative, "raw_attempt")
                    except (OSError, ValueError) as exc:
                        self.check("raw attempt file readable: " + relative, False, str(exc))
        self.check("at least one experiment attempt exists", bool(directories))
        for directory in directories:
            relative = directory.relative_to(self.root).as_posix()
            self.stage("attempt " + relative, lambda relative=relative: self.attempt(relative))
        completed_smoke = [relative for relative, meta in self.attempts.items() if meta.get("mode") == "smoke" and meta.get("status") == "complete"]
        self.check("completed disposable smoke attempt preserved", bool(completed_smoke), completed_smoke)

    def attempt(self, relative):
        execution = self.read(relative + "/execution.json")
        self.attempts[relative] = execution
        mode = execution["mode"]
        self.check(relative + ": recognized terminal status", mode in ("smoke", "train", "evaluate") and execution["status"] in ("complete", "failed"))
        hashes = execution["snapshot_hashes"]
        snapshot_dir = self.path(relative + "/scripts")
        actual_names = {path.name for path in snapshot_dir.glob("*.py") if path.is_file()}
        self.check(relative + ": snapshot index matches captured scripts", bool(hashes) and set(hashes) == actual_names and "run_detection.py" in hashes)
        for name, expected in sorted(hashes.items()):
            if "/" in name or "\\" in name or not name.endswith(".py"):
                raise ValueError("Invalid snapshot filename: " + str(name))
            self.hash_file(relative + "/scripts/" + name, "execution_snapshot", expected)
        self.check(relative + ": snapshot bytes match execution hashes", True, {"count": len(hashes), "compared_with_current_scripts": False})
        captured_protocol = self.read(relative + "/protocol.json")
        captured_data = self.read(relative + "/dataset.yaml")
        self.check(relative + ": captured protocol and data match frozen inputs", captured_protocol == self.protocol and captured_data == self.dataset_config
                   and execution["protocol_sha256"] == self.hash_file(relative + "/protocol.json") == self.hash_file("resultados/predeclared_protocol.json")
                   and execution["dataset_manifest_sha256"] == self.hash_file("resultados/dataset_manifest_selected.json"))
        self.check(relative + ": protocol declared before execution", utc(self.protocol["declared_utc"]) <= utc(execution["started_utc"]))
        self.check(relative + ": runtime versions and GPU recorded", str(execution["torch"]).split("+")[0] == "2.9.1"
                   and execution["ultralytics"] == "8.3.221" and execution["cuda"] == "12.8" and "RTX 5080" in execution["gpu"])
        if execution["status"] != "complete":
            self.notes.append(relative + " is a preserved failed attempt; it must not be selected as the final train/evaluation.")
            return
        self.check(relative + ": positive elapsed time and GPU allocation", number(execution["elapsed_s"]) and execution["elapsed_s"] > 0
                   and execution["cuda_max_allocated_bytes"] > 0 and utc(execution["finished_utc"]) >= utc(execution["started_utc"]))
        if mode in ("smoke", "train"):
            arguments = self.read(relative + "/requested_train_args.json")
            expected = dict(self.protocol["train"])
            if mode == "smoke":
                expected.update(epochs=1, close_mosaic=0)
            self.check(relative + ": requested training arguments match protocol", all(arguments.get(key) == value for key, value in expected.items())
                       and arguments["data"] == self.dataset_config["path"].rstrip("/") + "/selected.yaml")
            structure = self.read(relative + "/model_training_structure.json")
            epochs = self.read(relative + "/epoch_timings.json")
            training_epochs = [row for row in epochs if row["event"] == "training_epoch"]
            self.check(relative + ": complete fixed epoch sequence", [row["epoch"] for row in training_epochs] == list(range(1, expected["epochs"] + 1)))
            self.check(relative + ": real model and epoch tensors on CUDA", structure["device"] == "cuda:0" and bool(epochs)
                       and all(row["device"] == "cuda:0" and row["cuda_allocated_bytes"] > 0 and row["cuda_max_allocated_bytes"] > 0 for row in epochs))
            names = structure["names"]
            ordered_names = [names[str(index)] if str(index) in names else names[index] for index in range(len(CLASSES))] if isinstance(names, dict) else names
            self.check(relative + ": eleven-class head and trainable parameters", structure["nc"] == 11 and ordered_names == CLASSES
                       and 0 < structure["parameters_trainable"] <= structure["parameters_total"]
                       and structure["initial_checkpoint_sha256"] == self.protocol["model_sha256"])
            self.read(relative + "/validation_results.json")
            self.hash_file(relative + "/training/weights/best.pt")
            self.hash_file(relative + "/training/weights/last.pt")
        elif mode == "evaluate":
            arguments = self.read(relative + "/requested_eval_args.json")
            self.check(relative + ": requested evaluation arguments match protocol", all(arguments.get(key) == value for key, value in self.protocol["inference"].items())
                       and arguments["split"] == "test" and arguments["data"] == self.dataset_config["path"].rstrip("/") + "/selected.yaml")

    def selections_and_evaluation(self):
        training = self.read("resultados/training_selection.json")
        evaluation = self.read("resultados/evaluation_selection.json")
        train_path, eval_path = training["attempt"], evaluation["attempt"]
        train = self.attempts[train_path]
        evaluate = self.attempts[eval_path]
        self.check("selected train and evaluation completed in correct modes", train["mode"] == "train" and evaluate["mode"] == "evaluate"
                   and train["status"] == evaluate["status"] == "complete")
        self.check("selection records full fixed training and validation-only checkpoint choice", training["completed_epochs"] == self.protocol["train"]["epochs"] == 20
                   and training["selection"] == "validation native best checkpoint, before test evaluation")
        for name in ("best", "last"):
            digest = self.hash_file("models/fine_tuned_" + name + ".pt", "selected_checkpoint", training[name + "_sha256"])
            self.check("selected " + name + " equals preserved training checkpoint", digest == self.hash_file(train_path + "/training/weights/" + name + ".pt"))
        self.check("evaluation used selected best checkpoint", evaluation["weights_sha256"] == training["best_sha256"])
        self.check("training finished before test evaluation started", utc(train["finished_utc"]) <= utc(evaluate["started_utc"]))
        self.check("selected prediction and native metric paths belong to evaluation attempt", evaluation["predictions_path"] == eval_path + "/predictions_test.jsonl"
                   and evaluation["native_metrics_path"] == eval_path + "/native_test_metrics.json")
        native = self.read(evaluation["native_metrics_path"])
        predictions = self.lines(evaluation["predictions_path"])
        self.predictions = predictions
        self.evaluation_selection = evaluation
        self.check("finite native scalar metrics", bool(native["results_dict"]) and all(number(value) for value in native["results_dict"].values()))
        ids, ap = native["ap_class_index"], native["all_ap"]
        self.check("native AP matrix has ten IoUs per valid class", bool(ids) and len(ids) == len(ap) and len(ids) == len(set(ids))
                   and all(type(index) is int and 0 <= index < 11 for index in ids)
                   and all(len(row) == 10 and all(number(value) and 0 <= value <= 1 for value in row) for row in ap))
        self.check("native AP means agree with scalar outputs", equal_number(sum(row[0] for row in ap) / len(ap), native["results_dict"]["metrics/mAP50(B)"])
                   and equal_number(sum(sum(row) for row in ap) / (len(ap) * 10), native["results_dict"]["metrics/mAP50-95(B)"]))
        test = {row["image_path"]: row for row in self.manifest["images"] if row["split"] == "test"}
        keys = [row["image_path"] for row in predictions]
        self.check("one saved prediction row for every held-out image", len(keys) == len(set(keys)) == len(test) and set(keys) == set(test))
        invalid = []
        for row in predictions:
            key = row["image_path"]
            source = test[key]
            if [row["width"], row["height"]] != [source["width"], source["height"]]:
                invalid.append(key + ": dimensions")
            if len(row["predictions"]) > self.protocol["inference"]["max_det"]:
                invalid.append(key + ": max_det")
            for index, prediction in enumerate(row["predictions"]):
                box = prediction["xyxy_pixels"]
                valid = type(prediction["class_id"]) is int and 0 <= prediction["class_id"] < 11
                valid = valid and number(prediction["confidence"]) and self.protocol["inference"]["conf"] <= prediction["confidence"] <= 1
                valid = valid and len(box) == 4 and all(number(value) for value in box) and box[0] <= box[2] and box[1] <= box[3]
                if not valid:
                    invalid.append(f"{key}: prediction {index}")
        self.check("prediction classes, scores and original-pixel boxes are valid; zero-area predictions preserved", not invalid, invalid)

    def fixed_counts(self):
        metrics = self.read("resultados/contagens/metrics.json")
        associations = self.lines("resultados/contagens/associations.jsonl")
        self.hash_file("resultados/contagens/metrics.csv")
        self.check("counting inputs match frozen manifest and raw predictions", metrics["inputs"]["manifest"]["sha256"] == self.hash_file("resultados/dataset_manifest_selected.json")
                   and metrics["inputs"]["predictions"]["sha256"] == self.hash_file(self.evaluation_selection["predictions_path"]))
        thresholds = self.protocol["evaluation"]["fixed_confidence_thresholds"]
        self.check("counting uses declared class order, test split and thresholds", metrics["classes"] == CLASSES and metrics["split"] == "test"
                   and [row["confidence_threshold"] for row in metrics["thresholds"]] == thresholds == [.25, .5, .75]
                   and all(row["iou_threshold"] == .5 for row in metrics["thresholds"]))
        test = [row for row in self.manifest["images"] if row["split"] == "test"]
        support = Counter(label["class_id"] for row in test for label in row["labels"])
        errors = []
        for threshold in metrics["thresholds"]:
            confidence = threshold["confidence_threshold"]
            predicted = Counter(prediction["class_id"] for row in self.predictions for prediction in row["predictions"] if prediction["confidence"] >= confidence)
            rows = threshold["per_class"]
            if [row["class_id"] for row in rows] != list(range(11)) or [row["class_name"] for row in rows] != CLASSES or threshold["image_count"] != len(test):
                errors.append(f"threshold {confidence}: class order or image count")
            for row in rows + [threshold["micro"]]:
                tp, fp, fn = (row[key] for key in ("tp", "fp", "fn"))
                if not all(type(value) is int and value >= 0 for value in (tp, fp, fn)):
                    errors.append(f"threshold {confidence}: invalid counters")
                expected = {"gt_count": tp + fn, "prediction_count": tp + fp, "precision": ratio(tp, tp + fp),
                            "recall": ratio(tp, tp + fn), "f1": ratio(2 * tp, 2 * tp + fp + fn)}
                if any(not equal_number(row[key], value) for key, value in expected.items()):
                    errors.append(f"threshold {confidence}: count or ratio inconsistency")
            for row in rows:
                if row["gt_count"] != support[row["class_id"]] or row["prediction_count"] != predicted[row["class_id"]]:
                    errors.append(f"threshold {confidence}: source support or prediction count")
            if any(threshold["micro"][key] != sum(row[key] for row in rows) for key in ("tp", "fp", "fn", "gt_count", "prediction_count")):
                errors.append(f"threshold {confidence}: micro aggregation")
        self.check("fixed counts support, micro aggregation and zero-denominator formulas", not errors, errors)
        expected_keys = {(image["image_path"], class_id, threshold) for image in test for class_id in range(11) for threshold in thresholds}
        observed_keys = [(row["image_path"], row["class_id"], row["confidence_threshold"]) for row in associations]
        self.check("association audit covers every image, class and threshold exactly once", len(observed_keys) == len(set(observed_keys)) == len(expected_keys)
                   and set(observed_keys) == expected_keys and metrics["audit_record_count"] == len(observed_keys))
        self.check("association lists agree with reported TP FP FN", all(len(row["matches"]) == row["tp"] and len(row["false_positives"]) == row["fp"]
                   and len(row["false_negatives"]) == row["fn"] for row in associations))
        self.notes.append("Fixed-count checks verify provenance, coverage, support and arithmetic; independent IoU matching is performed by the separate auditor.")

    def run(self):
        started = dt.datetime.now(dt.timezone.utc).isoformat()
        for name, function in (("dataset", self.dataset), ("protocol history and downloads", self.history_and_downloads),
                               ("runtime", self.runtime), ("raw attempts and snapshots", self.raw_attempt_files),
                               ("selections and native evaluation", self.selections_and_evaluation), ("fixed counts", self.fixed_counts)):
            self.stage(name, function)
        self.hash_file("scripts/verify_detection_artifacts.py", "verifier_source")
        hashes = [self.hashes[key] for key in sorted(self.hashes)]
        result = {"schema_version": "detection-provenance-v1", "started_utc": started,
                  "checked_utc": dt.datetime.now(dt.timezone.utc).isoformat(), "root": str(self.root),
                  "all_passed": bool(self.checks) and all(row["passed"] for row in self.checks),
                  "check_count": len(self.checks), "checks": self.checks, "hash_count": len(hashes), "hashes": hashes,
                  "raw_attempt_files_hashed": sum("raw_attempt" in row["roles"] for row in hashes),
                  "excluded_raw_paths": self.excluded_raw_paths,
                  "hash_scope": "Critical evidence, selected images/labels, preserved excluded originals, downloaded sources, every raw attempt file except ZIP, __pycache__, runtime/cache directories. Original dataset ZIP separately verified if present.",
                  "limitations": self.notes}
        destination = self.path("resultados/provenance_checks.json")
        destination.parent.mkdir(parents=True, exist_ok=True)
        destination.write_text(json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf-8")
        print(json.dumps({"all_passed": result["all_passed"], "check_count": result["check_count"], "hash_count": result["hash_count"],
                          "report": str(destination), "failed_checks": [row for row in self.checks if not row["passed"]]}, indent=2))
        return 0 if result["all_passed"] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--root", type=Path, default=ROOT_DEFAULT, help="Experiment root; defaults to this script's parent experiment folder")
    args = parser.parse_args()
    try:
        return Verifier(args.root).run()
    except (OSError, ValueError) as exc:
        print("ERROR: " + str(exc), file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
