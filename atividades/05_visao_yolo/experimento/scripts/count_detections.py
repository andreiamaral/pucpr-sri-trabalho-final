#!/usr/bin/env python3
"""Recalculate detection counts from saved predictions; Python standard library only.

No images or model are loaded. image_path is an exact manifest key, not a path to
resolve. Each selected image must have one predictions.jsonl record, even when
its predictions list is empty. Ground-truth and predicted boxes are never clipped.
Zero-area predictions are preserved with IoU zero; ground truth must have positive
area. An eligible zero-area prediction is a false positive, never a match.

Outputs: metrics.json, metrics.csv and associations.jsonl. CSV empty numeric cells
mean JSON null. --self-test exercises only artificial fixtures in a temporary dir.
"""
import argparse
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import tempfile


CONFIDENCE_THRESHOLDS = (0.25, 0.50, 0.75)
IOU_THRESHOLD = 0.50
SCHEMA_VERSION = "detection-counts-v1"


def fail(message):
    raise ValueError(message)


def object_value(value, context):
    if not isinstance(value, dict):
        fail(f"{context}: expected an object")
    return value


def list_value(value, context):
    if not isinstance(value, list):
        fail(f"{context}: expected a list")
    return value


def integer(value, context, minimum=0):
    if type(value) is not int or value < minimum:
        fail(f"{context}: expected an integer >= {minimum}")
    return value


def finite(value, context):
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        fail(f"{context}: expected a finite number")
    try:
        result = float(value)
    except (ValueError, OverflowError):
        fail(f"{context}: expected a finite number")
    if not math.isfinite(result):
        fail(f"{context}: expected a finite number")
    return result


def image_key(value, context):
    if not isinstance(value, str) or not value.strip():
        fail(f"{context}: expected a nonempty image_path string")
    return value


def box_value(value, context, allow_zero_area=False):
    list_value(value, context)
    if len(value) != 4:
        fail(f"{context}: expected four XYXY coordinates")
    box = [finite(v, f"{context}[{index}]") for index, v in enumerate(value)]
    if box[0] > box[2] or box[1] > box[3]:
        fail(f"{context}: box coordinates must not be inverted")
    area = (box[2] - box[0]) * (box[3] - box[1])
    if not math.isfinite(area) or area < 0 or (area == 0 and not allow_zero_area):
        requirement = "nonnegative" if allow_zero_area else "positive"
        fail(f"{context}: box area must be finite and {requirement}")
    return box


def zero_area(box):
    return (box[2] - box[0]) * (box[3] - box[1]) == 0


def outside(box, width, height):
    return box[0] < 0 or box[1] < 0 or box[2] > width or box[3] > height


def validate_objects(records, classes, context, prediction=False):
    objects = []
    for index, item in enumerate(list_value(records, context)):
        row = object_value(item, f"{context}[{index}]")
        class_id = integer(row.get("class_id"), f"{context}[{index}].class_id")
        if class_id >= len(classes):
            fail(f"{context}[{index}]: class_id {class_id} outside [0, {len(classes) - 1}]")
        obj = {"index": index, "class_id": class_id,
               "xyxy_pixels": box_value(row.get("xyxy_pixels"), f"{context}[{index}].xyxy_pixels", allow_zero_area=prediction)}
        if prediction:
            confidence = finite(row.get("confidence"), f"{context}[{index}].confidence")
            if not 0 <= confidence <= 1:
                fail(f"{context}[{index}]: confidence outside [0, 1]")
            obj["confidence"] = confidence
        objects.append(obj)
    return objects


def reject_constant(value):
    fail(f"Nonfinite JSON constant: {value}")


def parse_json(text, context):
    try:
        return json.loads(text, parse_constant=reject_constant)
    except (json.JSONDecodeError, ValueError) as exc:
        fail(f"{context}: {exc}")


def read_inputs(manifest_path, predictions_path, split):
    manifest_bytes = manifest_path.read_bytes()
    predictions_bytes = predictions_path.read_bytes()
    manifest = object_value(parse_json(manifest_bytes.decode("utf-8-sig"), "manifest"), "manifest")
    classes = list_value(manifest.get("classes"), "manifest.classes")
    if not classes or any(not isinstance(c, str) or not c.strip() for c in classes):
        fail("manifest.classes: expected a nonempty list of nonempty class names")
    if len(set(classes)) != len(classes):
        fail("manifest.classes: duplicate class names")
    images = {}
    for index, item in enumerate(list_value(manifest.get("images"), "manifest.images")):
        row = object_value(item, f"manifest.images[{index}]")
        key = image_key(row.get("image_path"), f"manifest.images[{index}]")
        if key in images:
            fail(f"Duplicate manifest image_path: {key}")
        row_split = row.get("split")
        if not isinstance(row_split, str) or not row_split.strip():
            fail(f"{key}: split must be a nonempty string")
        width = integer(row.get("width"), f"{key}.width", 1)
        height = integer(row.get("height"), f"{key}.height", 1)
        labels = validate_objects(row.get("labels"), classes, f"{key}.labels")
        images[key] = {"image_path": key, "manifest_image_index": index, "split": row_split,
                       "width": width, "height": height, "labels": labels}
    selected = [image for image in images.values() if image["split"] == split]
    if not selected:
        fail(f"Manifest contains no images in requested split: {split!r}")
    predictions = {}
    for line_number, line in enumerate(predictions_bytes.decode("utf-8-sig").splitlines(), 1):
        if not line.strip():
            continue
        row = object_value(parse_json(line, f"predictions line {line_number}"), f"predictions line {line_number}")
        key = image_key(row.get("image_path"), f"predictions line {line_number}")
        if key in predictions:
            fail(f"Duplicate prediction image_path: {key}")
        if key not in images:
            fail(f"Prediction image missing from manifest: {key}")
        width = integer(row.get("width"), f"predictions {key}.width", 1)
        height = integer(row.get("height"), f"predictions {key}.height", 1)
        if (width, height) != (images[key]["width"], images[key]["height"]):
            fail(f"Prediction dimensions do not match manifest: {key}")
        predictions[key] = validate_objects(row.get("predictions"), classes, f"{key}.predictions", prediction=True)
    missing = [image["image_path"] for image in selected if image["image_path"] not in predictions]
    if missing:
        fail(f"Missing prediction image record(s): {missing}")
    selected_keys = {image["image_path"] for image in selected}
    degenerate = [obj for image in selected for obj in predictions[image["image_path"]] if zero_area(obj["xyxy_pixels"])]
    validation = {
        "manifest_image_count": len(images), "selected_image_count": len(selected),
        "prediction_image_count": len(predictions),
        "ignored_known_image_records_outside_split": sum(key not in selected_keys for key in predictions),
        "selected_ground_truth_boxes": sum(len(image["labels"]) for image in selected),
        "selected_prediction_boxes_before_threshold": sum(len(predictions[image["image_path"]]) for image in selected),
        "selected_gt_boxes_outside_image_preserved": sum(outside(obj["xyxy_pixels"], image["width"], image["height"])
            for image in selected for obj in image["labels"]),
        "selected_prediction_boxes_outside_image_preserved": sum(outside(obj["xyxy_pixels"], image["width"], image["height"])
            for image in selected for obj in predictions[image["image_path"]]),
        "selected_zero_area_prediction_boxes_preserved": len(degenerate),
        "selected_zero_area_prediction_max_confidence": max((obj["confidence"] for obj in degenerate), default=None),
        "selected_zero_area_predictions_at_thresholds": [
            {"confidence_threshold": threshold, "prediction_count": sum(obj["confidence"] >= threshold for obj in degenerate)}
            for threshold in CONFIDENCE_THRESHOLDS],
        "physical_image_files_read": False,
    }
    inputs = {
        "manifest": {"path": str(manifest_path.resolve()), "sha256": hashlib.sha256(manifest_bytes).hexdigest()},
        "predictions": {"path": str(predictions_path.resolve()), "sha256": hashlib.sha256(predictions_bytes).hexdigest()},
    }
    return classes, selected, predictions, inputs, validation


def iou(box_a, box_b):
    if zero_area(box_a) or zero_area(box_b):
        return 0.0
    intersection = max(0.0, min(box_a[2], box_b[2]) - max(box_a[0], box_b[0])) * max(
        0.0, min(box_a[3], box_b[3]) - max(box_a[1], box_b[1]))
    area_a = (box_a[2] - box_a[0]) * (box_a[3] - box_a[1])
    area_b = (box_b[2] - box_b[0]) * (box_b[3] - box_b[1])
    union = area_a + area_b - intersection
    if not math.isfinite(union) or union <= 0:
        fail("Box union must be finite and positive")
    return intersection / union


def counts(tp, fp, fn):
    def ratio(numerator, denominator):
        return numerator / denominator if denominator else None
    return {"tp": tp, "fp": fp, "fn": fn, "gt_count": tp + fn, "prediction_count": tp + fp,
            "precision": ratio(tp, tp + fp), "recall": ratio(tp, tp + fn),
            "f1": ratio(2 * tp, 2 * tp + fp + fn)}


def best_candidate(prediction, labels):
    """Highest IoU; original GT index resolves exact ties. No tolerance added."""
    if not labels:
        return None, None
    candidates = [(iou(prediction["xyxy_pixels"], label["xyxy_pixels"]), label["index"], label) for label in labels]
    score, _, label = min(candidates, key=lambda candidate: (-candidate[0], candidate[1]))
    return label, score


def match_class(labels, predictions, confidence_threshold):
    ordered = sorted((prediction for prediction in predictions if prediction["confidence"] >= confidence_threshold),
                     key=lambda prediction: (-prediction["confidence"], prediction["index"]))
    free = {label["index"]: label for label in labels}
    matches, false_positives = [], []
    for prediction in ordered:
        best_free, best_free_iou = best_candidate(prediction, list(free.values()))
        if best_free is not None and best_free_iou >= IOU_THRESHOLD:
            matches.append({"prediction_index": prediction["index"], "gt_index": best_free["index"],
                            "confidence": prediction["confidence"], "iou": best_free_iou,
                            "prediction_xyxy_pixels": prediction["xyxy_pixels"], "gt_xyxy_pixels": best_free["xyxy_pixels"]})
            del free[best_free["index"]]
        else:
            best_any, best_any_iou = best_candidate(prediction, labels)
            if not labels:
                reason = "no_ground_truth_of_this_class"
            elif best_any_iou >= IOU_THRESHOLD:
                reason = "overlap_only_with_already_matched_ground_truth"
            else:
                reason = "iou_below_threshold_for_this_class"
            false_positives.append({"prediction_index": prediction["index"], "confidence": prediction["confidence"],
                                   "xyxy_pixels": prediction["xyxy_pixels"], "reason": reason,
                                   "best_unmatched_gt_index": best_free["index"] if best_free else None,
                                   "best_unmatched_iou": best_free_iou,
                                   "best_same_class_gt_index": best_any["index"] if best_any else None,
                                   "best_same_class_iou": best_any_iou})
    false_negatives = [{"gt_index": label["index"], "xyxy_pixels": label["xyxy_pixels"],
                        "reason": "no_accepted_prediction_match_at_this_threshold"}
                       for label in sorted(free.values(), key=lambda label: label["index"])]
    return {"prediction_indices_in_match_order": [prediction["index"] for prediction in ordered],
            "excluded_prediction_indices_below_threshold": [prediction["index"] for prediction in predictions
                                                             if prediction["confidence"] < confidence_threshold],
            "ground_truth_indices": [label["index"] for label in labels],
            "matches": matches, "false_positives": false_positives, "false_negatives": false_negatives,
            **counts(len(matches), len(false_positives), len(false_negatives))}


def evaluate(manifest_path, predictions_path, split, out_dir):
    manifest_path, predictions_path, out_dir = Path(manifest_path), Path(predictions_path), Path(out_dir)
    if not isinstance(split, str) or not split.strip():
        fail("split must be a nonempty string")
    classes, images, predictions, inputs, validation = read_inputs(manifest_path, predictions_path, split)
    for output_name in ("metrics.json", "metrics.csv", "associations.jsonl"):
        if (out_dir / output_name).resolve() in {manifest_path.resolve(), predictions_path.resolve()}:
            fail("Output would overwrite an input file")
    totals, associations = [], []
    for threshold in CONFIDENCE_THRESHOLDS:
        class_counts = [[0, 0, 0] for _ in classes]
        for image in images:
            key = image["image_path"]
            for class_id, class_name in enumerate(classes):
                result = match_class([label for label in image["labels"] if label["class_id"] == class_id],
                                     [prediction for prediction in predictions[key] if prediction["class_id"] == class_id], threshold)
                associations.append({"image_path": key, "manifest_image_index": image["manifest_image_index"],
                                     "split": split, "width": image["width"], "height": image["height"],
                                     "class_id": class_id, "class_name": class_name,
                                     "confidence_threshold": threshold, "iou_threshold": IOU_THRESHOLD, **result})
                for index, field in enumerate(("tp", "fp", "fn")):
                    class_counts[class_id][index] += result[field]
        per_class = [{"class_id": class_id, "class_name": class_name, **counts(*class_counts[class_id])}
                     for class_id, class_name in enumerate(classes)]
        micro_counts = [sum(row[index] for row in class_counts) for index in range(3)]
        totals.append({"confidence_threshold": threshold, "iou_threshold": IOU_THRESHOLD,
                       "image_count": len(images), "per_class": per_class, "micro": counts(*micro_counts)})
    summary = {"schema_version": SCHEMA_VERSION, "split": split, "classes": classes, "inputs": inputs,
               "validation": validation,
               "protocol": {"confidence_thresholds": list(CONFIDENCE_THRESHOLDS), "iou_threshold": IOU_THRESHOLD,
                            "threshold_comparison": ">= (inclusive, no tolerance)", "matching": "greedy, image-specific, class-specific",
                            "prediction_order": "descending confidence; ascending original prediction list index",
                            "gt_choice": "maximum IoU among unmatched GT; ascending original label list index on exact ties",
                            "box_area": "continuous XYXY pixels; no +1; no clipping",
                            "precision": "TP/(TP+FP)", "recall": "TP/(TP+FN)", "f1": "2TP/(2TP+FP+FN)",
                            "zero_denominator": None, "micro": "sum TP/FP/FN before calculating ratios",
                            "prediction_index": "zero-based index in the original predictions array",
                            "gt_index": "zero-based index in the original labels array",
                            "source_prediction_processing": "saved predictions used as provided; no NMS or model inference",
                            "image_coverage": "one prediction record per selected manifest image; exact image_path key",
                            "outside_boxes": "preserved exactly and counted; no silent clipping",
                            "zero_area_predictions": "preserved with original indices and coordinates; IoU=0; counted as FP when confidence reaches threshold",
                            "ground_truth_area": "strictly positive; inverted or nonfinite boxes remain invalid"},
               "thresholds": totals, "audit_file": "associations.jsonl", "audit_record_count": len(associations)}
    # All validation and matching finish before any output is written.
    out_dir.mkdir(parents=True, exist_ok=True)
    (out_dir / "metrics.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + "\n", encoding="utf-8")
    fields = ["confidence_threshold", "iou_threshold", "aggregation", "class_id", "class_name", "image_count",
              "tp", "fp", "fn", "gt_count", "prediction_count", "precision", "recall", "f1"]
    with (out_dir / "metrics.csv").open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for threshold_result in totals:
            common = {key: threshold_result[key] for key in ("confidence_threshold", "iou_threshold", "image_count")}
            for row in threshold_result["per_class"]:
                writer.writerow({**common, "aggregation": "class", **row})
            writer.writerow({**common, "aggregation": "micro", "class_id": None, "class_name": None,
                             **threshold_result["micro"]})
    with (out_dir / "associations.jsonl").open("w", encoding="utf-8") as stream:
        for association in associations:
            stream.write(json.dumps(association, ensure_ascii=False, allow_nan=False) + "\n")
    return summary


def self_test():
    """Small analytical fixtures; never loads the real dataset or model."""
    def label(class_id, box):
        return {"class_id": class_id, "xyxy_pixels": box}
    def pred(class_id, confidence, box):
        return {**label(class_id, box), "confidence": confidence}
    box_a, box_b, box_c = [0, 0, 10, 10], [20, 0, 30, 10], [0, 20, 10, 30]
    fixture = {"classes": ["A", "B", "empty"], "images": [
        {"image_path": "synthetic/a.png", "split": "test", "width": 40, "height": 40,
         "labels": [label(0, box_a), label(1, box_b), label(0, box_c)]},
        {"image_path": "synthetic/empty.png", "split": "test", "width": 40, "height": 40, "labels": []}]}
    predictions = [
        {"image_path": "synthetic/a.png", "width": 40, "height": 40,
         "predictions": [pred(0, .90, box_a), pred(0, .80, box_a), pred(0, .75, box_b),
                         pred(0, .50, [0, 20, 20, 30]), pred(1, .25, box_b)]},
        {"image_path": "synthetic/empty.png", "width": 40, "height": 40, "predictions": []}]
    checks = []
    def check(name, condition):
        if not condition:
            raise AssertionError(name)
        checks.append(name)
    with tempfile.TemporaryDirectory(prefix="detection-counts-synthetic-") as temporary:
        root = Path(temporary)
        manifest_path, prediction_path = root / "manifest.json", root / "predictions.jsonl"
        def write_inputs(manifest, rows):
            manifest_path.write_text(json.dumps(manifest), encoding="utf-8")
            prediction_path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")
        write_inputs(fixture, predictions)
        result = evaluate(manifest_path, prediction_path, "test", root / "out")
        audit = [json.loads(line) for line in (root / "out/associations.jsonl").read_text(encoding="utf-8").splitlines()]
        t25, t50, t75 = result["thresholds"]
        check("analytical micro counts at all thresholds", [tuple(t["micro"][field] for field in ("tp", "fp", "fn"))
              for t in result["thresholds"]] == [(3, 2, 0), (2, 2, 1), (1, 2, 2)])
        check("analytical ratios", t25["micro"]["precision"] == .6 and t25["micro"]["recall"] == 1
              and t25["micro"]["f1"] == .75 and t50["micro"]["f1"] == 4 / 7)
        a25 = next(row for row in audit if row["confidence_threshold"] == .25 and row["class_id"] == 0
                   and row["image_path"] == "synthetic/a.png")
        check("duplicate detection is FP", a25["false_positives"][0]["prediction_index"] == 1
              and a25["false_positives"][0]["reason"] == "overlap_only_with_already_matched_ground_truth")
        check("wrong class creates FP and FN", t75["per_class"][0]["fp"] == 2 and t75["per_class"][1]["fn"] == 1)
        check("inclusive confidence equality .25 .50 .75", t25["per_class"][1]["tp"] == 1
              and t50["per_class"][0]["tp"] == 2 and t75["per_class"][0]["fp"] == 2)
        check("inclusive IoU equality and original indices", a25["matches"][1]["iou"] == .5
              and (a25["matches"][1]["prediction_index"], a25["matches"][1]["gt_index"]) == (3, 2))
        check("empty denominators are null", all(t25["per_class"][2][field] is None for field in ("precision", "recall", "f1")))
        check("FN-only F1 zero while precision null", t75["per_class"][1]["precision"] is None
              and t75["per_class"][1]["recall"] == 0 and t75["per_class"][1]["f1"] == 0)
        check("one audit record per image class threshold", len(audit) == 18)
        with (root / "out/metrics.csv").open(newline="", encoding="utf-8") as stream:
            csv_rows = list(csv.DictReader(stream))
        check("CSV rows and null serialization", len(csv_rows) == 12 and csv_rows[2]["precision"] == "")
        tie_gt = validate_objects([label(0, box_a), label(0, box_a)], ["A"], "ties")
        tie_pred = validate_objects([pred(0, .6, box_a), pred(0, .6, box_a)], ["A"], "ties", True)
        tied = match_class(tie_gt, tie_pred, .5)
        check("score and IoU ties use original indices", [(m["prediction_index"], m["gt_index"]) for m in tied["matches"]] == [(0, 0), (1, 1)])
        best_gt = validate_objects([label(0, box_a), label(0, [1, 0, 11, 10])], ["A"], "best")
        best_pred = validate_objects([pred(0, .6, [1, 0, 11, 10])], ["A"], "best", True)
        check("maximum IoU beats earlier GT index", match_class(best_gt, best_pred, .5)["matches"][0]["gt_index"] == 1)
        outside_fixture = copy.deepcopy(fixture)
        outside_predictions = copy.deepcopy(predictions)
        outside_fixture["images"][0]["labels"][0]["xyxy_pixels"] = [-2, 0, 10, 10]
        outside_predictions[0]["predictions"][0]["xyxy_pixels"] = [-2, 0, 10, 10]
        write_inputs(outside_fixture, outside_predictions)
        preserved = evaluate(manifest_path, prediction_path, "test", root / "outside")
        outside_audit = json.loads((root / "outside/associations.jsonl").read_text(encoding="utf-8").splitlines()[0])
        check("outside GT preserved without clipping", preserved["validation"]["selected_gt_boxes_outside_image_preserved"] == 1
              and outside_audit["matches"][0]["gt_xyxy_pixels"] == [-2, 0, 10, 10])
        degenerate_fixture = {"classes": ["A"], "images": [
            {"image_path": "synthetic/degenerate.png", "split": "test", "width": 40, "height": 40,
             "labels": [label(0, box_a)]}]}
        degenerate_predictions = [{"image_path": "synthetic/degenerate.png", "width": 40, "height": 40,
                                  "predictions": [pred(0, .9, [2, 2, 2, 8]), pred(0, .8, [2, 2, 8, 2]),
                                                  pred(0, .01, [2, 2, 2, 2])]}]
        write_inputs(degenerate_fixture, degenerate_predictions)
        degenerate_result = evaluate(manifest_path, prediction_path, "test", root / "degenerate")
        degenerate_audit = [json.loads(line) for line in (root / "degenerate/associations.jsonl").read_text(encoding="utf-8").splitlines()]
        check("high-confidence zero-area predictions are FP and retain GT FN", all(
            (row["micro"]["tp"], row["micro"]["fp"], row["micro"]["fn"]) == (0, 2, 1) for row in degenerate_result["thresholds"]))
        check("zero-width height and point predictions all preserved and counted", degenerate_result["validation"]["selected_prediction_boxes_before_threshold"] == 3
              and degenerate_result["validation"]["selected_zero_area_prediction_boxes_preserved"] == 3
              and degenerate_result["validation"]["selected_zero_area_prediction_max_confidence"] == .9
              and all(row["prediction_count"] == 2 for row in degenerate_result["validation"]["selected_zero_area_predictions_at_thresholds"]))
        check("degenerate audit preserves coordinates indices and IoU zero", all(
            row["prediction_indices_in_match_order"] == [0, 1] and row["excluded_prediction_indices_below_threshold"] == [2]
            and [fp["xyxy_pixels"] for fp in row["false_positives"]] == [[2, 2, 2, 8], [2, 2, 8, 2]]
            and all(fp["best_same_class_iou"] == 0 for fp in row["false_positives"])
            and row["false_negatives"][0]["gt_index"] == 0 for row in degenerate_audit))
        check("zero-area IoU is zero even for two point boxes", iou([2, 2, 2, 2], [2, 2, 2, 2]) == 0)
        invalid_cases = []
        invalid_cases.append(("missing prediction image", fixture, predictions[:1]))
        invalid_cases.append(("duplicate prediction image", fixture, predictions + [predictions[0]]))
        bad_class = copy.deepcopy(predictions); bad_class[0]["predictions"][0]["class_id"] = 3
        invalid_cases.append(("out of range class", fixture, bad_class))
        bad_box = copy.deepcopy(predictions); bad_box[0]["predictions"][0]["xyxy_pixels"][0] = float("nan")
        invalid_cases.append(("nonfinite box", fixture, bad_box))
        bad_conf = copy.deepcopy(predictions); bad_conf[0]["predictions"][0]["confidence"] = float("inf")
        invalid_cases.append(("nonfinite confidence", fixture, bad_conf))
        wrong_size = copy.deepcopy(predictions); wrong_size[0]["width"] = 41
        invalid_cases.append(("dimensions mismatch", fixture, wrong_size))
        zero_gt = copy.deepcopy(fixture); zero_gt["images"][0]["labels"][0]["xyxy_pixels"] = [2, 2, 2, 8]
        invalid_cases.append(("zero-area ground truth", zero_gt, predictions))
        inverted_prediction = copy.deepcopy(predictions); inverted_prediction[0]["predictions"][0]["xyxy_pixels"] = [8, 2, 2, 8]
        invalid_cases.append(("inverted prediction coordinates", fixture, inverted_prediction))
        for name, test_manifest, test_predictions in invalid_cases:
            write_inputs(test_manifest, test_predictions)
            try:
                evaluate(manifest_path, prediction_path, "test", root / "must-not-exist")
            except ValueError:
                check(f"reject {name}", True)
            else:
                raise AssertionError(f"accepted invalid fixture: {name}")
        check("invalid inputs create no output", not (root / "must-not-exist").exists())
    return {"all_passed": True, "check_count": len(checks), "checks": checks,
            "data": "artificial fixtures only; temporary files removed"}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", type=Path)
    parser.add_argument("--predictions", type=Path)
    parser.add_argument("--split", help="Required explicit split, e.g. test")
    parser.add_argument("--out-dir", type=Path)
    parser.add_argument("--self-test", action="store_true", help="Run only small synthetic fixtures in a temporary directory")
    args = parser.parse_args(argv)
    if args.self_test:
        if any(value is not None for value in (args.manifest, args.predictions, args.split, args.out_dir)):
            parser.error("--self-test cannot be combined with dataset arguments")
        print(json.dumps(self_test(), indent=2))
        return 0
    missing = [name for name in ("manifest", "predictions", "split", "out_dir") if getattr(args, name) is None]
    if missing:
        parser.error("required arguments: " + ", ".join("--" + name.replace("_", "-") for name in missing))
    try:
        summary = evaluate(args.manifest, args.predictions, args.split, args.out_dir)
    except (OSError, UnicodeError, ValueError) as exc:
        print(f"ERROR: {exc}", file=sys.stderr)
        return 2
    print(json.dumps({"split": summary["split"], "image_count": summary["validation"]["selected_image_count"],
                      "outputs": [str(args.out_dir / name) for name in ("metrics.json", "metrics.csv", "associations.jsonl")],
                      "micro": [{"confidence_threshold": row["confidence_threshold"], **row["micro"]}
                                for row in summary["thresholds"]]}, indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
