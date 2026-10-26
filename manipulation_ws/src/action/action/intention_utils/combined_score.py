import json

# Full label set used by --combined_score; labels missing from gaze/gesture get MISSING_LABEL_SCORE.
COMBINED_LABELS = [
    "banana", "detergent bottle", "juice", "ketchup bottle",
    "pepper bottle", "salt bottle", "sponge", "tomato",
]
MISSING_LABEL_SCORE = 0.0001


def _parse_label_scores(info_str):
    """Parse gesture/gaze info JSON into {canonical_label: score}.

    Handles both flat items {"label": "x", "score": s} and the nested gaze
    format {"label": {"label": "x", "score": s}}.
    """
    if not info_str or info_str.strip() in ("", "[]", "None"):
        return {}
    try:
        items = json.loads(info_str)
    except (json.JSONDecodeError, TypeError):
        return {}
    scores = {}
    for item in items:
        if isinstance(item, dict) and isinstance(item.get("label"), dict):
            item = item["label"]
        if not isinstance(item, dict) or "score" not in item:
            continue
        name = str(item.get("label", "")).strip().lower()
        # Map e.g. "ketchup" / "ketchup bottle" to the canonical label by its first word.
        for canon in COMBINED_LABELS:
            if name == canon or name.split(" ")[0] == canon.split(" ")[0]:
                scores[canon] = float(item["score"])
                break
    return scores


def pad_label_scores(info_str):
    """Gesture/gaze info -> all COMBINED_LABELS in alphabetical order, missing labels
    set to MISSING_LABEL_SCORE (the per-modality scores combine_label_scores uses).

    Returns a list of {"label": canon, "score": s}, or "None" when the modality has no scores.
    """
    scores = _parse_label_scores(info_str)
    if not scores:
        return "None"
    return [
        {"label": label, "score": scores.get(label, MISSING_LABEL_SCORE)}
        for label in sorted(COMBINED_LABELS)
    ]


def combine_label_scores(gesture_str, gaze_str):
    """Multiply gesture and gaze scores per label, then normalize by the sum.

    Returns a JSON string sorted alphabetically by label, or "None" when neither input has scores.
    """
    gesture_scores = _parse_label_scores(gesture_str)
    gaze_scores = _parse_label_scores(gaze_str)
    if not gesture_scores and not gaze_scores:
        return "None"
    products = {
        label: gesture_scores.get(label, MISSING_LABEL_SCORE) * gaze_scores.get(label, MISSING_LABEL_SCORE)
        for label in COMBINED_LABELS
    }
    total = sum(products.values())
    info = [{"label": label, "score": score / total} for label, score in products.items()]
    info.sort(key=lambda item: item["label"])
    return json.dumps(info, ensure_ascii=False)


def _canonical_label(name):
    """Map e.g. "ketchup" / "ketchup bottle" to its COMBINED_LABELS entry, or None."""
    name = str(name or "").strip().lower()
    for canon in COMBINED_LABELS:
        if name == canon or name.split(" ")[0] == canon.split(" ")[0]:
            return canon
    return None


def _item_label_name(item):
    if isinstance(item, dict):
        label = item.get("label")
        if isinstance(label, dict):
            label = label.get("label")
        return str(label or "").strip().lower()
    return str(item).strip().lower()


def fill_and_sort_label_info(info_str):
    """Add every COMBINED_LABELS entry missing from gesture/gaze info with score 0,
    then sort alphabetically by label.

    Empty input ("", "[]", "None") means the modality is unavailable and is returned
    unchanged (no zero padding). Existing items are kept as-is; added items follow
    their format (nested gaze format if any item is nested). Non-list JSON input is
    returned unchanged.
    """
    if not info_str or info_str.strip() in ("", "[]", "None"):
        return info_str
    try:
        items = json.loads(info_str)
    except (json.JSONDecodeError, TypeError):
        return info_str
    if not isinstance(items, list):
        return info_str
    nested = any(isinstance(it, dict) and isinstance(it.get("label"), dict) for it in items)
    present = {_canonical_label(_item_label_name(it)) for it in items}
    for canon in COMBINED_LABELS:
        if canon in present:
            continue
        item = {"label": canon, "score": 0.0}
        items.append({"label": item} if nested else item)
    items.sort(key=_item_label_name)
    return json.dumps(items, ensure_ascii=False)
