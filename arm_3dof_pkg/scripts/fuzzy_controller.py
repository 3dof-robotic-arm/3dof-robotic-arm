# ==========================================
# Fuzzy Logic Controller - YAML driven
# ==========================================
#
# Usage inside the ROS node (after the launch file loads the YAML
# with <rosparam command="load" file="$(find pkg)/config/....yaml"/>):
#
#     cfg = rospy.get_param('/fuzzy')
#     validate_config(cfg)
#     effort, prev_err[j] = compute_joint_effort(
#         cfg, 'joint1', target, actual, prev_err[j])
#
# Usage outside ROS (tests):
#
#     cfg = load_config('fuzzy_logic.yaml')
#
# Notes:
#   - Membership shapes: first input label = left shoulder,
#     last input label = right shoulder, the rest = triangular.
#   - output_membership / velocity_limit / signals are not used
#     (Height method only needs the output centers).

import os

# ==========================================
# Config loading and validation
# ==========================================

def load_config(path):
    """Load the YAML file and return the 'fuzzy' section."""
    import yaml  # imported here so ROS code that uses get_param needs no PyYAML

    with open(path, "r") as f:
        data = yaml.safe_load(f)

    if not isinstance(data, dict) or "fuzzy" not in data:
        raise ValueError("YAML must have a top-level 'fuzzy' key")

    cfg = data["fuzzy"]
    validate_config(cfg)
    return cfg


def _require(cfg, *path):
    """Return cfg[path[0]][path[1]]... or raise a clear error."""
    node = cfg
    walked = []
    for key in path:
        walked.append(str(key))
        if not isinstance(node, dict) or key not in node:
            raise ValueError("Missing config key: fuzzy." + ".".join(walked))
        node = node[key]
    return node


def validate_config(cfg):
    """Raise ValueError with a clear message if anything is missing."""
    labels = _require(cfg, "labels")
    out_labels = _require(cfg, "output_labels")

    if len(labels) < 3:
        raise ValueError("fuzzy.labels needs at least 3 labels")

    for name in ("error", "error_rate"):
        for lab in labels:
            for p in ("left", "peak", "right"):
                _require(cfg, "input_membership", name, lab, p)

    for lab in out_labels:
        _require(cfg, "output_centers", lab)

    for rate_lab in labels:
        for err_lab in labels:
            out = _require(cfg, "rules", rate_lab, err_lab)
            if out not in out_labels:
                raise ValueError(
                    "Rule [%s][%s] -> '%s' is not in output_labels"
                    % (rate_lab, err_lab, out)
                )

    for name in ("error", "error_rate"):
        for k in ("actual_min", "actual_max", "scaled_min", "scaled_max"):
            _require(cfg, "scaling", name, k)
        if _require(cfg, "scaling", name, "actual_max") <= \
                _require(cfg, "scaling", name, "actual_min"):
            raise ValueError("fuzzy.scaling.%s: actual_max must be > actual_min" % name)

    for k in ("scaled_min", "scaled_max", "normalized_min", "normalized_max"):
        _require(cfg, "scaling", "output", k)

    for k in ("update_rate_hz", "position_tolerance_rad",
              "normalized_output_limit", "minimum_effort_ratio"):
        _require(cfg, "controller", k)

    if _require(cfg, "controller", "update_rate_hz") <= 0:
        raise ValueError("fuzzy.controller.update_rate_hz must be > 0")

    joints = _require(cfg, "joints")
    for jname in joints:
        for k in ("effort_limit", "effort_scale",
                  "lower_limit_rad", "upper_limit_rad"):
            _require(cfg, "joints", jname, k)


# ==========================================
# Function 1: Calculate Error
# ==========================================

def calculate_error(target, actual):
    """error = target - actual"""
    return target - actual


# ==========================================
# Function 2: Calculate Error Rate
# ==========================================

def calculate_error_rate(error, previous_error, dt):
    """error_rate = (error - previous_error) / dt"""
    if dt <= 0:
        raise ValueError("dt must be greater than zero")
    return (error - previous_error) / dt


# ==========================================
# Function 3: Scale Input
# ==========================================

def scale_input(value, actual_min, actual_max, scaled_min, scaled_max):
    """
    Clip value to [actual_min, actual_max], then map it linearly
    to [scaled_min, scaled_max].
    """
    value = max(actual_min, min(actual_max, value))
    ratio = (value - actual_min) / (actual_max - actual_min)
    return scaled_min + ratio * (scaled_max - scaled_min)


# ==========================================
# Function 4-6: Membership Functions
# ==========================================

def triangular_mf(x, left, peak, right):
    if x <= left or x >= right:
        return 0.0
    if x == peak:
        return 1.0
    if x < peak:
        return (x - left) / (peak - left)
    return (right - x) / (right - peak)


def left_shoulder_mf(x, peak, right):
    """1 up to peak, then falls to 0 at right."""
    if x <= peak:
        return 1.0
    if x >= right:
        return 0.0
    return (right - x) / (right - peak)


def right_shoulder_mf(x, left, peak):
    """Rises from left to peak, then stays 1."""
    if x <= left:
        return 0.0
    if x >= peak:
        return 1.0
    return (x - left) / (peak - left)


# ==========================================
# Function 7: Input Membership Functions
# ==========================================

def get_input_memberships(cfg, input_name, x):
    """
    Membership degrees of every input label for the scaled value x.
    input_name: 'error' or 'error_rate'
    """
    labels = cfg["labels"]
    params = cfg["input_membership"][input_name]
    memberships = {}

    for i, lab in enumerate(labels):
        p = params[lab]
        if i == 0:
            memberships[lab] = left_shoulder_mf(x, p["peak"], p["right"])
        elif i == len(labels) - 1:
            memberships[lab] = right_shoulder_mf(x, p["left"], p["peak"])
        else:
            memberships[lab] = triangular_mf(x, p["left"], p["peak"], p["right"])

    return memberships


# ==========================================
# Function 8: Fuzzification
# ==========================================

def fuzzification(cfg, error, error_rate):
    sc = cfg["scaling"]

    scaled_error = scale_input(
        error,
        sc["error"]["actual_min"], sc["error"]["actual_max"],
        sc["error"]["scaled_min"], sc["error"]["scaled_max"],
    )
    scaled_rate = scale_input(
        error_rate,
        sc["error_rate"]["actual_min"], sc["error_rate"]["actual_max"],
        sc["error_rate"]["scaled_min"], sc["error_rate"]["scaled_max"],
    )

    error_memberships = get_input_memberships(cfg, "error", scaled_error)
    rate_memberships = get_input_memberships(cfg, "error_rate", scaled_rate)

    return scaled_error, scaled_rate, error_memberships, rate_memberships


# ==========================================
# Function 9: Apply Fuzzy Rules
# ==========================================

def apply_rules(cfg, error_memberships, rate_memberships):
    """AND = MIN, Aggregation = MAX."""
    labels = cfg["labels"]
    rules = cfg["rules"]
    activations = {lab: 0.0 for lab in cfg["output_labels"]}

    for rate_label in labels:
        for error_label in labels:
            height = min(rate_memberships[rate_label],
                         error_memberships[error_label])
            out_label = rules[rate_label][error_label]
            activations[out_label] = max(activations[out_label], height)

    return activations


# ==========================================
# Function 10: Height Defuzzification
# ==========================================

def defuzzification(cfg, activations):
    """output = sum(height * center) / sum(height)"""
    centers = cfg["output_centers"]
    numerator = 0.0
    denominator = 0.0

    for lab in cfg["output_labels"]:
        h = activations[lab]
        numerator += h * centers[lab]
        denominator += h

    if denominator == 0.0:
        return 0.0
    return numerator / denominator


# ==========================================
# Function 11: Normalize Output
# ==========================================

def normalize_output(cfg, fuzzy_output):
    """Map fuzzy output range to the normalized range, then clip."""
    o = cfg["scaling"]["output"]
    ratio = (fuzzy_output - o["scaled_min"]) / (o["scaled_max"] - o["scaled_min"])
    normalized = o["normalized_min"] + ratio * (o["normalized_max"] - o["normalized_min"])

    limit = abs(cfg["controller"]["normalized_output_limit"])
    return max(-limit, min(limit, normalized))


# ==========================================
# Function 12: Main Fuzzy Controller
# ==========================================

def fuzzy_controller(cfg, error, error_rate):
    """
    Inputs (units from the YAML scaling section):
        error      : position error  (rad)
        error_rate : error rate      (rad/s)
    Returns:
        normalized output in [-1, 1]
    """
    _, _, err_m, rate_m = fuzzification(cfg, error, error_rate)
    activations = apply_rules(cfg, err_m, rate_m)
    fuzzy_output = defuzzification(cfg, activations)
    return normalize_output(cfg, fuzzy_output)


# ==========================================
# Function 13: Joint Effort
# ==========================================

def compute_joint_effort(cfg, joint_name, target, actual,
                         previous_error, dt=None):
    """
    Returns (effort, error). Pass the returned error back as
    previous_error on the next control step (one per joint).

    On the first step, or when the target changes, start with
    previous_error = target - actual to avoid an error-rate spike.
    """
    if joint_name not in cfg["joints"]:
        raise ValueError("Unknown joint '%s'. Known: %s"
                         % (joint_name, sorted(cfg["joints"].keys())))

    ctrl = cfg["controller"]
    joint = cfg["joints"][joint_name]

    if dt is None:
        dt = 1.0 / ctrl["update_rate_hz"]

    # Respect joint limits
    target = max(joint["lower_limit_rad"], min(joint["upper_limit_rad"], target))
    error = calculate_error(target, actual)

    # Reached the target
    if abs(error) < ctrl["position_tolerance_rad"]:
        return 0.0, error

    error_rate = calculate_error_rate(error, previous_error, dt)
    out = fuzzy_controller(cfg, error, error_rate)

    # Deadband (assumed meaning of minimum_effort_ratio)
    if abs(out) < ctrl["minimum_effort_ratio"]:
       out = 0.0

    effort = out * joint["effort_scale"]
    effort = max(-joint["effort_limit"], min(joint["effort_limit"], effort))
    return effort, error


# ==========================================
# Tests
# ==========================================

if __name__ == "__main__":
    import copy
    import math

    here = os.path.dirname(os.path.abspath(__file__))
    cfg = load_config(os.path.join(here, "fuzzy_logic.yaml"))
    print("Config loaded and validated.")

    e_max = cfg["scaling"]["error"]["actual_max"]
    r_max = cfg["scaling"]["error_rate"]["actual_max"]

    print("\n=== Test 1: Error sweep (rate = 0) ===")
    for e in [-3.14, -2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0, 3.14]:
        print("error=%6.2f rad | rate= 0.00 | out=%7.3f"
              % (e, fuzzy_controller(cfg, e, 0.0)))

    print("\n=== Test 2: Rate sweep (error = 0.5) ===")
    for r in [-2.0, -1.0, -0.5, 0.0, 0.5, 1.0, 2.0]:
        print("error= 0.50 rad | rate=%5.2f | out=%7.3f"
              % (r, fuzzy_controller(cfg, 0.5, r)))

    print("\n=== Test 3: Sanity checks ===")
    assert abs(fuzzy_controller(cfg, 0.0, 0.0)) < 1e-9, "f(0,0) must be 0"
    assert fuzzy_controller(cfg, 0.5, 0.0) > 0
    assert fuzzy_controller(cfg, -0.5, 0.0) < 0

    # Same numbers as the hard-coded version
    assert abs(fuzzy_controller(cfg, 0.5, 0.0) - 0.159) < 1e-3
    assert abs(fuzzy_controller(cfg, 0.5, -0.5) - (-0.073)) < 1e-3
    assert abs(fuzzy_controller(cfg, 0.5, 2.0) - 0.826) < 1e-3
    print("Matches the hard-coded version.")

    steps = 15
    worst = 0.0
    for i in range(-steps, steps + 1):
        for j in range(-steps, steps + 1):
            e = i / steps * e_max
            r = j / steps * r_max
            worst = max(worst, abs(fuzzy_controller(cfg, e, r)
                                   + fuzzy_controller(cfg, -e, -r)))
    print("Max antisymmetry violation: %.2e" % worst)
    assert worst < 1e-9

    for i in range(-steps, steps + 1):
        for j in range(-steps, steps + 1):
            o = fuzzy_controller(cfg, i / steps * 5, j / steps * 5)
            assert -1.0 <= o <= 1.0
    print("All outputs within [-1, 1].")

    print("\n=== Test 4: Joint effort ===")
    eff, err = compute_joint_effort(cfg, "joint1", 0.8, 0.3, 0.5)
    print("joint1 target=0.8 actual=0.3 -> error=%.3f, effort=%.2f" % (err, eff))
    assert abs(eff - 9.55) < 0.05

    eff, err = compute_joint_effort(cfg, "joint1", 0.8, 0.79, 0.01)
    print("within tolerance -> effort=%.2f" % eff)
    assert eff == 0.0

    # Target beyond the joint limit is clipped
    eff, err = compute_joint_effort(cfg, "joint2", 10.0, 3.0, 0.14159)
    print("target 10 clipped to pi -> error=%.3f" % err)
    assert abs(err - (math.pi - 3.0)) < 1e-9

    print("\n=== Test 5: Config is really used ===")
    cfg2 = copy.deepcopy(cfg)
    cfg2["joints"]["joint2"]["effort_scale"] = 30.0
    a, _ = compute_joint_effort(cfg, "joint2", 0.8, 0.3, 0.5)
    b, _ = compute_joint_effort(cfg2, "joint2", 0.8, 0.3, 0.5)
    print("joint2 effort scale 60 -> %.2f, scale 30 -> %.2f" % (a, b))
    assert abs(a - 2 * b) < 1e-9

    cfg3 = copy.deepcopy(cfg)
    cfg3["rules"]["Z"]["Z"] = "PS"
    assert fuzzy_controller(cfg3, 0.0, 0.0) > 0
    print("Changing a rule in the config changes the output.")

    print("\n=== Test 6: Validation errors ===")
    bad = copy.deepcopy(cfg)
    del bad["rules"]["PB"]["Z"]
    try:
        validate_config(bad)
        raise AssertionError("should have failed")
    except ValueError as ex:
        print("OK ->", ex)

    bad = copy.deepcopy(cfg)
    del bad["scaling"]["error_rate"]
    try:
        validate_config(bad)
        raise AssertionError("should have failed")
    except ValueError as ex:
        print("OK ->", ex)

    try:
        compute_joint_effort(cfg, "joint9", 0.5, 0.0, 0.5)
        raise AssertionError("should have failed")
    except ValueError as ex:
        print("OK ->", ex)

    print("\nAll tests passed.")
