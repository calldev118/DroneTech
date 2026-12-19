"""PX4 v1.18 messages as DDS types, built from PX4's own .msg files.

PX4 sends and receives its uORB messages over uXRCE-DDS as the DDS types
"px4_msgs::msg::dds_::<Name>_" on topics "rt/fmu/out/<topic>" and "rt/fmu/in/<topic>"
(from src/modules/uxrce_dds_client/dds_topics.yaml). Since PX4 v1.16 a message whose
MESSAGE_VERSION is not 0 gets "_v<version>" added to its topic name.

Instead of copying field lists by hand, msg_class() reads the .msg file from the PX4 tree
(tools/sitl/PX4-Autopilot, read only) and makes a Cyclone DDS dataclass with the same
fields in the same order: the CDR bytes are then identical to what PX4's generated
serializers (uORB/ucdr/*.h) write, which check_tools.py tests size by size.
"""
import re
import types
from dataclasses import dataclass, field
from pathlib import Path

import cyclonedds.idl.types as t
from cyclonedds.idl import IdlStruct

ROOT = Path(__file__).resolve().parents[2]
PX4 = ROOT / "tools" / "sitl" / "PX4-Autopilot"
MSG = PX4 / "msg"
UCDR = PX4 / "build" / "px4_sitl_sih" / "uORB" / "ucdr"

PRIM = {"uint8": t.uint8, "int8": t.int8, "uint16": t.uint16, "int16": t.int16,
        "uint32": t.uint32, "int32": t.int32, "uint64": t.uint64, "int64": t.int64,
        "float32": t.float32, "float64": t.float64, "bool": bool, "char": t.uint8}

# the command and state numbers the labs use (from the .msg files and px4_custom_mode.h)
CMD_NAV_LAND, CMD_DO_SET_MODE, CMD_ARM_DISARM = 21, 176, 400
MAIN_MODE_POSCTL, MAIN_MODE_OFFBOARD = 3, 6
NAV_STATE = {0: "Manual", 1: "Altitude", 2: "Position", 3: "Mission", 4: "Hold", 5: "Return",
             14: "Offboard", 15: "Stabilized", 17: "Takeoff", 18: "Land", 12: "Descend"}
ARMED = 2
RESULT = {0: "ACCEPTED", 1: "TEMPORARILY_REJECTED", 2: "DENIED", 3: "UNSUPPORTED",
          4: "FAILED", 5: "IN_PROGRESS", 6: "CANCELLED"}


def msg_file(name):
    for f in (MSG / "versioned" / f"{name}.msg", MSG / f"{name}.msg"):
        if f.exists():
            return f
    raise FileNotFoundError(name)


def parse_msg(name):
    """Fields [(name, type, array_length or 0)] and MESSAGE_VERSION of a PX4 .msg file."""
    fields, version = [], 0
    for line in msg_file(name).read_text().splitlines():
        line = line.split("#", 1)[0].strip()
        if not line:
            continue
        m = re.match(r"(\w+)(\[(\d+)\])?\s+(\w+)\s*(=\s*(\S+))?$", line)
        if not m:
            continue
        typ, n, fname, const = m.group(1), m.group(3), m.group(4), m.group(6)
        if const is not None:                          # a constant, not a field
            if fname == "MESSAGE_VERSION":
                version = int(const)
            continue
        fields.append((fname, typ, int(n) if n else 0))
    return fields, version


_CACHE = {}


def msg_class(name):
    """A Cyclone DDS dataclass for PX4 message `name` (e.g. "VehicleStatus")."""
    if name in _CACHE:
        return _CACHE[name]
    fields, _ = parse_msg(name)
    ann, defaults = {}, {}
    for fname, typ, n in fields:
        base = PRIM[typ]
        if n:
            ann[fname] = t.array[base, n]
            zero = False if base is bool else (0.0 if base in (t.float32, t.float64) else 0)
            defaults[fname] = field(default_factory=lambda n=n, z=zero: [z] * n)
        else:
            ann[fname] = base
            defaults[fname] = False if base is bool else (0.0 if base in (t.float32, t.float64) else 0)

    def body(ns):
        ns["__annotations__"] = ann
        ns.update(defaults)
    cls = types.new_class(name + "_", (IdlStruct,), {"typename": f"px4_msgs::msg::dds_::{name}_"},
                          body)
    cls = dataclass(cls)
    _CACHE[name] = cls
    return cls


def topic_name(topic, name):
    """The DDS topic name PX4 uses: rt/fmu/out/vehicle_status -> rt/fmu/out/vehicle_status_v4."""
    _, version = parse_msg(name)
    return "rt/" + topic.lstrip("/") + (f"_v{version}" if version else "")


def px4_cdr_size(snake):
    """ucdr_topic_size_<snake>() from PX4's generated header: the CDR size PX4 sends."""
    h = (UCDR / f"{snake}.h").read_text()
    return int(re.search(r"ucdr_topic_size_\w+\(\)\s*\{\s*return (\d+);", h).group(1))


def snake(name):
    return re.sub(r"(?<!^)(?=[A-Z])", "_", name).lower()


def out_topics():
    """PX4's default /fmu/out topics with their rate limits (dds_topics.yaml)."""
    y = (PX4 / "src" / "modules" / "uxrce_dds_client" / "dds_topics.yaml").read_text()
    pubs = y.split("subscriptions:")[0]
    out = []
    for m in re.finditer(r"- topic: (\S+)\s+type: px4_msgs::msg::(\w+)(\s+rate_limit: ([\d.]+))?",
                         pubs):
        out.append((m.group(1), m.group(2), float(m.group(4)) if m.group(4) else None))
    return out
