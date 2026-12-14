"""Message definitions beside the bags (docs/flight-data.md "Recording").

``ros2 bag record`` (Jazzy) stores each topic's message definition in the MCAP
file, but finds none for the types an action generates (``<pkg>/action/
<Name>_FeedbackMessage``, ``..._SendGoal_Request`` ...): those topics are
recorded without a schema and cannot be decoded offline ("Message definition
... not found"; the 12-08 flight review, R-2). After each bag stops the
daemon writes ``rosbag_definitions.json`` into the flight: for every type of
the flight's bags, its complete ``ros2msg`` definition (the type, then each
nested type after a ``====`` separator and ``MSG: <type>``, as MCAP's
``ros2msg`` schema encoding has it), built from the installed interfaces as
they ran. ``iii flight-data verify`` checks that every recorded type has a
definition in the MCAP file or in this file.

API: ``message_definition(type_name) -> str`` (raises ``LookupError``);
``bag_types(flight_path) -> set[str]``; ``write_definitions(flight_path) ->
dict`` (``{"types": n, "missing": [...]}``).
"""

from __future__ import annotations

import importlib
import json
from pathlib import Path
import re
from typing import Any

import yaml

from . import layout

DEFINITIONS_FILE = "rosbag_definitions.json"
SEPARATOR = "=" * 80
# rosidl's IDL names -> .msg names.
_PRIMITIVES = {
    "boolean": "bool", "octet": "byte", "char": "char", "float": "float32", "double": "float64",
    "long double": "float64", "int8": "int8", "uint8": "uint8", "int16": "int16", "uint16": "uint16",
    "int32": "int32", "uint32": "uint32", "int64": "int64", "uint64": "uint64",
    "string": "string", "wstring": "wstring",
}
_SEQUENCE = re.compile(r"^sequence<(.+?)(?:,\s*(\d+))?>$")
_ARRAY = re.compile(r"^(.+)\[(\d+)\]$")
_BOUNDED = re.compile(r"^(w?string)<(\d+)>$")
_ACTION_PARTS = {
    "Goal": ("Goal",), "Result": ("Result",), "Feedback": ("Feedback",),
    "FeedbackMessage": ("Impl", "FeedbackMessage"),
    "SendGoal_Request": ("Impl", "SendGoalService", "Request"),
    "SendGoal_Response": ("Impl", "SendGoalService", "Response"),
    "GetResult_Request": ("Impl", "GetResultService", "Request"),
    "GetResult_Response": ("Impl", "GetResultService", "Response"),
}


def message_class(type_name: str) -> Any:
    """The Python class of ``pkg/msg/Name``, ``pkg/srv/Name_Request`` or ``pkg/action/Name_Part``."""
    parts = type_name.split("/")
    if len(parts) == 2:
        # A nested field type (pkg/Name): a message, or a part of an action.
        for kind in ("msg", "action", "srv"):
            try:
                return message_class(f"{parts[0]}/{kind}/{parts[1]}")
            except LookupError:
                continue
        raise LookupError(f"no installed type {type_name}")
    if len(parts) != 3:
        raise LookupError(f"not a ROS type name: {type_name}")
    package, kind, name = parts
    try:
        module = importlib.import_module(f"{package}.{kind}")
    except ImportError as exc:
        raise LookupError(f"{type_name}: {exc}") from exc
    if kind == "msg":
        found = getattr(module, name, None)
    elif kind == "srv":
        base, _, side = name.rpartition("_")
        found = getattr(getattr(module, base, None), side, None) if side in ("Request", "Response") else None
        if found is None and side == "Event":
            found = getattr(getattr(module, base, None), "Event", None)
    elif kind == "action":
        found = None
        for suffix, path in _ACTION_PARTS.items():
            if name.endswith("_" + suffix):
                found = getattr(module, name[: -len(suffix) - 1], None)
                for attribute in path:
                    found = getattr(found, attribute, None)
                break
    else:
        found = None
    if found is None:
        raise LookupError(f"no installed type {type_name}")
    return found


def _field_type(idl: str) -> tuple[str, str | None]:
    """(.msg field type, nested type name or None) of an IDL field type."""
    match = _SEQUENCE.match(idl)
    if match:
        inner, nested = _field_type(match.group(1))
        return (f"{inner}[<={match.group(2)}]" if match.group(2) else f"{inner}[]"), nested
    match = _ARRAY.match(idl)
    if match:
        inner, nested = _field_type(match.group(1))
        return f"{inner}[{match.group(2)}]", nested
    match = _BOUNDED.match(idl)
    if match:
        return f"{match.group(1)}<={match.group(2)}", None
    if idl in _PRIMITIVES:
        return _PRIMITIVES[idl], None
    # pkg/Name: written as given and defined below under "MSG: pkg/Name", as
    # rosbag2 writes its dependencies.
    return idl, idl


def _own_text(cls: Any) -> tuple[str, list[str]]:
    lines, nested = [], []
    for field_name, idl in cls.get_fields_and_field_types().items():
        written, dependency = _field_type(idl)
        lines.append(f"{written} {field_name}")
        if dependency is not None:
            nested.append(dependency)
    return "\n".join(lines) + "\n", nested


def message_definition(type_name: str) -> str:
    cls = message_class(type_name)
    text, pending = _own_text(cls)
    seen = {type_name, "/".join(type_name.split("/")[::2])}
    parts = [text]
    while pending:
        dependency = pending.pop(0)
        if dependency in seen:
            continue
        seen.add(dependency)
        own, more = _own_text(message_class(dependency))
        parts.append(f"{SEPARATOR}\nMSG: {dependency}\n{own}")
        pending.extend(more)
    return "\n".join(parts)


def bag_types(flight_path: Path) -> set[str]:
    types = set()
    for metadata in sorted(Path(flight_path).glob("rosbag*/metadata.yaml")):
        try:
            info = (yaml.safe_load(metadata.read_text(encoding="utf-8")) or {}).get("rosbag2_bagfile_information") or {}
        except (OSError, yaml.YAMLError):
            continue
        for entry in info.get("topics_with_message_count") or []:
            try:
                types.add(str(entry["topic_metadata"]["type"]))
            except (KeyError, TypeError):
                continue
    return types


def write_definitions(flight_path: Path) -> dict:
    flight_path = Path(flight_path)
    path = flight_path / DEFINITIONS_FILE
    try:
        existing = json.loads(path.read_text(encoding="utf-8"))
    except (OSError, ValueError):
        existing = {}
    definitions = dict(existing.get("types") or {})
    missing = []
    for type_name in sorted(bag_types(flight_path)):
        if type_name in definitions:
            continue
        try:
            definitions[type_name] = message_definition(type_name)
        except Exception as exc:  # an uninstalled or unknown type
            missing.append(f"{type_name}: {exc}")
    document = {"encoding": "ros2msg", "types": dict(sorted(definitions.items())), "missing": missing}
    layout.write_atomically(path, json.dumps(document, indent=1) + "\n")
    return {"types": len(definitions), "missing": missing}
