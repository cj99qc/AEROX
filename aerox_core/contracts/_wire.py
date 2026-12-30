"""Strict, deterministic JSON conversion shared by payloads and envelopes."""
from __future__ import annotations

import json
from dataclasses import fields, is_dataclass
from typing import Any, Mapping, TypeVar

T = TypeVar("T")


def wire(value: Any) -> Any:
    """Copy records recursively, including read-only mappings and tuple arrays."""
    if is_dataclass(value):
        return {f.name: wire(getattr(value, f.name)) for f in fields(value)}
    if isinstance(value, Mapping):
        return {k: wire(v) for k, v in value.items()}
    if isinstance(value, (tuple, list)):
        return [wire(item) for item in value]
    return value


def record(model: type[T], data: Mapping[str, Any]) -> T:
    """Wire records must carry even fields that have Python constructor defaults."""
    if not isinstance(data, Mapping):
        raise ValueError(f"{model.__name__} must be an object")
    expected = {f.name for f in fields(model)}
    missing = expected.difference(data)
    extra = set(data).difference(expected)
    if missing or extra:
        raise ValueError(f"{model.__name__} fields missing={sorted(missing)}, "
                         f"unexpected={sorted(map(str, extra))}")
    return model(**data)


def _unique_object(pairs: list[tuple[str, Any]]) -> dict[str, Any]:
    result = {}
    for key, value in pairs:
        if key in result:
            raise ValueError(f"duplicate JSON field {key!r}")
        result[key] = value
    return result


def _invalid_number(value: str) -> None:
    raise ValueError(f"non-finite JSON number {value}")


def decode(text: str) -> dict[str, Any]:
    if not isinstance(text, str):
        raise ValueError("expected JSON text")
    result = json.loads(text, object_pairs_hook=_unique_object, parse_constant=_invalid_number)
    if not isinstance(result, dict):
        raise ValueError("expected a JSON object")
    return result


def encode(data: Mapping[str, Any]) -> str:
    return json.dumps(data, allow_nan=False, sort_keys=True, separators=(",", ":"))
