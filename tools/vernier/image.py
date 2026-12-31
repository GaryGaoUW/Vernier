"""Program image (docs/spec.md section 10.2): load and validate.

Format::

    { "imem": [{"addr": 0, "word": 12345}, ...],
      "regs": [{"addr": 16, "value": 1}, ...],
      "enable_mask": 1 }

An optional top-level ``"meta"`` object is accepted and ignored. Any other key
is an error (catches typos).
"""

from __future__ import annotations

import json
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any, Dict, List, Tuple, Union

from . import regs as R


class ImageError(ValueError):
    pass


@dataclass
class Image:
    imem: List[Tuple[int, int]] = field(default_factory=list)   # (addr, word)
    regs: List[Tuple[int, int]] = field(default_factory=list)   # (addr, value), in order
    enable_mask: int = 0
    init: List[Tuple[int, int]] = field(default_factory=list)  # (lane, 20-bit word)
    meta: Dict[str, Any] = field(default_factory=dict)

    def to_dict(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {
            "imem": [{"addr": a, "word": w} for a, w in self.imem],
            "regs": [{"addr": a, "value": v} for a, v in self.regs],
            "enable_mask": self.enable_mask,
            **({"init": [{"lane": l, "word": w} for l, w in self.init]} if self.init else {}),
        }
        if self.meta:
            d["meta"] = self.meta
        return d


_TOP_KEYS = {"imem", "regs", "enable_mask"}


def _int(v, where: str) -> int:
    # bool is a subclass of int in Python; reject it explicitly
    if isinstance(v, bool) or not isinstance(v, int):
        raise ImageError(f"{where}: expected an integer, got {v!r}")
    return v


def _entry(e, keys: Tuple[str, str], where: str) -> Tuple[int, int]:
    if not isinstance(e, dict):
        raise ImageError(f"{where}: expected an object, got {e!r}")
    missing = [k for k in keys if k not in e]
    if missing:
        raise ImageError(f"{where}: missing key(s) {missing}")
    extra = sorted(set(e) - set(keys))
    if extra:
        raise ImageError(f"{where}: unknown key(s) {extra}")
    return _int(e[keys[0]], f"{where}.{keys[0]}"), _int(e[keys[1]], f"{where}.{keys[1]}")


def validate(d: Any) -> Image:
    """Validate an image dict and return an :class:`Image`. Raises :class:`ImageError`."""
    if not isinstance(d, dict):
        raise ImageError("image: top level must be an object")
    missing = sorted(_TOP_KEYS - set(d))
    if missing:
        raise ImageError(f"image: missing key(s) {missing}")
    extra = sorted(set(d) - _TOP_KEYS - {"meta", "init"})
    if extra:
        raise ImageError(f"image: unknown key(s) {extra}")

    img = Image()

    if not isinstance(d["imem"], list):
        raise ImageError("imem: must be a list")
    seen = set()
    for i, e in enumerate(d["imem"]):
        where = f"imem[{i}]"
        a, w = _entry(e, ("addr", "word"), where)
        if not 0 <= a < R.IMEM_DEPTH:
            raise ImageError(f"{where}.addr: {a} outside 0..{R.IMEM_DEPTH - 1}")
        if not 0 <= w < (1 << R.IMEM_WORD_BITS):
            raise ImageError(f"{where}.word: 0x{w:X} does not fit in {R.IMEM_WORD_BITS} bits")
        if a in seen:
            raise ImageError(f"{where}.addr: duplicate address {a}")
        seen.add(a)
        img.imem.append((a, w))

    if not isinstance(d["regs"], list):
        raise ImageError("regs: must be a list")
    for i, e in enumerate(d["regs"]):
        where = f"regs[{i}]"
        a, v = _entry(e, ("addr", "value"), where)
        if not 0 <= a <= 0xFF:
            raise ImageError(f"{where}.addr: 0x{a:X} outside 0x00..0xFF")
        if not 0 <= v <= 0xFFFF:
            raise ImageError(f"{where}.value: 0x{v:X} does not fit in 16 bits")
        if a not in R.REG_MAP:
            raise ImageError(f"{where}.addr: 0x{a:02X} is not a mapped register")
        mr = R.REG_MAP[a]
        if a == R.CTRL:
            raise ImageError(f"{where}: CTRL is managed by the loader (use enable_mask)")
        if mr.reg.is_read_only:
            raise ImageError(f"{where}: {mr.name} (0x{a:02X}) is read-only")
        img.regs.append((a, v))

    m = _int(d["enable_mask"], "enable_mask")
    if not 0 <= m < (1 << R.NLANES):
        raise ImageError(f"enable_mask: 0x{m:X} outside 0..0x{(1 << R.NLANES) - 1:X}")
    img.enable_mask = m

    init = d.get("init", [])
    if not isinstance(init, list):
        raise ImageError("init: must be a list")
    for i, e in enumerate(init):
        where = f"init[{i}]"
        lane, w = _entry(e, ("lane", "word"), where)
        if not 0 <= lane < R.NLANES:
            raise ImageError(f"{where}.lane: {lane} outside 0..{R.NLANES - 1}")
        if not 0 <= w < (1 << 20):
            raise ImageError(f"{where}.word: 0x{w:X} is not a 20-bit instruction")
        img.init.append((lane, w))

    meta = d.get("meta", {})
    if not isinstance(meta, dict):
        raise ImageError("meta: must be an object")
    img.meta = dict(meta)
    return img


def loads(text: str) -> Image:
    try:
        d = json.loads(text)
    except json.JSONDecodeError as e:
        raise ImageError(f"image: invalid JSON: {e}") from None
    return validate(d)


def load(path: Union[str, Path]) -> Image:
    p = Path(path)
    try:
        return loads(p.read_text())
    except ImageError as e:
        raise ImageError(f"{p}: {e}") from None


def as_image(obj: Union[Image, Dict[str, Any], str, Path]) -> Image:
    """Accept an Image, a dict, a JSON string or a path."""
    if isinstance(obj, Image):
        return validate(obj.to_dict())
    if isinstance(obj, dict):
        return validate(obj)
    if isinstance(obj, Path):
        return load(obj)
    if isinstance(obj, str):
        s = obj.lstrip()
        return loads(obj) if s.startswith("{") else load(obj)
    raise ImageError(f"cannot interpret {type(obj).__name__} as an image")
