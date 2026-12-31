"""Image validation (docs/spec.md section 10.2)."""

import json

import pytest

from vernier import ImageError, loads_image, validate, regs as R
from vernier.image import as_image, load


def good():
    return {"imem": [{"addr": 0, "word": 12345}],
            "regs": [{"addr": 16, "value": 1}],
            "enable_mask": 1}


def test_spec_example_is_valid():
    img = validate(good())
    assert img.imem == [(0, 12345)]
    assert img.regs == [(16, 1)]
    assert img.enable_mask == 1


def test_roundtrip_json():
    img = loads_image(json.dumps(good()))
    assert validate(img.to_dict()) == img
    assert as_image(img) == img
    assert as_image(json.dumps(good())) == img


def test_load_from_file():
    # write inside the project (tools/tests/.out), never /tmp
    from pathlib import Path
    out = Path(__file__).parent / ".out"
    out.mkdir(exist_ok=True)
    p = out / "img.json"
    p.write_text(json.dumps(good()))
    assert load(p).imem == [(0, 12345)]
    try:
        p.write_text("{not json")
        with pytest.raises(ImageError, match="img.json"):
            load(p)
    finally:
        p.unlink()
        out.rmdir()


def test_meta_allowed():
    d = good()
    d["meta"] = {"program": "uart_tx"}
    assert validate(d).meta == {"program": "uart_tx"}


@pytest.mark.parametrize("mutate, msg", [
    (lambda d: d.pop("imem"), "missing"),
    (lambda d: d.pop("regs"), "missing"),
    (lambda d: d.pop("enable_mask"), "missing"),
    (lambda d: d.update(extra=1), "unknown key"),
    (lambda d: d.update(imem={}), "list"),
    (lambda d: d.update(regs={}), "list"),
    (lambda d: d.update(meta=[]), "meta"),
    (lambda d: d["imem"].append({"addr": 32, "word": 0}), r"imem\[1\].addr"),
    (lambda d: d["imem"].append({"addr": 63, "word": 0}), r"imem\[1\].addr"),
    (lambda d: d["imem"].append({"addr": 64, "word": 0}), r"imem\[1\].addr"),
    (lambda d: d["imem"].append({"addr": -1, "word": 0}), r"imem\[1\].addr"),
    (lambda d: d["imem"].append({"addr": 1, "word": 1 << 20}), r"imem\[1\].word"),
    (lambda d: d["imem"].append({"addr": 1, "word": -1}), r"imem\[1\].word"),
    (lambda d: d["imem"].append({"addr": 0, "word": 1}), "duplicate"),
    (lambda d: d["imem"].append({"addr": 1}), "missing"),
    (lambda d: d["imem"].append({"addr": 1, "word": 1, "x": 0}), "unknown key"),
    (lambda d: d["imem"].append({"addr": "1", "word": 1}), "integer"),
    (lambda d: d["imem"].append({"addr": True, "word": 1}), "integer"),
    (lambda d: d["imem"].append([1, 2]), "object"),
    (lambda d: d["regs"].append({"addr": 0x100, "value": 0}), r"regs\[1\].addr"),
    (lambda d: d["regs"].append({"addr": 0x10, "value": 0x10000}), r"regs\[1\].value"),
    (lambda d: d["regs"].append({"addr": 0x0A, "value": 0}), "not a mapped"),
    (lambda d: d["regs"].append({"addr": R.ID, "value": 0}), "read-only"),
    (lambda d: d["regs"].append({"addr": R.LANE0_PC, "value": 0}), "read-only"),
    (lambda d: d["regs"].append({"addr": R.TDC1_EVCOUNT, "value": 0}), "read-only"),
    (lambda d: d["regs"].append({"addr": R.CTRL, "value": 1}), "CTRL"),
    (lambda d: d.update(enable_mask=16), "enable_mask"),
    (lambda d: d.update(enable_mask=-1), "enable_mask"),
    (lambda d: d.update(enable_mask=1.0), "integer"),
])
def test_invalid(mutate, msg):
    d = good()
    mutate(d)
    with pytest.raises(ImageError, match=msg):
        validate(d)


def test_imem_top_address_valid():
    d = good()
    d["imem"].append({"addr": R.IMEM_DEPTH - 1, "word": 1})
    assert validate(d).imem[-1] == (31, 1)


def test_not_an_object():
    with pytest.raises(ImageError):
        validate([])
    with pytest.raises(ImageError, match="invalid JSON"):
        loads_image("{")
