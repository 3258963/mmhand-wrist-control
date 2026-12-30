"""确保导读指向可打开的文件，模式表与示例数值和当前代码一致。"""

import re
from pathlib import Path
from urllib.parse import unquote, urlsplit

import pytest

from wrist.control.allocation import TDA_PRELOAD_RAISED, allocation_step
from wrist.control.coordinates import ui_to_model_torque
from wrist.geometry.model import positive_null_direction, wrist_eval
from wrist.modes import MODES

ROOT = Path(__file__).resolve().parents[1]
DOCS = ROOT / "docs"


def test_document_links_resolve():
    pages = [ROOT / "README.md", *DOCS.rglob("*.md")]
    for page in pages:
        for link in re.findall(r"\]\(([^)]+)\)", page.read_text(encoding="utf-8")):
            url = urlsplit(link)
            if not url.scheme and url.path:
                target = (page.parent / unquote(url.path)).resolve()
                assert target.is_relative_to(ROOT) and target.exists(), (page.name, link)


def test_modes_table_follows_selector():
    page = (DOCS / "腕部控制模式与逻辑.md").read_text(encoding="utf-8")
    rows = re.findall(r"^\| (\S+) \| `([a-z0-9_]+)` \|", page, flags=re.MULTILINE)
    assert rows == [(m.name, m.key) for m in MODES]


def test_guide_computations_at_model_zero():
    pose = wrist_eval(0.0, 0.0)
    n = positive_null_direction(0.0, 0.0, out_model=pose)
    assert n is not None
    tau = ui_to_model_torque(0.1, 0.0)
    forces, flags, alpha, info = allocation_step(pose.r_m, n, *tau, 3.0, 0.5, 29.0)
    assert forces is not None and alpha == pytest.approx(1.0)
    assert flags & TDA_PRELOAD_RAISED
    guide = (DOCS / "代码导读.md").read_text(encoding="utf-8")
    for values in ([5 * v for v in n], forces):
        shown = "[" + ", ".join(f"{v:.3f}" for v in values) + "] N"
        assert shown in guide
    modes = (DOCS / "腕部控制模式与逻辑.md").read_text(encoding="utf-8")
    assert f"t ≈ {info['t']:.3f} N" in modes
