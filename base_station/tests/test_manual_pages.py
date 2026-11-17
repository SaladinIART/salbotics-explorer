"""The Explorer 6 and Gecko manual pages build from their Markdown, embed every picture, and leave no Markdown or
internal names behind."""
import importlib.util
import re
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
spec = importlib.util.spec_from_file_location("manual_page", ROOT / "product" / "rover" / "manual_page.py")
MP = importlib.util.module_from_spec(spec)
spec.loader.exec_module(MP)


def test_pages_build_clean():
    for name, (title, _out, pages) in MP.BOOKS.items():
        page = MP.build(name).read_text(encoding="utf-8")
        md = "\n".join((ROOT / "product" / "rover" / name / p).read_text(encoding="utf-8") for p in pages)
        assert page.count("<img") == len(re.findall(r"!\[[^\]]*\]\(img/", md))
        text = re.sub(r"<[^>]+>", "", re.sub(r'data:image/png;base64,[^"]+', "", page))
        assert "**" not in text and not re.search(r"^\s*\|", text, re.M)
        assert not re.search(r"rover|torquelab|\bCP-|\bD-0\d\d", text, re.I)
        assert f"<title>{title} manual</title>" in page and "Draft" in page
