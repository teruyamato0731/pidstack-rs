"""Check that the shared guides are present and navigate within generated Rustdoc."""

from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit


class Page(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.links = []
        self.ids = set()
        self.feed(path.read_text(encoding="utf-8"))

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if "id" in attrs:
            self.ids.add(attrs["id"])
        if tag == "a" and "href" in attrs:
            self.links.append(attrs["href"])


root = Path("target/doc").resolve()
crate = root / "pidstack"
guide = crate / "guide"
pages = [crate / "index.html", guide / "index.html"]
pages.extend(crate / f"struct.{name}.html" for name in (
    "Pid", "Controller", "Range", "RateLimiter", "LowPassFilter",
    "Differentiator", "TrapezoidalProfiler",
))
pages.extend(guide / name / "index.html" for name in (
    "installation", "usage", "pid", "controller", "components",
    "trapezoidal_profiler", "numerical_contract", "examples",
))

for path in pages:
    page = Page(path)
    for href in page.links:
        link = urlsplit(href)
        if link.scheme or link.netloc or not link.path:
            continue
        target = (path.parent / unquote(link.path)).resolve()
        if not target.is_relative_to(root):
            continue
        assert not link.path.endswith(".md"), (path, href)
        if link.path.endswith(".html"):
            assert target.is_file(), (path, href)
            # Rustdoc source pages use JS-handled line ranges such as #1-88.
            if link.fragment and target.is_relative_to(crate):
                assert unquote(link.fragment) in Page(target).ids, (path, href)
    print("Verified", path.relative_to(root))
