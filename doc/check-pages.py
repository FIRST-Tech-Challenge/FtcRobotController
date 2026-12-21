"""Check the built MkDocs site using only the Python standard library."""

from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urljoin, urlparse
from xml.etree import ElementTree
import json
import re


class Page(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.ids = set()
        self.links = []
        self.feed(path.read_text(encoding="utf-8"))
        self.close()

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if "id" in attrs:
            self.ids.add(attrs["id"])
        if tag in ("a", "script", "link", "img", "source"):
            link = attrs.get("href") or attrs.get("src")
            if link:
                self.links.append(link)


root = Path(__file__).resolve().parents[1]
site = root / "build/site"
pages = {path: Page(path) for path in site.rglob("index.html")}
errors = []
count = 0
sources = (root / "docs").rglob("*.md")
expected = set()
for source in sources:
    rel = source.relative_to(root / "docs")
    folder = rel.parent if rel.name == "index.md" else rel.with_suffix("")
    expected.add(site / folder / "index.html")
if not expected:
    raise SystemExit("No source pages found")
for path in expected.symmetric_difference(pages):
    errors.append(f"Source/build mismatch: {path.relative_to(site)}")

for path, page in pages.items():
    for link in page.links:
        url = urlparse(urljoin(path.as_uri(), link))
        if url.scheme != "file":
            continue
        count += 1
        target = Path(unquote(url.path))
        if target.is_dir():
            target /= "index.html"
        if not target.is_file() or (
            url.fragment and target in pages and unquote(url.fragment) not in pages[target].ids
        ):
            errors.append(f"{path.relative_to(site)}: {link}")

for path in (site / "assets").rglob("*.svg"):
    ElementTree.parse(path)
for path in [root / "README.md", root / ".github/CONTRIBUTING.md",
             *root.glob("doc/*.md"), *root.glob("TeamCode/**/teamcode/readme.md")]:
    for link in re.findall(r"\]\(([^)]*)\)", path.read_text(encoding="utf-8")):
        url = urlparse(link)
        if not url.scheme and not (path.parent / unquote(url.path)).exists():
            errors.append(f"{path.relative_to(root)}: {link}")

index = json.loads((site / "search/search_index.json").read_text(encoding="utf-8"))
if not any("PracticeDriveIntake" in entry["text"] for entry in index["docs"]):
    errors.append("PracticeDriveIntake missing from search index")
print(f"{len(pages)} pages; {count} internal references; {len(errors)} errors")
if errors:
    raise SystemExit("\n".join(errors))
