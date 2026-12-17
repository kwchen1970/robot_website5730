import argparse
import re
from html.parser import HTMLParser
from pathlib import Path
from urllib.parse import unquote, urlsplit


class Page(HTMLParser):
    def __init__(self, path):
        super().__init__()
        self.references = []
        self.ids = set()
        self.feed(path.read_text(encoding='utf-8'))

    def handle_starttag(self, tag, attributes):
        attributes = dict(attributes)
        if 'id' in attributes:
            self.ids.add(attributes['id'])
        self.references.extend(attributes[key] for key in ('href', 'src') if attributes.get(key))


parser = argparse.ArgumentParser()
parser.add_argument('directory', type=Path)
root = parser.parse_args().directory.resolve()
errors = []
pages = {}
for path in root.rglob('*'):
    if not re.fullmatch(r'[a-z0-9_]+(?:\.[a-z0-9_]+)?', path.name) or path.name == 'node_modules':
        errors.append(f'Invalid filename: {path.relative_to(root)}')
    if path.suffix in {'.mov', '.mp4', '.webm', '.mkv', '.avi'}:
        errors.append(f'Local video: {path.relative_to(root)}')
    if path.suffix == '.html' and path.is_file():
        pages[path] = Page(path)

for name in ('index', 'design', 'system', 'results', 'conclusion', 'appendix'):
    if root / f'{name}.html' not in pages:
        errors.append(f'Missing {name}.html')

for path, page in pages.items():
    for reference in page.references:
        url = urlsplit(reference)
        if url.scheme or url.netloc:
            continue
        relative = unquote(url.path)
        target = path.parent
        for segment in Path(relative).parts:
            if segment == '..':
                target = target.parent
            elif target.is_dir() and segment in {item.name for item in target.iterdir()}:
                target /= segment
            else:
                errors.append(f'{path.name}: missing or incorrectly cased path {reference}')
                break
        else:
            target = target if relative else path
            if relative.startswith('/') or not target.is_relative_to(root) or not target.is_file():
                errors.append(f'{path.name}: invalid local target {reference}')
            elif url.fragment and target in pages and unquote(url.fragment) not in pages[target].ids:
                errors.append(f'{path.name}: missing anchor {reference}')

if errors:
    raise SystemExit('\n'.join(errors))
print(f'Validated {len(pages)} pages in {root.name}')
