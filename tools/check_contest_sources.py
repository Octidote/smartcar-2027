"""Compare official contest article text, reference URLs and embedded images."""

import argparse
from concurrent.futures import ThreadPoolExecutor
from datetime import datetime, timedelta, timezone
from hashlib import sha256
from html.parser import HTMLParser
import json
from pathlib import Path
import re
import subprocess
from time import sleep
from urllib.parse import parse_qsl, urlencode, urljoin, urlsplit, urlunsplit


BASELINE = Path(__file__).resolve().parents[1] / '规则解读' / '官方来源版本.json'
USER_AGENT = ('Mozilla/5.0 (Windows NT 10.0; Win64; x64) AppleWebKit/537.36 '
              'Chrome/142.0.0.0 Safari/537.36')
FALLBACK = 'https://blog.csdn.net/zhuoqingjoking97298/article/details/'
TIMESTAMP = re.compile(r'20\d{2}-\d\d-\d\d \d\d:\d\d:\d\d')
CHINA_TIME = timezone(timedelta(hours=8))
IMAGE_LIMIT_BYTES = 16 * 1024 * 1024
PNG_SIGNATURE = b'\x89PNG\r\n\x1a\n'
TRACKING = {'spm', 'sharerid', 'sharerefer', 'sharesource', 'sharetype'}


def normalize_reference(base_url, raw):
    if not raw or raw.startswith('#'):
        return None
    url = urlsplit(urljoin(base_url, raw))
    if url.scheme not in ('http', 'https') or not url.netloc:
        return None
    query = urlencode([(key, value) for key, value in parse_qsl(url.query, keep_blank_values=True)
                       if key.lower() not in TRACKING and not key.lower().startswith('utm_')])
    return urlunsplit((url.scheme, url.netloc.lower(), url.path, query, url.fragment))


class ArticleBody(HTMLParser):
    def __init__(self):
        super().__init__()
        self.depth = 0
        self.fragments = []
        self.references = []
        self.revision = None

    def handle_starttag(self, tag, attrs):
        attrs = dict(attrs)
        if tag == 'meta' and attrs.get('property') == 'article:modified_time':
            try:
                stamp = datetime.fromisoformat(attrs.get('content') or '')
                if stamp.tzinfo is not None:
                    self.revision = stamp.astimezone(CHINA_TIME).strftime('%Y-%m-%d %H:%M:%S')
            except ValueError:
                pass
        if tag == 'div' and (self.depth or attrs.get('id') == 'content_views'):
            self.depth += 1
        if not self.depth:
            return
        if tag == 'img':
            raw = attrs.get('data-src') or attrs.get('data-original') or attrs.get('src')
            self.references.append(('image', raw))
        elif tag == 'a':
            self.references.append(('link', attrs.get('href')))
        elif tag in ('iframe', 'video', 'source', 'embed', 'object'):
            self.references.append((tag, attrs.get('src') or attrs.get('data')))

    def handle_endtag(self, tag):
        if tag == 'div' and self.depth:
            self.depth -= 1

    def handle_data(self, data):
        if self.depth and data.strip():
            self.fragments.append(' '.join(data.split()))


def inspect(page, expected_title, base_url):
    if expected_title not in page:
        return None
    parser = ArticleBody()
    parser.feed(page)
    body = ' '.join(parser.fragments)
    if not body:
        return None
    stamp = TIMESTAMP.search(page)
    references = [{'kind': kind, 'url': url} for kind, raw in parser.references
                  if (url := normalize_reference(base_url, raw)) is not None]
    return parser.revision or (stamp[0] if stamp else None), sha256(body.encode('utf-8')).hexdigest(), references


def observe(entry):
    candidates = (entry['url'], entry.get('linked_url'), FALLBACK + entry['url'].rsplit('/', 1)[1])
    for url in dict.fromkeys(url for url in candidates if url):
        try:
            response = subprocess.run(['curl', '-fsSL', '--max-time', '8', '-A', USER_AGENT, url],
                                      capture_output=True, timeout=10)
        except (OSError, subprocess.TimeoutExpired):
            continue
        if response.returncode:
            continue
        observed = inspect(response.stdout.decode('utf-8', errors='replace'), entry['title'], entry['url'])
        if observed is not None:
            return (*observed, url)
    return None


def collect_pending(pool, fetch, keys, attempts):
    """Keep successful reads and retry only the keys that still have no evidence."""
    observations = dict.fromkeys(keys)
    for attempt in range(attempts):
        pending = [key for key, result in observations.items() if result is None]
        if not pending:
            break
        if attempt:
            sleep(min(2 ** (attempt - 1), 4))
        observations.update(zip(pending, pool.map(fetch, pending), strict=True))
    return observations


def compare(entry, observed):
    if observed is None:
        return 2, entry['url']
    revision, digest, references, url = observed
    text_changed = revision != entry['revision_cst'] or digest != entry['text_sha256']
    references_changed = references != entry.get('references')
    detail = f'{revision or "unknown time"}  {digest}  {len(references)} references  {url}'
    if text_changed:
        detail += '  TEXT_OR_REVISION_CHANGED'
    if references_changed:
        detail += '  REFERENCES_CHANGED'
        old = {(ref['kind'], ref['url']) for ref in entry.get('references', [])}
        new = {(ref['kind'], ref['url']) for ref in references}
        changes = [*(f'  - {kind} {target}' for kind, target in sorted(old - new)),
                   *(f'  + {kind} {target}' for kind, target in sorted(new - old))]
        if changes:
            detail += '\n' + '\n'.join(changes)
    return int(text_changed or references_changed), detail


def image_urls(references):
    return {urlsplit(ref['url'])._replace(fragment='').geturl()
            for ref in references if ref['kind'] == 'image'}


def image_digest(url):
    try:
        response = subprocess.run(
            ['curl', '-fsSL', '--max-time', '8', '--max-filesize', str(IMAGE_LIMIT_BYTES), '-A', USER_AGENT, url],
            capture_output=True, timeout=10,
        )
    except (OSError, subprocess.TimeoutExpired):
        return None
    body = response.stdout
    if response.returncode or len(body) > IMAGE_LIMIT_BYTES:
        return None
    # Reject HTML placeholders and incomplete images rather than recording their hashes.
    if body.startswith(PNG_SIGNATURE) and body.endswith(b'\x00\x00\x00\x00IEND\xaeB\x60\x82'):
        return sha256(body).hexdigest()
    if body.startswith(b'\xff\xd8\xff') and body.endswith(b'\xff\xd9'):
        return sha256(body).hexdigest()
    if body.startswith((b'GIF87a', b'GIF89a')) and body.endswith(b';'):
        return sha256(body).hexdigest()
    if len(body) >= 12 and body[:4] == b'RIFF' and body[8:12] == b'WEBP':
        if int.from_bytes(body[4:8], 'little') + 8 == len(body):
            return sha256(body).hexdigest()
    return None


def compare_images(before, current):
    issues = []
    for url, digest in sorted(current.items()):
        if digest is None:
            issues.append((2, f'IMAGE_UNVERIFIED {url}'))
        elif before.get(url) is None:
            issues.append((1, f'IMAGE_BASELINE_MISSING {url}'))
        elif before[url] != digest:
            issues.append((1, f'IMAGE_CONTENT_CHANGED {url}'))
    return issues


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--snapshot', type=Path, help='Write observations to a new review file without editing the baseline')
    parser.add_argument('--text-only', action='store_true', help='Skip image bytes and check article text and references')
    parser.add_argument('--saved-html', action='append', nargs=2, metavar=('ARTICLE_ID', 'FILE'),
                        help='Compare an article saved locally as HTML. Repeat for multiple articles (text-only).')
    parser.add_argument('--article', action='append', metavar='ARTICLE_ID',
                        help='Check only the specified article ID; repeat to select more than one')
    parser.add_argument('--attempts', type=int, default=3,
                        help='Total attempts for each still-unverified article or image (default: 3)')
    args = parser.parse_args()
    if not 1 <= args.attempts <= 5:
        parser.error('--attempts must be between 1 and 5')
    baseline = json.loads(BASELINE.read_text(encoding='utf-8'))
    articles = {entry['url'].rsplit('/', 1)[1]: entry for entry in baseline}
    selected = args.article or ([article for article, _ in args.saved_html] if args.saved_html else list(articles))
    if len(selected) != len(set(selected)) or set(selected) - articles.keys():
        parser.error('Article selection contains an unknown or repeated ID')
    baseline = [articles[article] for article in selected]
    statuses = ('MATCH', 'REVIEW', 'UNVERIFIED')
    if args.saved_html:
        if not args.text_only:
            parser.error('--saved-html requires --text-only. Saved HTML does not verify the current image bytes.')
        saved = {}
        for article_id, path in args.saved_html:
            if article_id not in selected or article_id in saved:
                parser.error(f'Unselected or repeated saved article ID: {article_id}')
            try:
                entry = articles[article_id]
                archive = Path(path).read_text(encoding='utf-8-sig')
                row = inspect(archive, entry['title'], entry['url'])
                saved[article_id] = (*row, str(Path(path))) if row is not None else None
            except (OSError, UnicodeError) as error:
                parser.error(f'{article_id}: {error}')
        observed = [saved.get(entry['url'].rsplit('/', 1)[1]) for entry in baseline]
    else:
        with ThreadPoolExecutor(max_workers=len(baseline)) as pool:
            article_results = collect_pending(pool, lambda index: observe(baseline[index]), range(len(baseline)),
                                              args.attempts)
        observed = list(article_results.values())
    urls_per_article = [image_urls(record[2]) if record is not None else set() for record in observed]
    all_images = sorted(set().union(*urls_per_article))
    image_digests = {}
    if all_images and not args.text_only:
        with ThreadPoolExecutor(max_workers=min(6, len(all_images))) as pool:
            image_digests = collect_pending(pool, image_digest, all_images, args.attempts)
    outcomes = [compare(entry, record) for entry, record in zip(baseline, observed, strict=True)]
    snapshots, codes = [], []
    for entry, record, (text_code, details), urls in zip(baseline, observed, outcomes, urls_per_article, strict=True):
        article_id = entry["url"].rsplit("/", 1)[1]
        if record is None:
            source = '  (no readable saved HTML)' if args.saved_html else ''
            print(f'UNVERIFIED  {article_id}  {details}{source}')
            codes.append(text_code)
            snapshots.append(None)
            continue
        item = {**entry, 'revision_cst': record[0], 'text_sha256': record[1], 'references': record[2]}
        if args.text_only:
            code = text_code
            label = f'SAVED_{statuses[code]}' if args.saved_html else statuses[code]
            print(f'{label}  {article_id}  {details}  (images skipped)')
            item.pop('image_sha256', None)
        else:
            current = {url: image_digests[url] for url in sorted(urls)}
            issues = compare_images(entry.get('image_sha256', {}), current)
            changed = text_code == 1 or any(status == 1 for status, _ in issues)
            unverified = any(status == 2 for status, _ in issues)
            code = int(changed) | (2 if unverified else 0)
            label = 'REVIEW+UNVERIFIED' if code == 3 else statuses[code]
            print(f'{label}  {article_id}  {details}  {len(current) - len(issues)}/{len(current)} image hashes match')
            for _, detail in issues:
                print(f'  {detail}')
            item['image_sha256'] = current
        codes.append(code)
        snapshots.append(item)
    if args.snapshot:
        with args.snapshot.open('x', encoding='utf-8') as stream:
            # Preserve the historical layout with all articles; explicit subsets carry their IDs.
            data = snapshots if selected == list(articles) else dict(zip(selected, snapshots, strict=True))
            json.dump(data, stream, ensure_ascii=False, indent=2)
            stream.write('\n')
    return int(any(code & 1 for code in codes)) | (2 if any(code & 2 for code in codes) else 0)


if __name__ == '__main__':
    raise SystemExit(main())
